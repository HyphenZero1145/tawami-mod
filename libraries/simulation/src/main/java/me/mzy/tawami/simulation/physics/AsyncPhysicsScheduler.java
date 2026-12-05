package me.mzy.tawami.simulation.physics;

import java.util.concurrent.ExecutionException;
import java.util.concurrent.ForkJoinPool;
import java.util.concurrent.ForkJoinWorkerThread;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;


/**
 * Keeps exactly one physics step in flight. The client thread prepares and
 * commits steps; only {@link PhysicsWorld#simulatePreparedStep} runs in the
 * dedicated pool.
 */
public final class AsyncPhysicsScheduler implements AutoCloseable {
    public static final double TICK_BUDGET_MS = 50.0;

    private static final AtomicInteger WORKER_IDS = new AtomicInteger();

    private final PhysicsWorld physicsWorld;
    private final ForkJoinPool physicsPool;

    private Future<PhysicsWorld.StepResult> inFlight;
    private PhysicsStepEvent inFlightRecording;
    private Throwable failure;
    private boolean closed;

    public AsyncPhysicsScheduler(PhysicsWorld physicsWorld) {
        this(physicsWorld, defaultParallelism());
    }

    AsyncPhysicsScheduler(PhysicsWorld physicsWorld, int parallelism) {
        this.physicsWorld = physicsWorld;
        this.physicsPool = new ForkJoinPool(
                Math.max(1, parallelism),
                AsyncPhysicsScheduler::createWorker,
                null,
                false
        );
    }

    /**
     * Waits for and publishes the preceding tick's step. Normally the future
     * is already complete; when physics exceeds its 50 ms budget this is the
     * deliberate game-tick barrier.
     */
    public Completion finishPreviousStep() {
        Future<PhysicsWorld.StepResult> pending = inFlight;
        if (pending == null) {
            return null;
        }

        long waitStartedNanos = System.nanoTime();
        try {
            PhysicsWorld.StepResult result = pending.get();
            double waitMs = (System.nanoTime() - waitStartedNanos) / 1_000_000.0;
            double[] timings = physicsWorld.commitPreparedStep(result);
            physicsWorld.recordTraceCompletion(result, timings, waitMs);
            Completion completion = new Completion(timings, waitMs, timings[0] > TICK_BUDGET_MS, null);
            if (inFlightRecording != null) {
                inFlightRecording.finish(completion, result.preparedStep().activeVehicles().size());
            }
            return completion;
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            failure = exception;
            return new Completion(null, 0.0, false, exception);
        } catch (ExecutionException exception) {
            failure = exception.getCause() != null ? exception.getCause() : exception;
            physicsWorld.failEventTrace();
            return new Completion(null, 0.0, false, failure);
        } finally {
            inFlight = null;
            inFlightRecording = null;
        }
    }

    /**
     * Captures host state on the caller thread and starts one asynchronous
     * fixed-delta physics step.
     */
    public void startStep(double dt) {
        if (closed || failure != null) {
            return;
        }
        if (inFlight != null) {
            throw new IllegalStateException("A physics step is already in flight");
        }

        if (PhysicsStepEvent.recording()) {
            PhysicsStepEvent event = new PhysicsStepEvent();
            event.begin();
            PhysicsWorld.PreparedStep preparedStep = physicsWorld.prepareStep(dt);
            inFlight = physicsPool.submit(() -> {
                PhysicsWorld.StepResult result = physicsWorld.simulatePreparedStep(preparedStep);
                event.end();
                return result;
            });
            inFlightRecording = event;
        } else {
            PhysicsWorld.PreparedStep preparedStep = physicsWorld.prepareStep(dt);
            inFlight = physicsPool.submit(() -> physicsWorld.simulatePreparedStep(preparedStep));
        }
    }

    public Throwable failure() {
        return failure;
    }

    public int parallelism() {
        return physicsPool.getParallelism();
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;

        Future<PhysicsWorld.StepResult> pending = inFlight;
        if (pending != null) {
            try {
                pending.get();
            } catch (InterruptedException exception) {
                Thread.currentThread().interrupt();
            } catch (ExecutionException ignored) {
                // The client is already stopping; the tick path reports live failures.
            } finally {
                inFlight = null;
                inFlightRecording = null;
            }
        }

        physicsPool.shutdown();
        try {
            if (!physicsPool.awaitTermination(5, TimeUnit.SECONDS)) {
                physicsPool.shutdownNow();
            }
        } catch (InterruptedException exception) {
            physicsPool.shutdownNow();
            Thread.currentThread().interrupt();
        }
    }

    private static int defaultParallelism() {
        return Math.max(1, Runtime.getRuntime().availableProcessors() - 2);
    }

    private static ForkJoinWorkerThread createWorker(ForkJoinPool pool) {
        ForkJoinWorkerThread worker = ForkJoinPool.defaultForkJoinWorkerThreadFactory.newThread(pool);
        worker.setName("Tawami-Physics-" + WORKER_IDS.incrementAndGet());
        worker.setPriority(Math.max(Thread.MIN_PRIORITY, Thread.NORM_PRIORITY - 1));
        return worker;
    }

    public record Completion(double[] timings, double waitMs, boolean overBudget, Throwable failure) {
        public double preparationMs() {
            return timings[1];
        }

        public double publicationMs() {
            return timings[8];
        }

        public double simulationAndQueueMs() {
            return timings[0] - preparationMs() - publicationMs();
        }

        /** Preparation and collection of the same step happen on different client ticks. */
        public boolean exceedsClientBudget(double budgetMs) {
            return preparationMs() >= budgetMs || waitMs + publicationMs() >= budgetMs;
        }
    }
}

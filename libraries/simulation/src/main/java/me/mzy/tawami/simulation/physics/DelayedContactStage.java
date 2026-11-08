// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.List;
import java.util.concurrent.ForkJoinPool;
import java.util.concurrent.ForkJoinTask;

/**
 * Opt-in one-substep delayed soft-contact stage.
 *
 * <p>Owns the geometry snapshot, the prepared-contact batch and the candidate
 * cache for one physics world. The stage exists only when
 * {@code -Dtawami.delayedContacts=true} is set; with the property absent the
 * ordinary contact stage is used unchanged.</p>
 *
 * <p>Lifecycle for one 2 kHz substep:</p>
 * <ol>
 *   <li>{@link #beginSubstep} captures the geometry at the start of the substep
 *       and submits preparation of the <em>previous</em> segment.</li>
 *   <li>The internal-force stage runs while preparation is in flight.</li>
 *   <li>{@link #applyAfterInternal} joins preparation and projects the
 *       discovered contacts using the current geometry and velocities.</li>
 *   <li>{@link #beginCandidateRebuild} / {@link #appendGeneratedCandidate}
 *       retain active identities across the ten-substep candidate rebuild.</li>
 * </ol>
 *
 * <p>The stage is deliberately single-owner: all methods run on the physics
 * thread except the preparation task, which reads only the frozen snapshot and
 * writes only this stage's batch.</p>
 *
 * <p><strong>Rejected:</strong> the original implementation failed in-game
 * acceptance with severe clipping and an explosion-like response. Current-face
 * qualification and weight repairs also failed subsequent in-game acceptance.
 * Further optimization is stopped; the opt-in remains default-off and is kept
 * only for reproduction.</p>
 */
final class DelayedContactStage {
    static final String ENABLE_PROPERTY = "tawami.delayedContacts";

    private final SoftBodyCollisionManager manager;
    private final CollisionPipeline pipeline;
    private CollisionGeometrySnapshot snapshot;
    private List<SoftBodyVehicle> snapshotVehicles = List.of();
    private DelayedContactBatch batch = new DelayedContactBatch();
    private DelayedCandidateCache cache = new DelayedCandidateCache();
    private ForkJoinTask<Long> pendingPrepare;
    private long step;

    DelayedContactStage(VoxelSnapshot voxelSnapshot, SoftBodyCollisionManager manager) {
        this.manager = manager;
        this.pipeline = new CollisionPipeline(voxelSnapshot, manager,
                CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
    }

    static boolean enabledByProperty() {
        return Boolean.getBoolean(ENABLE_PROPERTY);
    }

    /** Freeze the start-of-substep geometry and start the previous-segment check. */
    void beginSubstep(List<SoftBodyVehicle> vehicles, float dt) {
        syncVehicles(vehicles);
        snapshot.capture(false);
        long currentStep = step++;
        pendingPrepare = currentPool().submit(
                () -> pipeline.prepareDelayedContacts(snapshot, batch, dt, currentStep));
    }

    /** Join preparation, then apply the discovered contacts to the current state. */
    long applyAfterInternal(List<SoftBodyVehicle> vehicles, float dt) {
        ForkJoinTask<Long> prepare = pendingPrepare;
        pendingPrepare = null;
        if (prepare != null) prepare.join();
        return pipeline.applyDelayedContacts(vehicles, batch, dt, step - 1);
    }

    /** Preserve active contacts before the ordinary candidate list is replaced. */
    void beginCandidateRebuild() {
        cache.captureActive(manager, batch);
        cache.beginRebuild(manager);
    }

    void appendGeneratedCandidate(CollisionCandidateBuffer buffer) {
        cache.appendGenerated(manager, buffer);
    }

    int candidateCount() {
        return manager.contactCount.get();
    }

    long candidateDropped() {
        return cache.dropped;
    }

    private ForkJoinPool currentPool() {
        ForkJoinPool pool = ForkJoinTask.getPool();
        if (pool != null && pool.getParallelism() > 1) return pool;
        return ForkJoinPool.commonPool();
    }

    private void syncVehicles(List<SoftBodyVehicle> vehicles) {
        if (sameVehicles(vehicles)) return;
        snapshot = new CollisionGeometrySnapshot(vehicles);
        snapshotVehicles = List.copyOf(vehicles);
        batch = new DelayedContactBatch();
        cache = new DelayedCandidateCache();
        step = 0L;
        pendingPrepare = null;
        manager.clearContacts();
    }

    private boolean sameVehicles(List<SoftBodyVehicle> vehicles) {
        if (snapshotVehicles.size() != vehicles.size()) return false;
        for (int i = 0; i < vehicles.size(); i++) {
            if (snapshotVehicles.get(i) != vehicles.get(i)) return false;
        }
        return true;
    }
}

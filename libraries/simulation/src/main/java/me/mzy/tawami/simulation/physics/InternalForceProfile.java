package me.mzy.tawami.simulation.physics;

import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.util.Arrays;

/** Reused by one vehicle's worker; read by the world only after the parallel solve joins. */
final class InternalForceProfile {
    enum Metric {
        WORKER_WALL("internal_worker_wall_us", true),
        WORKER_CPU("internal_worker_cpu_us", true),
        CPU_SAMPLES("internal_cpu_samples", false),
        WORKER_SAMPLES("internal_worker_samples", false),
        PREPARE("internal_prepare_us", true),
        PRESSURE("internal_pressure_us", true),
        DEFORM_TRIGGER("deform_trigger_us", true),
        NORMAL("normal_beam_us", true),
        SUPPORT("support_beam_us", true),
        BOUNDED("bounded_beam_us", true),
        OTHER_BEAMS("other_beam_us", true),
        BREAK_COMMIT("internal_break_commit_us", true),
        REMAINDER("internal_remainder_us", true),
        PLASTIC_CANDIDATES("plastic_candidates", false),
        NORMAL_PLASTIC("normal_plastic_updates", false),
        BOUNDED_PLASTIC("bounded_plastic_updates", false),
        OTHER_PLASTIC("other_plastic_updates", false),
        DEFORM_CHECKS("deform_trigger_checks", false),
        DEFORM_TRIGGERS("deform_trigger_beams", false);

        final String column;
        final boolean nanos;

        Metric(String column, boolean nanos) {
            this.column = column;
            this.nanos = nanos;
        }
    }

    static final Metric[] METRICS = Metric.values();
    private static final ThreadMXBean THREADS = ManagementFactory.getThreadMXBean();
    final long[] values = new long[METRICS.length];
    private long started;
    private long boundary;
    private long cpuStarted;

    void reset() {
        Arrays.fill(values, 0L);
    }

    void begin() {
        reset();
        cpuStarted = THREADS.isCurrentThreadCpuTimeSupported() && THREADS.isThreadCpuTimeEnabled()
                ? THREADS.getCurrentThreadCpuTime() : -1L;
        started = boundary = System.nanoTime();
        values[Metric.WORKER_SAMPLES.ordinal()] = 1L;
    }

    /** Called only at phase boundaries during an F8 capture, never once per beam. */
    void endPhase(Metric metric) {
        long now = System.nanoTime();
        values[metric.ordinal()] = now - boundary;
        boundary = now;
    }

    void finish() {
        values[Metric.WORKER_WALL.ordinal()] = System.nanoTime() - started;
        if (cpuStarted >= 0L) {
            long cpuFinished = THREADS.getCurrentThreadCpuTime();
            if (cpuFinished >= cpuStarted) {
                values[Metric.WORKER_CPU.ordinal()] = cpuFinished - cpuStarted;
                values[Metric.CPU_SAMPLES.ordinal()] = 1L;
            }
        }
    }

    void increment(Metric metric) {
        values[metric.ordinal()]++;
    }

    void add(InternalForceProfile other) {
        for (int i = 0; i < values.length; i++) values[i] += other.values[i];
    }
}

// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Map;

/**
 * Original speed-controlled normal-force policy for the existing bounded clutch.
 * Centrifugal force is proportional to speed squared; spring preload defines the
 * start threshold. End threshold normalizes maximum force, not a guarantee of
 * zero slip. No thermal, wear, shoe geometry, hysteresis or upstream model claim.
 */
public record CentrifugalClutchPolicy(double engageRPMStart, double engageRPMEnd,
        double capacity, double stiffness, double dampingRatio, double additionalEngineInertia) {
    public CentrifugalClutchPolicy {
        nonnegative("engageRPMStart", engageRPMStart);
        positive("engageRPMEnd", engageRPMEnd);
        if (engageRPMStart >= engageRPMEnd)
            throw new IllegalArgumentException("engageRPMEnd must exceed engageRPMStart");
        positive("lockTorque", capacity);
        nonnegative("clutchStiffness", stiffness);
        nonnegative("clutchDampingRatio", dampingRatio);
        nonnegative("additionalEngineInertia", additionalEngineInertia);
    }

    /** Input values must already have passed the assembled variable/expression resolver. */
    public static CentrifugalClutchPolicy from(Map<String, Object> parameters, double inferredCapacity) {
        return new CentrifugalClutchPolicy(required(parameters, "engageRPMStart"),
                required(parameters, "engageRPMEnd"), optional(parameters, "lockTorque", inferredCapacity),
                optional(parameters, "clutchStiffness", 10000),
                optional(parameters, "clutchDampingRatio", 1),
                optional(parameters, "additionalEngineInertia", 0));
    }

    /** Allocation-free; freeze this command once per physics substep before prediction/solve. */
    public float engagement(double crankRPM) {
        if (!Double.isFinite(crankRPM)) throw new IllegalArgumentException("crankRPM must be finite");
        double speed = Math.abs(crankRPM);
        if (speed <= engageRPMStart) return 0;
        if (speed >= engageRPMEnd) return 1;
        // Factored difference of squares avoids cancellation and squaring overflow.
        double force = (speed - engageRPMStart) / (engageRPMEnd - engageRPMStart)
                * ((speed + engageRPMStart) / (engageRPMEnd + engageRPMStart));
        return (float) Math.clamp(force, 0, 1);
    }

    /** Convenience for the existing solver's release-pedal interface. */
    public float releasePedal(double crankRPM) { return 1 - engagement(crankRPM); }

    private static double required(Map<String, Object> parameters, String key) {
        if (!parameters.containsKey(key)) throw new IllegalArgumentException(key + " must be explicit");
        Object value = parameters.get(key);
        if (!(value instanceof Number number)) throw new IllegalArgumentException(key + " must be resolved numeric data");
        return number.doubleValue();
    }

    private static double optional(Map<String, Object> parameters, String key, double fallback) {
        return parameters.containsKey(key) ? required(parameters, key) : fallback;
    }

    private static void positive(String key, double value) {
        nonnegative(key, value);
        if (value <= 0 || (float)value == 0) throw new IllegalArgumentException(key + " must be positive and float-representable");
    }

    private static void nonnegative(String key, double value) {
        if (!Double.isFinite(value) || value < 0 || value > Float.MAX_VALUE
                || value != 0 && (float)value == 0)
            throw new IllegalArgumentException(key + " must be finite, nonnegative and float-representable");
    }
}

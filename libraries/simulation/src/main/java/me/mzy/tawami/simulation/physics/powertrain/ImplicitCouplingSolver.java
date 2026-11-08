/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Stateless local backward-Euler solve for a symmetric elastic friction coupling.
 * The reduced-inertia spring solve, saturation and angular-memory rules are based on
 * maintainer Zhengyi Miao's MIT KinetiForgeVehicles
 * Source/KinetiForge/Private/VehicleClutchComponent.cpp, GetTorqueSpringModel.
 * Tawami omits its series shaft stiffness and uses caller-owned runtime arrays.
 * See SOURCE_PROVENANCE.md and docs/powertrain/powertrain-coupling-kernel-fix.md
 * for the recorded origin and subsequent numerical corrections.
 */
public final class ImplicitCouplingSolver {
    private static final float MIN_INERTIA = 1e-7f;

    private ImplicitCouplingSolver() {
    }

    /** Allocates two scratch arrays and a result; diagnostics/tests only. Runtime uses solveInto. */
    public static Result solveAllocating(float dt, float slip, float inertiaA, float inertiaB,
                               float stiffness, float dampingRatio, float capacity,
                               float engagement, float angleDifference) {
        float[] torque = {0.0f};
        float[] angle = {angleDifference};
        boolean saturated = solveInto(dt, slip, inertiaA, inertiaB, stiffness, dampingRatio,
                capacity, engagement, torque, angle, 0);
        return new Result(torque[0], angle[0], saturated);
    }

    /** Allocation-free hot-loop variant writing directly into a caller-owned runtime SoA. */
    public static boolean solveInto(float dt, float slip, float inertiaA, float inertiaB,
                                    float stiffness, float dampingRatio, float capacity, float engagement,
                                    float[] torqueState, float[] angleState, int index) {
        float lock = Math.clamp(engagement, 0.0f, 1.0f);
        if (dt <= 0.0f || lock <= 0.0f || capacity <= 0.0f) {
            torqueState[index] = 0.0f;
            angleState[index] = 0.0f;
            return false;
        }

        float ja = Math.max(inertiaA, MIN_INERTIA);
        float jb = Math.max(inertiaB, MIN_INERTIA);
        float reducedInertia = ja * jb / (ja + jb);
        float spring = Math.max(0.0f, stiffness);
        float damping = 2.0f * Math.max(0.0f, dampingRatio)
                * (float) Math.sqrt(spring * reducedInertia);
        float scaledSlip = slip * lock;
        float implicitCoefficient = spring * dt + damping;
        // Virtual elastic memory advances at lock * postSlip; damping uses the same slip.
        float denominator = 1.0f + implicitCoefficient * lock * dt / reducedInertia;
        float unconstrainedTorque = (spring * angleState[index] + implicitCoefficient * scaledSlip) / denominator;
        float currentCapacity = capacity * lock;
        float torque = Math.clamp(unconstrainedTorque, -currentCapacity, currentCapacity);
        boolean saturated = Math.abs(unconstrainedTorque) > currentCapacity;

        // Freeze elastic memory during sliding at capacity. Full disengagement clears it
        // above; partial engagement does not apply an extra per-step decay.
        float nextAngle = angleState[index];
        if (!saturated) nextAngle += lock * (slip - dt * torque / reducedInertia) * dt;
        torqueState[index] = torque;
        angleState[index] = nextAngle;
        return saturated;
    }

    public record Result(float torque, float angleDifference, boolean saturated) {
    }
}

package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ImplicitCouplingSolverTest {
    @Test
    void implicitSolveMatchesBackwardEulerEquation() {
        float dt = 0.01f;
        float slip = 20.0f;
        float ja = 0.2f;
        float jb = 1.8f;
        float stiffness = 120.0f;
        float dampingRatio = 0.35f;

        ImplicitCouplingSolver.Result result = ImplicitCouplingSolver.solveAllocating(
                dt, slip, ja, jb, stiffness, dampingRatio, 10_000.0f, 1.0f, 0.1f);

        float reduced = ja * jb / (ja + jb);
        float damping = 2.0f * dampingRatio * (float) Math.sqrt(stiffness * reduced);
        float coefficient = stiffness * dt + damping;
        float expected = (stiffness * 0.1f + coefficient * slip)
                / (1.0f + coefficient * dt / reduced);
        assertEquals(expected, result.torque(), 1e-4f);
        float postSlip = slip - dt * result.torque() / reduced;
        assertEquals(0.1f + dt * postSlip, result.angleDifference(), 1e-6f);
        assertEquals(stiffness * result.angleDifference() + damping * postSlip, result.torque(), 1e-4f);
        assertFalse(result.saturated());
    }

    @Test
    void capacityClampPreventsSpringWindup() {
        ImplicitCouplingSolver.Result result = ImplicitCouplingSolver.solveAllocating(
                0.01f, 1000.0f, 0.2f, 1.0f, 500.0f, 0.5f, 50.0f, 1.0f, 0.25f);
        assertEquals(50.0f, result.torque(), 1e-6f);
        assertEquals(0.25f, result.angleDifference(), 1e-6f);
        assertTrue(result.saturated());
    }

    @Test
    void disengagedCouplingClearsState() {
        ImplicitCouplingSolver.Result result = ImplicitCouplingSolver.solveAllocating(
                0.01f, 20.0f, 0.2f, 1.0f, 500.0f, 0.5f, 500.0f, 0.0f, 2.0f);
        assertEquals(0.0f, result.torque());
        assertEquals(0.0f, result.angleDifference());
    }

    @Test
    void partialEngagementUsesTheSamePostSlipInTorqueAndMemory() {
        float dt = .1f, lock = .5f, stiffness = 100f, oldAngle = .02f;
        var result = ImplicitCouplingSolver.solveAllocating(dt, 1f, 1f, 1f,
                stiffness, .2f, 1000f, lock, oldAngle);
        float postSlip = 1f - dt * result.torque() / .5f;
        float damping = 2f * .2f * (float) Math.sqrt(stiffness * .5f);
        assertFalse(result.saturated());
        assertEquals(oldAngle + lock * dt * postSlip, result.angleDifference(), 1e-6f);
        assertEquals(stiffness * result.angleDifference() + damping * lock * postSlip,
                result.torque(), 1e-4f);
    }

    @Test
    void closedCouplingDoesNotCreateKineticOrElasticEnergy() {
        float speedA = 2f, speedB = -1f, angle = .1f;
        float previousEnergy = .5f * speedA * speedA + speedB * speedB + 50f * angle * angle;
        for (int step = 0; step < 100; step++) {
            var result = ImplicitCouplingSolver.solveAllocating(.01f, speedA - speedB, 1f, 2f,
                    100f, .2f, 10000f, 1f, angle);
            assertFalse(result.saturated());
            speedA -= .01f * result.torque();
            speedB += .01f * result.torque() / 2f;
            angle = result.angleDifference();
            float energy = .5f * speedA * speedA + speedB * speedB + 50f * angle * angle;
            assertTrue(energy <= previousEnergy + 1e-5f);
            previousEnergy = energy;
        }
    }
}

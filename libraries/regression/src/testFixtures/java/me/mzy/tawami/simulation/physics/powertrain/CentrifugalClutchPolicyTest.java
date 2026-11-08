// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Map;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class CentrifugalClutchPolicyTest {
    @Test void thresholdsNormalForceAndRotationSymmetry() {
        var policy = new CentrifugalClutchPolicy(1000, 2000, 200, 10000, 1, 0);
        assertEquals(0, policy.engagement(1000));
        assertEquals(1, policy.engagement(2000));
        assertEquals(5f / 12f, policy.engagement(1500), 1e-7);
        assertEquals(1 - 5f / 12f, policy.releasePedal(1500), 1e-7);
        float previous = 0;
        for (int rpm = 0; rpm <= 5000; rpm += 10) {
            float engagement = policy.engagement(rpm);
            assertEquals(engagement, policy.engagement(-rpm));
            assertTrue(engagement >= previous && engagement <= 1);
            previous = engagement;
        }
    }

    @Test void explicitCapacityOverridesInferenceAndMissingCapacityUsesCallerPolicy() {
        var explicit = CentrifugalClutchPolicy.from(Map.of("engageRPMStart", 1200,
                "engageRPMEnd", 2400, "lockTorque", 320, "additionalEngineInertia", .04), 150);
        assertEquals(320, explicit.capacity());
        assertEquals(.04, explicit.additionalEngineInertia());
        var inferred = CentrifugalClutchPolicy.from(Map.of("engageRPMStart", 1200, "engageRPMEnd", 2400,
                "lockSpringCoef", .75), 150);
        assertEquals(150, inferred.capacity());
        assertEquals(10000, inferred.stiffness());
        assertEquals(1, inferred.dampingRatio());
        assertEquals(0, inferred.additionalEngineInertia());
    }

    @Test void rejectsMissingUnresolvedDegenerateAndNonfiniteValues() {
        assertThrows(IllegalArgumentException.class, () -> CentrifugalClutchPolicy.from(Map.of(), 100));
        assertThrows(IllegalArgumentException.class, () -> CentrifugalClutchPolicy.from(
                Map.of("engageRPMStart", "$start", "engageRPMEnd", 3000), 100));
        for (double bad : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY, 1e100, 1e-100}) {
            assertThrows(IllegalArgumentException.class, () -> new CentrifugalClutchPolicy(bad, 2000, 100, 10000, 1, 0));
            assertThrows(IllegalArgumentException.class, () -> new CentrifugalClutchPolicy(1000, 2000, bad, 10000, 1, 0));
        }
        assertThrows(IllegalArgumentException.class, () -> new CentrifugalClutchPolicy(2000, 2000, 100, 10000, 1, 0));
        assertThrows(IllegalArgumentException.class, () -> new CentrifugalClutchPolicy(2100, 2000, 100, 10000, 1, 0));
        var policy = new CentrifugalClutchPolicy(0, 2000, 100, 10000, 1, 0);
        assertEquals(.25, policy.engagement(1000), 1e-7);
        assertThrows(IllegalArgumentException.class, () -> policy.engagement(Double.NaN));
    }

    @Test void extremeFiniteThresholdsAvoidOverflowAndCancellation() {
        double end = Float.MAX_VALUE;
        var policy = new CentrifugalClutchPolicy(end / 2, end, 100, 10000, 1, 0);
        assertEquals(5f / 12f, policy.engagement(end * .75), 1e-7);
        assertEquals(1, policy.engagement(Double.MAX_VALUE));
        var narrow = new CentrifugalClutchPolicy(2000, Math.nextUp(2000.), 100, 10000, 1, 0);
        assertEquals(0, narrow.engagement(2000));
        assertEquals(1, narrow.engagement(Math.nextUp(2000.)));
    }

    @Test void existingCouplingMaintainsCapacityAndDissipatesForFrozenCommand() {
        var policy = new CentrifugalClutchPolicy(1000, 2000, 200, 10000, 1, 0);
        float engagement = policy.engagement(1500);
        float a = 1500 * (float)(Math.PI / 30), b = 0;
        float ja = .2f, jb = 1, dt = .0005f;
        float[] torque = {0}, twist = {0};
        double priorEnergy = .5 * ja * a * a + .5 * jb * b * b;
        for (int step = 0; step < 500; step++) {
            ImplicitCouplingSolver.solveInto(dt, a - b, ja, jb, (float)policy.stiffness(),
                    (float)policy.dampingRatio(), (float)policy.capacity(), engagement, torque, twist, 0);
            assertTrue(Math.abs(torque[0]) <= policy.capacity() * engagement + 1e-4);
            a -= dt * torque[0] / ja;
            b += dt * torque[0] / jb;
            double energy = .5 * ja * a * a + .5 * jb * b * b
                    + .5 * policy.stiffness() * twist[0] * twist[0];
            assertTrue(energy <= priorEnergy + .002, "passive two-inertia clutch");
            priorEnergy = energy;
        }
        ImplicitCouplingSolver.solveInto(dt, a - b, ja, jb, 10000, 1, 200,
                policy.engagement(500), torque, twist, 0);
        assertEquals(0, torque[0]);
        assertEquals(0, twist[0]);
    }
}

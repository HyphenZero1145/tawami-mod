/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Arrays;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class JointCouplingSolverTest {
    @Test
    void singleKelvinChannelMatchesClosedFormAndPreservesSpringState() {
        var w = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(1, .02, new double[]{2}, new double[]{10},
                new double[]{100}, new double[]{3}, new double[]{1000}, new boolean[]{false}, new double[]{.1}, w);
        double expected = (100 * .1 + 5 * 10) / (1 + 5 * .02 * 2);
        assertEquals(expected, w.torque[0], 1e-12);
        assertEquals(.1 + .02 * (10 - .02 * 2 * expected), w.nextAngle[0], 1e-12);
    }

    @Test
    void saturatedKelvinUsesPlasticSlipWithoutPuttingDampingIntoElasticMemory() {
        var w = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(1, .1, new double[]{1}, new double[]{100},
                new double[]{10}, new double[]{100}, new double[]{2}, new boolean[]{false}, new double[]{0}, w);
        assertEquals(2, w.torque[0], 1e-12);
        assertEquals(.1 * 2 / 101, w.nextAngle[0], 1e-12);
        assertTrue(w.nextSlip[0] - w.nextAngle[0] / .1 > 0);
    }

    @Test
    void dryFrictionSticksOrSlidesAndHasNoMemory() {
        var w = new JointCouplingSolver.Workspace();
        for (double slip : new double[]{-100, -1, 0, 1, 100}) {
            JointCouplingSolver.solve(1, .1, new double[]{2}, new double[]{slip},
                    new double[]{0}, new double[]{0}, new double[]{10}, new boolean[]{true}, new double[]{33}, w);
            assertEquals(Math.clamp(slip / .2, -10, 10), w.torque[0], 1e-10);
            assertEquals(0, w.nextAngle[0]);
            assertTrue(w.torque[0] * w.nextSlip[0] >= -1e-9);
        }
    }

    @Test
    void duplicateDryChannelsWithSingularSharedInertiaStillReachAnOptimalFace() {
        var w = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(2, .1, new double[]{2, 2, 2, 2}, new double[]{1, 1},
                new double[]{0, 0}, new double[]{0, 0}, new double[]{10, 10},
                new boolean[]{true, true}, new double[]{0, 0}, w);
        assertEquals(5, w.torque[0] + w.torque[1], 1e-10);
        assertEquals(0, w.nextSlip[0], 1e-10);
        assertEquals(0, w.nextSlip[1], 1e-10);
    }

    @Test
    void zeroResponseAllowsSaturatedDryFrictionAndDisconnectedClearsState() {
        var w = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(3, .1, new double[9], new double[]{2, -3, 44},
                new double[]{0, 0, 100}, new double[3], new double[]{4, 5, 0},
                new boolean[]{true, true, false}, new double[]{99, 99, 99}, w);
        assertArrayEquals(new double[]{4, -5, 0}, Arrays.copyOf(w.torque, 3), 1e-12);
        assertArrayEquals(new double[3], Arrays.copyOf(w.nextAngle, 3), 1e-12);
    }

    @Test
    void threeChannelsSatisfyIndependentConstitutiveAndCoulombConditions() {
        var random = new Random(829101);
        var w = new JointCouplingSolver.Workspace();
        for (int sample = 0; sample < 2000; sample++) {
            double r1 = .2 + 5 * random.nextDouble(), r2 = -.2 - 5 * random.nextDouble();
            double[][] j = {{1, -.5 * r1, -.5 * r1}, {1, -.5 * r2, -.5 * r2}, {0, 1, -1}};
            double[] inverseInertia = {.1 + random.nextDouble() * 10, .1 + random.nextDouble() * 4, .1 + random.nextDouble() * 4};
            double[] a = response(j, inverseInertia);
            double[] velocity = {random.nextDouble() * 100 - 50, random.nextDouble() * 100 - 50, random.nextDouble() * 100 - 50};
            double[] slip = map(j, velocity);
            double[] k = {100, 200, 0}, c = {3, 4, sample % 2 == 0 ? 0 : 10};
            double[] cap = {random.nextDouble() * 100, random.nextDouble() * 100, random.nextDouble() * 100};
            double[] q = {random.nextDouble() - .5, random.nextDouble() - .5, 0};
            boolean[] dry = {false, false, sample % 2 == 0};
            double dt = .0005 + .1 * random.nextDouble();
            JointCouplingSolver.solve(3, dt, a, slip, k, c, cap, dry, q, w);
            double[] nextVelocity = apply(j, inverseInertia, velocity, w.torque, dt);
            double[] measuredSlip = map(j, nextVelocity);
            for (int i = 0; i < 3; i++) {
                assertEquals(measuredSlip[i], w.nextSlip[i], 2e-10);
                assertTrue(Math.abs(w.torque[i]) <= cap[i] + 1e-10);
                if (dry[i]) {
                    if (Math.abs(w.torque[i]) < cap[i] - 1e-7) assertEquals(0, measuredSlip[i], 2e-7);
                    assertTrue(w.torque[i] * measuredSlip[i] >= -2e-6);
                } else {
                    double demand = k[i] * q[i] + (k[i] * dt + c[i]) * measuredSlip[i];
                    assertEquals(Math.clamp(demand, -cap[i], cap[i]), w.torque[i], 2e-7);
                    double strainRate = (w.nextAngle[i] - q[i]) / dt;
                    assertEquals(k[i] * w.nextAngle[i] + c[i] * strainRate, w.torque[i], 2e-9);
                    double plasticRate = measuredSlip[i] - strainRate;
                    assertTrue(w.torque[i] * plasticRate >= -2e-6);
                }
            }
        }
    }

    @Test
    void overlappingDctAndCenterCouplingCannotCreateKineticPlusElasticEnergy() {
        double[][] j = {{1, -1.6, -2.4}, {1, -.8, -1.2}, {0, 2, -3}};
        double[] inverseInertia = {5, 2, .5}, a = response(j, inverseInertia);
        double[] k = {600, 900, 0}, c = {8, 4, 0}, cap = {20, 30, 12};
        boolean[] dry = {false, false, true};
        double[] q = {0, 0, 0}, velocity = {120, 8, -3};
        var w = new JointCouplingSolver.Workspace();
        double previous = energy(velocity, inverseInertia, q, k);
        for (int step = 0; step < 1000; step++) {
            JointCouplingSolver.solve(3, .0005, a, map(j, velocity), k, c, cap, dry, q, w);
            velocity = apply(j, inverseInertia, velocity, w.torque, .0005);
            System.arraycopy(w.nextAngle, 0, q, 0, 3);
            double current = energy(velocity, inverseInertia, q, k);
            assertTrue(current <= previous + 1e-9, "energy grew at " + step);
            previous = current;
        }
    }

    @Test
    void channelPermutationPreservesThePhysicalSolution() {
        double[] a = {3, 1, -.5, 1, 4, .8, -.5, .8, 2};
        double[] slip = {10, -8, 3}, k = {100, 200, 0}, c = {4, 5, 0}, cap = {8, 12, 4}, q = {.1, -.2, 0};
        boolean[] dry = {false, false, true};
        var first = new JointCouplingSolver.Workspace();
        var second = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(3, .01, a, slip, k, c, cap, dry, q, first);
        int[] permutation = {2, 0, 1};
        double[] reorderedA = new double[9];
        boolean[] reorderedDry = new boolean[3];
        for (int i = 0; i < 3; i++) {
            reorderedDry[i] = dry[permutation[i]];
            for (int l = 0; l < 3; l++) reorderedA[i * 3 + l] = a[permutation[i] * 3 + permutation[l]];
        }
        JointCouplingSolver.solve(3, .01, reorderedA, permute(slip, permutation), permute(k, permutation),
                permute(c, permutation), permute(cap, permutation), reorderedDry, permute(q, permutation), second);
        for (int i = 0; i < 3; i++) {
            assertEquals(first.torque[permutation[i]], second.torque[i], 1e-10);
            assertEquals(first.nextAngle[permutation[i]], second.nextAngle[i], 1e-10);
        }
    }

    @Test
    void invalidResponseAndInputsAreRejectedRatherThanClampedIntoInventedInertias() {
        var w = new JointCouplingSolver.Workspace();
        for (double[] a : new double[][]{{1, 2, 2, 1}, {1, 1, 0, 1}, {-1, 0, 0, 1}, {1, Double.NaN, 0, 1}})
            assertThrows(IllegalArgumentException.class, () -> JointCouplingSolver.solve(2, .01, a,
                    new double[2], new double[2], new double[2], new double[]{1, 1},
                    new boolean[]{true, true}, new double[2], w));
        assertThrows(IllegalArgumentException.class, () -> JointCouplingSolver.solve(1, 0,
                new double[]{1}, new double[]{0}, new double[]{0}, new double[]{0}, new double[]{1},
                new boolean[]{true}, new double[]{0}, w));
    }

    private static double[] response(double[][] j, double[] inverseInertia) {
        double[] result = new double[9];
        for (int row = 0; row < 3; row++) for (int col = 0; col < 3; col++)
            for (int body = 0; body < 3; body++) result[row * 3 + col] += j[row][body] * inverseInertia[body] * j[col][body];
        return result;
    }
    private static double[] map(double[][] j, double[] velocity) {
        double[] result = new double[3];
        for (int row = 0; row < 3; row++) for (int body = 0; body < 3; body++) result[row] += j[row][body] * velocity[body];
        return result;
    }
    private static double[] apply(double[][] j, double[] inverseInertia, double[] velocity, double[] torque, double dt) {
        double[] result = velocity.clone();
        for (int body = 0; body < 3; body++) for (int row = 0; row < 3; row++)
            result[body] -= dt * inverseInertia[body] * j[row][body] * torque[row];
        return result;
    }
    private static double energy(double[] velocity, double[] inverseInertia, double[] q, double[] k) {
        double result = 0;
        for (int i = 0; i < 3; i++) result += .5 * velocity[i] * velocity[i] / inverseInertia[i] + .5 * k[i] * q[i] * q[i];
        return result;
    }
    private static double[] permute(double[] values, int[] order) {
        return new double[]{values[order[0]], values[order[1]], values[order[2]]};
    }
}

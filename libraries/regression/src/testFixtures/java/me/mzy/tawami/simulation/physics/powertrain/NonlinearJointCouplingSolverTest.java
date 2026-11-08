/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class NonlinearJointCouplingSolverTest {
    private static final double[][] J = {{1, -1.6, -2.4}, {1, -.8, -1.2}, {0, 2, -3}};
    private static final double[] INV_INERTIA = {5, 2, .5};

    @Test
    void exponentOneMatchesTheCompleteThreeChannelLinearJointSolve() {
        var nonlinear = new NonlinearJointCouplingSolver.Workspace();
        var linear = new JointCouplingSolver.Workspace();
        var random = new Random(915281);
        double[] a = response(J, INV_INERTIA);
        for (int sample = 0; sample < 1000; sample++) {
            double[] slip = {random.nextDouble() * 100 - 50, random.nextDouble() * 100 - 50, random.nextDouble() * 50 - 25};
            double[] k = {100, 200, 0}, c = {3, 4, .1 + random.nextDouble() * 50};
            double[] capacity = {random.nextDouble() * 100, random.nextDouble() * 100, random.nextDouble() * 100};
            double[] angle = {random.nextDouble() - .5, random.nextDouble() - .5, 0};
            double dt = .0005 + random.nextDouble() * .1;
            JointCouplingSolver.solve(3, dt, a, slip, k, c, capacity, new boolean[3], angle, linear);
            NonlinearJointCouplingSolver.solve(dt, a, slip, k, c, capacity, angle, c[2], 1, nonlinear);
            assertArrayEquals(java.util.Arrays.copyOf(linear.torque,3), nonlinear.torque, 2e-7);
            assertEquals(linear.nextAngle[0], nonlinear.nextAngle[0], 2e-9);
            assertEquals(linear.nextAngle[1], nonlinear.nextAngle[1], 2e-9);
            assertEquals(0, nonlinear.nextAngle[2]); // Third channel deliberately has no elastic state.
            assertArrayEquals(java.util.Arrays.copyOf(linear.nextSlip,3), nonlinear.nextSlip, 2e-8);
        }
    }

    @Test
    void randomSharedInertiasSatisfyAllThreeConstitutiveLawsAndPlasticPower() {
        var random = new Random(906007);
        var w = new NonlinearJointCouplingSolver.Workspace();
        for (int sample = 0; sample < 3000; sample++) {
            double r1 = .2 + random.nextDouble() * 4, r2 = sample % 4 == 0 ? r1 : .2 + random.nextDouble() * 4;
            double[][] j = {{1, -.3 * r1, -.7 * r1}, {1, -.3 * r2, -.7 * r2}, {0, 2, -1}};
            double[] inv = {.1 + random.nextDouble() * 10, .1 + random.nextDouble() * 4, .1 + random.nextDouble() * 4};
            double[] a = response(j, inv);
            double[] velocity = {random.nextDouble() * 100 - 50, random.nextDouble() * 100 - 50, random.nextDouble() * 100 - 50};
            double[] slip = map(j, velocity), k = {100, 200}, c = {3, 4};
            double[] cap = {random.nextDouble() * 100, sample % 5 == 0 ? 0 : random.nextDouble() * 100, random.nextDouble() * 100};
            double[] q = {random.nextDouble() - .5, random.nextDouble() - .5};
            double dt = .0005 + random.nextDouble() * .1;
            double coefficient = .1 + random.nextDouble() * 20, exponent = .5 + random.nextDouble() * 2.5;
            NonlinearJointCouplingSolver.solve(dt, a, slip, k, c, cap, q, coefficient, exponent, w);
            double[] nextVelocity = apply(j, inv, velocity, w.torque, dt);
            double[] observed = map(j, nextVelocity);
            assertArrayEquals(observed, w.nextSlip, 2e-9);
            for (int i = 0; i < 2; i++) {
                double demand = k[i] * q[i] + (k[i] * dt + c[i]) * observed[i];
                assertEquals(Math.clamp(demand, -cap[i], cap[i]), w.torque[i], 2e-7);
                if (cap[i] > 0) {
                    double strain = (w.nextAngle[i] - q[i]) / dt;
                    assertEquals(k[i] * w.nextAngle[i] + c[i] * strain, w.torque[i], 2e-9);
                    assertTrue(w.torque[i] * (observed[i] - strain) >= -2e-6);
                } else assertEquals(0, w.nextAngle[i]);
            }
            double expectedThird = Math.copySign(Math.min(cap[2], coefficient * Math.pow(Math.abs(observed[2]), exponent)), observed[2]);
            assertEquals(expectedThird, w.torque[2], 2e-6);
            assertTrue(w.torque[2] * observed[2] >= -1e-8);
        }
    }

    @Test
    void allPositiveExponentExamplesDissipateKineticPlusElasticEnergy() {
        double[] a = response(J, INV_INERTIA);
        var w = new NonlinearJointCouplingSolver.Workspace();
        for (double exponent : new double[]{.5, 1, 1.8, 3}) {
            double[] velocity = {120, 8, -3}, q = {0, 0}, k = {600, 900}, c = {8, 4}, cap = {20, 30, 12};
            double previous = energy(velocity, q, k);
            for (int step = 0; step < 1000; step++) {
                NonlinearJointCouplingSolver.solve(.0005, a, map(J, velocity), k, c, cap, q, 10, exponent, w);
                velocity = apply(J, INV_INERTIA, velocity, w.torque, .0005);
                q[0] = w.nextAngle[0]; q[1] = w.nextAngle[1];
                double next = energy(velocity, q, k);
                assertTrue(next <= previous + 1e-9, "exponent=" + exponent + " step=" + step);
                previous = next;
            }
        }
    }

    @Test
    void disconnectedClutchesLeaveTheScalarPowerDamperAndNoElasticMemory() {
        var w = new NonlinearJointCouplingSolver.Workspace();
        double[] a = response(J, INV_INERTIA), slip = {300, -100, 20};
        NonlinearJointCouplingSolver.solve(.1, a, slip, new double[]{100, 100}, new double[]{3, 3},
                new double[]{0, 0, 1000}, new double[]{8, -3}, 2, 1.8, w);
        assertEquals(0, w.torque[0]); assertEquals(0, w.torque[1]);
        assertArrayEquals(new double[3], w.nextAngle);
        double post = 20 - .1 * a[8] * w.torque[2];
        assertEquals(2 * Math.pow(post, 1.8), w.torque[2], 1e-8);
    }

    @Test
    void zeroViscosityOrCapacityIsAnExactTwoChannelSolve() {
        double[] a = response(J, INV_INERTIA), slip = {10, -3, 500}, k = {100, 200}, c = {4, 5}, q = {.1, -.2};
        var reference = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(2, .01, new double[]{a[0], a[1], a[3], a[4]}, slip, k, c,
                new double[]{50, 80}, new boolean[2], q, reference);
        var w = new NonlinearJointCouplingSolver.Workspace();
        for (double[] choice : new double[][]{{0, 100}, {20, 0}}) {
            NonlinearJointCouplingSolver.solve(.01, a, slip, k, c, new double[]{50, 80, choice[1]}, q, choice[0], 1.8, w);
            assertEquals(reference.torque[0], w.torque[0]);
            assertEquals(reference.torque[1], w.torque[1]);
            assertEquals(0, w.torque[2]);
        }
    }

    @Test
    void boundedLogDemandAvoidsOverflowWhenExponentOrCoefficientIsLarge() {
        var w = new NonlinearJointCouplingSolver.Workspace();
        NonlinearJointCouplingSolver.solve(.0005, new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1},
                new double[]{0, 0, 100}, new double[]{0, 0}, new double[]{0, 0},
                new double[]{0, 0, 12}, new double[2], Double.MAX_VALUE, 1000, w);
        assertEquals(12, w.torque[2], 1e-12);
        assertTrue(Double.isFinite(w.nextSlip[2]));
    }

    @Test
    void malformedParametersAndFullMatrixAreRejected() {
        var w = new NonlinearJointCouplingSolver.Workspace();
        double[] a = response(J, INV_INERTIA);
        for (double exponent : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY})
            assertThrows(IllegalArgumentException.class, () -> NonlinearJointCouplingSolver.solve(.01, a, new double[3],
                    new double[2], new double[2], new double[]{0, 0, 10}, new double[2], 1, exponent, w));
        double[] indefinite = {1, 0, 2, 0, 1, 0, 2, 0, 1};
        assertThrows(IllegalArgumentException.class, () -> NonlinearJointCouplingSolver.solve(.01, indefinite, new double[3],
                new double[2], new double[2], new double[]{0, 0, 10}, new double[2], 1, 1.8, w));
    }

    @Test
    void hugeViscosityUsesInertiaBoundInsteadOfAnUnresolvedEnormousExplicitDemand() {
        var w = new NonlinearJointCouplingSolver.Workspace();
        NonlinearJointCouplingSolver.solve(.1, new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1},
                new double[]{0, 0, .001}, new double[2], new double[2], new double[]{0, 0, 1e100},
                new double[2], 1e100, 1, w);
        assertEquals(.01, w.torque[2], 1e-12);
        assertEquals(0, w.nextSlip[2], 1e-12);
    }

    private static double[] response(double[][] j, double[] inv) {
        double[] a = new double[9];
        for (int i = 0; i < 3; i++) for (int l = 0; l < 3; l++) for (int b = 0; b < 3; b++) a[i * 3 + l] += j[i][b] * inv[b] * j[l][b];
        return a;
    }
    private static double[] map(double[][] j, double[] velocity) {
        double[] slip = new double[3];
        for (int i = 0; i < 3; i++) for (int b = 0; b < 3; b++) slip[i] += j[i][b] * velocity[b];
        return slip;
    }
    private static double[] apply(double[][] j, double[] inv, double[] velocity, double[] torque, double dt) {
        double[] next = velocity.clone();
        for (int b = 0; b < 3; b++) for (int i = 0; i < 3; i++) next[b] -= dt * inv[b] * j[i][b] * torque[i];
        return next;
    }
    private static double energy(double[] velocity, double[] q, double[] k) {
        double e = 0;
        for (int i = 0; i < 3; i++) e += .5 * velocity[i] * velocity[i] / INV_INERTIA[i];
        for (int i = 0; i < 2; i++) e += .5 * k[i] * q[i] * q[i];
        return e;
    }
}

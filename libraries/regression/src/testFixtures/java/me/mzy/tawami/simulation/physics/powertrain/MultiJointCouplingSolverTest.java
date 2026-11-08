/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class MultiJointCouplingSolverTest {
    @Test
    void fourAndFiveChannelsSatisfyConstitutiveKktAndPassivity() {
        Random random = new Random(508021);
        JointCouplingSolver.Workspace w = new JointCouplingSolver.Workspace();
        double[][] jacobian = {
                {1, -1.2, 0, 0, 0, 0, 0},
                {1, 0, -1.5, 0, 0, 0, 0},
                {0, 1, -1, 0, 0, 0, 0},
                {0, 0, 0, 1, -1.1, 0, 0},
                {0, 0, 0, 1, 0, -1.3, 0}
        };
        double[] inverseInertia = {.4, .8, .6, .5, .9, .7, .3};
        for (int n : new int[]{4, 5}) for (int sample = 0; sample < 500; sample++) {
            double[] response = response(jacobian, inverseInertia, n);
            double[] velocity = new double[7];
            for (int i = 0; i < velocity.length; i++) velocity[i] = random.nextDouble() * 80 - 40;
            double[] slip = map(jacobian, velocity, n);
            double[] stiffness = new double[n], damping = new double[n], capacity = new double[n], angle = new double[n];
            boolean[] dry = new boolean[n];
            for (int i = 0; i < n; i++) {
                dry[i] = i % 3 == 2;
                stiffness[i] = dry[i] ? 0 : 80 + random.nextDouble() * 500;
                damping[i] = random.nextDouble() * 8;
                capacity[i] = 1 + random.nextDouble() * 50;
                angle[i] = dry[i] ? 0 : random.nextDouble() - .5;
            }
            double dt = .0005 + random.nextDouble() * .02;
            JointCouplingSolver.solve(n, dt, response, slip, stiffness, damping, capacity, dry, angle, w);
            double[] nextVelocity = apply(jacobian, inverseInertia, velocity, w.torque, n, dt);
            double[] measuredSlip = map(jacobian, nextVelocity, n);
            for (int i = 0; i < n; i++) {
                assertEquals(measuredSlip[i], w.nextSlip[i], 2e-9);
                assertTrue(Math.abs(w.torque[i]) <= capacity[i] + 1e-9);
                double h = stiffness[i] * dt + damping[i];
                double inverseH = dry[i] ? 0 : 1 / h;
                double rhs = dry[i] ? slip[i] : slip[i] + stiffness[i] * angle[i] * inverseH;
                double residual = -rhs;
                for (int j = 0; j < n; j++)
                    residual += (dt * response[i * n + j] + (i == j ? inverseH : 0)) * w.torque[j];
                double tol = 2e-7 * (1 + Math.abs(rhs));
                if (w.torque[i] > -capacity[i] + 1e-7 && w.torque[i] < capacity[i] - 1e-7)
                    assertEquals(0, residual, tol);
                else if (w.torque[i] <= -capacity[i] + 1e-7) assertTrue(residual >= -tol);
                else assertTrue(residual <= tol);

                if (dry[i]) {
                    assertEquals(0, w.nextAngle[i]);
                    if (Math.abs(w.torque[i]) < capacity[i] - 1e-7) assertEquals(0, measuredSlip[i], 2e-7);
                    assertTrue(w.torque[i] * measuredSlip[i] >= -2e-6);
                } else {
                    double rate = (w.nextAngle[i] - angle[i]) / dt;
                    assertEquals(stiffness[i] * w.nextAngle[i] + damping[i] * rate, w.torque[i], 2e-8);
                    assertTrue(w.torque[i] * (measuredSlip[i] - rate) >= -2e-6);
                }
            }
            assertTrue(energy(nextVelocity, inverseInertia, w.nextAngle, stiffness, n)
                    <= energy(velocity, inverseInertia, angle, stiffness, n) + 2e-8);
        }
    }

    @Test
    void fiveChannelSingularPositiveSemidefiniteResponseIsAccepted() {
        double[] response = new double[25];
        for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) response[i * 5 + j] = 2;
        var w = new JointCouplingSolver.Workspace();
        assertDoesNotThrow(() -> JointCouplingSolver.solve(5, .1, response, new double[]{1, 1, 1, 1, 1},
                new double[5], new double[5], new double[]{10, 10, 10, 10, 10},
                new boolean[]{true, true, true, true, true}, new double[5], w));
        for (double torque : w.torque) assertTrue(Math.abs(torque) <= 10);
    }

    @Test
    void fiveChannelIndefiniteResponseIsRejected() {
        double[] response = new double[25];
        for (int i = 0; i < 5; i++) response[i * 5 + i] = 1;
        response[1] = response[5] = 2;
        assertThrows(IllegalArgumentException.class, () -> JointCouplingSolver.solve(5, .01, response,
                new double[5], new double[5], new double[5], new double[]{1, 1, 1, 1, 1},
                new boolean[]{true, true, true, true, true}, new double[5], new JointCouplingSolver.Workspace()));
    }

    @Test
    void workspaceReuseAcrossChannelCountsAndBoundsMatchesFreshWorkspace() {
        var reused = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(5, .01, identity(5), new double[]{50, -30, 20, -10, 5},
                new double[5], new double[5], new double[]{2, 3, 4, 5, 6},
                new boolean[]{true, true, true, true, true}, new double[5], reused);
        JointCouplingSolver.solve(3, .03, identity(3), new double[]{-.1, .2, -.3},
                new double[]{30, 40, 50}, new double[]{2, 3, 4}, new double[]{9, 8, 7},
                new boolean[]{false, false, false}, new double[]{.1, -.2, .3}, reused);

        double[] slip = {-.4, 1.2, -2.3, 4.5, -6.7};
        double[] stiffness = {100, 0, 200, 300, 0};
        double[] damping = {4, 0, 2, 8, 0};
        double[] capacity = {30, .5, 3, 20, 1};
        boolean[] dry = {false, true, false, false, true};
        double[] angle = {.2, 17, -.1, .05, -23};
        JointCouplingSolver.solve(5, .02, identity(5), slip, stiffness, damping, capacity, dry, angle, reused);
        var fresh = new JointCouplingSolver.Workspace();
        JointCouplingSolver.solve(5, .02, identity(5), slip, stiffness, damping, capacity, dry, angle, fresh);
        assertArrayEquals(fresh.torque, reused.torque, 1e-12);
        assertArrayEquals(fresh.nextSlip, reused.nextSlip, 1e-12);
        assertArrayEquals(fresh.nextAngle, reused.nextAngle, 1e-12);
    }

    private static double[] response(double[][] j, double[] inverseInertia, int n) {
        double[] result = new double[n * n];
        for (int row = 0; row < n; row++) for (int col = 0; col < n; col++)
            for (int body = 0; body < inverseInertia.length; body++)
                result[row * n + col] += j[row][body] * inverseInertia[body] * j[col][body];
        return result;
    }

    private static double[] identity(int n) {
        double[] result = new double[n * n];
        for (int i = 0; i < n; i++) result[i * n + i] = 1;
        return result;
    }

    private static double[] map(double[][] j, double[] velocity, int n) {
        double[] result = new double[n];
        for (int row = 0; row < n; row++) for (int body = 0; body < velocity.length; body++)
            result[row] += j[row][body] * velocity[body];
        return result;
    }

    private static double[] apply(double[][] j, double[] inverseInertia, double[] velocity,
                                  double[] torque, int n, double dt) {
        double[] result = velocity.clone();
        for (int body = 0; body < result.length; body++) for (int row = 0; row < n; row++)
            result[body] -= dt * inverseInertia[body] * j[row][body] * torque[row];
        return result;
    }

    private static double energy(double[] velocity, double[] inverseInertia, double[] angle,
                                 double[] stiffness, int n) {
        double result = 0;
        for (int i = 0; i < velocity.length; i++) result += .5 * velocity[i] * velocity[i] / inverseInertia[i];
        for (int i = 0; i < n; i++) result += .5 * stiffness[i] * angle[i] * angle[i];
        return result;
    }
}

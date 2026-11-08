/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Model derivation and design inputs: docs/powertrain/powertrain-nonlinear-joint-model.md.
 * Current reuse and provenance boundaries: docs/provenance/powertrain-current-dependency-audit.md.
 *
 * Original joint solve for two bounded Kelvin/plastic channels and one bounded
 * monotone power-law viscous channel. All share the supplied 3x3 symmetric PSD
 * response A=J M^-1 J^T. No gearbox/engagement/controller policy is embedded.
 * The first two channels use JointCouplingSolver's exact active-set elimination;
 * a scalar monotone root then resolves the nonlinear third channel simultaneously.
 */
public final class NonlinearJointCouplingSolver {
    public static final class Workspace {
        public final double[] torque = new double[3];
        public final double[] nextSlip = new double[3];
        public final double[] nextAngle = new double[3];
        private final JointCouplingSolver.Workspace linear = new JointCouplingSolver.Workspace();
        private final double[] reducedResponse = new double[4];
        private final double[] reducedSlip = new double[2];
        private final double[] stiffness = new double[3];
        private final double[] damping = new double[3];
        private final double[] capacity = new double[3];
        private final double[] angle = new double[3];
        private final boolean[] dry = new boolean[3];
    }

    private NonlinearJointCouplingSolver() { }

    /**
     * response/freeSlip/capacity have 9/3/3 entries; stiffness/damping/angle need 2.
     * viscosity has units Nm/(rad/s)^exponent in channel three's own coordinates.
     * capacity[2] is finite and nonnegative; exponent must be finite and strictly positive.
     * Only first two nextAngle entries have elastic state; nextAngle[2] is always zero.
     */
    public static void solve(double dt, double[] response, double[] freeSlip,
                             double[] stiffness, double[] damping, double[] capacity, double[] angle,
                             double viscosity, double exponent, Workspace w) {
        if (response.length < 9 || freeSlip.length < 3 || stiffness.length < 2
                || damping.length < 2 || capacity.length < 3 || angle.length < 2)
            throw new IllegalArgumentException("Short nonlinear coupling input array");
        if (!Double.isFinite(viscosity) || viscosity < 0 || !Double.isFinite(exponent) || exponent <= 0
                || !Double.isFinite(capacity[2]) || capacity[2] < 0)
            throw new IllegalArgumentException("Invalid power viscosity or capacity");
        for (int i = 0; i < 2; i++) {
            w.stiffness[i] = stiffness[i]; w.damping[i] = damping[i];
            w.capacity[i] = capacity[i]; w.angle[i] = angle[i];
        }
        w.capacity[2] = 0; w.dry[2] = false;
        // Validate the complete physical response with channel three disconnected.
        // Its capacity remains zero in this temporary linear problem, not an invented inertia.
        JointCouplingSolver.solve(3, dt, response, freeSlip, w.stiffness, w.damping,
                w.capacity, w.dry, w.angle, w.linear);
        w.reducedResponse[0] = response[0]; w.reducedResponse[1] = response[1];
        w.reducedResponse[2] = response[3]; w.reducedResponse[3] = response[4];
        double slipAtZero = freeSlip[2] - dt * (response[6] * w.linear.torque[0]
                + response[7] * w.linear.torque[1]);
        if (!Double.isFinite(slipAtZero)) throw new ArithmeticException("Nonlinear coupling slip overflow");
        double bound = demand(slipAtZero, viscosity, exponent, capacity[2]);
        if (bound != 0) {
            // The bounded dry-friction solution reaches zero slip (or capacity)
            // before any finite passive viscosity can. It supplies an inertia-based
            // upper bound even when the explicit viscous demand is astronomically large.
            w.capacity[2] = capacity[2]; w.dry[2] = true;
            JointCouplingSolver.solve(3, dt, response, freeSlip, w.stiffness, w.damping,
                    w.capacity, w.dry, w.angle, w.linear);
            bound = Math.copySign(Math.min(Math.abs(bound), Math.abs(w.linear.torque[2])), bound);
            w.capacity[2] = 0; w.dry[2] = false;
        }
        double lower = Math.min(0, bound), upper = Math.max(0, bound);
        // The elastic solution is the minimizer of a convex box problem for fixed
        // lambda. PSD A makes its Schur response monotone even when a clutch switches
        // between its free and saturated faces. No derivative at zero is required.
        for (int iteration = 0; iteration < 96 && lower < upper; iteration++) {
            double lambda = lower + (upper - lower) * .5;
            if (lambda == lower || lambda == upper) break;
            double slip = eliminate(lambda, dt, response, freeSlip, w);
            double residual = lambda - demand(slip, viscosity, exponent, capacity[2]);
            if (residual > 0) upper = lambda;
            else lower = lambda;
        }
        double lambda = lower + (upper - lower) * .5;
        double thirdSlip = eliminate(lambda, dt, response, freeSlip, w);
        w.torque[0] = w.linear.torque[0]; w.torque[1] = w.linear.torque[1]; w.torque[2] = lambda;
        w.nextAngle[0] = w.linear.nextAngle[0]; w.nextAngle[1] = w.linear.nextAngle[1]; w.nextAngle[2] = 0;
        w.nextSlip[0] = w.linear.nextSlip[0]; w.nextSlip[1] = w.linear.nextSlip[1]; w.nextSlip[2] = thirdSlip;
    }

    private static double eliminate(double lambda, double dt, double[] response, double[] freeSlip, Workspace w) {
        w.reducedSlip[0] = freeSlip[0] - dt * response[2] * lambda;
        w.reducedSlip[1] = freeSlip[1] - dt * response[5] * lambda;
        JointCouplingSolver.solve(2, dt, w.reducedResponse, w.reducedSlip, w.stiffness, w.damping,
                w.capacity, w.dry, w.angle, w.linear);
        double slip = freeSlip[2] - dt * (response[6] * w.linear.torque[0]
                + response[7] * w.linear.torque[1] + response[8] * lambda);
        if (!Double.isFinite(slip)) throw new ArithmeticException("Nonlinear coupling slip overflow");
        return slip;
    }

    private static double demand(double slip, double coefficient, double exponent, double capacity) {
        if (coefficient == 0 || capacity == 0 || slip == 0) return 0;
        // Logarithms avoid intermediate overflow/underflow before the finite authored cap.
        double logMagnitude = Math.log(coefficient) + exponent * Math.log(Math.abs(slip));
        double magnitude = logMagnitude >= Math.log(capacity) ? capacity : Math.exp(logMagnitude);
        return Math.copySign(magnitude, slip);
    }
}

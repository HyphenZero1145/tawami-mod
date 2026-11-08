// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Model derivation and design inputs: docs/powertrain/powertrain-lsd-spec.md.
 * Current reuse and provenance boundaries: docs/provenance/powertrain-current-dependency-audit.md.
 *
 * Model derivation and design inputs: docs/powertrain/powertrain-lsd-spec.md.
 * Current reuse and provenance boundaries: docs/provenance/powertrain-current-dependency-audit.md.
 * Bounded secondary coupling jointly solved with the existing elastic main clutch.
 * LSD uses Coulomb friction; splitshaft can use Coulomb friction or implicit viscosity;
 * a central differential also accepts monotone implicit power-law viscosity.
 * All branch choices are local algebra, not persistent modes or filtered controls. */
public final class LsdCouplingSolver {
    private LsdCouplingSolver() {}

    public static final class Result {
        public double clutchTorque, differentialTorque, clutchTwist;
    }

    /** Torque and speed are both in the carrier coordinate. Zero power selects drive. */
    public static double capacity(double preload, double drive, double coast, double torque, double speed) {
        return preload + (torque * speed < 0 ? coast : drive) * Math.abs(torque);
    }

    /** G is B M^-1 B^T; slip is B*w at the beginning of the transmission substage.
     * No state is committed on failure. The caller applies each torque once through its forces. */
    public static boolean solveInto(double dt, double clutchSlip, double differentialSlip,
                                    double gcc, double gcd, double gdd,
                                    double stiffness, double dampingRatio, double clutchCapacity,
                                    double engagement, double oldTwist, double differentialCapacity,
                                    Result result) {
        return solveBoundedInto(dt, clutchSlip, differentialSlip, gcc, gcd, gdd, stiffness, dampingRatio,
                clutchCapacity, engagement, oldTwist, differentialCapacity, false, 0, result);
    }

    /** Viscosity uses end-of-step slip, preventing an explicit high-coefficient overshoot. */
    public static boolean solveViscousInto(double dt, double clutchSlip, double couplingSlip,
                                          double gcc, double gcd, double gdd, double stiffness,
                                          double dampingRatio, double clutchCapacity, double engagement,
                                          double oldTwist, double couplingCapacity, double viscousCoef, Result result) {
        return solveBoundedInto(dt, clutchSlip, couplingSlip, gcc, gcd, gdd, stiffness, dampingRatio,
                clutchCapacity, engagement, oldTwist, couplingCapacity, true, viscousCoef, result);
    }

    private static boolean solveBoundedInto(double dt, double clutchSlip, double differentialSlip,
                                           double gcc, double gcd, double gdd, double stiffness,
                                           double dampingRatio, double clutchCapacity, double engagement,
                                           double oldTwist, double differentialCapacity, boolean viscous,
                                           double viscousCoef, Result result) {
        if (!(dt > 0) || !Double.isFinite(dt) || !(gcc > 0) || !(gdd > 0)
                || !Double.isFinite(gcc) || !Double.isFinite(gcd) || !Double.isFinite(gdd)
                || !Double.isFinite(clutchSlip) || !Double.isFinite(differentialSlip)
                || !Double.isFinite(oldTwist) || !nonnegative(stiffness) || !nonnegative(dampingRatio)
                || !nonnegative(clutchCapacity) || !nonnegative(differentialCapacity)
                || !Double.isFinite(engagement) || !nonnegative(viscousCoef)) return false;
        if (!(gcc - gcd * (gcd / gdd) > 0)) return false;
        double e = Math.clamp(engagement, 0, 1);
        double limit = clutchCapacity * e;
        double damping = 2 * dampingRatio * Math.sqrt(stiffness / gcc);
        double gain = e * (stiffness * dt + damping);
        double memory = limit > 0 ? stiffness * oldTwist : 0;
        if (limit == 0) gain = 0;
        double cc = 1 + gain * dt * gcc, cd = gain * dt * gcd;
        // The second row is either delta_next=0, or lambda=k*delta_next.
        // Bounds are tested against the corresponding row after solving both channels.
        double scale = viscous ? viscousCoef : 1;
        double dc = scale * dt * gcd, dd = (viscous ? 1 : 0) + scale * dt * gdd;
        double secondaryRhs = scale * differentialSlip;
        double rhs = memory + gain * clutchSlip;
        if (!Double.isFinite(cc) || !Double.isFinite(cd) || !Double.isFinite(rhs)
                || !Double.isFinite(dc) || !Double.isFinite(dd) || !Double.isFinite(secondaryRhs) || !(dd > 0)) return false;

        // Each clipped channel has an interior, positive-bound and negative-bound branch.
        // Recheck both constitutive laws, including candidates that leave a bound.
        for (int main = 0; main < 3; main++) for (int diff = 0; diff < 3; diff++) {
            double tau, lambda;
            if (main == 0 && diff == 0) {
                double determinant = cc * dd - cd * dc;
                if (!(determinant > 0) || !Double.isFinite(determinant)) continue;
                tau = (rhs * dd - cd * secondaryRhs) / determinant;
                lambda = (cc * secondaryRhs - dc * rhs) / determinant;
            } else if (main == 0) {
                lambda = diff == 1 ? differentialCapacity : -differentialCapacity;
                tau = (rhs - cd * lambda) / cc;
            } else if (diff == 0) {
                tau = main == 1 ? limit : -limit;
                lambda = (secondaryRhs - dc * tau) / dd;
            } else {
                tau = main == 1 ? limit : -limit;
                lambda = diff == 1 ? differentialCapacity : -differentialCapacity;
            }
            if (!Double.isFinite(tau) || !Double.isFinite(lambda)) continue;
            double nextClutchSlip = clutchSlip - dt * (gcc * tau + gcd * lambda);
            double unconstrained = memory + gain * nextClutchSlip;
            double requiredDiff = (secondaryRhs - dc * tau) / dd;
            if (!Double.isFinite(unconstrained) || !Double.isFinite(requiredDiff)
                    || !close(tau, Math.clamp(unconstrained, -limit, limit))
                    || !close(lambda, Math.clamp(requiredDiff, -differentialCapacity, differentialCapacity))) continue;
            // Bound roundoff before publishing; saturation freezes the main clutch's elastic memory.
            tau = Math.clamp(tau, -limit, limit);
            lambda = Math.clamp(lambda, -differentialCapacity, differentialCapacity);
            nextClutchSlip = clutchSlip - dt * (gcc * tau + gcd * lambda);
            double nextTwist = limit == 0 ? 0 : Math.abs(unconstrained) > limit
                    ? oldTwist : oldTwist + dt * e * nextClutchSlip;
            if (!Double.isFinite(nextTwist) || !Float.isFinite((float) tau)
                    || !Float.isFinite((float) lambda) || !Float.isFinite((float) nextTwist)) return false;
            result.clutchTorque = tau;
            result.differentialTorque = lambda;
            result.clutchTwist = nextTwist;
            return true;
        }
        return false;
    }
    /** Independent monotone power-law damper. Eliminate the clipped main channel, then
     * bisect its scalar secondary residual. No Newton overshoot or persistent mode. */
    public static boolean solvePowerViscousInto(double dt, double clutchSlip, double couplingSlip,
            double gcc, double gcd, double gdd, double stiffness, double dampingRatio,
            double clutchCapacity, double engagement, double oldTwist, double capacity,
            double coefficient, double exponent, Result result) {
        if (!(exponent > 0) || !Double.isFinite(exponent)) return false;
        if (exponent == 1 || coefficient == 0 || capacity == 0)
            return solveViscousInto(dt, clutchSlip, couplingSlip, gcc, gcd, gdd, stiffness,
                    dampingRatio, clutchCapacity, engagement, oldTwist, capacity, coefficient, result);
        if (!(dt > 0) || !Double.isFinite(dt) || !(gcc > 0) || !(gdd > 0)
                || !Double.isFinite(gcc) || !Double.isFinite(gcd) || !Double.isFinite(gdd)
                || !(gcc - gcd * (gcd / gdd) > 0) || !Double.isFinite(clutchSlip)
                || !Double.isFinite(couplingSlip) || !Double.isFinite(oldTwist)
                || !nonnegative(stiffness) || !nonnegative(dampingRatio)
                || !nonnegative(clutchCapacity) || !nonnegative(capacity)
                || !nonnegative(coefficient) || !Double.isFinite(engagement)) return false;
        double e = Math.clamp(engagement, 0, 1), limit = clutchCapacity * e;
        double gain = limit == 0 ? 0 : e * (stiffness * dt + 2 * dampingRatio * Math.sqrt(stiffness / gcc));
        double memory = limit == 0 ? 0 : stiffness * oldTwist;
        double cc = 1 + gain * dt * gcc, cd = gain * dt * gcd, rhs = memory + gain * clutchSlip;
        if (!Double.isFinite(cc) || !Double.isFinite(cd) || !Double.isFinite(rhs)) return false;
        double lo = -capacity, hi = capacity, lambda = 0, tau = 0;
        for (int iteration = 0; iteration < 80; iteration++) {
            lambda = lo * .5 + hi * .5;
            tau = Math.clamp((rhs - cd * lambda) / cc, -limit, limit);
            double next = couplingSlip - dt * (gcd * tau + gdd * lambda);
            if (!Double.isFinite(next) || !Double.isFinite(tau)) return false;
            double required = Math.copySign(Math.min(capacity, coefficient * Math.pow(Math.abs(next), exponent)), next);
            double residual = lambda - required;
            if (Math.abs(residual) <= 1e-10 * (1 + Math.abs(lambda))) break;
            if (residual > 0) hi = lambda; else lo = lambda;
            if (iteration == 79) return false;
        }
        double nextSlip = clutchSlip - dt * (gcc * tau + gcd * lambda);
        double unconstrained = memory + gain * nextSlip;
        double twist = limit == 0 ? 0 : Math.abs(unconstrained) > limit
                ? oldTwist : oldTwist + dt * e * nextSlip;
        if (!Double.isFinite(unconstrained) || !Float.isFinite((float)tau)
                || !Float.isFinite((float)lambda) || !Float.isFinite((float)twist)) return false;
        result.clutchTorque = tau; result.differentialTorque = lambda; result.clutchTwist = twist;
        return true;
    }
    private static boolean close(double a, double b) { return Math.abs(a - b) <= 1e-9 * (1 + Math.max(Math.abs(a), Math.abs(b))); }
    private static boolean nonnegative(double value) { return Double.isFinite(value) && value >= 0; }
}

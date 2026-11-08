/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Original positive ideal-CVT ratio controller, independent of P/R/N/D and its input coupling.
 * Explicit ratio commands are strictly validated. Optional RPM targeting linearly mixes
 * low/high load targets and applies separately specified ratio-per-second slew limits.
 * Public smoothing fields are not assumed to have these rate units or transfer functions.
 */
public final class CvtRatioSelector {
    private final double minimum;
    private final double maximum;
    private final double increasePerSecond;
    private final double decreasePerSecond;
    private double ratio;

    /** Initial/reset ratio=max is Tawami policy for a stationary launch. */
    public CvtRatioSelector(double minimum, double maximum, double increasePerSecond, double decreasePerSecond) {
        if (!Double.isFinite(minimum) || minimum <= 0 || !Double.isFinite(maximum) || maximum < minimum
                || !Double.isFinite(increasePerSecond) || increasePerSecond < 0
                || !Double.isFinite(decreasePerSecond) || decreasePerSecond < 0)
            throw new IllegalArgumentException("Invalid CVT ratio interval or slew rate");
        this.minimum = minimum;
        this.maximum = maximum;
        this.increasePerSecond = increasePerSecond;
        this.decreasePerSecond = decreasePerSecond;
        reset();
    }

    /** An instantaneous physics-thread command; the caller owns coupling-state changes. */
    public void setRatio(double commandedRatio) {
        if (!Double.isFinite(commandedRatio) || commandedRatio < minimum || commandedRatio > maximum)
            throw new IllegalArgumentException("CVT ratio command outside authored interval");
        ratio = commandedRatio;
    }

    public void approachRatio(double commandedRatio, double dt) {
        if (!Double.isFinite(commandedRatio) || commandedRatio < minimum || commandedRatio > maximum
                || !Double.isFinite(dt) || dt < 0)
            throw new IllegalArgumentException("Invalid CVT ratio target or timestep");
        double difference = commandedRatio - ratio;
        double maximumChange = (difference >= 0 ? increasePerSecond : decreasePerSecond) * dt;
        ratio += Math.copySign(Math.min(Math.abs(difference), maximumChange), difference);
        ratio = Math.clamp(ratio, minimum, maximum);
    }

    /**
     * Autonomous engineering strategy, not an upstream controller reconstruction.
     * outputAV is the CVT output before downstream gears; target input RPM is divided by its magnitude.
     * Exact zero output speed targets maximum ratio without an empirical epsilon.
     * Reverse selection belongs to another signed mechanism, not a negative CVT ratio.
     */
    public void targetRpm(double outputAV, double throttle, double lowRpm, double highRpm, double dt) {
        if (!Double.isFinite(outputAV) || !Double.isFinite(throttle) || throttle < 0 || throttle > 1
                || !Double.isFinite(lowRpm) || lowRpm <= 0 || !Double.isFinite(highRpm) || highRpm < lowRpm)
            throw new IllegalArgumentException("Invalid CVT RPM target");
        double targetRpm = lowRpm + throttle * (highRpm - lowRpm);
        double targetAV = targetRpm * Math.PI / 30;
        if (!Double.isFinite(targetAV)) throw new IllegalArgumentException("CVT RPM target overflow");
        double desired = outputAV == 0 ? maximum : Math.clamp(targetAV / Math.abs(outputAV), minimum, maximum);
        approachRatio(desired, dt);
    }

    public double ratio() { return ratio; }
    public double minimum() { return minimum; }
    public double maximum() { return maximum; }
    public void reset() { ratio = maximum; }
}

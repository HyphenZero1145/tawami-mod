// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Project missing-capacity envelope of the already selected torque model.
 * Not an authored/native clutch rule; explicit capacities always take precedence. */
public final class ProjectTurboClutchCapacity {
    /** Maintainer-selected uniform project reserve; not a fitted/native default. */
    public static final double DEFAULT_RESERVE=1.5;
    private ProjectTurboClutchCapacity() {}
    public static double baseDefault(double basePeak) {
        if(!Double.isFinite(basePeak)||basePeak<=0)throw new IllegalArgumentException("Invalid base torque peak");
        double value=DEFAULT_RESERVE*basePeak;
        if(!Double.isFinite(value)||value>Float.MAX_VALUE)throw new IllegalArgumentException("Dry capacity reserve overflow");
        return value;
    }
    public static double derive(double basePeak,double maxCurvePSI,double maxGateLimit) {
        if(!Double.isFinite(basePeak)||basePeak<=0||!Double.isFinite(maxCurvePSI)||maxCurvePSI<0
                ||!Double.isFinite(maxGateLimit)||maxGateLimit<0)throw new IllegalArgumentException("Invalid capacity envelope");
        double value=baseDefault(basePeak)*ProjectTurboTorqueGain.fromSignedCurvePSI(Math.min(maxCurvePSI,maxGateLimit));
        if(!Double.isFinite(value)||value>Float.MAX_VALUE)throw new IllegalArgumentException("Turbo capacity envelope overflow");
        return value;
    }
}

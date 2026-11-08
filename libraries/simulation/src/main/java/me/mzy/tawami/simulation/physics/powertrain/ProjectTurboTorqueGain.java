// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Equal-temperature project combustion proxy, sampled from the signed output history.
 * Sub-unit gain is a project assumption, not measured native torque or physical MAP. */
public final class ProjectTurboTorqueGain {
    private ProjectTurboTorqueGain() {}
    public static final double NOMINAL_ATMOSPHERE_PA=101325;
    public static final double PA_PER_PSI=6894.757293168;
    public static double fromSignedCurvePSI(double signedQ) {
        if(!Double.isFinite(signedQ))throw new IllegalArgumentException("Nonfinite curve Q");
        double gain=Math.max(0,1+signedQ*(PA_PER_PSI/NOMINAL_ATMOSPHERE_PA));
        if(!Double.isFinite(gain))throw new IllegalArgumentException("Torque gain overflow");
        return gain;
    }
}

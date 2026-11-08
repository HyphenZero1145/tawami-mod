// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** One output-history proxy, not physical MAP. Asymmetric slew is a project approximation
 * from permitted native scalar observations; no vehicle identity or calibration.
 * Near-closed controller demand vents the proxy; native partial-opening transients remain approximate.
 * Its owner stores the returned pressure and handles reset/transaction rollback. */
public final class ProjectTurboPressureOutput {
    public static final double RELEASE_RATE_PSI_PER_SECOND=150;
    public static final double DEFAULT_RISE_RATE_PSI_PER_SECOND=25;
    public static final double CLOSED_DEMAND=.01;
    public static final double FULL_PRESSURE_DEMAND=.02;
    private ProjectTurboPressureOutput() {}

    /** Exact constant-target slew step. Raw Q and controller demand (excluding idle rescue) are beginning-of-step inputs. */
    public static double advance(double pressure,double signedQ,double opening,boolean runningForward,double riseRate,double dt) {
        if(!Double.isFinite(pressure)||!Double.isFinite(signedQ)
                ||!Double.isFinite(opening)||opening<0||opening>1||!Double.isFinite(dt)||dt<=0
                ||dt>ProjectTurboPreparedDriver.MAX_OWNER_STEP_SECONDS||!Double.isFinite(riseRate)||riseRate<=0)
            throw new IllegalArgumentException("Invalid project turbo pressure step");
        double demandGain=Math.max(0,Math.min(1,(opening-CLOSED_DEMAND)/(FULL_PRESSURE_DEMAND-CLOSED_DEMAND)));
        double target=runningForward&&demandGain>0?signedQ*demandGain:0;
        double distance=(target>pressure?riseRate:RELEASE_RATE_PSI_PER_SECOND)*dt;
        return target>pressure?Math.min(target,pressure+distance):Math.max(target,pressure-distance);
    }
}

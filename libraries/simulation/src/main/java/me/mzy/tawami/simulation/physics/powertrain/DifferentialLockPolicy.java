// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.List;
import java.util.Map;

/** Independently chosen finite Coulomb lock between output coordinates, without a controller.
 * "locked" starts engaged, "activeLock" starts released; commands never imply wheel speed targets. */
public record DifferentialLockPolicy(double maximumTorque, double initialCommand) {
    public DifferentialLockPolicy {
        if (!Double.isFinite(maximumTorque) || maximumTorque < 0 || !Float.isFinite((float)maximumTorque)
                || !Double.isFinite(initialCommand) || initialCommand < 0 || initialCommand > 1)
            throw new IllegalArgumentException("Invalid differential lock parameters");
    }
    public static String initialMode(Map<String,Object> parameters) {
        Object mode=parameters.getOrDefault("diffType",parameters.getOrDefault("differentialType","open"));
        if (mode instanceof List<?> modes) mode=modes.isEmpty()?null:modes.getFirst();
        return mode instanceof String name?name:null;
    }
    public static boolean applies(Map<String,Object> parameters) {
        String mode=initialMode(parameters);
        return "locked".equals(mode) || "activeLock".equals(mode) || "dually".equals(mode);
    }
    /** Missing capacity uses a caller-supplied rated carrier moment, a project calibration
     * rather than an inferred upstream default. The controller remains explicit. */
    public static DifferentialLockPolicy from(Map<String,Object> parameters,double ratedCarrierMoment) {
        if (!applies(parameters)) throw new IllegalArgumentException("Not a differential lock mode");
        String key = parameters.containsKey("tawamiLockTorque") ? "tawamiLockTorque"
                : "activeLock".equals(initialMode(parameters)) && parameters.containsKey("activeLockTorque")
                ? "activeLockTorque" : "lockTorque";
        Object value=parameters.getOrDefault(key,ratedCarrierMoment);
        if (!(value instanceof Number number)) throw new IllegalArgumentException("Unresolved differential lock capacity");
        String mode=initialMode(parameters);
        return new DifferentialLockPolicy(number.doubleValue(),"locked".equals(mode)||"dually".equals(mode)?1:0);
    }
    public double capacity(double command) {
        if (!Double.isFinite(command) || command<0 || command>1)
            throw new IllegalArgumentException("Differential lock command must be in [0,1]");
        return maximumTorque*command;
    }
}

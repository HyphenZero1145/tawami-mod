// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Drive;

/** A finite dry local channel, independently of whether its actuator is a
 * split clutch or a named differential lock. Commands retain their public owners. */
final class HydraulicDryChannel {
    final LocalCouplingMap coordinate;
    final DifferentialLockPolicy lock;
    private final double splitCapacity;
    double lockCommand;

    private HydraulicDryChannel(LocalCouplingMap coordinate, double rated) {
        this.coordinate = coordinate;
        lock = coordinate.split() ? null : DifferentialLockPolicy.from(coordinate.device().parameters(), rated);
        splitCapacity = coordinate.split()
                ? ((Number)coordinate.device().parameters().get("lockTorque")).doubleValue() : 0;
        reset();
    }

    static HydraulicDryChannel[] compile(Drive drive, double ratedCrankTorque) {
        return LocalCouplingMap.compile(drive).stream()
                .filter(c -> c.split() ? "locked".equals(c.device().parameters().get("splitType"))
                        : DifferentialLockPolicy.applies(c.device().parameters()))
                .map(c -> new HydraulicDryChannel(c, ratedCrankTorque * Math.abs(c.ratedRatio())))
                .toArray(HydraulicDryChannel[]::new);
    }

    double capacity(double splitCommand) {
        return lock == null ? splitCapacity * splitCommand : lock.capacity(lockCommand);
    }

    void reset() { lockCommand = lock == null ? 0 : lock.initialCommand(); }
}

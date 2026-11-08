/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Physics-thread command and feedback boundary. No scheduling/controller algorithm is implied.
 * Commands persist until replaced, released or reset. Read feedback on the same physics owner;
 * client/UI callers must use the existing input snapshots or their own explicit handoff.
 * Gear indices address authored arrays, including neutral and reverse, rather than PRND modes.
 * See docs/powertrain/powertrain-control-interface.md for ownership and reset contracts.
 */
public interface PowertrainControlPort {
    int driveCount();
    String driveName(int drive);
    int gearCount(int drive);
    int selectedGear(int drive);
    double authoredGearRatio(int drive, int gear);
    void selectGear(int drive, int gear);
    void shiftGear(int drive, long steps);
    void releaseGearControl(int drive);
    void setDriveControls(int drive, float throttle, float clutchPedal, boolean starter);
    void releaseDriveControls(int drive);
    void setEngineTorqueFactor(int drive, double factor);
    double engineAngularVelocity(int drive);
    double engineCombustionTorque(int drive);
    double transmittedTorque(int drive);
    boolean hasDualClutch(int drive);
    boolean dualClutchExternallyControlled(int drive);
    int dualClutchGear(int drive, int channel);
    double dualClutchRatio(int drive, int channel);
    double dualClutchEngagement(int drive, int channel);
    double dualClutchTorque(int drive, int channel);
    boolean hasConverter(int drive);
    boolean hasCvt(int drive);
    boolean hasDifferentialLock(int drive);
    int differentialLockCount(int drive);
    String differentialLockName(int drive, int lock);
    void setDifferentialLockRatio(int drive, String deviceName, double command);
    double differentialLockCapacity(int drive, String deviceName);
    boolean hasSplitClutch(int drive);
    int rangeCount(int drive);
    void setRange(int drive, int range, int selection);
    double rangeRatio(int drive, int range);
    void setDifferentialLockRatio(int drive, double command);
    void setSplitClutchRatio(int drive, double command);
    void setConverterLockup(int drive, double command);
    void setCvtAutomatic(int drive, boolean automatic);
    void setCvtRatio(int drive, double ratio);
    void setDualClutchChannel(int drive, int channel, int gear, double engagement);
    void releaseDualClutchControl(int drive);
}

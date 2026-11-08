/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/** State and pedal interface for the retained, user-owned KinetiForge coupling kernel. */
public final class FrictionClutchSolver {
    private final float capacity, stiffness, dampingRatio;
    private float activeCapacity;
    private final float[] torque = new float[1];
    private final float[] twist = new float[1];
    private final float[] predictionTorque = new float[1], predictionTwist = new float[1];
    private final LsdCouplingSolver.Result coupled = new LsdCouplingSolver.Result();
    public FrictionClutchSolver(double capacity, double stiffness, double dampingRatio) {
        if (!Double.isFinite(capacity) || capacity <= 0 || capacity > Float.MAX_VALUE
                || !Double.isFinite(stiffness) || stiffness < 0 || stiffness > Float.MAX_VALUE
                || !Double.isFinite(dampingRatio) || dampingRatio < 0 || dampingRatio > Float.MAX_VALUE)
            throw new IllegalArgumentException("Invalid clutch parameters");
        this.capacity = (float) capacity;
        activeCapacity=this.capacity;
        this.stiffness = (float) stiffness;
        this.dampingRatio = (float) dampingRatio;
    }
    public float solve(float dt, double engineSpeed, double drivenSpeed, double engineInertia,
                       double drivenInertia, float pedal, boolean connected) {
        ImplicitCouplingSolver.solveInto(dt, (float) (engineSpeed - drivenSpeed),
                (float) engineInertia, (float) drivenInertia, stiffness, dampingRatio,
                activeCapacity, connected ? 1 - Math.clamp(pedal, 0, 1) : 0, torque, twist, 0);
        return torque[0];
    }
    public float predict(float dt, double engineSpeed, double drivenSpeed, double engineInertia,
                         double drivenInertia, float pedal, boolean connected) {
        predictionTwist[0] = twist[0];
        ImplicitCouplingSolver.solveInto(dt, (float) (engineSpeed - drivenSpeed),
                (float) engineInertia, (float) drivenInertia, stiffness, dampingRatio,
                activeCapacity, connected ? 1 - Math.clamp(pedal, 0, 1) : 0,
                predictionTorque, predictionTwist, 0);
        return predictionTorque[0];
    }
    /** Previews both bounded channels. Commit only after validating mapped wheel torques. */
    public boolean solveWithDifferential(float dt, double slip, double differentialSlip,
                                          double gcc, double gcd, double gdd, float pedal,
                                          boolean connected, double differentialCapacity) {
        return LsdCouplingSolver.solveInto(dt, slip, differentialSlip, gcc, gcd, gdd,
                stiffness, dampingRatio, activeCapacity, connected ? 1 - Math.clamp(pedal, 0, 1) : 0,
                twist[0], differentialCapacity, coupled);
    }
    public boolean solveWithSplit(float dt, double slip, double splitSlip, double gcc, double gcd, double gdd,
                                  float pedal, boolean connected, double splitCapacity, boolean viscous, double coefficient) {
        double engagement = connected ? 1 - Math.clamp(pedal, 0, 1) : 0;
        return viscous ? LsdCouplingSolver.solveViscousInto(dt, slip, splitSlip, gcc, gcd, gdd,
                stiffness, dampingRatio, activeCapacity, engagement, twist[0], splitCapacity, coefficient, coupled)
                : LsdCouplingSolver.solveInto(dt, slip, splitSlip, gcc, gcd, gdd,
                stiffness, dampingRatio, activeCapacity, engagement, twist[0], splitCapacity, coupled);
    }
    public boolean solveWithCenter(float dt, double slip, double axleSlip, double gcc, double gcd,
            double gdd, float pedal, boolean connected, double capacity, double coefficient, double exponent) {
        return LsdCouplingSolver.solvePowerViscousInto(dt, slip, axleSlip, gcc, gcd, gdd,
                stiffness, dampingRatio, activeCapacity, connected ? 1 - Math.clamp(pedal, 0, 1) : 0,
                twist[0], capacity, coefficient, exponent, coupled);
    }
    public void commitCoupled() {
        torque[0] = (float) coupled.clutchTorque;
        twist[0] = (float) coupled.clutchTwist;
    }
    public float coupledClutchTorque() { return (float) coupled.clutchTorque; }
    public double couplingTorque() { return coupled.differentialTorque; }
    /** Owner-selected capacity for this solve; keeps the existing elastic memory. */
    void capacityForStep(double value) {
        if(!Double.isFinite(value)||value<=0||value>Float.MAX_VALUE)throw new IllegalArgumentException("Invalid step capacity");
        activeCapacity=(float)value;
    }
    public void reset() { torque[0] = twist[0] = 0;activeCapacity=capacity; }
}

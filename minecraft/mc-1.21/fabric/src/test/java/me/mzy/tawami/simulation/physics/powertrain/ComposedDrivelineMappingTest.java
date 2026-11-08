// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic weighted center with two independently coupled axles and supported reactions. */
class ComposedDrivelineMappingTest {
    private static final double LEFT_SHARE = .3;
    private static final double DT = .01;

    private static SoftBodyVehicle rig(boolean mounts, boolean dct) {
        var center = Map.<String,Object>of("diffType", "viscous", "viscousCoef", 15,
                "viscousTorque", 50, "viscousExponent", 1, "diffTorqueSplit", LEFT_SHARE);
        var rows = new ArrayList<>(CenterPowertrainTest.devices(center, mounts, 2, -1));
        for (int i = 0; i < rows.size(); i++) {
            Device device = rows.get(i);
            if (!device.name().equals("axle0") && !device.name().equals("axle1")) continue;
            var parameters = new java.util.LinkedHashMap<>(device.parameters());
            parameters.put("diffType", "locked");
            parameters.put("lockTorque", 100_000);
            rows.set(i, new Device(device.type(), device.name(), device.inputName(), device.inputIndex(), parameters));
        }
        if (dct) {
            rows.remove(1);
            rows.set(1, new Device("dctGearbox", "box", "engine", 1,
                    Map.of("gearRatios", List.of(-2, 0, 2), "clutchTorque", 200,
                            "clutchStiffness", 10_000, "clutchDampingRatio", 1)));
        }
        var vehicle = SplitPowertrainRuntimeTest.body();
        vehicle.powertrain.addSpecs(rows);
        vehicle.powertrain.finalizeSetup();
        assertEquals(1, vehicle.powertrain.driveCount(), vehicle.powertrain.configurationDiagnostics().toString());
        return vehicle;
    }

    @Test
    void weightedCenterAndTwoAxleLocksCoupleAndDissipateInNeutral() {
        var vehicle = rig(false, false);
        vehicle.powertrain.setControls(0, 1);
        double[] initial = {12, 8, 1, -1};
        for (int i = 0; i < initial.length; i++) SplitPowertrainRuntimeTest.speed(vehicle, i, initial[i]);
        double before = hubEnergy(vehicle);

        vehicle.powertrain.solve((float)DT);
        double[] applied = wheelTorques(vehicle);
        double centerLambda = -(applied[0] + applied[1]) / 2;
        assertEquals(-centerLambda, applied[2] + applied[3], 2e-3,
                "weighted center reaction must balance the signed rear branch");
        SplitPowertrainRuntimeTest.integrate(vehicle);
        double postCenterSlip = vehicle.wheels.getAngularVelocity(0) + vehicle.wheels.getAngularVelocity(1)
                + .5 * (vehicle.wheels.getAngularVelocity(2) + vehicle.wheels.getAngularVelocity(3));

        assertEquals(Math.clamp(15 * postCenterSlip, -50, 50), centerLambda, 2e-3,
                "weighted center viscosity must use its post-step local slip");
        assertEquals(vehicle.wheels.getAngularVelocity(0), vehicle.wheels.getAngularVelocity(1), 2e-4,
                "front axle lock must equalize its local wheel speeds");
        assertEquals(vehicle.wheels.getAngularVelocity(2), vehicle.wheels.getAngularVelocity(3), 2e-4,
                "rear axle lock must equalize its local wheel speeds");
        assertTrue(hubEnergy(vehicle) <= before + 1e-5, "closed composed network generated hub energy");
        assertEquals(0, vehicle.powertrain.debugClutchTorque(), 1e-6, "neutral leaves the crank disconnected");
    }

    @Test
    void manualAndDctMountedReactionsMatchWeightedBranchTorque() {
        for (boolean dct : new boolean[]{false, true}) {
            var vehicle = rig(true, dct);
            vehicle.powertrain.requestShiftUp();
            vehicle.powertrain.engineState(0).angularVelocity = 100;
            for (int wheel = 0; wheel < 4; wheel++) SplitPowertrainRuntimeTest.speed(vehicle, wheel, 10 + wheel);
            vehicle.powertrain.solve((float)DT);

            double trunkInput = dct
                    ? vehicle.powertrain.dualClutchRatio(0, 0) * vehicle.powertrain.dualClutchTorque(0, 0)
                    + vehicle.powertrain.dualClutchRatio(0, 1) * vehicle.powertrain.dualClutchTorque(0, 1)
                    : vehicle.powertrain.debugActiveRatio() * vehicle.powertrain.debugClutchTorque();
            assertEquals(-trunkInput, LsdPowertrainRuntimeTest.moment(vehicle, 52, 54), 2e-2,
                    "common mount reacts to the gearbox weighted input");
            double[] expectedShare = {LEFT_SHARE, 1 - LEFT_SHARE};
            double[] branchRatio = {6, -5}; // mount reduction 3/5 times axle reduction 2/-1
            for (int branch = 0; branch < 2; branch++) {
                double branchTorque = (SplitPowertrainRuntimeTest.torque(vehicle, branch * 2)
                        + SplitPowertrainRuntimeTest.torque(vehicle, branch * 2 + 1)) / branchRatio[branch];
                double returned = trunkInput * expectedShare[branch];
                int first = 55 + branch * 3;
                double mountMoment = LsdPowertrainRuntimeTest.moment(vehicle, first, first + 2);
                assertEquals(-branchTorque + returned, mountMoment, 3e-2,
                        "branch mount " + branch + " routes measured outgoing torque and weighted input; branch="
                                + branchTorque + " returned=" + returned + " mount=" + mountMoment
                                + " trunkInput=" + trunkInput + " clutch=" + vehicle.powertrain.debugClutchTorque());
            }
            assertEquals(0, LsdPowertrainRuntimeTest.moment(vehicle, 0, vehicle.nodes.count - 1), 5e-2,
                    "all driveline reactions balance across the node fixture");
        }
    }

    private static double[] wheelTorques(SoftBodyVehicle vehicle) {
        double[] result = new double[4];
        for (int wheel = 0; wheel < 4; wheel++) result[wheel] = SplitPowertrainRuntimeTest.torque(vehicle, wheel);
        return result;
    }

    private static double hubEnergy(SoftBodyVehicle vehicle) {
        double energy = 0;
        for (int wheel = 0; wheel < 4; wheel++) {
            double speed = vehicle.wheels.getAngularVelocity(wheel);
            energy += .5 * vehicle.wheels.getDriveRotationalInertia(wheel) * speed * speed;
        }
        return energy;
    }
}

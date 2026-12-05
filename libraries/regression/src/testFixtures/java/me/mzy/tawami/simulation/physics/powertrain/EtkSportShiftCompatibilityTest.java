// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.Arrays;
import java.util.LinkedHashMap;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Opt-in test with the user's local vehicle and prescribed rolling motion. */
class EtkSportShiftCompatibilityTest {
    private static final float DT = .0005f;

    @Test void stageOneEtkcUsesSpeedBandsForUpshiftAndBrakingDownshift() {
        String paths = System.getenv("TAWAMI_ETKC_ROOTS");
        assumeTrue(paths != null && !paths.isBlank(), "requires local ETKC and common assets");
        var roots = Arrays.stream(paths.split(";")).map(File::new).toList();
        var parts = new LinkedHashMap<String, JsonObject>();
        var config = JBeamLoader.loadConfiguration(roots, "etkc", "2.0t-stage1.pc", parts);
        assertNotNull(config);
        var vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("etkc", config, parts, vehicle));
        var powertrain = vehicle.powertrain;
        assertTrue(powertrain.defaultSportMode());
        assertTrue(powertrain.hasConverter(0));
        for (int i = 0; i < 4; i++) powertrain.requestShiftUp();
        double third = powertrain.authoredGearRatio(0, powertrain.selectedGear(0) - 1);
        double fourth = powertrain.authoredGearRatio(0, powertrain.selectedGear(0));
        double fifth = powertrain.authoredGearRatio(0, powertrain.selectedGear(0) + 1);
        double maxRpm = ((Number) powertrain.inputDevices().stream()
                .filter(d -> d.type().equals("combustionEngine")).findFirst().orElseThrow().parameters().get("maxRPM")).doubleValue();
        double maxWheelSpeed = maxRpm * Math.PI / 30 / powertrain.debugFinalDriveRatio() * vehicle.wheels.tireRadius[2];
        double speed = .92 * maxWheelSpeed / fourth;
        setRollingMotion(vehicle, speed);
        powertrain.engineState(0).angularVelocity = .8 * maxRpm * Math.PI / 30;
        vehicle.electrics.set(ElectricSignals.DRIVER_SHIFT_CONTROL, 1);
        vehicle.electrics.set(ElectricSignals.THROTTLE_INPUT, 1);
        var inputs = vehicle.electrics.snapshot();

        for (int i = 0; i < 20; i++) {
            SplitPowertrainRuntimeTest.clearForces(vehicle);
            powertrain.solve(DT, inputs);
        }
        assertEquals("S · Shifting", powertrain.drivingShiftDisplay());
        assertEquals("4", powertrain.debugCurrentGearName());
        for (int i = 0; i < 120; i++) {
            SplitPowertrainRuntimeTest.clearForces(vehicle);
            powertrain.solve(DT, inputs);
        }
        assertTrue(powertrain.debugActiveRatio() < fourth && powertrain.debugActiveRatio() > fifth);
        for (int i = 0; i < 1600; i++) {
            SplitPowertrainRuntimeTest.clearForces(vehicle);
            powertrain.solve(DT, inputs);
        }
        assertEquals("5", powertrain.debugCurrentGearName());
        assertEquals(fifth, powertrain.debugActiveRatio(), 1e-5);
        assertTrue(powertrain.debugClutchEngagement() > 0);

        setRollingMotion(vehicle, .92 * maxWheelSpeed / third);
        vehicle.electrics.set(ElectricSignals.BRAKE_INPUT, 1);
        var braking = vehicle.electrics.snapshot();
        for (int i = 0; i < 1600; i++) {
            SplitPowertrainRuntimeTest.clearForces(vehicle);
            powertrain.solve(DT, braking);
        }
        assertEquals("3", powertrain.debugCurrentGearName());
        assertEquals(third, powertrain.debugActiveRatio(), 1e-5);
    }

    private static void setRollingMotion(SoftBodyVehicle vehicle, double speed) {
        var refs = vehicle.cameras.refNodes();
        assertNotNull(refs);
        Vector3d forward = position(vehicle, refs.ref()).sub(position(vehicle, refs.back()));
        forward.y = 0;
        forward.normalize(speed);
        Arrays.fill(vehicle.nodes.velX, (float) forward.x);
        Arrays.fill(vehicle.nodes.velZ, (float) forward.z);
        var wheels = vehicle.wheels;
        for (int wheel = 0; wheel < wheels.count; wheel++) {
            Vector3d axleStart = position(vehicle, wheels.node1[wheel]);
            Vector3d axle = position(vehicle, wheels.node2[wheel]).sub(axleStart)
                    .normalize(Math.copySign(speed / wheels.tireRadius[wheel], wheels.wheelDir[wheel]));
            for (int ray = 0; ray < wheels.numRays[wheel]; ray++) {
                int index = wheel * WheelContainer.MAX_RAYS + ray;
                setHubVelocity(vehicle, wheels.hubInnerNodes[index], axleStart, axle, forward);
                setHubVelocity(vehicle, wheels.hubOuterNodes[index], axleStart, axle, forward);
            }
        }
        vehicle.sampleMotion(DT);
    }

    private static void setHubVelocity(SoftBodyVehicle v, int node, Vector3d center, Vector3d axle, Vector3d forward) {
        Vector3d velocity = axle.cross(position(v, node).sub(center), new Vector3d()).add(forward);
        v.nodes.velX[node] = (float) velocity.x;
        v.nodes.velY[node] = (float) velocity.y;
        v.nodes.velZ[node] = (float) velocity.z;
    }

    private static Vector3d position(SoftBodyVehicle v, int node) {
        return new Vector3d(v.nodes.posX[node], v.nodes.posY[node], v.nodes.posZ[node]);
    }
}

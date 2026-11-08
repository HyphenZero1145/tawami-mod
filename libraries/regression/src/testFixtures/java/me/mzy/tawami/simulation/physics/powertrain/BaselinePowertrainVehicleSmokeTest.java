/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import java.io.File;
import java.util.HashMap;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Opt-in read-only user asset check. No upstream vehicle assets are included in this test. */
class BaselinePowertrainVehicleSmokeTest {
    @Test void userSuppliedNaturallyAspiratedManualVehicleTransfersTorque() {
        String directory = System.getenv("TAWAMI_POWERTRAIN_CORPUS");
        Assumptions.assumeTrue(directory != null && new File(directory).isDirectory());
        String vehicleName = System.getenv().getOrDefault("TAWAMI_POWERTRAIN_VEHICLE", "covet");
        String configuration = System.getenv().getOrDefault("TAWAMI_POWERTRAIN_PC", "13s_M.pc");
        var parts = new HashMap<String,JsonObject>();
        var selection = new HashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(List.of(new File(directory)), vehicleName, configuration, parts, selection));
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle(vehicleName, selection, parts, vehicle));
        assertTrue(vehicle.powertrain.driveCount() > 0, vehicle.powertrain.diagnostic());
        if (vehicleName.equals("covet") && configuration.equals("13s_M.pc"))
            assertEquals(1, vehicle.powertrain.mountedReactionCount(), vehicle.powertrain.configurationDiagnostics().toString());
        System.out.println("[powertrain smoke] final drive ratio=" + vehicle.powertrain.debugFinalDriveRatio());
        assertTrue(vehicle.powertrain.debugFinalDriveRatio() > 1, "Selected ordinary car must retain its final reduction");
        vehicle.electrics.set(ElectricSignals.SHIFT_UP_EVENT,1);
        vehicle.electrics.set(ElectricSignals.THROTTLE_INPUT,1);
        vehicle.electrics.set(ElectricSignals.CLUTCH_INPUT,0);
        vehicle.powertrain.solve(.0005f,vehicle.electrics.snapshot());
        assertTrue(vehicle.powertrain.debugActiveRatio() > 0);
        assertTrue(vehicle.powertrain.debugClutchTorque() > 0);
        double force = 0;
        for (int i = 0; i < vehicle.nodes.count; i++) {
            assertTrue(Float.isFinite(vehicle.nodes.forceX[i]));
            assertTrue(Float.isFinite(vehicle.nodes.forceY[i]));
            assertTrue(Float.isFinite(vehicle.nodes.forceZ[i]));
            force += Math.abs(vehicle.nodes.forceX[i]) + Math.abs(vehicle.nodes.forceY[i]) + Math.abs(vehicle.nodes.forceZ[i]);
        }
        assertTrue(force > 0, "An engaged running drive must apply node forces");
        // Headless rotor check: integrate velocities on fixed geometry, without terrain,
        // tire contacts or Minecraft. This exercises sustained angular transfer, not driving feel.
        for (int step = 0; step < 2000; step++) {
            for (int i = 0; i < vehicle.nodes.count; i++) {
                if (vehicle.nodes.mass[i] > 0) {
                    float scale = .0005f / vehicle.nodes.mass[i];
                    vehicle.nodes.velX[i] += vehicle.nodes.forceX[i] * scale;
                    vehicle.nodes.velY[i] += vehicle.nodes.forceY[i] * scale;
                    vehicle.nodes.velZ[i] += vehicle.nodes.forceZ[i] * scale;
                }
                vehicle.nodes.forceX[i] = vehicle.nodes.forceY[i] = vehicle.nodes.forceZ[i] = 0;
            }
            vehicle.powertrain.solve(.0005f,vehicle.electrics.snapshot());
        }
        assertTrue(vehicle.powertrain.debugEngineRPM() > 0);
        assertTrue(vehicle.powertrain.engineState(0).running,"An unloaded accelerated rotor drive must not stall");
        assertTrue(Float.isFinite(vehicle.powertrain.debugEngineRPM()));
        double rotation = 0;
        for (int wheel = 0; wheel < vehicle.wheels.count; wheel++) rotation += Math.abs(vehicle.wheels.getAngularVelocity(wheel));
        assertTrue(rotation > 0,"Drive must sustain wheel rotation");
        vehicle.powertrain.reset();
        vehicle.powertrain.engineState(0).angularVelocity = 0;
        vehicle.powertrain.engineState(0).running = false;
        vehicle.electrics.set(ElectricSignals.THROTTLE_INPUT,0);
        vehicle.electrics.set(ElectricSignals.CLUTCH_INPUT,1);
        vehicle.electrics.set(ElectricSignals.STARTER_INPUT,1);
        for (int step = 0; step < 4000; step++) vehicle.powertrain.solve(.0005f,vehicle.electrics.snapshot());
        assertTrue(vehicle.powertrain.engineState(0).running,"Starter signal must restart a stopped engine");
        assertTrue(vehicle.powertrain.debugEngineRPM() > 0);
    }
}

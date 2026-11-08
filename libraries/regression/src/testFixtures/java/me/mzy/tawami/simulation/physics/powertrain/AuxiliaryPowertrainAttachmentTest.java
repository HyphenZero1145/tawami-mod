// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class AuxiliaryPowertrainAttachmentTest {
    private static Device device(String type, String name, String parent, int port, Map<String,Object> parameters) {
        return new Device(type, name, parent, port, parameters);
    }

    private static List<Device> mainDrive(Map<String,Object> engineParameters) {
        return new ArrayList<>(List.of(
                device("combustionEngine", "engine", "dummy", 0, engineParameters),
                device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 200)),
                device("manualGearbox", "gearbox", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 2))),
                device("differential", "axle", "gearbox", 1, Map.of("gearRatio", 3)),
                device("shaft", "left", "axle", 1, Map.of("wheelName", "W0")),
                device("shaft", "right", "axle", 2, Map.of("wheelName", "W1"))));
    }

    private static Map<String,Object> engine() {
        return Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000, "torque", 100, "numberOfOutputPorts", 3);
    }

    @Test void terminalHydraulicPumpOnSeparateEnginePortKeepsDriveWithExplicitLimits() {
        var devices = mainDrive(engine());
        devices.add(device("hydraulicPump", "pump", "engine", 2, Map.of(
                "pumpType", "fixedDisplacement", "pumpMaxDisplacement", .0001,
                "pumpWorkingPressure", 20_000_000, "gearRatio", .8)));

        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("pump load")
                && note.contains("hydraulic pressure") && note.contains("actuators")));
        assertFalse(build.diagnostics().stream().anyMatch(note -> note.contains("unsupported device type 'hydraulicPump'")));
    }

    @Test void inlinePumpCannotBeRemovedFromTheWheelPowerPath() {
        var devices = new ArrayList<Device>();
        devices.add(device("combustionEngine", "engine", "dummy", 0, engine()));
        devices.add(device("hydraulicPump", "pump", "engine", 1, Map.of("pumpType", "fixedDisplacement")));
        devices.add(device("frictionClutch", "clutch", "pump", 1, Map.of("clutchTorque", 200)));
        devices.addAll(mainDrive(Map.of()).subList(2, 6));
        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("hydraulicPump attachment must be a valid terminal engine accessory")));
    }

    @Test void hydraulicPumpCannotShareAnEnginePortWithAnotherAccessory() {
        var devices = mainDrive(engine());
        devices.add(device("hydraulicPump", "pump", "engine", 2, Map.of("pumpType", "fixedDisplacement")));
        devices.add(device("compressor", "airPump", "engine", 2,
                Map.of("energyStorage", "air", "pumpDisplacement", .001)));

        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("hydraulicPump attachment must be a valid terminal engine accessory")));
    }

    @Test void unknownDeviceDownstreamOfPumpCannotBeBypassed() {
        var devices = mainDrive(engine());
        devices.add(device("hydraulicPump", "pump", "engine", 2, Map.of("pumpType", "fixedDisplacement")));
        devices.add(device("unknownHydraulicDevice", "unknown", "pump", 1, Map.of()));

        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("unsupported device type 'unknownHydraulicDevice'")));
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("hydraulicPump attachment must be a valid terminal engine accessory")));
    }

    @Test void malformedPumpConfigurationStillRejectsDrive() {
        var devices = mainDrive(engine());
        devices.add(device("hydraulicPump", "pump", "engine", 2, Map.of("pumpMaxDisplacement", Double.NaN)));

        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("pumpMaxDisplacement must be a finite number")));
    }

    @Test void ignoringPumpDoesNotMakeInvalidMainDriveValid() {
        var devices = List.of(
                device("combustionEngine", "engine", "dummy", 0, engine()),
                device("hydraulicPump", "pump", "engine", 2, Map.of("pumpType", "fixedDisplacement")));

        var build = BaselinePowertrainCompiler.compile(devices, SplitPowertrainRuntimeTest.body().wheels);

        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("pump attachment retained but not simulated")));
        assertTrue(build.diagnostics().stream().anyMatch(note -> note.contains("engine requires a supported input coupling")));
    }

    @Test void pneumaticCompressorAndMechanicalSuperchargerRemainDistinct() {
        var compressorDrive = mainDrive(engine());
        compressorDrive.add(device("compressor", "airPump", "engine", 2,
                Map.of("energyStorage", "air", "pumpDisplacement", .001)));
        var compressorBuild = BaselinePowertrainCompiler.compile(compressorDrive,
                SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1, compressorBuild.drives().size());
        assertTrue(compressorBuild.diagnostics().stream().anyMatch(note -> note.contains("pneumatic brakes are not modeled")));

        var supercharged = mainDrive(Map.of("inertia", 1, "idleRPM", 800, "maxRPM", 6000,
                "torque", 100, "supercharger", "roots"));
        var superchargerBuild = BaselinePowertrainCompiler.compile(supercharged,
                SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1, superchargerBuild.drives().size(), superchargerBuild.diagnostics().toString());
        assertTrue(superchargerBuild.diagnostics().stream().anyMatch(note -> note.contains("supercharger reference delegated to separate project admission")));
        assertFalse(superchargerBuild.diagnostics().stream().anyMatch(note -> note.contains("hydraulic pump attachment")));
    }
}

// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import me.mzy.tawami.simulation.physics.WheelContainer;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/** Independently authored synthetic tests, without upstream vehicle fixtures. */
class BaselinePowertrainInputTest {
    private static Device device(String type, String name, String parent, int port, Map<String, Object> parameters) {
        return new Device(type, name, parent, port, parameters);
    }
    private static WheelContainer wheels() {
        WheelContainer wheels = new WheelContainer(null);
        wheels.count = 2;
        wheels.name[0] = "left";
        wheels.name[1] = "right";
        return wheels;
    }
    private static List<Device> drive() {
        return new ArrayList<>(List.of(
                device("combustionEngine", "engine", "", 0, Map.of("inertia", .2, "idleRPM", 800, "maxRPM", 6000, "torque", 150)),
                device("frictionClutch", "clutch", "engine", 1, Map.of("clutchTorque", 300)),
                device("manualGearbox", "gears", "clutch", 1, Map.of("gearRatios", List.of(-2, 0, 3))),
                device("shaft", "prop", "gears", 1, Map.of("gearRatio", 2)),
                device("differential", "diff", "prop", 1, Map.of("gearRatio", 3)),
                device("shaft", "axleL", "diff", 1, Map.of("wheelName", "left")),
                device("wheel", "right", "diff", 2, Map.of())));
    }

    @Test void ratiosAndDifferentialSharesAreExplicit() {
        Build build = BaselinePowertrainCompiler.compile(drive(), wheels());
        assertTrue(build.diagnostics().isEmpty(), build.diagnostics().toString());
        assertEquals(1, build.drives().size());
        for (WheelLink link : build.drives().getFirst().wheels()) {
            assertEquals(6, link.ratio());
            assertEquals(.5, link.share());
        }
    }

    @Test void lsdCompilerPreservesLocalCoordinatesAndStaticModesIndependentOfRowOrder() {
        List<Device> devices=drive();
        devices.set(4,device("differential","diff","prop",1,Map.of("gearRatio",3,"diffType",List.of("lsd"),
                "lsdPreload",100,"lsdLockCoef",.2,"lsdRevLockCoef",.4)));
        devices.set(5,device("shaft","axleL","diff",1,Map.of("gearRatio",2,"wheelName","left")));
        devices.set(6,device("shaft","axleR","diff",2,Map.of("gearRatio",-1,"wheelName","right")));
        for (int seed=0;seed<10;seed++) {
            java.util.Collections.shuffle(devices,new java.util.Random(seed));
            Build build=BaselinePowertrainCompiler.compile(devices,wheels());
            assertEquals(1,build.drives().size(),build.diagnostics().toString());
            var lsd=build.drives().getFirst().lsd();
            assertEquals(6,lsd.carrierRatio()); assertEquals(2,lsd.leftRatio()); assertEquals(-1,lsd.rightRatio());
            assertEquals(0,build.drives().getFirst().wheels().get(lsd.leftLink()).wheelIndex());
            assertEquals(1,build.drives().getFirst().wheels().get(lsd.rightLink()).wheelIndex());
            assertTrue(build.diagnostics().toString().contains("Tawami single-transfer capacity"));
            assertFalse(build.diagnostics().toString().contains("diff[lsd"));
        }
    }
    @Test void malformedLsdParametersAndAsymmetricOrSwitchableModesDisableTheDrive() {
        for (Map<String,Object> parameters:List.<Map<String,Object>>of(
                Map.of("diffType","lsd","lsdPreload",-1), Map.of("diffType","lsd","lsdLockCoef",Double.NaN),
                Map.of("diffType","lsd","lsdRevLockCoef","$unknown"),
                Map.of("diffType","lsd","diffTorqueSplit",.6),
                Map.of("diffType",List.of("lsd","unknown")),
                Map.of("diffType","lsd","differentialType","open"))) {
            List<Device> devices=drive(); devices.set(4,device("differential","diff","prop",1,parameters));
            Build build=BaselinePowertrainCompiler.compile(devices,wheels());
            assertTrue(build.drives().isEmpty(),parameters.toString());
        }
    }
    @Test void nestedDifferentialLsdTopologyIsRejectedRatherThanFlattenedToOpen() {
        List<Device> devices=drive();
        devices.set(3,device("differential","prop","gears",1,Map.of("diffType","open")));
        devices.set(4,device("differential","diff","prop",1,Map.of("diffType","lsd")));
        devices.add(device("wheel","extra","prop",2,Map.of("wheelName","right")));
        Build build=BaselinePowertrainCompiler.compile(devices,wheels());
        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().toString().contains("LSD"));
    }
    @Test void lsdFieldsFollowExistingVariableAndConfigurationPrecedence() {
        Map<String,Object> part=Map.of("powertrain",List.of(
                List.of("type","name","inputName","inputIndex","lsdLockCoef"),
                Map.of("lsdPreload",20,"lsdRevLockCoef","$coast"),
                List.of("differential","diff","prop",1,"$drive",Map.of("lsdPreload",30))),
                "diff",Map.of("diffType","lsd","lsdPreload",10,"lsdLockCoef",.1));
        Device d=BaselinePowertrainParser.parsePart(part,Map.of("drive",.2,"coast",.05)).getFirst();
        assertEquals(10,d.parameters().get("lsdPreload"));
        assertEquals(.1,d.parameters().get("lsdLockCoef"));
        assertEquals(.05,d.parameters().get("lsdRevLockCoef"));
        assertFalse(d.inputNotices().isEmpty());
    }

    @Test void authoredRowOrderDoesNotChangeWheelLinksOrNestedReactionDependencies() {
        List<Device> devices = drive();
        devices.set(3, device("torsionReactor", "prop", "gears", 1,
                Map.of("gearRatio", 2, "torqueReactionNodes:", List.of("a", "b", "c"))));
        devices.add(device("torsionReactor", "inner", "prop", 1,
                Map.of("gearRatio", 4, "reactionAxisNodes:", List.of("from", "to"))));
        devices.set(4, device("differential", "diff", "inner", 1, Map.of("gearRatio", 3)));
        Build baseline = BaselinePowertrainCompiler.compile(devices, wheels());
        assertEquals(1, baseline.drives().size(), baseline.diagnostics().toString());
        var expected = baseline.drives().getFirst();
        assertEquals(List.of("inner", "prop"), expected.reactions().stream().map(r -> r.device().name()).toList());
        for (int seed = 0; seed < 20; seed++) {
            java.util.Collections.shuffle(devices, new java.util.Random(seed));
            Build shuffled = BaselinePowertrainCompiler.compile(devices, wheels());
            assertEquals(1, shuffled.drives().size(), shuffled.diagnostics().toString());
            var actual = shuffled.drives().getFirst();
            for (WheelLink link : expected.wheels())
                assertEquals(link, actual.wheels().stream().filter(w -> w.wheelIndex() == link.wheelIndex()).findFirst().orElseThrow());
            assertEquals(expected.reactions().stream().map(r -> r.device().name()).toList(),
                    actual.reactions().stream().map(r -> r.device().name()).toList());
            for (int index = 0; index < expected.reactions().size(); index++) {
                assertEquals(expected.reactions().get(index).inputRatio(), actual.reactions().get(index).inputRatio());
                assertEquals(expected.reactions().get(index).inputShare(), actual.reactions().get(index).inputShare());
            }
            assertFalse(shuffled.diagnostics().toString().contains("reactionAxisNodes:"),
                    "the explicit Tawami axis field is modeled configuration");
        }
    }

    @Test void dummyEngineRootAndConnectedWheelAliasAreExplicitAssumptions() {
        List<Device> devices = drive();
        Device engine = devices.getFirst();
        devices.set(0, device(engine.type(), engine.name(), "dummy", 0, engine.parameters()));
        devices.set(5, device("shaft", "axleL", "diff", 1, Map.of("connectedWheel", "left")));
        WheelContainer wheels = wheels();
        wheels.nameToIndex.put("left", 0);
        wheels.nameToIndex.put("right", 1);
        wheels.name[0] = null;
        wheels.name[1] = null;
        Build build = BaselinePowertrainCompiler.compile(devices, wheels);
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
    }

    @Test void enormousFloatParametersAndMultipleNeutralRatiosFail() {
        List<Device> devices = drive();
        Map<String, Object> parameters = new LinkedHashMap<>(devices.getFirst().parameters());
        parameters.put("inertia", 1e100);
        devices.set(0, device("combustionEngine", "engine", "", 0, parameters));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
        devices = drive();
        devices.set(2, device("manualGearbox", "gears", "clutch", 1, Map.of("gearRatios", List.of(0, 0, 3))));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
    }

    @Test void boostFallsBackToBaseCurveAndUnknownDifferentialStillFails() {
        List<Device> devices = drive();
        Device original = devices.getFirst();
        Map<String, Object> parameters = new LinkedHashMap<>(original.parameters());
        parameters.put("turbocharger", "turbo");
        devices.set(0, device(original.type(), original.name(), "", 0, parameters));
        Build build = BaselinePowertrainCompiler.compile(devices, wheels());
        assertEquals(1,build.drives().size());
        assertTrue(build.diagnostics().toString().contains("turbocharger"));
        devices = drive();
        devices.set(4, device("differential", "diff", "prop", 1, Map.of("differentialType", "unknown")));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
    }

    @Test void cyclesDuplicatesMissingParentsAndPortConflictsFail() {
        List<Device> devices = drive();
        devices.set(0, device("combustionEngine", "engine", "axleL", 1, devices.getFirst().parameters()));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
        devices = drive();
        devices.add(devices.getFirst());
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).diagnostics().toString().contains("duplicate"));
        devices = drive();
        devices.set(3, device("shaft", "prop", "absent", 1, Map.of()));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
        devices = drive();
        devices.set(6, device("wheel", "right", "diff", 1, Map.of()));
        assertTrue(BaselinePowertrainCompiler.compile(devices, wheels()).drives().isEmpty());
    }

    @Test void repeatedWheelPathsDisableAllOwners() {
        List<Device> devices = drive();
        devices.set(6, device("wheel", "right", "diff", 2, Map.of("wheelName", "left")));
        Build build = BaselinePowertrainCompiler.compile(devices, wheels());
        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().toString().contains("multiple powertrain paths"));
    }

    @Test void unknownPhysicsParameterAndExpressionAreNeverDropped() {
        List<Device> devices = drive();
        devices.set(3, device("shaft", "prop", "gears", 1, Map.of("gearRatio", "$=2+2", "friction", 2)));
        Build build = BaselinePowertrainCompiler.compile(devices, wheels());
        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().toString().contains("gearRatio"));
        assertEquals(2,devices.get(3).parameters().get("friction"));
        devices.set(3, device("shaft", "prop", "gears", 1, Map.of("gearRatio",2,"friction",2,"uiName","Prop shaft")));
        Build simplified = BaselinePowertrainCompiler.compile(devices,wheels());
        assertEquals(1,simplified.drives().size());
        assertTrue(simplified.diagnostics().toString().contains("unmodeled"));
        assertTrue(simplified.diagnostics().toString().contains("friction"));
    }

    @Test void optionalClutchCapacityAndOpenAliasDoNotDisableTheDrive() {
        List<Device> devices = drive();
        devices.set(1,device("frictionClutch","clutch","engine",1,Map.of("uiName","Clutch")));
        devices.set(4,device("differential","diff","prop",1,Map.of("diffType",List.of("open"))));
        Build build = BaselinePowertrainCompiler.compile(devices,wheels());
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        assertTrue(build.diagnostics().toString().contains("capacity inferred"));
        devices.set(4,device("differential","diff","prop",1,Map.of("diffType",List.of("open","locked"))));
        build=BaselinePowertrainCompiler.compile(devices,wheels());
        assertEquals(1,build.drives().size());
        assertTrue(build.diagnostics().toString().contains("first entry as initial static mode"));
    }

    @Test void explicitlyNumberedSingleOutputCanPassThroughAnIdealReactor() {
        List<Device> devices = drive();
        devices.set(3,device("shaft","prop","gears",1,Map.of("outputPortOverride",List.of(2))));
        devices.add(device("torsionReactor","mount","prop",2,Map.of("gearRatio",4)));
        devices.set(4,device("differential","diff","mount",1,Map.of("diffType","open")));
        Build build = BaselinePowertrainCompiler.compile(devices,wheels());
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        assertTrue(build.diagnostics().toString().contains("mount reaction not simulated"));
        assertEquals(4,build.drives().getFirst().wheels().getFirst().ratio());
        assertEquals(1,build.drives().getFirst().reactions().getFirst().inputRatio(),
                "the reaction input ratio must exclude this reactor's own reduction");
        assertEquals(1,build.drives().getFirst().reactions().getFirst().inputShare());
        assertEquals(2,build.drives().getFirst().reactions().getFirst().wheels().size());
        devices.set(3,device("shaft","prop","gears",1,Map.of("outputPortOverride",List.of(1,2))));
        assertTrue(BaselinePowertrainCompiler.compile(devices,wheels()).drives().isEmpty());
    }

    @Test void malformedRowsAndUnresolvedModifiersStillDisableTheWholeDrive() {
        List<Device> devices = drive();
        devices.set(3,device("shaft","prop","gears",1,Map.of("!parseError","invalid row")));
        assertTrue(BaselinePowertrainCompiler.compile(devices,wheels()).drives().isEmpty());
        devices.set(3,device("shaft","prop","gears",1,Map.of("$*gearRatio",2)));
        assertTrue(BaselinePowertrainCompiler.compile(devices,wheels()).drives().isEmpty());
    }

    @Test void parserMapsReorderedHeadersAndKeepsLocalScopeIsolated() {
        Map<String, Object> part = Map.of("powertrain", List.of(
                List.of("name", "type", "inputIndex", "inputName"),
                Map.of("gearRatio", "$ratio"),
                List.of("first", "shaft", 1, "gears", Map.of("wheelName", "left", "gearRatio", 4)),
                List.of("second", "shaft", 2, "diff")),
                "first", Map.of("gearRatio", 9, "friction", 5));
        List<Device> devices = BaselinePowertrainParser.parsePart(part, Map.of("ratio", 3.0));
        assertEquals(9, devices.get(0).parameters().get("gearRatio"));
        assertEquals(5, devices.get(0).parameters().get("friction"));
        assertEquals(3.0, devices.get(1).parameters().get("gearRatio"));
        assertFalse(devices.get(1).parameters().containsKey("wheelName"));
        assertEquals("gears", devices.get(0).inputName());
    }

    @Test void parserReportsInvalidRowsAndEvaluatesSupportedExpressions() {
        List<Device> bad = BaselinePowertrainParser.parsePart(Map.of("powertrain", List.of("bad")), Map.of());
        assertTrue(BaselinePowertrainCompiler.compile(bad, wheels()).drives().isEmpty());
        List<Device> expression = BaselinePowertrainParser.parsePart(Map.of("powertrain", List.of(
                List.of("type", "name", "inputName", "inputIndex"),
                List.of("shaft", "test", "gears", 1, Map.of("gearRatio", "$=2+2")))), Map.of());
        assertEquals(4.0, expression.getFirst().parameters().get("gearRatio"));
    }

    @Test void aLocalRenameLoadsItsOwnNamedConfigurationRatherThanTheOldDevices() {
        Map<String, Object> part = Map.of("powertrain", List.of(
                List.of("type", "name", "inputName", "inputIndex"),
                List.of("shaft", "oldName", "gears", 1, Map.of("name", "newName"))),
                "oldName", Map.of("gearRatio", 9, "connectedWheel", "wrongWheel"),
                "newName", Map.of("gearRatio", 3));
        Device parsed = BaselinePowertrainParser.parsePart(part, Map.of()).getFirst();
        assertEquals("newName", parsed.name());
        assertEquals(3, parsed.parameters().get("gearRatio"));
        assertFalse(parsed.parameters().containsKey("connectedWheel"));
        assertTrue(parsed.inputNotices().isEmpty());
    }

    @Test void conflictingNamedValuesKeepCurrentPolicyAndReportTheActualConflict() {
        Map<String, Object> part = Map.of("powertrain", List.of(
                List.of("type", "name", "inputName", "inputIndex", "gearRatio"),
                Map.of("gearRatio", 2),
                List.of("shaft", "prop", "gears", 1, 3, Map.of("gearRatio", 4))),
                "prop", Map.of("gearRatio", 9));
        Device parsed = BaselinePowertrainParser.parsePart(part, Map.of()).getFirst();
        assertEquals(9, parsed.parameters().get("gearRatio"));
        assertEquals(1, parsed.inputNotices().size(), "ordinary scope/column/local overrides need no warning");
        assertTrue(parsed.inputNotices().getFirst().contains("gearRatio"));
        List<Device> devices = drive();
        devices.set(3, parsed);
        Build build = BaselinePowertrainCompiler.compile(devices, wheels());
        assertEquals(1, build.drives().size(), build.diagnostics().toString());
        assertTrue(build.diagnostics().stream().anyMatch(message -> message.contains("named configuration conflicts")));
        assertFalse(build.diagnostics().toString().contains("unmodeled"));
    }

    @Test void resolvedEqualNamedValuesAndOrdinaryScopeOverridesStayQuiet() {
        Map<String, Object> part = Map.of("powertrain", List.of(
                List.of("type", "name", "inputName", "inputIndex"),
                Map.of("gearRatios", List.of(-2, 0, 1)),
                List.of("manualGearbox", "gears", "clutch", 1,
                        Map.of("gearRatios", List.of(-2.0, 0.0, "$ratio")))),
                "gears", Map.of("gearRatios", List.of(-2, 0, 3)));
        Device parsed = BaselinePowertrainParser.parsePart(part, Map.of("ratio", 3.0)).getFirst();
        assertEquals(List.of(-2, 0, 3), parsed.parameters().get("gearRatios"));
        assertTrue(parsed.inputNotices().isEmpty(), "equal final values must not warn about overwritten intermediate scope values");
    }

    @Test void aBadDisconnectedComponentDoesNotSuppressValidDrive() {
        List<Device> devices = drive();
        devices.add(device("electricMotor", "unsupported", "", 0, Map.of()));
        Build build = BaselinePowertrainCompiler.compile(devices, wheels());
        assertEquals(1, build.drives().size());
        assertFalse(build.diagnostics().isEmpty());
    }
}

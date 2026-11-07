// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.client.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

class PowertrainInputAssemblerTest {
    static final List<String> HEADER=List.of("type","name","inputName","inputIndex");
    @Test void selectedTuningOverridesRowDefaultsAndPreservesNestedComponentSiblings() {
        var parts=List.<Map<String,Object>>of(
                Map.of("powertrain",List.of(HEADER,List.of("manualGearbox","box","clutch",1),
                        List.of("differential","axle","box",1,Map.of("gearRatio",1))),
                        "box",Map.of("gearRatios",List.of("$=-$components.ratios.reverse",0,
                                "$=$components.ratios.first","$=$components.ratios.second")),
                        "components",Map.of("ratios",Map.of("first",2,"second",1,"reverse",2))),
                Map.of("components",Map.of("ratios",Map.of("first",3))),
                Map.of("components",Map.of("ratios",Map.of("second",1.5))),
                Map.of("axle",Map.of("gearRatio",4.11)));
        var devices=PowertrainInputAssembler.assemble(parts,Map.of());
        assertEquals(List.of(-2.0,0,3,1.5),devices.getFirst().parameters().get("gearRatios"));
        assertEquals(4.11,devices.get(1).parameters().get("gearRatio"));
        assertEquals(Map.of("gearRatio",1),((List<?>)((List<?>)parts.getFirst().get("powertrain")).get(2)).get(4));
    }
    @Test void sourceTableScopesAndReorderedHeadersRemainIndependent() {
        var parts=List.<Map<String,Object>>of(
                Map.of("powertrain",List.of(HEADER,Map.of("gearRatio",2),List.of("shaft","a","box",1))),
                Map.of("powertrain",List.of(List.of("name","type","inputName","inputIndex"),List.of("b","shaft","a",1))));
        var devices=PowertrainInputAssembler.assemble(parts,Map.of());
        assertEquals(2,devices.get(0).parameters().get("gearRatio"));
        assertFalse(devices.get(1).parameters().containsKey("gearRatio"));
    }
    @Test void arraysReplaceWholeValuesButNestedTuningPreservesOtherKeys() {
        var base=Map.<String,Object>of("a",Map.of("curve",List.of(1,2),"other",5));
        var result=PowertrainInputAssembler.overlay(base,Map.of("a",Map.of("curve",List.of(3))));
        assertEquals(Map.of("curve",List.of(3),"other",5),result.get("a"));
        assertEquals(List.of(1,2),((Map<?,?>)base.get("a")).get("curve"));
    }
    @Test void numericTuningOperationsUseResolvedDefaultsAndUnknownBasesStayVisible() {
        var part=Map.<String,Object>of("powertrain",List.of(HEADER,List.of("shaft","axle","box",1,Map.of("gearRatio","$ratio"))),
                "axle",Map.of("$*gearRatio","$scale","$*unknown",2));
        var device=BaselinePowertrainParser.parsePart(part,Map.of("ratio",3.0,"scale",2.0)).getFirst();
        assertEquals(6.0,device.parameters().get("gearRatio"));
        assertFalse(device.parameters().containsKey("$*gearRatio"));
        assertEquals(2,device.parameters().get("$*unknown"));
    }
    @Test void namedTuningCannotRetargetConnectivity() {
        var part=Map.<String,Object>of("powertrain",List.of(HEADER,List.of("shaft","axle","box",1)),
                "axle",Map.of("inputName","somewhereElse","gearRatio",2));
        var device=BaselinePowertrainParser.parsePart(part,Map.of()).getFirst();
        assertEquals("box",device.inputName());
        assertTrue(device.parameters().containsKey("!identityConflict"));
    }

    @Test void projectSpecificLegacyKeysNormalizeAtAssetBoundaryAndTawamiWins() {
        Map<String,Object> gearbox = Map.ofEntries(
                Map.entry("beamcraftClutchTime", .2),
                Map.entry("beamcraftCvtAutomatic", false),
                Map.entry("tawamiCvtAutomatic", true),
                Map.entry("beamcraftCvtHighRPM", 5000),
                Map.entry("beamcraftCvtLowRPM", 1000),
                Map.entry("beamcraftRatioDecreaseRate", 2),
                Map.entry("beamcraftRatioIncreaseRate", 3),
                Map.entry("beamcraftLockTorque", 40),
                Map.entry("beamcraftClutchRatioSignal", "awd"));
        var normalized = PowertrainInputAssembler.selectedDictionaries(List.of(Map.of("gearbox", gearbox)))
                .get("gearbox");

        assertEquals(.2, ((Map<?,?>) normalized).get("tawamiClutchTime"));
        assertEquals(true, ((Map<?,?>) normalized).get("tawamiCvtAutomatic"));
        assertEquals(5000, ((Map<?,?>) normalized).get("tawamiCvtHighRPM"));
        assertEquals(1000, ((Map<?,?>) normalized).get("tawamiCvtLowRPM"));
        assertEquals(2, ((Map<?,?>) normalized).get("tawamiRatioDecreaseRate"));
        assertEquals(3, ((Map<?,?>) normalized).get("tawamiRatioIncreaseRate"));
        assertEquals(40, ((Map<?,?>) normalized).get("tawamiLockTorque"));
        assertEquals("awd", ((Map<?,?>) normalized).get("tawamiClutchRatioSignal"));
        assertFalse(((Map<?,?>) normalized).containsKey("beamcraftCvtAutomatic"));
        assertTrue(((Map<?,?>) normalized).containsKey("tawamiCvtAutomatic"));
    }

    @Test void legacyAndCanonicalKeysCompileThroughTheSameDeviceParameters() {
        var oldStyle = Map.<String,Object>of(
                "powertrain", List.of(HEADER, List.of("cvtGearbox", "box", "engine", 1)),
                "box", Map.of("minGearRatio", 1, "maxGearRatio", 3, "beamcraftCvtAutomatic", false));
        var currentStyle = Map.<String,Object>of(
                "powertrain", List.of(HEADER, List.of("cvtGearbox", "box", "engine", 1)),
                "box", Map.of("minGearRatio", 1, "maxGearRatio", 3, "tawamiCvtAutomatic", false));

        var legacy = PowertrainInputAssembler.assemble(List.of(oldStyle), Map.of()).getFirst();
        var current = PowertrainInputAssembler.assemble(List.of(currentStyle), Map.of()).getFirst();

        assertEquals(current.parameters(), legacy.parameters());
        assertEquals(false, legacy.parameters().get("tawamiCvtAutomatic"));
    }

    @Test void legacyModifierKeysApplyToCanonicalFieldsAndCanonicalModifierWins() {
        var parts = List.<Map<String,Object>>of(
                Map.of("gearbox", Map.of("tawamiRatioIncreaseRate", 2)),
                Map.of("gearbox", Map.of("$+beamcraftRatioIncreaseRate", 1,
                        "$+tawamiRatioIncreaseRate", 3)));

        var merged = PowertrainInputAssembler.selectedDictionaries(parts).get("gearbox");

        assertEquals(5.0, ((Map<?,?>) merged).get("tawamiRatioIncreaseRate"));
        assertFalse(((Map<?,?>) merged).containsKey("$+beamcraftRatioIncreaseRate"));
        assertFalse(((Map<?,?>) merged).containsKey("$+tawamiRatioIncreaseRate"));
    }

    @Test void expressionsCanStillAddressLegacyExtensionPaths() {
        var part = Map.<String,Object>of(
                "powertrain", List.of(HEADER, List.of("cvtGearbox", "box", "engine", 1)),
                "box", Map.of("tawamiCvtHighRPM", "$=$components.ratios.beamcraftCvtLowRPM"),
                "components", Map.of("ratios", Map.of("beamcraftCvtLowRPM", 1200)));

        var device = PowertrainInputAssembler.assemble(List.of(part), Map.of()).getFirst();

        assertEquals(1200.0, ((Number) device.parameters().get("tawamiCvtHighRPM")).doubleValue());
    }
}

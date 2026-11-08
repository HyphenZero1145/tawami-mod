package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.AdaptiveDamperParser;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.material.RelaxedJson;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Build-time parsing with a small hand-authored fixture; no vehicle asset is copied. */
class AdaptiveDamperParserTest {

    /** Relaxed syntax with deliberately interleaved columns to check name-based lookup. */
    private static final String SYNTHETIC_DAMPER_PART = """
            {
            "controller": [
                ["fileName"],
                ["drivingDynamics/actuators/adaptiveDampers" {"name":"testDamperBank", "dampBeamNames":["link_A", "link_B"]}]
            ],
            "testDamperBank": {
                "modes": [
                    ["name", "beamDampVelocitySplitCoef", "beamDampReboundCoef", "beamDampCoef",
                     "beamDampReboundFastCoef", "beamDampFastCoef"]
                    ["gentle",  0.9, 0.6,  0.65, 0.8,  0.75]
                    ["regular", 1,   1,    1,    1,    1]
                    ["firm",    1.2, 1.25, 1.35, 1.15, 1.1]
                ]
            }
            }
            """;

    // --- file name normalization -------------------------------------------

    @Test
    void normalizesControllerFileNames() {
        assertEquals("drivingdynamics/actuators/adaptivedampers",
                AdaptiveDamperParser.normalizeControllerFileName("drivingDynamics/actuators/adaptiveDampers"));
        // A mod may spell the whole loader path; matching is suffix-based.
        assertEquals("lua/vehicle/controller/drivingdynamics/actuators/adaptivedampers",
                AdaptiveDamperParser.normalizeControllerFileName(
                        "  lua\\vehicle\\controller\\drivingDynamics\\actuators\\adaptiveDampers.lua  "));
        assertEquals("drivingdynamics/actuators/adaptivedampers",
                AdaptiveDamperParser.normalizeControllerFileName("//drivingDynamics//actuators/adaptiveDampers/"));
        assertNull(AdaptiveDamperParser.normalizeControllerFileName("   "));
        assertNull(AdaptiveDamperParser.normalizeControllerFileName(null));
    }

    @Test
    void acceptsOnlyTheAdaptiveDamperControllerFile() {
        assertTrue(AdaptiveDamperParser.isAdaptiveDamperFileName("drivingDynamics/actuators/adaptiveDampers"));
        assertTrue(AdaptiveDamperParser.isAdaptiveDamperFileName(
                "lua/vehicle/controller/drivingDynamics/actuators/adaptiveDampers.lua"));
        assertFalse(AdaptiveDamperParser.isAdaptiveDamperFileName("drivingDynamics/actuators/activeDifferential"));
        assertFalse(AdaptiveDamperParser.isAdaptiveDamperFileName(""));
        assertFalse(AdaptiveDamperParser.isAdaptiveDamperFileName(null));
    }

    // --- row parsing -------------------------------------------------------

    @Test
    void parsesTheSyntheticDamperController() {
        List<AdaptiveDamperSpec> specs = AdaptiveDamperParser.parsePart(
                RelaxedJson.parse(SYNTHETIC_DAMPER_PART), Map.of());

        assertEquals(1, specs.size());
        AdaptiveDamperSpec spec = specs.get(0);
        assertEquals("testDamperBank", spec.instanceName());
        assertEquals(List.of("link_A", "link_B"), spec.dampBeamNames());
        assertEquals(List.of("gentle", "regular", "firm"), List.copyOf(spec.modes().keySet()));
    }

    @Test
    void readsSyntheticModeCoefficientsExactly() {
        Map<String, AdaptiveDamperMode> modes = AdaptiveDamperParser.parsePart(
                RelaxedJson.parse(SYNTHETIC_DAMPER_PART), Map.of()).get(0).modes();

        AdaptiveDamperMode gentle = modes.get("gentle");
        assertEquals(0.65f, gentle.beamDampCoef(), 0.0f);
        assertEquals(0.75f, gentle.beamDampFastCoef(), 0.0f);
        assertEquals(0.6f, gentle.beamDampReboundCoef(), 0.0f);
        assertEquals(0.8f, gentle.beamDampReboundFastCoef(), 0.0f);
        assertEquals(0.9f, gentle.beamDampVelocitySplitCoef(), 0.0f);

        AdaptiveDamperMode regular = modes.get("regular");
        for (float coef : new float[]{regular.beamDampCoef(), regular.beamDampFastCoef(),
                regular.beamDampReboundCoef(), regular.beamDampReboundFastCoef(),
                regular.beamDampVelocitySplitCoef()}) {
            assertEquals(1.0f, coef, 0.0f);
        }

        AdaptiveDamperMode firm = modes.get("firm");
        assertEquals(1.35f, firm.beamDampCoef(), 0.0f);
        assertEquals(1.1f, firm.beamDampFastCoef(), 0.0f);
        assertEquals(1.25f, firm.beamDampReboundCoef(), 0.0f);
        assertEquals(1.15f, firm.beamDampReboundFastCoef(), 0.0f);
        assertEquals(1.2f, firm.beamDampVelocitySplitCoef(), 0.0f);
    }

    @Test
    void missingCoefficientColumnsDefaultToOne() {
        JsonObject part = part("""
                {
                  "controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c","dampBeamNames":["b1"]}]],
                  "c":{"modes":[["name","beamDampCoef"],["soft",0.5]]}
                }
                """);
        AdaptiveDamperMode soft = AdaptiveDamperParser.parsePart(part, Map.of())
                .get(0).modes().get("soft");

        assertEquals(0.5f, soft.beamDampCoef(), 0.0f);
        assertEquals(1.0f, soft.beamDampFastCoef(), 0.0f);
        assertEquals(1.0f, soft.beamDampReboundCoef(), 0.0f);
        assertEquals(1.0f, soft.beamDampReboundFastCoef(), 0.0f);
        assertEquals(1.0f, soft.beamDampVelocitySplitCoef(), 0.0f);
    }

    @Test
    void dampBeamNamesFallBackToTheNamedControllerObject() {
        JsonObject part = part("""
                {
                  "controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c"}]],
                  "c":{
                    "dampBeamNames":["only_front"],
                    "modes":[["name"],["soft"]]
                  }
                }
                """);
        assertEquals(List.of("only_front"), AdaptiveDamperParser.parsePart(part, Map.of())
                .get(0).dampBeamNames());
    }

    @Test
    void inlineObjectOverridesAModeTableCell() {
        JsonObject part = part("""
                {
                  "controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c","dampBeamNames":["b"]}]],
                  "c":{"modes":[["name","beamDampCoef"],["hard",1.5,{"beamDampCoef":2.5}]]}
                }
                """);
        assertEquals(2.5f, AdaptiveDamperParser.parsePart(part, Map.of())
                .get(0).modes().get("hard").beamDampCoef(), 0.0f);
    }

    // --- graceful degradation ---------------------------------------------

    @Test
    void malformedOrUnrelatedDeclarationsYieldNoControllers() {
        assertTrue(AdaptiveDamperParser.parsePart(null, Map.of()).isEmpty());
        assertTrue(AdaptiveDamperParser.parsePart(part("{}"), Map.of()).isEmpty());
        assertTrue(AdaptiveDamperParser.parsePart(part("{\"controller\":{}}"), Map.of()).isEmpty());

        // A different controller file name.
        assertTrue(AdaptiveDamperParser.parsePart(part("""
                {"controller":[["fileName"],["drivingDynamics/actuators/activeDifferential",{"name":"c"}]]}
                """), Map.of()).isEmpty());

        // Adaptive damper row without a resolvable instance name.
        assertTrue(AdaptiveDamperParser.parsePart(part("""
                {"controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{}]]}
                """), Map.of()).isEmpty());

        // Instance name points at a part section that does not exist.
        assertTrue(AdaptiveDamperParser.parsePart(part("""
                {"controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"ghost"}]]}
                """), Map.of()).isEmpty());

        // Named object exists but declares no mode table.
        assertTrue(AdaptiveDamperParser.parsePart(part("""
                {"controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c"}]],"c":{}}
                """), Map.of()).isEmpty());

        // Mode table without the required "name" column.
        assertTrue(AdaptiveDamperParser.parsePart(part("""
                {"controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c"}]],
                 "c":{"modes":[["beamDampCoef"],[0.5]]}}
                """), Map.of()).isEmpty());
    }

    @Test
    void modeRowsWithoutANameAreSkipped() {
        JsonObject part = part("""
                {
                  "controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",{"name":"c","dampBeamNames":["b"]}]],
                  "c":{"modes":[["name","beamDampCoef"],["soft",0.5],["",0.1],[0.2]]}
                }
                """);
        assertEquals(List.of("soft"), List.copyOf(
                AdaptiveDamperParser.parsePart(part, Map.of()).get(0).modes().keySet()));
    }

    @Test
    void duplicateBeamNamesAreCollapsedInDeclarationOrder() {
        JsonObject part = part("""
                {
                  "controller":[["fileName"],["drivingDynamics/actuators/adaptiveDampers",
                                 {"name":"c","dampBeamNames":["b1","b2","b1"]}]],
                  "c":{"modes":[["name"],["soft"]]}
                }
                """);
        assertEquals(List.of("b1", "b2"), AdaptiveDamperParser.parsePart(part, Map.of())
                .get(0).dampBeamNames());
    }

    private static JsonObject part(String json) {
        return JsonParser.parseString(json).getAsJsonObject();
    }

    /** The synthetic controller row omits the comma before its inline options object. */
    @Test
    void theRelaxedSyntheticFixtureParsesThroughTheRelaxedLoader() {
        assertNotNull(RelaxedJson.parse(SYNTHETIC_DAMPER_PART));
    }
}

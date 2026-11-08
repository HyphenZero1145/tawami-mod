package me.mzy.tawami.assets.material;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import java.util.LinkedHashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for {@link GlowMapAliasExtractor}, the static lights-off material
 * alias extraction from JBeam {@code glowMap} sections. The current fixtures
 * are independently authored minimal schema examples: arbitrary material names,
 * shared targets, and unrelated signal metadata. They contain no vehicle data.
 * Comments and missing/trailing commas exercise {@link RelaxedJson}.
 * Backend-neutral; no GL, no Minecraft renderer.
 */
class GlowMapAliasExtractorTest {

    private static Map<String, String> extract(String relaxedJson) {
        Map<String, String> out = new LinkedHashMap<>();
        GlowMapAliasExtractor.collectFromJBeam(relaxedJson, out);
        return out;
    }

    @Test
    void authoredAliasesShareOffTargetsThroughRelaxedJson() {
        // Deliberately omit a comma between the last two entries as well as
        // retaining trailing commas; this is a schema fixture, not a vehicle.
        String jbeam = """
                {
                "alias_probe":{
                    // Three source keys, two independent lights-off targets.
                    "glowMap":{
                        "probe_marker":{"off":"idle_marker", "on":"active_marker",},
                        "probe_panel_a":{"off":"idle_panel"}
                        "probe_panel_b":{"off":"idle_panel"},
                    },
                },
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(3, aliases.size());
        assertEquals("idle_marker", aliases.get("probe_marker"));
        assertEquals("idle_panel", aliases.get("probe_panel_a"));
        assertEquals("idle_panel", aliases.get("probe_panel_b"));
    }

    @Test
    void unrelatedSignalMetadataDoesNotChangeTheOffAlias() {
        // The arbitrary signal weights have no role in static alias selection.
        // In particular, simpleFunction may be a string or an object.
        String jbeam = """
                {
                "metadata_probe":{
                    "glowMap":{
                        "probe_mixed":{"simpleFunction":{"fixture_u":0.27,"fixture_v":-0.63}, "off":"idle_shared", "on":"ignored_active"},
                        "probe_single":{"simpleFunction":"fixture_w", "off":"idle_shared"},
                        "probe_bright":{"off":"idle_shared", "on_intense":"ignored_bright"},
                        "probe_separate":{"off":"idle_separate"},
                    },
                },
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(4, aliases.size());
        assertEquals("idle_shared", aliases.get("probe_mixed"));
        assertEquals("idle_shared", aliases.get("probe_single"));
        assertEquals("idle_shared", aliases.get("probe_bright"));
        assertEquals("idle_separate", aliases.get("probe_separate"));
    }

    @Test
    void keysAndTargetsAreNormalisedToLowerCase() {
        String jbeam = """
                {
                "part":{"glowMap":{
                    "PROBE_MixedCASE":{"off":"Idle_Target", "on":"Ignored_Active"},
                }},
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(1, aliases.size());
        assertTrue(aliases.containsKey("probe_mixedcase"), "alias keys must be lowercase");
        assertEquals("idle_target", aliases.get("probe_mixedcase"));
    }

    @Test
    void entriesWithoutAStringOffAreSkipped() {
        String jbeam = """
                {
                "part":{"glowMap":{
                    "no_off_field":{"on":"x_on"},
                    "off_is_number":{"off":7},
                    "off_is_object":{"off":{"x":1}},
                    "off_is_empty":{"off":""},
                    "off_is_null":{"off":null},
                    "valid":{"off":"good"},
                }},
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(1, aliases.size(), "only the entry with a non-empty string off survives");
        assertEquals("good", aliases.get("valid"));
    }

    @Test
    void nonObjectGlowMapValuesAndPartsAreSkipped() {
        String jbeam = """
                {
                "part":{
                    "glowMap":{
                        "value_is_string":"just a string",
                        "value_is_array":["a", "b"],
                        "value_is_number":3,
                        "ok":{"off":"target"},
                    },
                },
                "string_part":"not an object",
                "array_part":[],
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(1, aliases.size(), "non-object glowMap values and non-object parts are skipped");
        assertEquals("target", aliases.get("ok"));
    }

    @Test
    void duplicateKeyInOneGlowMapKeepsLastOccurrence() {
        String jbeam = """
                {
                "part":{"glowMap":{
                    "shared":{"off":"first"},
                    "shared":{"off":"second"},
                }},
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(1, aliases.size());
        assertEquals("second", aliases.get("shared"), "the last occurrence in scan order wins");
    }

    @Test
    void missingGlowMapContributesNothing() {
        String jbeam = """
                {
                "part_without_glowmap":{
                    "nodes":[["id","posX"]],
                    "beams":[["id1:","id2:"]],
                },
                }
                """;
        assertTrue(extract(jbeam).isEmpty());
    }

    @Test
    void aDifferentlyCasedGlowMapKeyIsNotAnAlias() {
        // This is what makes skipping content without the substring "glowMap" safe:
        // collect() looks the key up case-sensitively on every part, so a "glowmap"
        // section never produced an alias in the first place.
        String jbeam = "{\"partA\":{\"glowmap\":{\"alpha\":{\"off\":\"targetA\"}}}}";
        assertTrue(extract(jbeam).isEmpty());
    }

    @Test
    void onlyPartsWithGlowMapAreProcessed() {
        String jbeam = """
                {
                "partA":{"glowMap":{"alpha":{"off":"targetA"}}},
                "partB":{"glowMap":{"beta":{"off":"targetB"}}},
                "partC":{"nodes":[]},
                }
                """;
        Map<String, String> aliases = extract(jbeam);
        assertEquals(2, aliases.size());
        assertEquals("targeta", aliases.get("alpha"));
        assertEquals("targetb", aliases.get("beta"));
    }

    @Test
    void malformedFileDegradesToNoAliasesWithoutThrowing() {
        Map<String, String> aliases = extract("this is { not json, [at all] ::: ");
        assertTrue(aliases.isEmpty(), "a malformed JBeam file must not throw or abort the scan");
    }

    @Test
    void nullInputsAreNoOps() {
        Map<String, String> out = new LinkedHashMap<>();
        GlowMapAliasExtractor.collectFromJBeam(null, out);
        GlowMapAliasExtractor.collectFromJBeam("{}", null);
        GlowMapAliasExtractor.collect(null, out);
        GlowMapAliasExtractor.collect(new JsonObject(), null);
        GlowMapAliasExtractor.collectFromGlowMap(null, out);
        assertTrue(out.isEmpty());
    }

    @Test
    void emptyOffTargetIsNotRegisteredEvenWithEmptyKeyCheck() {
        JsonObject glowMap = JsonParser.parseString("{\"key\":{\"off\":\"\"}}").getAsJsonObject();
        Map<String, String> out = new LinkedHashMap<>();
        GlowMapAliasExtractor.collectFromGlowMap(glowMap, out);
        assertTrue(out.isEmpty());
        assertNull(out.get("key"));
    }
}

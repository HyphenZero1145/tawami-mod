package me.mzy.tawami.assets.material;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * End-to-end lifecycle tests for the static glowMap alias index inside
 * {@link MaterialLibrary}: folder-based and ZIP-based vehicles are scanned for
 * {@code *.jbeam} glowMap aliases exactly like materials, lookups resolve
 * through the alias, aliases are scoped per namespace, collision resolution is
 * deterministic, a malformed JBeam file degrades safely, and
 * {@link MaterialLibrary#releaseMaterials} clears the namespace's alias index.
 *
 * <p>Each test builds its own vehicle tree in a {@link TempDir} and releases it
 * in teardown, so the in-process static library state does not leak between
 * tests. The current fixture text is independently authored from the material
 * alias schema; it contains only the fields needed by these assertions and no
 * vehicle-specific data or real asset paths.
 */
class MaterialLibraryAliasLifecycleTest {

    private static final String[] TEST_NAMESPACES = {"fixture_alpha", "fixture_beta", "zipcar", "collide"};

    @TempDir
    Path root;

    @AfterEach
    void releaseRemainingNamespaces() {
        for (String ns : TEST_NAMESPACES) {
            while (true) {
                // Ref-counted: release until the namespace is actually removed.
                boolean before = MaterialLibrary.getAliasNamespaces().contains(ns)
                        || MaterialLibrary.getLoadedNamespaces().contains(ns);
                if (!before) {
                    break;
                }
                MaterialLibrary.releaseMaterials(ns);
            }
        }
    }

    private static final String SHARED_IDLE_MATERIALS = """
            {
              "fixture_surface": {"mapTo":"idle_shared", "translucent":true}
            }
            """;

    /** Two synthetic source keys share a target; relaxed syntax is intentional. */
    private static final String ALPHA_JBEAM = """
            {
            "fixture_alias_part":{
                /* Folder and ZIP paths must apply the same alias rules. */
                "glowMap":{
                    "Probe_Panel_A":{"off":"Idle_Shared"}
                    "probe_panel_b":{"off":"idle_shared",},
                },
            },
            }
            """;

    private static final String BETA_JBEAM = """
            {
              "fixture_other_part":{
                "glowMap": {
                  "probe_beta": {
                    "off":"idle_beta",
                    "simpleFunction":{"fixture_x":0.18,"fixture_y":0.72}
                  }
                },
              },
            }
            """;

    private static void write(Path file, String content) throws IOException {
        Files.createDirectories(file.getParent());
        Files.writeString(file, content, StandardCharsets.UTF_8);
    }

    private static void writeZip(Path zip, java.util.Map<String, String> entries) throws IOException {
        try (ZipOutputStream out = new ZipOutputStream(Files.newOutputStream(zip))) {
            for (java.util.Map.Entry<String, String> entry : entries.entrySet()) {
                out.putNextEntry(new ZipEntry(entry.getKey()));
                out.write(entry.getValue().getBytes(StandardCharsets.UTF_8));
                out.closeEntry();
            }
        }
    }

    // ------------------------------------------------------------------
    // Folder-based vehicles
    // ------------------------------------------------------------------

    @Test
    void folderVehicleResolvesThroughGlowMapAlias() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");

        assertTrue(MaterialLibrary.getAliasNamespaces().contains("fixture_alpha"));
        MaterialDefinition def = MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a");
        assertNotNull(def, "the DAE material must resolve through the glowMap alias");
        assertEquals("idle_shared", def.mapTo);
        assertTrue(def.translucent, "alias resolution must keep the target's translucent flag");

        MaterialDefinition tail = MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_b");
        assertNotNull(tail);
        assertEquals("idle_shared", tail.mapTo);
    }

    @Test
    void folderVehicleAliasesSurviveDirectMaterialLookupFallback() throws IOException {
        // A DAE key that exists directly in the vehicle index must NOT be
        // redirected by an alias (direct mapTo wins).
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), """
                {
                  "direct_fixture": {"mapTo":"direct_surface"},
                  "idle_fixture": {"mapTo":"idle_shared", "translucent":true}
                }
                """);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/direct_alias.jbeam"),
                "{\"alias_probe\":{\"glowMap\":{\"direct_surface\":{\"off\":\"idle_shared\"}}}}");

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");

        // The direct key exists -> resolves to direct_surface, not the alias target.
        assertEquals("direct_surface", MaterialLibrary.getMaterial("fixture_alpha", "direct_surface").mapTo);
        assertEquals("idle_shared", MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a").mapTo);
    }

    // ------------------------------------------------------------------
    // ZIP-based vehicles
    // ------------------------------------------------------------------

    @Test
    void zipVehicleResolvesThroughGlowMapAlias() throws IOException {
        writeZip(root.resolve("zipcar.zip"), java.util.Map.of(
                "vehicles/zipcar/main.materials.json", SHARED_IDLE_MATERIALS,
                "vehicles/zipcar/body.jbeam", ALPHA_JBEAM));

        MaterialLibrary.requireMaterials(root.toFile(), "zipcar");

        MaterialDefinition def = MaterialLibrary.getMaterial("zipcar", "probe_panel_a");
        assertNotNull(def, "a ZIP-based vehicle must index glowMap aliases too");
        assertEquals("idle_shared", def.mapTo);
        assertTrue(MaterialLibrary.getAliasNamespaces().contains("zipcar"));
    }

    @Test
    void zipVehicleIgnoresMacOsxJunkEntries() throws IOException {
        writeZip(root.resolve("zipcar.zip"), java.util.Map.of(
                "vehicles/zipcar/main.materials.json", SHARED_IDLE_MATERIALS,
                "vehicles/zipcar/body.jbeam", ALPHA_JBEAM,
                "__MACOSX/vehicles/zipcar/._body.jbeam", ALPHA_JBEAM));

        MaterialLibrary.requireMaterials(root.toFile(), "zipcar");
        assertEquals("idle_shared",
                MaterialLibrary.getMaterial("zipcar", "probe_panel_a").mapTo);
    }

    // ------------------------------------------------------------------
    // Scoping
    // ------------------------------------------------------------------

    @Test
    void aliasesDoNotLeakAcrossVehicleNamespaces() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);
        write(root.resolve("fixture_beta/vehicles/fixture_beta/main.materials.json"), """
                {
                  "beta_fixture": {"mapTo":"idle_beta", "translucent":true}
                }
                """);
        write(root.resolve("fixture_beta/vehicles/fixture_beta/body.jbeam"), BETA_JBEAM);

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");
        MaterialLibrary.requireMaterials(root.toFile(), "fixture_beta");

        assertEquals("idle_shared",
                MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a").mapTo);
        assertEquals("idle_beta",
                MaterialLibrary.getMaterial("fixture_beta", "probe_beta").mapTo);

        // No leak: each namespace only sees its own aliases.
        assertNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_beta"));
        assertNull(MaterialLibrary.getMaterial("fixture_beta", "probe_panel_a"));
    }

    // ------------------------------------------------------------------
    // Collision determinism + malformed files
    // ------------------------------------------------------------------

    @Test
    void duplicateAliasAcrossFilesResolvesDeterministicallyToSortedLastFile() throws IOException {
        write(root.resolve("collide/vehicles/collide/main.materials.json"), """
                {
                  "mat_a": { "name": "mat_a", "mapTo": "mat_a", "Stages": [ { "baseColorMap": "/a.png" } ] },
                  "mat_b": { "name": "mat_b", "mapTo": "mat_b", "Stages": [ { "baseColorMap": "/b.png" } ] }
                }
                """);
        // a.jbeam sorts before b.jbeam, so b wins deterministically.
        write(root.resolve("collide/vehicles/collide/a.jbeam"),
                "{\"part\":{\"glowMap\":{\"shared_light\":{\"off\":\"mat_a\"}}}}");
        write(root.resolve("collide/vehicles/collide/b.jbeam"),
                "{\"part\":{\"glowMap\":{\"shared_light\":{\"off\":\"mat_b\"}}}}");

        MaterialLibrary.requireMaterials(root.toFile(), "collide");

        assertEquals("mat_b", MaterialLibrary.getMaterial("collide", "shared_light").mapTo,
                "the alphabetically-last scanned file must win for a duplicate alias key");
    }

    @Test
    void malformedJBeamDoesNotBlockMaterialIndexing() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/broken.jbeam"), "this is { not json, [at all] ::: ");

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");

        // The good file's aliases still indexed; the malformed one contributed nothing.
        assertEquals("idle_shared",
                MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a").mapTo);
        assertNotNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_b"));
    }

    @Test
    void jbeamWithoutGlowMapStillIndexesMaterials() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"),
                "{\"fixture_without_aliases\":{\"nodes\":[]}}");

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");
        assertNotNull(MaterialLibrary.getMaterial("fixture_alpha", "idle_shared"),
                "a JBeam without a glowMap must not disturb material indexing");
        assertNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a"));
    }

    // ------------------------------------------------------------------
    // Lifecycle / cleanup
    // ------------------------------------------------------------------

    @Test
    void releaseClearsTheNamespaceAliasIndex() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");
        assertTrue(MaterialLibrary.getAliasNamespaces().contains("fixture_alpha"));
        assertNotNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a"));

        MaterialLibrary.releaseMaterials("fixture_alpha");

        assertFalse(MaterialLibrary.getAliasNamespaces().contains("fixture_alpha"));
        assertFalse(MaterialLibrary.getLoadedNamespaces().contains("fixture_alpha"));
        assertNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a"),
                "after release the alias must no longer resolve");
    }

    @Test
    void referenceCountingKeepsAliasesUntilLastInstanceReleases() throws IOException {
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/main.materials.json"), SHARED_IDLE_MATERIALS);
        write(root.resolve("fixture_alpha/vehicles/fixture_alpha/body.jbeam"), ALPHA_JBEAM);

        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");
        MaterialLibrary.requireMaterials(root.toFile(), "fixture_alpha");
        MaterialLibrary.releaseMaterials("fixture_alpha");

        assertTrue(MaterialLibrary.getAliasNamespaces().contains("fixture_alpha"),
                "one release of two references must keep the index alive");
        assertNotNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a"));

        MaterialLibrary.releaseMaterials("fixture_alpha");
        assertFalse(MaterialLibrary.getAliasNamespaces().contains("fixture_alpha"));
        assertNull(MaterialLibrary.getMaterial("fixture_alpha", "probe_panel_a"));
    }

    @Test
    void releaseIsIdempotentForUnknownNamespace() {
        MaterialLibrary.releaseMaterials("does_not_exist"); // must not throw
        assertFalse(MaterialLibrary.getAliasNamespaces().contains("does_not_exist"));
    }
}

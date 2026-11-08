package me.mzy.tawami.visuals.model;

import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.simulation.physics.*;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

import java.io.File;
import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/** Explicit local assets only; reports timings and a fingerprint, never asset contents. */
@EnabledIfEnvironmentVariable(named = "TAWAMI_BINDING_ASSETS", matches = ".+")
class VehicleBindingBenchmarkTest {
    @Test
    void bindLocalVehicles() {
        assertTrue(DaeMeshLoader.MESH_CACHE.isEmpty(), "Run this benchmark alone in a fresh test JVM");
        List<File> roots = List.of(new File(System.getenv("TAWAMI_BINDING_ASSETS")));
        for (String[] input : new String[][]{{"etk800", "rennspecht_8r_A.pc"},
                {"bastion", "base_v6_awd_A.pc"}}) {
            Map<String, JsonObject> parts = new LinkedHashMap<>();
            var config = JBeamLoader.loadConfiguration(roots, input[0], input[1], parts);
            assertNotNull(config);
            parts.values().forEach(p -> p.remove("props")); // Headless: no Minecraft registries.
            SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
            assertTrue(new JBeamAssembler(roots).assembleVehicle(input[0], config, parts, vehicle));
            FlexbodyContainer flex = vehicle.flexbodies;
            DaeMeshLoader.requireMeshes(roots, input[0], Arrays.asList(Arrays.copyOf(flex.meshName, flex.meshCount)));
            try {
                Integer firstHash = null;
                int firstCount = 0;
                for (int pass = 0; pass < 3; pass++) {
                    flex.isSkinningBound = false;
                    long start = System.nanoTime();
                    FlexbodyBindingUtil.performBinding(flex, vehicle);
                    double ms = (System.nanoTime() - start) / 1e6;
                    int hash = 1;
                    for (int[] a : new int[][]{flex.vCenterNode, flex.vVxNode, flex.vVyNode, flex.vVzNode})
                        hash = 31 * hash + Arrays.hashCode(a);
                    for (float[] a : new float[][]{flex.vWeightX, flex.vWeightY, flex.vWeightZ,
                            flex.vNormWeightX, flex.vNormWeightY, flex.vNormWeightZ, flex.vRestCrossLength,
                            flex.skinnedPosX, flex.skinnedPosY, flex.skinnedPosZ, flex.uvU, flex.uvV})
                        hash = 31 * hash + Arrays.hashCode(a);
                    hash = 31 * hash + Arrays.hashCode(flex.vUseCrossZ);
                    System.out.printf(Locale.ROOT, "BINDING %s pass=%d vertices=%d ms=%.3f hash=%08x%n",
                            input[0], pass, flex.totalVertexCount, ms, hash);
                    assertTrue(flex.totalVertexCount > 0);
                    if (firstHash == null) {
                        firstHash = hash;
                        firstCount = flex.totalVertexCount;
                    } else {
                        assertEquals(firstHash.intValue(), hash, "Repeated binding must be deterministic");
                        assertEquals(firstCount, flex.totalVertexCount);
                    }
                }
            } finally {
                DaeMeshLoader.releaseVehicleModels(input[0]);
            }
        }
    }
}

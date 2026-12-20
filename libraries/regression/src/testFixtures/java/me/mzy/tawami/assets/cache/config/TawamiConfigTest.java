package me.mzy.tawami.assets.cache.config;

import me.mzy.tawami.assets.config.TawamiConfig;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TawamiConfigTest {
    @TempDir
    Path tempDir;

    @Test
    void optionalDiagnosticsLoadWithoutConfigVersionOrKeyRewrite() throws Exception {
        Path file = tempDir.resolve(TawamiConfig.FILE_NAME);
        Files.writeString(file, """
                {"diagnostics":{"physicsEventTrace":true,"physicsTraceKey":"key.keyboard.f9",
                  "physicsDetailedTimings":true}}
                """);
        TawamiConfig config = TawamiConfig.load(tempDir);
        assertTrue(config.diagnostics.physicsEventTrace);
        assertTrue(config.diagnostics.physicsDetailedTimings);
        assertEquals("key.keyboard.f9", config.diagnostics.physicsTraceKey);

        Files.writeString(file, "{\"diagnostics\":{\"physicsTraceKey\":\"\"}}");
        config = TawamiConfig.load(tempDir);
        assertFalse(config.diagnostics.physicsDetailedTimings);
        assertEquals("", config.diagnostics.physicsTraceKey);
        assertEquals("", JsonParser.parseString(Files.readString(file)).getAsJsonObject()
                .getAsJsonObject("diagnostics").get("physicsTraceKey").getAsString());
    }

    @Test
    void migratesLegacyConfigWithoutChangingItsValuesOrRemovingBackup() throws Exception {
        Path legacy = tempDir.resolve("beamcraft.json");
        String legacyJson = """
                {"assetRoots":["C:/vehicles", "mods/beamcraft/vehicles"],
                 "input":{"throttle":{"keys":[{"key":"key.keyboard.w","value":1.0}],"riseTime":0.3}},
                 "future":{"keep":true}}
                """;
        Files.writeString(legacy, legacyJson);

        TawamiConfig config = TawamiConfig.load(tempDir);
        JsonObject migrated = JsonParser.parseString(Files.readString(
                tempDir.resolve(TawamiConfig.FILE_NAME))).getAsJsonObject();

        assertEquals(List.of("C:/vehicles", "mods/beamcraft/vehicles"), config.assetRoots);
        assertEquals("key.keyboard.w", config.input.throttle.keys.getFirst().key);
        assertEquals(0.3, config.input.throttle.riseTime);
        assertTrue(migrated.getAsJsonObject("future").get("keep").getAsBoolean());
        assertTrue(Files.exists(legacy));
        assertTrue(JsonParser.parseString(Files.readString(legacy)).getAsJsonObject()
                .getAsJsonObject("future").get("keep").getAsBoolean());
    }

    @Test
    void existingNewConfigWinsOverLegacyConfig() throws Exception {
        Files.writeString(tempDir.resolve("beamcraft.json"), "{\"assetRoots\":[\"legacy\"]}");
        Files.writeString(tempDir.resolve(TawamiConfig.FILE_NAME), "{\"assetRoots\":[\"new\"]}");

        TawamiConfig config = TawamiConfig.load(tempDir);

        assertEquals(List.of("new"), config.assetRoots);
        assertEquals(List.of("new"), JsonParser.parseString(Files.readString(
                tempDir.resolve(TawamiConfig.FILE_NAME))).getAsJsonObject()
                .getAsJsonArray("assetRoots").asList().stream().map(e -> e.getAsString()).toList());
        assertTrue(Files.exists(tempDir.resolve("beamcraft.json")));
    }

    @Test
    void malformedLegacyConfigIsLeftIntactAndNewDefaultsAreCreated() throws Exception {
        Path legacy = tempDir.resolve("beamcraft.json");
        String malformed = "{not json";
        Files.writeString(legacy, malformed);

        TawamiConfig config = TawamiConfig.load(tempDir);

        assertEquals(List.of(TawamiConfig.DEFAULT_ROOT), config.assetRoots);
        assertEquals(malformed, Files.readString(legacy));
        assertTrue(Files.exists(tempDir.resolve(TawamiConfig.FILE_NAME)));
    }

    @Test
    void defaultRootsAlsoSearchHistoricalAssetFolderWithoutChangingConfig() {
        TawamiConfig config = TawamiConfig.load(tempDir);
        List<String> roots = config.resolveAssetRoots(tempDir.resolve("game").toFile())
                .stream().map(File::toPath).map(Path::toString).toList();

        assertEquals(2, roots.size());
        assertTrue(roots.get(0).endsWith("mods" + File.separator + "tawami" + File.separator + "vehicles"));
        assertTrue(roots.get(1).endsWith("mods" + File.separator + "beamcraft" + File.separator + "vehicles"));
        assertFalse(config.assetRoots.contains("mods/beamcraft/vehicles"));
    }

    @Test
    void createsSparseConfigWithoutSerializingInputDefaults() throws Exception {
        TawamiConfig config = TawamiConfig.load(tempDir);
        JsonObject saved = JsonParser.parseString(Files.readString(
                tempDir.resolve(TawamiConfig.FILE_NAME))).getAsJsonObject();

        assertEquals(0, saved.getAsJsonObject("input").size());
        assertEquals(null, config.input.exitVehicle);
        assertEquals(null, config.input.steering);
        assertEquals(null, config.input.throttle);
        assertEquals(512, config.vehicleCache.sleepingMemoryMiB);
        assertEquals(0.85, config.vehicleCache.heapHighWatermark);
        assertEquals(512L * 1024L * 1024L, config.sleepingVehicleCacheBytes());

        TawamiConfig.Input defaults = TawamiConfig.Input.defaults();
        assertEquals(List.of("key.keyboard.left.shift"), defaults.exitVehicle.keys);
        assertEquals(List.of("key.keyboard.space"), defaults.handbrake.keys);
        assertEquals("b", new TawamiConfig.Gamepad().handbrake);
        assertEquals("key.keyboard.left", defaults.steering.keys.getFirst().key);
        assertEquals(0.15, defaults.throttle.riseTime);
        assertTrue(Files.exists(tempDir.resolve(TawamiConfig.FILE_NAME)));
    }

    @Test
    void migratesMissingInputFieldsWithoutDiscardingUnknownFields() throws Exception {
        Path file = tempDir.resolve(TawamiConfig.FILE_NAME);
        Files.writeString(file, """
                {
                  "assetRoots": ["custom/vehicles"],
                  "futureSetting": {"enabled": true},
                  "input": {
                    "throttle": {
                      "keys": [
                        {"key": "key.keyboard.up", "value": 1.0},
                        {"key": "key.keyboard.w", "value": 1.0}
                      ],
                      "riseTime": 0.4,
                      "fallTime": 0.6
                    }
                  }
                }
                """, StandardCharsets.UTF_8);

        TawamiConfig config = TawamiConfig.load(tempDir);
        JsonObject saved = JsonParser.parseString(Files.readString(file)).getAsJsonObject();

        assertEquals(List.of("key.keyboard.up", "key.keyboard.w"),
                config.input.throttle.keys.stream().map(key -> key.key).toList());
        assertEquals(0.4, config.input.throttle.riseTime);
        assertEquals(0.6, config.input.throttle.fallTime);
        assertEquals(null, config.input.steering);
        assertEquals(null, config.input.brake);
        assertEquals(null, config.input.shiftUp);
        assertTrue(saved.has("futureSetting"));
        assertTrue(!saved.getAsJsonObject("input").has("shiftUp"));
    }

    @Test
    void invalidInputSectionDoesNotDiscardAssetSettings() throws Exception {
        Path file = tempDir.resolve(TawamiConfig.FILE_NAME);
        Files.writeString(file, """
                {
                  "assetRoots": ["custom/vehicles", "external/vehicles"],
                  "conflict": {"notify": true, "strategy": "earlier-root"},
                  "input": {
                    "exitVehicle": "",
                    "throttle": "key.keyboard.up"
                  }
                }
                """, StandardCharsets.UTF_8);

        TawamiConfig config = TawamiConfig.load(tempDir);
        JsonObject saved = JsonParser.parseString(Files.readString(file)).getAsJsonObject();

        assertEquals(List.of("custom/vehicles", "external/vehicles"), config.assetRoots);
        assertTrue(config.conflict.notify);
        assertEquals("earlier-root", config.conflict.strategy);
        assertEquals(null, config.input.steering);
        assertEquals(0, saved.getAsJsonObject("input").size());
        assertEquals("custom/vehicles", saved.getAsJsonArray("assetRoots").get(0).getAsString());
    }

    @Test
    void explicitZeroRampTimeIsPreservedWhileMissingFieldsStayUnset() throws Exception {
        Path file = tempDir.resolve(TawamiConfig.FILE_NAME);
        Files.writeString(file, """
                {
                  "input": {
                    "throttle": {
                      "keys": [],
                      "riseTime": 0
                    }
                  }
                }
                """, StandardCharsets.UTF_8);

        TawamiConfig config = TawamiConfig.load(tempDir);
        JsonObject saved = JsonParser.parseString(Files.readString(file)).getAsJsonObject();

        assertEquals(0.0, config.input.throttle.riseTime);
        assertEquals(null, config.input.throttle.fallTime);
        assertTrue(config.input.throttle.keys.isEmpty());
        JsonObject throttle = saved.getAsJsonObject("input").getAsJsonObject("throttle");
        assertEquals(0.0, throttle.get("riseTime").getAsDouble());
        assertTrue(!throttle.has("fallTime"));
    }

    @Test
    void normalizesUnsafeVehicleCacheSettings() throws Exception {
        Path file = tempDir.resolve(TawamiConfig.FILE_NAME);
        Files.writeString(file, """
                {
                  "vehicleCache": {
                    "sleepingMemoryMiB": -20,
                    "heapHighWatermark": 1.5
                  }
                }
                """, StandardCharsets.UTF_8);

        TawamiConfig config = TawamiConfig.load(tempDir);

        assertEquals(0, config.vehicleCache.sleepingMemoryMiB);
        assertEquals(0.85, config.vehicleCache.heapHighWatermark);
        assertEquals(0L, config.sleepingVehicleCacheBytes());
    }

    @Test
    void seatOffsetsAreNormalizedClampedAndSavedPerSeries() throws Exception {
        Files.writeString(tempDir.resolve(TawamiConfig.FILE_NAME), """
                {
                  "seatOffsets": {
                    "Sunburst2": {"forward": 5.0, "left": -0.25, "up": 0.1},
                    "  COVET ": {"forward": 0.1, "left": 0.0, "up": 0.0},
                    "blank": null
                  }
                }
                """, StandardCharsets.UTF_8);

        TawamiConfig config = TawamiConfig.load(tempDir);
        TawamiConfig.SeatOffset sunburst = config.seatOffset("sunburst2");
        assertEquals(TawamiConfig.MAX_SEAT_OFFSET, sunburst.forward);
        assertEquals(-0.25, sunburst.left);
        assertEquals(0.1, sunburst.up);
        assertEquals(0.1, config.seatOffset("covet").forward);
        assertEquals(null, config.seatOffset("blank"));
        assertEquals(2, config.seatOffsets.size());

        TawamiConfig.SeatOffset created = config.seatOffsetOrCreate("ETK800");
        created.forward = 0.5;
        created.up = -0.2;
        assertTrue(TawamiConfig.save(tempDir, config));

        TawamiConfig reloaded = TawamiConfig.load(tempDir);
        assertEquals(0.5, reloaded.seatOffset("etk800").forward);
        assertEquals(-0.2, reloaded.seatOffset("etk800").up);
        assertTrue(reloaded.clearSeatOffset("etk800"));
        assertFalse(reloaded.clearSeatOffset("etk800"));
        assertEquals(null, reloaded.seatOffset("etk800"));
    }
}

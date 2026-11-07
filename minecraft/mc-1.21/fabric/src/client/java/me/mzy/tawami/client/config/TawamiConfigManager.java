package me.mzy.tawami.client.config;

import java.io.File;
import java.nio.file.Path;
import java.util.List;

/** Owns the single loaded config instance shared by client subsystems. */
public final class TawamiConfigManager {
    private static volatile TawamiConfig current;
    private static volatile List<File> assetRoots = List.of();

    private TawamiConfigManager() {
    }

    public static TawamiConfig initialize(Path configDir, File gameDir) {
        TawamiConfig loaded = TawamiConfig.load(configDir);
        current = loaded;
        assetRoots = List.copyOf(loaded.resolveAssetRoots(gameDir));
        return loaded;
    }

    public static TawamiConfig get() {
        TawamiConfig config = current;
        if (config == null) {
            throw new IllegalStateException("Tawami config has not been initialized");
        }
        return config;
    }

    public static List<File> assetRoots() {
        get();
        return assetRoots;
    }
}

package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.texture.NativeImage;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.util.Identifier;

import java.io.ByteArrayInputStream;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Turns the JPEG/PNG previews bundled in the vehicle asset packs into GUI
 * textures and keeps a small LRU set alive while the menu screen is open.
 * Missing or undecodable previews are remembered as negative entries so the
 * archive is not reopened every rendered frame.
 */
final class VehicleThumbnailCache implements AutoCloseable {
    private static final int MAX_TEXTURES = 12;
    private static final Texture MISSING = new Texture(null, 0, 0);

    /** Loaded texture; {@code id == null} marks a known-missing thumbnail. */
    record Texture(Identifier id, int width, int height) {
        boolean present() {
            return id != null;
        }
    }

    private final Map<String, Texture> entries = new LinkedHashMap<>(16, 0.75f, true) {
        @Override
        protected boolean removeEldestEntry(Map.Entry<String, Texture> eldest) {
            if (size() > MAX_TEXTURES) {
                release(eldest.getValue());
                return true;
            }
            return false;
        }
    };
    private int nextId;

    /** Never returns {@code null}; check {@link Texture#present()} for a real image. */
    Texture get(MinecraftClient client, VehicleCatalog catalog, String vehicleName, String pcFile) {
        String key = (vehicleName == null ? "" : vehicleName.toLowerCase(Locale.ROOT))
                + "|" + (pcFile == null ? "" : pcFile.toLowerCase(Locale.ROOT));
        Texture cached = entries.get(key);
        if (cached != null) {
            return cached;
        }
        Texture loaded = load(client, catalog, vehicleName, pcFile);
        entries.put(key, loaded == null ? MISSING : loaded);
        return entries.get(key);
    }

    private Texture load(MinecraftClient client, VehicleCatalog catalog, String vehicleName, String pcFile) {
        if (client == null || catalog == null || vehicleName == null || vehicleName.isBlank()) {
            return null;
        }
        VehicleCatalog.Thumbnail thumbnail = catalog.thumbnail(vehicleName, pcFile);
        if (thumbnail == null) {
            return null;
        }
        NativeImage image = null;
        try {
            // Use the InputStream overload: NativeImage.read(byte[]) copies the whole
            // file onto the small LWJGL MemoryStack and throws "Out of stack space"
            // for previews larger than ~64 KiB, while the stream overload allocates
            // native memory of any size.
            image = NativeImage.read(new ByteArrayInputStream(thumbnail.bytes()));
            int width = image.getWidth();
            int height = image.getHeight();
            if (width <= 0 || height <= 0) {
                image.close();
                return null;
            }
            NativeImageBackedTexture texture = new NativeImageBackedTexture(image);
            Identifier id = Identifier.of("tawami", "dynamic/vehicle_thumb_" + (nextId++));
            client.getTextureManager().registerTexture(id, texture);
            return new Texture(id, width, height);
        } catch (Exception | OutOfMemoryError e) {
            if (image != null) {
                image.close();
            }
            return null;
        }
    }

    @Override
    public void close() {
        for (Texture texture : entries.values()) {
            release(texture);
        }
        entries.clear();
    }

    private static void release(Texture texture) {
        if (texture == null || texture.id() == null) {
            return;
        }
        MinecraftClient.getInstance().getTextureManager().destroyTexture(texture.id());
    }
}
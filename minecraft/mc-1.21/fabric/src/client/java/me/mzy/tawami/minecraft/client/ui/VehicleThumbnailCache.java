package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.texture.NativeImage;
import net.minecraft.client.texture.NativeImageBackedTexture;
import net.minecraft.util.Identifier;

import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import javax.imageio.ImageIO;

/**
 * Turns the JPEG/PNG previews bundled in the vehicle asset packs into GUI
 * textures and keeps a small LRU set alive while the menu screen is open.
 * Missing or undecodable previews are remembered as negative entries so the
 * archive is not reopened every rendered frame.
 *
 * <p>Decoding goes through {@link ImageIO} rather than
 * {@code NativeImage.read}: vanilla's PNG reader rejects JPEG files with
 * "Bad PNG Signature", and the byte[] helper copies the whole file onto the
 * small LWJGL MemoryStack. The decoded picture is scaled down to the icon size
 * once, so every frame just draws a small static texture.
 */
final class VehicleThumbnailCache implements AutoCloseable {
    private static final org.slf4j.Logger LOGGER = org.slf4j.LoggerFactory.getLogger("tawami");
    private static final int MAX_TEXTURES = 12;
    private static final int ICON_WIDTH = 136;
    private static final int ICON_HEIGHT = 76;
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
            image = decodeThumbnail(thumbnail.bytes(), ICON_WIDTH, ICON_HEIGHT);
            NativeImageBackedTexture texture = new NativeImageBackedTexture(image);
            Identifier id = Identifier.of("tawami", "dynamic/vehicle_thumb_" + (nextId++));
            client.getTextureManager().registerTexture(id, texture);
            return new Texture(id, ICON_WIDTH, ICON_HEIGHT);
        } catch (Exception | OutOfMemoryError e) {
            if (image != null) {
                image.close();
            }
            LOGGER.warn("[Tawami] Failed to decode vehicle thumbnail for {} ({}): {}",
                    vehicleName, pcFile, e.toString());
            return null;
        }
    }

    /**
     * Decodes JPEG/PNG bytes with ImageIO, scales them with bilinear filtering
     * to {@code width x height} and packs the pixels into a NativeImage.
     */
    static NativeImage decodeThumbnail(byte[] encoded, int width, int height) throws IOException {
        int[] pixels = decodeArgb(encoded, width, height);
        NativeImage image = new NativeImage(NativeImage.Format.RGBA, width, height, false);
        try {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int argb = pixels[y * width + x];
                    int alpha = (argb >>> 24) & 0xFF;
                    int red = (argb >>> 16) & 0xFF;
                    int green = (argb >>> 8) & 0xFF;
                    int blue = argb & 0xFF;
                    // NativeImage RGBA expects ABGR packed in an int.
                    image.setColor(x, y, (alpha << 24) | (blue << 16) | (green << 8) | red);
                }
            }
        } catch (RuntimeException e) {
            image.close();
            throw e;
        }
        return image;
    }

    /** AWT-only half of {@link #decodeThumbnail}: returns TYPE_INT_ARGB pixels. */
    static int[] decodeArgb(byte[] encoded, int width, int height) throws IOException {
        BufferedImage source = ImageIO.read(new ByteArrayInputStream(encoded));
        if (source == null) {
            throw new IOException("Unsupported image format");
        }
        BufferedImage scaled = new BufferedImage(width, height, BufferedImage.TYPE_INT_ARGB);
        Graphics2D graphics = scaled.createGraphics();
        try {
            graphics.setRenderingHint(RenderingHints.KEY_INTERPOLATION,
                    RenderingHints.VALUE_INTERPOLATION_BILINEAR);
            graphics.setRenderingHint(RenderingHints.KEY_RENDERING,
                    RenderingHints.VALUE_RENDER_QUALITY);
            graphics.drawImage(source, 0, 0, width, height, null);
        } finally {
            graphics.dispose();
        }
        int[] pixels = new int[width * height];
        scaled.getRGB(0, 0, width, height, pixels, 0, width);
        return pixels;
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
package me.mzy.tawami.minecraft.client.ui;

import net.minecraft.client.texture.NativeImage;
import org.junit.jupiter.api.Test;

import javax.imageio.ImageIO;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.image.BufferedImage;
import java.io.ByteArrayOutputStream;
import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleThumbnailCacheTest {
    @Test
    void decodesJpegPreviewsAndScalesThemToIconSize() throws Exception {
        // A 800x448 opaque JPEG like the stock BeamNG preview pictures.
        byte[] jpeg = encode(solidImage(800, 448, new Color(200, 40, 30, 255), false), "jpg");

        int[] pixels = VehicleThumbnailCache.decodeArgb(jpeg, 136, 76);
        assertEquals(136 * 76, pixels.length);
        int argb = pixels[38 * 136 + 68];
        int alpha = (argb >>> 24) & 0xFF;
        int red = (argb >>> 16) & 0xFF;
        int green = (argb >>> 8) & 0xFF;
        int blue = argb & 0xFF;
        assertEquals(255, alpha);
        assertTrue(red > 150, "red channel should stay near the source colour, was " + red);
        assertTrue(green < 90, "green channel should stay near the source colour, was " + green);
        assertTrue(blue < 90, "blue channel should stay near the source colour, was " + blue);

        NativeImage image = VehicleThumbnailCache.decodeThumbnail(jpeg, 136, 76);
        try {
            assertEquals(136, image.getWidth());
            assertEquals(76, image.getHeight());
        } finally {
            image.close();
        }
    }

    @Test
    void decodesTransparentPngPreviews() throws Exception {
        byte[] png = encode(solidImage(400, 224, new Color(20, 180, 60, 128), true), "png");

        int[] pixels = VehicleThumbnailCache.decodeArgb(png, 136, 76);
        int argb = pixels[10 * 136 + 10];
        int alpha = (argb >>> 24) & 0xFF;
        int green = (argb >>> 8) & 0xFF;
        assertTrue(alpha > 100 && alpha < 160, "alpha should be preserved, was " + alpha);
        assertTrue(green > 130, "green channel should survive, was " + green);
    }

    @Test
    void rejectsUndecodablePreviewBytes() {
        byte[] garbage = "not an image".getBytes();
        assertThrows(IOException.class, () -> VehicleThumbnailCache.decodeThumbnail(garbage, 136, 76));
    }

    private static BufferedImage solidImage(int width, int height, Color color, boolean alpha) {
        BufferedImage image = new BufferedImage(width, height,
                alpha ? BufferedImage.TYPE_INT_ARGB : BufferedImage.TYPE_INT_RGB);
        Graphics2D graphics = image.createGraphics();
        try {
            graphics.setColor(color);
            graphics.fillRect(0, 0, width, height);
        } finally {
            graphics.dispose();
        }
        return image;
    }

    private static byte[] encode(BufferedImage image, String format) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        if (!ImageIO.write(image, format, out)) {
            throw new IOException("No ImageIO writer for " + format);
        }
        return out.toByteArray();
    }
}
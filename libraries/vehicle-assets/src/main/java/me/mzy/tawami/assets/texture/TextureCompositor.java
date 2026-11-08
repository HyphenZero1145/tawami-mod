package me.mzy.tawami.assets.texture;

/**
 * Composes a base-colour RGBA texture with a separate single-channel opacity
 * texture, producing one RGBA image for upload.
 *
 * <p><b>Alpha rule (BeamNG-appropriate)</b>: the opacity texture's meaningful
 * single channel -- the <em>red</em> channel, see the BC4/8-bit decode contract
 * in {@link DdsDecoder} -- <em>multiplies</em> the base image's alpha:
 *
 * <pre>out.a = round(base.a * opacity.r / 255)</pre>
 *
 * <p>Multiplication is chosen because it degenerates to a pure replace when the
 * base has no alpha of its own: a DXT1/BC1 diffuse decodes with alpha 255, so
 * {@code out.a} becomes exactly the opacity value, which is the classic BeamNG
 * cutout behaviour for a BC4 opacity map. When the diffuse does carry baked
 * alpha (BC3/DXT5), it is preserved and scaled rather than discarded.
 *
 * <p>The opacity channel is a mask, not a colour: no color-space conversion is
 * applied to it, and its own {@code srgb} flag is ignored. The result inherits
 * the base image's {@code srgb} flag. Material-level alpha factors are applied
 * later, at render time, not here.
 *
 * <p><b>Dimension mismatch</b>: the two textures must have identical
 * dimensions; otherwise this throws {@link IllegalArgumentException}. BeamNG
 * emits matching diffuse/opacity pairs per stage, and silently scaling one of
 * the pair would misalign cutout geometry, so mismatch is rejected rather than
 * guessed.
 */
public final class TextureCompositor {

    private static final float[] SRGB_TO_LINEAR = new float[256];
    private static final byte[] LINEAR_TO_SRGB = new byte[4097];
    static {
        for (int i = 0; i < SRGB_TO_LINEAR.length; i++) SRGB_TO_LINEAR[i] = srgbToLinear(i / 255f);
        for (int i = 0; i < LINEAR_TO_SRGB.length; i++) {
            LINEAR_TO_SRGB[i] = (byte) Math.round(linearToSrgb(i / 4096f) * 255f);
        }
    }

    private TextureCompositor() {
    }

    /** Flatten a masked diffuse layer and opaque flat paint, keeping coverage opaque.
     * Factors and blending are linear; sRGB texture channels are decoded/encoded around the blend.
     * The mask is data and is never gamma corrected. Inputs remain unchanged.
     */
    public static DecodedImage composeFlatPaint(DecodedImage texture, DecodedImage mask,
                                                float paintR, float paintG, float paintB,
                                                float factorR, float factorG, float factorB,
                                                boolean paintOnTop) {
        byte[] pixels = texture.pixelData();
        byte[] masks = mask.pixelData();
        byte[] out = new byte[pixels.length];
        float[] paint = {paintR, paintG, paintB};
        float[] factor = {factorR, factorG, factorB};
        for (int i = 0; i < out.length; i += 4) {
            // Masks can be lower resolution (ETK800 uses a half-size paint mask).
            // Sample at the same normalized UV, with linear filtering and repeat wrap.
            float coverage = texture.width() == mask.width() && texture.height() == mask.height()
                    ? (masks[i] & 255) / 255f
                    : sampleMask(masks, mask.width(), mask.height(),
                        (i / 4 % texture.width() + 0.5f) / texture.width(),
                        (i / 4 / texture.width() + 0.5f) / texture.height());
            if (!paintOnTop) {
                coverage *= (pixels[i + 3] & 255) / 255f;
            }
            float paintWeight = paintOnTop ? coverage : 1f - coverage;
            for (int c = 0; c < 3; c++) {
                float color = (pixels[i + c] & 255) / 255f;
                if (texture.isSrgb()) color = SRGB_TO_LINEAR[pixels[i + c] & 255];
                color = paint[c] * paintWeight + color * factor[c] * (1f - paintWeight);
                color = Math.max(0f, Math.min(1f, color));
                out[i + c] = texture.isSrgb() ? LINEAR_TO_SRGB[Math.round(color * 4096f)]
                        : (byte) Math.round(color * 255f);
            }
            out[i + 3] = (byte) 255;
        }
        return DecodedImage.ofOwned(texture.width(), texture.height(), out, texture.isSrgb());
    }

    private static float srgbToLinear(float value) {
        return value <= 0.04045f ? value / 12.92f : (float) Math.pow((value + 0.055f) / 1.055f, 2.4);
    }

    private static float sampleMask(byte[] pixels, int width, int height, float u, float v) {
        float x = u * width - 0.5f, y = v * height - 0.5f;
        int ix = (int) Math.floor(x), iy = (int) Math.floor(y);
        float fx = x - ix, fy = y - iy;
        int x0 = Math.floorMod(ix, width), x1 = Math.floorMod(ix + 1, width);
        int y0 = Math.floorMod(iy, height), y1 = Math.floorMod(iy + 1, height);
        float top = (pixels[(y0 * width + x0) * 4] & 255) * (1f - fx)
                + (pixels[(y0 * width + x1) * 4] & 255) * fx;
        float bottom = (pixels[(y1 * width + x0) * 4] & 255) * (1f - fx)
                + (pixels[(y1 * width + x1) * 4] & 255) * fx;
        return (top * (1f - fy) + bottom * fy) / 255f;
    }

    private static float linearToSrgb(float value) {
        return value <= 0.0031308f ? value * 12.92f : 1.055f * (float) Math.pow(value, 1.0 / 2.4) - 0.055f;
    }

    /**
     * Composes {@code base} with {@code opacity} into a new RGBA image. The
     * inputs are not modified and may be released by the caller afterwards.
     *
     * @param base    base-colour RGBA texture
     * @param opacity single-channel opacity texture
     * @return a new image with {@code rgb} from {@code base} and
     *         {@code a = round(base.a * opacity.r / 255)}
     * @throws NullPointerException     if either argument is null
     * @throws IllegalArgumentException if the dimensions differ
     */
    public static DecodedImage composeBaseWithOpacity(DecodedImage base, DecodedImage opacity) {
        return composeBaseWithOpacity(base, opacity, false);
    }

    /**
     * As {@link #composeBaseWithOpacity(DecodedImage, DecodedImage)}, optionally
     * premultiplying {@code rgb} by the mask.
     *
     * <p>{@code premultiplyRgb} is for a material whose BeamNG {@code translucentBlendOp}
     * is {@code PreMulAlpha}: that mode blends with {@code (ONE, ONE_MINUS_SRC_ALPHA)},
     * which weights the source rgb by nothing, so the rgb has to arrive already scaled
     * by the effective alpha. Scaling only the alpha would leave the mask's soft parts
     * adding full-strength colour — the mask's antialiased edge would glow.
     *
     * @param premultiplyRgb scale {@code rgb} by the mask as well as the alpha
     */
    public static DecodedImage composeBaseWithOpacity(DecodedImage base, DecodedImage opacity,
                                                      boolean premultiplyRgb) {
        if (base.width() != opacity.width() || base.height() != opacity.height()) {
            throw new IllegalArgumentException("diffuse/opacity dimension mismatch: " + base.width() + "x" + base.height()
                    + " vs " + opacity.width() + "x" + opacity.height());
        }
        byte[] basePixels = base.pixelData();
        byte[] opacityPixels = opacity.pixelData();
        byte[] out = new byte[basePixels.length];
        for (int i = 0; i < basePixels.length; i += 4) {
            int opacityValue = opacityPixels[i] & 0xFF;
            int rgbScale = premultiplyRgb ? opacityValue : 255;
            out[i] = (byte) (((basePixels[i] & 0xFF) * rgbScale + 127) / 255);
            out[i + 1] = (byte) (((basePixels[i + 1] & 0xFF) * rgbScale + 127) / 255);
            out[i + 2] = (byte) (((basePixels[i + 2] & 0xFF) * rgbScale + 127) / 255);
            int baseAlpha = basePixels[i + 3] & 0xFF;
            out[i + 3] = (byte) ((baseAlpha * opacityValue + 127) / 255);
        }
        return DecodedImage.ofOwned(base.width(), base.height(), out, base.isSrgb());
    }

    /**
     * Composes the opacity mask over flat white, for a material that has no
     * base-colour texture at all. BeamNG's stock grille materials are exactly this
     * shape: a flat {@code baseColorFactor} for the colour plus an {@code opacityMap}
     * for the holes, and no {@code baseColorMap} anywhere in the material.
     *
     * <p>White is the identity for the colour, so the plan's factor tints the result
     * unchanged; what matters is that the pattern rides on the <em>alpha</em> the
     * cutout shader tests, exactly as it does for a textured material. Without this
     * there is nothing for that test to read and the part draws as an unbroken panel.
     *
     * @param opacity single-channel opacity texture
     * @return a new image with white {@code rgb} and {@code a = opacity.r}
     */
    public static DecodedImage composeWhiteWithOpacity(DecodedImage opacity) {
        return composeWhiteWithOpacity(opacity, false);
    }

    /**
     * As {@link #composeWhiteWithOpacity(DecodedImage)}, optionally premultiplying the
     * white by the mask — premultiplied white <em>is</em> the mask, so the rgb becomes
     * the mask value rather than 255. See the base-composite overload for why.
     */
    public static DecodedImage composeWhiteWithOpacity(DecodedImage opacity, boolean premultiplyRgb) {
        byte[] opacityPixels = opacity.pixelData();
        byte[] out = new byte[opacityPixels.length];
        for (int i = 0; i < out.length; i += 4) {
            int mask = opacityPixels[i] & 0xFF;
            byte channel = (byte) (premultiplyRgb ? mask : 0xFF);
            out[i] = channel;
            out[i + 1] = channel;
            out[i + 2] = channel;
            // The mask's own srgb flag is ignored, as it is for the base-composite path:
            // the channel is coverage, not colour.
            out[i + 3] = opacityPixels[i];
        }
        return DecodedImage.ofOwned(opacity.width(), opacity.height(), out, opacity.isSrgb());
    }
}

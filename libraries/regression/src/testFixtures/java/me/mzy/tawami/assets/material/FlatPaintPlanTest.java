package me.mzy.tawami.assets.material;

import com.google.gson.JsonParser;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class FlatPaintPlanTest {
    private MaterialRenderPlan plan(String stages, String flags) {
        return MaterialRenderPlanner.plan(MaterialDefinition.fromJson("body", JsonParser.parseString(
                "{\"version\":1.5,\"activeLayers\":2,\"Stages\":" + stages + flags + "}")
                .getAsJsonObject(), "test"));
    }

    @Test
    void mainBodyMixesMaskedDetailsOverPaintWithoutCuttingHoles() {
        MaterialRenderPlan plan = plan("""
                [{"colorPaletteMap":"/vehicles/common/nullcolormaskR.color.png"},
                 {"baseColorMap":"body_b.color.png","opacityMap":"body_o.data.png"}]
                """, "");
        assertEquals(MaterialRenderPlan.RenderMode.OPAQUE, plan.mode());
        assertFalse(plan.hasOpacity(), "layer coverage is not surface transparency");
        assertFalse(plan.flatPaint().paintOnTop());
        assertEquals("body_o.data.png", plan.flatPaint().maskPath());
        assertEquals(RgbaColor.WHITE, plan.flatPaint().paintColor());
    }

    @Test
    void extraPartsUseTheReverseLayerOrderAndRetainBothFactors() {
        MaterialRenderPlan plan = plan("""
                [{"baseColorMap":"extra_b.color.png","baseColorFactor":[0.2,0.3,0.4,1]},
                 {"colorPaletteMap":"paint_p.color.png","opacityMap":"extra_c.data.png",
                  "baseColorFactor":[0.8,0.9,1,1]}]
                """, "");
        assertTrue(plan.flatPaint().paintOnTop());
        assertEquals(new RgbaColor(0.8f, 0.9f, 1, 1), plan.flatPaint().paintColor());
        assertEquals(new RgbaColor(0.2f, 0.3f, 0.4f, 1), plan.flatPaint().textureFactor());
        assertEquals(RgbaColor.WHITE, plan.colorFactor(), "factors are baked once into the composite");
    }

    @Test
    void glassCutoutsAndUnmaskedMaterialsKeepTheirExistingPath() {
        String stages = """
                [{"colorPaletteMap":"paint_p.color.png"},
                 {"baseColorMap":"body_b.color.png","opacityMap":"body_o.data.png"}]
                """;
        assertNull(plan(stages, ",\"translucent\":true").flatPaint());
        assertNull(plan(stages, ",\"alphaRef\":127").flatPaint());
        assertNull(plan(stages.replace("\"opacityMap\":\"body_o.data.png\"", "\"roughnessFactor\":1"), "").flatPaint());
    }
}

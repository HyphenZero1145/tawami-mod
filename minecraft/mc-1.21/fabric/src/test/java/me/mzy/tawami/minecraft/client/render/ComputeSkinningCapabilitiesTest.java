package me.mzy.tawami.minecraft.client.render;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertThrows;

class ComputeSkinningCapabilitiesTest {

    @Test
    void acceptsMinimumOpenGl32LimitsForTypicalNodeTableEvenWithSingleVertexTextureUnit() {
        assertDoesNotThrow(() -> ComputeSkinningPipeline.validateCapabilities(true, 65_536, 1, 1_024));
    }

    @Test
    void rejectsMissingOpenGl32() {
        assertThrows(IllegalStateException.class,
                () -> ComputeSkinningPipeline.validateCapabilities(false, 65_536, 16, 512));
    }

    @Test
    void rejectsNodeTableExceedingTextureBufferLimit() {
        assertThrows(IllegalStateException.class,
                () -> ComputeSkinningPipeline.validateCapabilities(true, 65_536, 16, 65_537));
    }

    @Test
    void rejectsZeroVertexTextureUnits() {
        assertThrows(IllegalStateException.class,
                () -> ComputeSkinningPipeline.validateCapabilities(true, 65_536, 0, 512));
    }

    @Test
    void acceptsDirectFallbackOnOpenGl31WithStandard2DTextureLimit() {
        assertDoesNotThrow(() -> ComputeSkinningPipeline.validateDirectCapabilities(true, 4_096, 1, 2_048));
        assertThrows(IllegalStateException.class,
                () -> ComputeSkinningPipeline.validateDirectCapabilities(false, 4_096, 16, 512));
        assertThrows(IllegalStateException.class,
                () -> ComputeSkinningPipeline.validateDirectCapabilities(true, 128, 16, 512));
    }
}

// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class DualClutchSelectorTest {
    @Test void startsNeutralAndAlternatesChannelsWithLinearHandoff() {
        var selector = new DualClutchSelector(new double[] {-3, 0, 4, 2, 1}, .1);
        assertEquals(1, selector.index());
        assertEquals(0, selector.ratio(0));
        selector.select(2);
        assertEquals(4, selector.ratio(0));
        assertEquals(0, selector.engagement(0));
        selector.step(.1);
        assertEquals(1, selector.engagement(0));
        selector.select(3);
        assertEquals(4, selector.ratio(0));
        assertEquals(2, selector.ratio(1));
        selector.step(.025);
        assertEquals(.75, selector.engagement(0), 1e-12);
        assertEquals(.25, selector.engagement(1), 1e-12);
        selector.step(.075);
        assertEquals(0, selector.ratio(0));
        assertEquals(1, selector.engagement(1));
        selector.select(4);
        assertEquals(1, selector.ratio(0));
    }

    @Test void neutralAndDirectionChangesDoNotOverlapOppositeRatios() {
        var selector = new DualClutchSelector(new double[] {-3, 0, 4, 2}, .1);
        selector.select(2);
        selector.step(.1);
        long oldGeneration = selector.generation(0);
        selector.select(0);
        assertEquals(0, selector.ratio(0));
        assertTrue(selector.generation(0) > oldGeneration);
        assertEquals(-3, selector.ratio(1));
        assertEquals(0, selector.engagement(1));
        selector.step(.05);
        assertEquals(.5, selector.engagement(1), 1e-12);
        selector.select(2);
        assertEquals(0, selector.ratio(1));
        assertEquals(4, selector.ratio(0));
        selector.step(.02);
        selector.select(1);
        assertEquals(0, selector.ratio(0));
        assertEquals(0, selector.ratio(1));
        selector.step(10);
        assertEquals(0, selector.engagement(0));
        assertEquals(0, selector.engagement(1));
    }

    @Test void rapidReselectionRetiresFadingMemoryAndKeepsPresentSelectedCommand() {
        var selector = new DualClutchSelector(new double[] {0, 4, 3, 2}, 1);
        selector.select(1);
        selector.step(1);
        selector.select(2);
        selector.step(.2);
        long fadedGeneration = selector.generation(0), sourceGeneration = selector.generation(1);
        selector.select(3);
        assertEquals(2, selector.ratio(0));
        assertEquals(3, selector.ratio(1));
        assertTrue(selector.generation(0) > fadedGeneration);
        assertEquals(sourceGeneration, selector.generation(1));
        assertEquals(0, selector.engagement(0));
        assertEquals(.2, selector.engagement(1), 1e-12);
        selector.step(.5);
        assertEquals(.5, selector.engagement(0), 1e-12);
        assertEquals(.1, selector.engagement(1), 1e-12);
        selector.step(.5);
        assertEquals(1, selector.engagement(0));
        assertEquals(0, selector.ratio(1));
    }

    @Test void sameSelectionDoesNotRestartAndResetInvalidatesElasticMemory() {
        var selector = new DualClutchSelector(new double[] {2, 0, 2}, 1);
        selector.select(0);
        selector.step(.25);
        long generation = selector.generation(0);
        selector.select(0);
        selector.step(.25);
        assertEquals(.5, selector.engagement(0));
        assertEquals(generation, selector.generation(0));
        selector.select(2); // Different authored gear despite equal numerical ratio.
        assertTrue(selector.generation(1) > 0);
        selector.reset();
        assertEquals(1, selector.index());
        assertEquals(0, selector.ratio(0));
        assertEquals(0, selector.ratio(1));
        assertTrue(selector.generation(0) > generation);
        selector.select(0);
        assertTrue(selector.generation(0) > generation);
    }

    @Test void engagementBudgetAndStepPartitionAreStable() {
        var fine = new DualClutchSelector(new double[] {0, 4, 3}, .1);
        var coarse = new DualClutchSelector(new double[] {0, 4, 3}, .1);
        fine.select(1); coarse.select(1);
        fine.step(.1); coarse.step(.1);
        fine.select(2); coarse.select(2);
        for (int i = 0; i < 100; i++) {
            fine.step(.001);
            assertTrue(fine.engagement(0) >= 0 && fine.engagement(1) >= 0);
            assertEquals(1, fine.engagement(0) + fine.engagement(1), 1e-12);
        }
        coarse.step(Double.MAX_VALUE);
        for (int channel = 0; channel < 2; channel++) {
            assertEquals(coarse.ratio(channel), fine.ratio(channel));
            assertEquals(coarse.engagement(channel), fine.engagement(channel), 1e-12);
        }
    }

    @Test void defensiveCopyInstantaneousPolicyAndInvalidInputChecks() {
        double[] ratios = {0, 3};
        var instant = new DualClutchSelector(ratios, 0);
        ratios[1] = -7;
        instant.select(1);
        assertEquals(3, instant.ratio(0));
        assertEquals(1, instant.engagement(0));
        for (double[] bad : new double[][] {{}, {1}, {0}, {0, 0, 1}, {0, Double.NaN}})
            assertThrows(IllegalArgumentException.class, () -> new DualClutchSelector(bad, .1));
        assertThrows(IllegalArgumentException.class, () -> new DualClutchSelector(null, .1));
        assertThrows(IllegalArgumentException.class, () -> new DualClutchSelector(new double[] {0, 1}, -1));
        assertThrows(IllegalArgumentException.class, () -> instant.select(-1));
        assertThrows(IllegalArgumentException.class, () -> instant.select(2));
        assertThrows(IllegalArgumentException.class, () -> instant.step(-1));
        assertThrows(IllegalArgumentException.class, () -> instant.step(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> instant.ratio(2));
        assertThrows(IllegalArgumentException.class, () -> instant.engagement(-1));
        assertThrows(IllegalArgumentException.class, () -> instant.generation(3));
    }
}

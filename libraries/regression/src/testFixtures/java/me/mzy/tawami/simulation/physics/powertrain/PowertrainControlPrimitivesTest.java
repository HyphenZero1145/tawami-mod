// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic actuator contracts, without transmission scheduling controllers. */
class PowertrainControlPrimitivesTest {
    @Test void explicitGearSelectionUsesAuthoredIndicesAndRetainsBoundedRelativeShifts() {
        var gearbox = new ManualGearboxSolver(new double[]{-3, 0, 4, 2});
        assertEquals(4, gearbox.gearCount());
        gearbox.select(3);
        assertEquals(3, gearbox.index());
        assertEquals(2, gearbox.ratio());
        assertEquals(-3, gearbox.ratioAt(0));
        gearbox.shift(Long.MIN_VALUE);
        assertEquals(0, gearbox.index());
        gearbox.shift(Long.MAX_VALUE);
        assertEquals(3, gearbox.index());
        assertThrows(IllegalArgumentException.class, () -> gearbox.select(-1));
        assertThrows(IllegalArgumentException.class, () -> gearbox.ratioAt(4));
        assertEquals(3, gearbox.index());
        gearbox.reset();
        assertEquals(1, gearbox.index());
    }

    @Test void externalClutchCommandsRetirePolicyAndStayFixedAcrossSelectAndStep() {
        var selector = new DualClutchSelector(new double[]{-3, 0, 4, 2}, .1);
        selector.select(2);
        selector.step(.1);
        long priorGeneration = selector.generation(0);
        selector.setChannel(1, 3, .7);
        assertTrue(selector.externalControl());
        assertTrue(selector.generation(0) > priorGeneration);
        assertEquals(-1, selector.channelIndex(0));
        assertEquals(0, selector.engagement(0));
        selector.setChannel(0, 2, .2);
        selector.select(0);
        selector.step(10);
        assertEquals(1, selector.index());
        assertEquals(4, selector.ratio(0));
        assertEquals(2, selector.ratio(1));
        assertEquals(.2, selector.engagement(0));
        assertEquals(.7, selector.engagement(1));
    }

    @Test void authoredGearChangesInvalidateMemoryButEngagementChangesRetainIt() {
        var selector = new DualClutchSelector(new double[]{0, 3, 3}, .1);
        selector.setChannel(0, 1, .2);
        long generation = selector.generation(0);
        selector.setChannel(0, 1, .8);
        assertEquals(generation, selector.generation(0));
        selector.setChannel(0, 2, .8);
        assertTrue(selector.generation(0) > generation);
        generation = selector.generation(0);
        selector.setChannel(0, 0, 1);
        assertTrue(selector.generation(0) > generation);
        assertEquals(0, selector.ratio(0));
        assertEquals(0, selector.engagement(0));
    }

    @Test void releaseOrResetLeavesNeutralAndAllowsPolicySelectionToResume() {
        var selector = new DualClutchSelector(new double[]{0, 3, 2}, .1);
        selector.setChannel(0, 1, 1);
        selector.setChannel(1, 2, 1);
        long first = selector.generation(0), second = selector.generation(1);
        selector.releaseExternalControl();
        assertFalse(selector.externalControl());
        assertEquals(0, selector.index());
        assertEquals(0, selector.ratio(0));
        assertEquals(0, selector.ratio(1));
        assertTrue(selector.generation(0) > first);
        assertTrue(selector.generation(1) > second);
        selector.select(1);
        selector.step(.1);
        assertEquals(1, selector.engagement(0));
        selector.setChannel(1, 2, .5);
        selector.reset();
        assertFalse(selector.externalControl());
        assertEquals(0, selector.index());
    }

    @Test void invalidClutchCommandsDoNotTakeOwnershipOrChangeExistingCommands() {
        var selector = new DualClutchSelector(new double[]{0, 3}, .1);
        for (double bad : new double[]{-1, 1.01, Double.NaN, Double.POSITIVE_INFINITY})
            assertThrows(IllegalArgumentException.class, () -> selector.setChannel(0, 1, bad));
        assertThrows(IllegalArgumentException.class, () -> selector.setChannel(2, 1, .5));
        assertThrows(IllegalArgumentException.class, () -> selector.setChannel(0, 2, .5));
        assertFalse(selector.externalControl());
        selector.setChannel(0, 1, .5);
        assertThrows(IllegalArgumentException.class, () -> selector.setChannel(0, -1, 1));
        assertThrows(IllegalArgumentException.class, () -> selector.select(2));
        assertThrows(IllegalArgumentException.class, () -> selector.step(Double.NaN));
        assertEquals(.5, selector.engagement(0));
        assertEquals(2, selector.gearCount());
        assertEquals(3, selector.ratioAt(1));
    }

    private static NaturallyAspiratedEngineSolver.Parameters engine(double friction, double viscosity) {
        return new NaturallyAspiratedEngineSolver.Parameters(1, 800, 6000, friction, viscosity,
                100, 400, 200, new double[]{0, 6000}, new double[]{100, 100});
    }

    private static NaturallyAspiratedEngineSolver.State state(double rpm) {
        var state = new NaturallyAspiratedEngineSolver.State();
        state.running = true;
        state.angularVelocity = rpm * Math.PI / 30;
        return state;
    }

    @Test void combustionReductionAppliesAfterIdleRescueWithoutReducingLossesOrLoad() {
        var state = state(700);
        double initialOmega = state.angularVelocity;
        NaturallyAspiratedEngineSolver.step(state, engine(10, .2), .01, 0, false, 20, .25);
        double idleTorque = 10 + .2 * initialOmega + 20 + 5;
        assertEquals(idleTorque * .25, state.combustionTorque, 1e-12);
        assertEquals(idleTorque / 100, state.actualThrottle, 1e-12);
        double driven = initialOmega + .01 * (idleTorque * .25 - 20);
        assertEquals((driven - .1) / 1.002, state.angularVelocity, 1e-12);
    }

    @Test void combustionCutCannotOverrideLimiterAndDoesNotReduceStarterTorque() {
        var state = state(6000);
        NaturallyAspiratedEngineSolver.step(state, engine(0, 0), .01, 1, false, 0, .5);
        assertTrue(state.limiterActive);
        assertEquals(0, state.combustionTorque);
        state = state(0);
        NaturallyAspiratedEngineSolver.step(state, engine(10, .2), .1, 1, true, 20, 0);
        assertEquals(0, state.combustionTorque);
        assertEquals(7 / 1.02, state.angularVelocity, 1e-12);
    }

    @Test void defaultEngineOverloadMatchesFactorOneAndRejectsInvalidFactorsBeforeMutation() {
        var original = state(700);
        var commanded = state(700);
        var parameters = engine(10, .2);
        NaturallyAspiratedEngineSolver.step(original, parameters, .01, .5, false, 20);
        NaturallyAspiratedEngineSolver.step(commanded, parameters, .01, .5, false, 20, 1);
        assertEquals(original.angularVelocity, commanded.angularVelocity);
        assertEquals(original.combustionTorque, commanded.combustionTorque);
        assertEquals(original.actualThrottle, commanded.actualThrottle);
        for (double bad : new double[]{-1, 1.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            double before = commanded.angularVelocity;
            assertThrows(IllegalArgumentException.class, () -> NaturallyAspiratedEngineSolver.step(
                    commanded, parameters, .01, 1, false, 0, bad));
            assertEquals(before, commanded.angularVelocity);
            assertEquals(original.combustionTorque, commanded.combustionTorque);
        }
    }
}

/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class CvtRatioSelectorTest {
    @Test
    void explicitAuthorRatiosAndResetRemainWithinTheActualInterval() {
        var selector = new CvtRatioSelector(2.54, 5.54, 2, 4);
        assertEquals(5.54, selector.ratio());
        selector.setRatio(3.71);
        assertEquals(3.71, selector.ratio());
        selector.reset();
        assertEquals(5.54, selector.ratio());
    }

    @Test
    void independentSlewRatesNeverOvershootAndComposeAcrossTimesteps() {
        var selector = new CvtRatioSelector(.5, 5, 2, 4);
        selector.approachRatio(1, .25);
        assertEquals(4, selector.ratio());
        selector.approachRatio(1, 2);
        assertEquals(1, selector.ratio());
        selector.approachRatio(5, .25);
        assertEquals(1.5, selector.ratio());
        var split = new CvtRatioSelector(.5, 5, 2, 4);
        split.setRatio(1);
        for (int i = 0; i < 10; i++) split.approachRatio(5, .025);
        assertEquals(selector.ratio(), split.ratio(), 1e-12);
    }

    @Test
    void rpmTargetIsAnExplicitOwnLoadInterpolationWithBoundedRatio() {
        var selector = new CvtRatioSelector(.5, 5, 100, 100);
        selector.targetRpm(100, .5, 1000, 3000, 1);
        assertEquals(2000 * Math.PI / 30 / 100, selector.ratio(), 1e-12);
        selector.targetRpm(-100, .5, 1000, 3000, 1);
        assertEquals(2000 * Math.PI / 30 / 100, selector.ratio(), 1e-12);
        selector.targetRpm(0, 0, 1000, 3000, 1);
        assertEquals(5, selector.ratio());
        selector.targetRpm(Double.MIN_VALUE, 1, 1000, 3000, 1);
        assertEquals(5, selector.ratio());
        selector.targetRpm(100000, 1, 1000, 3000, 1);
        assertEquals(.5, selector.ratio());
    }

    @Test
    void zeroRateOrZeroTimeHoldsRatio() {
        var selector = new CvtRatioSelector(1, 4, 0, 0);
        selector.approachRatio(1, 100);
        assertEquals(4, selector.ratio());
        selector.setRatio(2);
        selector.approachRatio(4, 0);
        assertEquals(2, selector.ratio());
    }

    @Test
    void invalidCommandsAreRejectedWithoutAlteringState() {
        var selector = new CvtRatioSelector(1, 4, 1, 1);
        for (double target : new double[]{0, -1, 5, Double.NaN, Double.POSITIVE_INFINITY})
            assertThrows(IllegalArgumentException.class, () -> selector.setRatio(target));
        assertEquals(4, selector.ratio());
        assertThrows(IllegalArgumentException.class, () -> selector.targetRpm(10, 2, 1000, 3000, 1));
        assertThrows(IllegalArgumentException.class, () -> selector.approachRatio(3, -1));
        assertThrows(IllegalArgumentException.class, () -> new CvtRatioSelector(4, 1, 1, 1));
        assertEquals(4, selector.ratio());
    }
}

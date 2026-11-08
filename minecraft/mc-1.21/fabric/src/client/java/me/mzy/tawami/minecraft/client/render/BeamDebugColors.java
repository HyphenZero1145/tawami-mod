package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.LBeamContainer;
import me.mzy.tawami.simulation.physics.TorsionBarContainer;

/** Captures damage colors at the joined physics barrier, without treating actuation as damage. */
public final class BeamDebugColors {
    public static final int NORMAL = 0xFF00FF00;
    public static final int DEFORMED = 0xFFFFFF00;
    public static final int BROKEN = 0xFFFF0000;

    private BeamDebugColors() {}

    public static int[] capture(BeamContainer beams) {
        int[] colors = new int[beams.count];
        for (int i = 0; i < colors.length; i++) {
            float actual;
            float expected;
            if (beams instanceof LBeamContainer angular) {
                actual = angular.restCosTheta[i];
                expected = neutral(angular.baseCosTheta[i], angular.targetCosTheta[i],
                        beams.precompTimer[i], beams.precompTimeTotal[i]);
            } else {
                actual = beams.restLength[i];
                expected = neutral(beams.baseRestLength[i], beams.targetRestLength[i],
                        beams.precompTimer[i], beams.precompTimeTotal[i]);
            }
            colors[i] = color(beams.broken[i], actual - expected, expected);
        }
        return colors;
    }

    public static int[] capture(TorsionBarContainer bars) {
        int[] colors = new int[bars.count];
        for (int i = 0; i < colors.length; i++) {
            double delta = bars.restAngle[i] - bars.baseRestAngle[i];
            float wrappedDelta = (float) Math.atan2(Math.sin(delta), Math.cos(delta));
            colors[i] = color(bars.broken[i], wrappedDelta, 1.0f);
        }
        return colors;
    }

    private static float neutral(float initial, float target, float remaining, float duration) {
        return remaining > 0 && duration > 0
                ? initial + (target - initial) * (1.0f - remaining / duration)
                : target;
    }

    private static int color(boolean broken, float delta, float reference) {
        if (broken) return BROKEN;
        return Math.abs(delta) > 1.0e-6f + 1.0e-5f * Math.abs(reference) ? DEFORMED : NORMAL;
    }
}

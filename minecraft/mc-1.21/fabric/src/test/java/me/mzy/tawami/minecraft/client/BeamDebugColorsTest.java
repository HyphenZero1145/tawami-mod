package me.mzy.tawami.minecraft.client;

import me.mzy.tawami.minecraft.client.render.BeamDebugColors;
import me.mzy.tawami.simulation.physics.BeamContainer;
import me.mzy.tawami.simulation.physics.LBeamContainer;
import me.mzy.tawami.simulation.physics.TorsionBarContainer;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class BeamDebugColorsTest {
    @Test
    void distinguishesPlasticDamageFromPrecompressionAndActuation() {
        BeamContainer beams = new BeamContainer();
        beams.count = 1;
        beams.baseRestLength[0] = 1.0f;
        beams.targetRestLength[0] = 0.8f;
        beams.precompTimeTotal[0] = 2.0f;
        beams.precompTimer[0] = 1.0f;
        beams.restLength[0] = 0.9f;
        beams.actuationRatio[0] = 0.5f;
        assertEquals(BeamDebugColors.NORMAL, BeamDebugColors.capture(beams)[0]);
        beams.precompTimer[0] = 0;
        beams.restLength[0] = 0.8f;
        assertEquals(BeamDebugColors.NORMAL, BeamDebugColors.capture(beams)[0]);
        beams.restLength[0] = 0.7f;
        int[] captured = BeamDebugColors.capture(beams);
        assertEquals(BeamDebugColors.DEFORMED, captured[0]);
        beams.broken[0] = true;
        assertEquals(BeamDebugColors.BROKEN, BeamDebugColors.capture(beams)[0]);
        assertEquals(BeamDebugColors.DEFORMED, captured[0], "published colors do not follow worker mutations");
    }

    @Test
    void angularBeamsAndTorsionBarsUseTheirDeformableNeutralAngles() {
        LBeamContainer angular = new LBeamContainer();
        angular.count = 1;
        angular.baseCosTheta[0] = 0.1f;
        angular.targetCosTheta[0] = 0.3f;
        angular.precompTimeTotal[0] = 2;
        angular.precompTimer[0] = 1;
        angular.restCosTheta[0] = 0.2f;
        assertEquals(BeamDebugColors.NORMAL, BeamDebugColors.capture(angular)[0]);
        angular.restCosTheta[0] = 0.4f;
        assertEquals(BeamDebugColors.DEFORMED, BeamDebugColors.capture(angular)[0]);
        angular.broken[0] = true;
        assertEquals(BeamDebugColors.BROKEN, BeamDebugColors.capture(angular)[0]);

        TorsionBarContainer torsion = new TorsionBarContainer();
        torsion.count = 1;
        torsion.baseRestAngle[0] = 0.5f;
        torsion.restAngle[0] = 0.5f;
        torsion.actuationAngle[0] = 0.4f;
        torsion.precompressionState[0] = 0.2f;
        assertEquals(BeamDebugColors.NORMAL, BeamDebugColors.capture(torsion)[0]);
        torsion.restAngle[0] = 0.6f;
        assertEquals(BeamDebugColors.DEFORMED, BeamDebugColors.capture(torsion)[0]);
        torsion.broken[0] = true;
        assertEquals(BeamDebugColors.BROKEN, BeamDebugColors.capture(torsion)[0]);
    }
}

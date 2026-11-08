// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class SuperchargerCapacityTest {
    private static ProjectSuperchargerPreparedDriver driver(Double max) {
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,
                new double[]{0,6000},new double[]{200,200});
        return new ProjectSuperchargerPreparedDriver(new NaturallyAspiratedEngineSolver.State(),p,
                new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,max,.04,new double[]{0,100},new double[]{.2,1}));
    }
    @Test void cubicEnvelopeCoversAllOpeningsIncludingInteriorMaximumAndFallbackReference() {
        for(Double max:new Double[]{null,8000.,16000.}) {
            var d=driver(max);
            double supported=max==null?6000:Math.min(6000,max/2);
            for(int n=0;n<=100;n++)for(int u=0;u<=100;u++)
                assertTrue(d.targetPressurePSI(n*supported/100,u/100.)<=d.maximumPressurePSI()+1e-10);
            assertEquals(ProjectSuperchargerPreparedDriver.combustionGain(d.maximumPressurePSI()),d.maximumCombustionGain());
            if(max==null)assertTrue(d.maximumPressurePSI()>d.targetPressurePSI(6000,1),"cubic maximum precedes engine cutoff");
        }
    }
    @Test void limiterOverrideReachesLoadedPreparation() {
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,
                new double[]{0,6000},new double[]{200,200});
        var s=new NaturallyAspiratedEngineSolver.State();s.angularVelocity=5910*Math.PI/30;s.running=true;
        var d=new ProjectSuperchargerPreparedDriver(s,p,new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,16000.,.04,new double[]{0,100},new double[]{.2,1}));
        d.step(.0005,1,false,0,1,NaturallyAspiratedEngineSolver.LimiterMode.SOFT);
        assertEquals(100,s.combustionTorque,1e-9);assertTrue(s.limiterActive);
        s.angularVelocity=5910*Math.PI/30;
        d.step(.0005,1,false,0,1,NaturallyAspiratedEngineSolver.LimiterMode.HARD);
        assertEquals(200*ProjectSuperchargerPreparedDriver.combustionGain(.125),s.combustionTorque,1e-9);
    }
}

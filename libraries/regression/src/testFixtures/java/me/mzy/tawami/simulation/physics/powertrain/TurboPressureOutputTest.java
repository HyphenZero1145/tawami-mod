// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class TurboPressureOutputTest {
    private static final double DT=(double)(float).0005;
    @Test void signedOutputCrossesZeroWithoutClippingAndClosedDemandStillVents() {
        double p=2;
        for(int i=0;i<1000;i++) {
            double before=p;
            p=ProjectTurboPressureOutput.advance(p,-3.5,.05,true,25,DT);
            assertTrue(p<=before&&before-p<=150*DT+1e-12);
        }
        assertEquals(-3.5,p);
        assertEquals(-3.5+25*DT,ProjectTurboPressureOutput.advance(p,10,1,true,25,DT),1e-12);
        for(int i=0;i<1000;i++)p=ProjectTurboPressureOutput.advance(p,-3.5,0,true,25,DT);
        assertEquals(0,p,"closure vents signed pressure to ambient rather than trapping vacuum");
        assertEquals(-1+25*DT,ProjectTurboPressureOutput.advance(-1,-3.5,1,false,25,DT),1e-12);
        double low=ProjectTurboTorqueGain.fromSignedCurvePSI(-1e-8),high=ProjectTurboTorqueGain.fromSignedCurvePSI(1e-8);
        assertTrue(low<1&&high>1&&high-low<2e-9);
        assertEquals(1,ProjectTurboTorqueGain.fromSignedCurvePSI(0));
        assertEquals(0,ProjectTurboTorqueGain.fromSignedCurvePSI(-20),"zero-density floor cannot reverse combustion");
    }
    @Test void releasedPressureDecouplesFromStillSpinningShaftAndReopensContinuously() {
        double p=0;
        for(int i=0;i<2000;i++)p=ProjectTurboPressureOutput.advance(p,19,1,true,25,DT);
        assertEquals(19,p);
        double to1=Double.NaN;
        for(int i=1;i<=400;i++) {
            double previous=p;p=ProjectTurboPressureOutput.advance(p,19,0,true,25,DT);
            assertTrue(p>=0&&previous-p<=150*DT+1e-12);
            if(Double.isNaN(to1)&&p<=1)to1=i*DT;
            if(i==200)assertEquals(4,p,.001);
        }
        assertTrue(to1>=.119&&to1<=.121);assertEquals(0,p);
        p=ProjectTurboPressureOutput.advance(p,18,1,true,25,DT);
        assertEquals(25*DT,p,1e-12,"reopening cannot teleport retained shaft Q into combustion");
        for(int i=0;i<2000;i++)p=ProjectTurboPressureOutput.advance(p,18,.5,true,25,DT);
        assertEquals(18,p);
    }
    @Test void constantTargetBoundariesAndStepPartitionAreWellDefined() {
        for(double q:new double[]{-3.5,0,5,20,45})for(double opening:new double[]{0,.0001,.01,.5,1}) {
            double a=0,b=0;
            for(int i=0;i<4000;i++) {
                a=ProjectTurboPressureOutput.advance(a,q,opening,true,25,DT);
                b=ProjectTurboPressureOutput.advance(b,q,opening,true,25,DT/2);
                b=ProjectTurboPressureOutput.advance(b,q,opening,true,25,DT/2);
                assertEquals(a,b,1e-10);assertTrue(a>=Math.min(0,q)&&a<=Math.max(0,q));
            }
            assertEquals(opening>.01?q:0,a,1e-10);
        }
        assertEquals(10-150*DT,ProjectTurboPressureOutput.advance(10,20,1,false,25,DT));
        for(double invalid:new double[]{-1,Double.NaN,Double.POSITIVE_INFINITY}) {
            if(!Double.isFinite(invalid))assertThrows(IllegalArgumentException.class,()->ProjectTurboPressureOutput.advance(invalid,20,1,true,25,DT));
            assertThrows(IllegalArgumentException.class,()->ProjectTurboPressureOutput.advance(0,20,invalid,true,25,DT));
            assertThrows(IllegalArgumentException.class,()->ProjectTurboPressureOutput.advance(0,20,1,true,25,invalid));
        }
    }
    @Test void nearClosedDemandHasAContinuousPressureTargetAndNoPersistentResidualBoost() {
        double p=19;
        for(int i=0;i<400;i++)p=ProjectTurboPressureOutput.advance(p,19,.01,true,25,DT);
        assertEquals(0,p,"1% demand must vent even with retained19PSI shaft Q");
        for(int i=0;i<2000;i++)p=ProjectTurboPressureOutput.advance(p,19,.015,true,25,DT);
        assertEquals(9.5,p,1e-10);
        for(int i=0;i<4000;i++) {
            double previous=p;
            p=ProjectTurboPressureOutput.advance(p,19,i%2==0?.0099:.0101,true,25,DT);
            assertTrue(Math.abs(p-previous)<=150*DT+1e-12);
        }
        assertTrue(p<=.19+1e-10,"small boundary noise must not restore full boost");
    }

}

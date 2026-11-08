// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Read-only pressure-target observations over a fixed synthetic shaft configuration. */
class TurboPressureTargetTest {
    private static final double[] Q_RPM={0,24000,60000,90000,150000,200000,250000};
    private static final double[] Q_PSI={-3.5,-1.5,22,30,34,39,45};
    private static final double[] E_RPM={0,3000,6000};
    private static final double[] E_THIRD={.1,1,1};

    private static ProjectTurboShaftSolver shaft(double initialOmega) {
        return new ProjectTurboShaftSolver(1.1,15.5,2e-6,5000,10.3,11.3,
                Q_RPM,Q_PSI,E_RPM,E_THIRD,initialOmega);
    }

    /** Deliberately simple linear scan, independent of the solver's sampling routine. */
    private static double referenceCurve(double rpm) {
        if(rpm<=Q_RPM[0])return Q_PSI[0];
        for(int i=1;i<Q_RPM.length;i++) {
            if(rpm<=Q_RPM[i]) {
                double fraction=(rpm-Q_RPM[i-1])/(Q_RPM[i]-Q_RPM[i-1]);
                return Q_PSI[i-1]+fraction*(Q_PSI[i]-Q_PSI[i-1]);
            }
        }
        return Q_PSI[Q_PSI.length-1];
    }
    private static double referenceTarget(double rpm) { return Math.max(0,referenceCurve(rpm)); }

    @Test void pressureTargetMatchesIndependentLinearQAcrossDomainAndNodes() {
        ProjectTurboShaftSolver s=shaft(0);
        for(int i=0;i<=256;i++) {
            double rpm=250000.0*i/256.0;
            s.reset(rpm*Math.PI/30.0);
            assertEquals(referenceTarget(rpm),s.pressureTargetPSI(),1e-10,"uniform domain rpm="+rpm);
            assertEquals(referenceCurve(rpm),s.signedCurvePSI(),1e-10,"signed Q uniform domain rpm="+rpm);
        }
        for(int i=0;i<Q_RPM.length;i++) {
            s.reset(Q_RPM[i]*Math.PI/30.0);
            assertEquals(Math.max(0,Q_PSI[i]),s.pressureTargetPSI(),1e-10,"Q node rpm="+Q_RPM[i]);
            assertEquals(Q_PSI[i],s.signedCurvePSI(),1e-10,"signed Q node rpm="+Q_RPM[i]);
        }
        s.reset(0);
        assertEquals(0,s.pressureTargetPSI(),0,"negative Q is projected to zero");
        assertEquals(-3.5,s.signedCurvePSI(),0,"raw signed Q remains negative");
        s.reset(s.upperAxis());
        assertEquals(45,s.pressureTargetPSI(),0,"upper authored endpoint");
    }

    @Test void repeatedTargetReadsDoNotChangeShaftEventsOrWorkCounters() {
        ProjectTurboShaftSolver s=shaft(0);
        s.reset(s.qzero()+1);
        for(int i=0;i<100;i++) {
            s.step(.00025,0,0);
            if(s.eventCount()>0)break;
        }
        assertTrue(s.eventCount()>0,"fixture reaches a Q-zero event before observation reads");
        long omegaBits=Double.doubleToRawLongBits(s.omega());
        int events=s.eventCount();long rhs=s.rhsEvaluations();
        for(int i=0;i<1000;i++){s.pressureTargetPSI();s.signedCurvePSI();}
        assertEquals(omegaBits,Double.doubleToRawLongBits(s.omega()));
        assertEquals(events,s.eventCount());assertEquals(rhs,s.rhsEvaluations());

        s.reset(0);assertEquals(0,s.pressureTargetPSI(),0);
        s.reset(s.upperAxis());assertEquals(45,s.pressureTargetPSI(),0);
    }

    @Test void observingEachStepLeavesTrajectoryEventsAndRhsExactlyUnchanged() {
        ProjectTurboShaftSolver observed=shaft(2400),control=shaft(2400);
        for(int frame=0;frame<200;frame++) {
            observed.pressureTargetPSI();observed.signedCurvePSI();
            observed.step(.00025,3000,10000);
            control.step(.00025,3000,10000);
            observed.pressureTargetPSI();observed.signedCurvePSI();
            assertEquals(Double.doubleToRawLongBits(control.omega()),Double.doubleToRawLongBits(observed.omega()),"axis frame="+frame);
            assertEquals(control.eventCount(),observed.eventCount(),"events frame="+frame);
            assertEquals(control.rhsEvaluations(),observed.rhsEvaluations(),"RHS count frame="+frame);
        }
    }
}

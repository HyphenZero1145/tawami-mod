// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class SplitCouplingSolverTest {
    @Test void isolatedViscousExamplesUseEndSlipAndRespectCapacity() {
        var r = new LsdCouplingSolver.Result();
        for (double sign : new double[]{-1,1}) {
            assertTrue(LsdCouplingSolver.solveViscousInto(.01,0,sign*10,1,0,5.0/6,
                    100,0,1000,0,0,500,15,r));
            assertEquals(sign*400.0/3,r.differentialTorque,1e-9);
            assertEquals(sign*80.0/9,sign*10-.01*5.0/6*r.differentialTorque,1e-9);
            assertTrue(LsdCouplingSolver.solveViscousInto(.01,0,sign*10,1,0,5.0/6,
                    100,0,1000,0,0,50,15,r));
            assertEquals(sign*50,r.differentialTorque);
        }
    }
    @Test void secondaryCanBackdriveEngineAndChangeMainTorqueSign() {
        var r = new LsdCouplingSolver.Result();
        assertTrue(LsdCouplingSolver.solveInto(.1,20,-12.5,9,-2,5.0/6,
                100,0,1000,1,0,1000,r));
        assertEquals(-250.0/13,r.clutchTorque,1e-9);
        assertEquals(-2550.0/13,r.differentialTorque,1e-9);
    }
    @Test void jointViscousLawsHoldAcrossSignedGearRatiosAndAllBoundCombinations() {
        var random = new Random(506);
        for (int i=0;i<2000;i++) {
            double invP=.1+random.nextDouble()*4, invS=.1+random.nextDouble()*4;
            double r=(random.nextBoolean()?1:-1)*(.1+random.nextDouble()*8);
            double gcc=.2+random.nextDouble()*4+r*r*invP, gcd=-r*invP, gdd=invP+invS;
            double vc=random.nextDouble()*200-100, vs=random.nextDouble()*200-100;
            double k=random.nextDouble()*300, c=random.nextDouble()*30, e=random.nextDouble(), z=random.nextDouble()-.5;
            var result=new LsdCouplingSolver.Result();
            assertTrue(LsdCouplingSolver.solveViscousInto(.01,vc,vs,gcc,gcd,gdd,100,.3,30,e,z,c,k,result));
            double postC=vc-.01*(gcc*result.clutchTorque+gcd*result.differentialTorque);
            double postS=vs-.01*(gcd*result.clutchTorque+gdd*result.differentialTorque);
            double unconstrained=100*z+e*(1+.6*Math.sqrt(100/gcc))*postC;
            assertEquals(Math.clamp(unconstrained,-30*e,30*e),result.clutchTorque,1e-7);
            assertEquals(Math.clamp(k*postS,-c,c),result.differentialTorque,1e-7);
            assertTrue(result.differentialTorque*postS>=-1e-8);
        }
    }
    @Test void zeroViscosityCannotProduceStaticHoldingTorque() {
        var r=new LsdCouplingSolver.Result();
        assertTrue(LsdCouplingSolver.solveViscousInto(.01,20,100,3,-1,2,100,0,1000,1,0,1000,0,r));
        assertEquals(0,r.differentialTorque);
        assertTrue(LsdCouplingSolver.solveViscousInto(.01,0,0,3,-1,2,100,0,1000,0,0,1000,200,r));
        assertEquals(0,r.differentialTorque);
    }
    @Test void closedEngineAndFourWheelSystemLosesEnergyWithEitherConstitutiveLaw() {
        for (boolean viscous:new boolean[]{false,true}) {
            double we=10, z=.1, r=-3;
            double[] w={3,1,-2,4}, j={1,2,3,4}, p={.5,1,0,0}, b={.5,1,-1,.5};
            double gcc=1, gcd=0, gdd=0;
            for(int i=0;i<4;i++) { gcc+=r*r*p[i]*p[i]/j[i]; gcd-=r*p[i]*b[i]/j[i]; gdd+=b[i]*b[i]/j[i]; }
            var result=new LsdCouplingSolver.Result();
            for(int step=0;step<500;step++) {
                double before=.5*we*we+50*z*z, vc=we, vs=0;
                for(int i=0;i<4;i++) { before+=.5*j[i]*w[i]*w[i]; vc-=r*p[i]*w[i]; vs+=b[i]*w[i]; }
                boolean ok=viscous?LsdCouplingSolver.solveViscousInto(.01,vc,vs,gcc,gcd,gdd,100,.2,10000,1,z,50,15,result)
                        :LsdCouplingSolver.solveInto(.01,vc,vs,gcc,gcd,gdd,100,.2,10000,1,z,50,result);
                assertTrue(ok); we-=.01*result.clutchTorque;
                for(int i=0;i<4;i++) w[i]+=.01*(r*p[i]*result.clutchTorque-b[i]*result.differentialTorque)/j[i];
                z=result.clutchTwist; double after=.5*we*we+50*z*z;
                for(int i=0;i<4;i++) after+=.5*j[i]*w[i]*w[i];
                assertTrue(after<=before+1e-10,"joint coupling generated energy");
            }
        }
    }
    @Test void viscousJointSolveCanLeaveTheMainOnlyPositiveBound() {
        var r=new LsdCouplingSolver.Result();
        // Main alone requests 50 (>40); secondary feedback brings the joint torque inside the bound.
        assertTrue(LsdCouplingSolver.solveViscousInto(.1,20,-12.5,3,-1,1,100,0,40,1,0,1000,100,r));
        assertEquals(475.0/17,r.clutchTorque,1e-9);
        assertEquals(-1500.0/17,r.differentialTorque,1e-9);
    }
}

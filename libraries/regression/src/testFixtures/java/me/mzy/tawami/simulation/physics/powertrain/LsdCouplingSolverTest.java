// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

class LsdCouplingSolverTest {
    @Test void signOfPowerSelectsCoefficientWithoutLowSpeedWindow() {
        for (double speed : new double[]{1, -1, 1e-12, -1e-12}) {
            assertEquals(30, LsdCouplingSolver.capacity(10, .2, .05, Math.copySign(100, speed), speed));
            assertEquals(15, LsdCouplingSolver.capacity(10, .2, .05, -Math.copySign(100, speed), speed));
        }
        assertEquals(30, LsdCouplingSolver.capacity(10, .2, .05, -100, 0));
        assertEquals(10, LsdCouplingSolver.capacity(10, .2, .05, 0, -10));
    }
    @Test void unequalInertiasStopOrSlideAtCapacityWithoutOvershoot() {
        var r = new LsdCouplingSolver.Result();
        for (double sign : new double[]{1, -1}) {
            assertTrue(LsdCouplingSolver.solveInto(.01, 0, sign, 1, 0, 5.0/6,
                    100, 1, 1000, 0, 12, 200, r));
            assertEquals(sign*120, r.differentialTorque, 1e-9);
            assertEquals(0, r.clutchTwist);
            assertTrue(LsdCouplingSolver.solveInto(.01, 0, sign, 1, 0, 5.0/6,
                    100, 1, 1000, 0, 0, 50, r));
            assertEquals(sign*50, r.differentialTorque, 1e-9);
            assertEquals(sign*7.0/12, sign-.01*5.0/6*r.differentialTorque, 1e-9);
        }
    }
    @Test void staticFrictionHoldsAZeroSlipPairAgainstUnequalExternalLoads() {
        var r = new LsdCouplingSolver.Result();
        // Begin with equal velocities, then apply external torque +40 on J=2 and -10 on J=3.
        double freeSlip = .01*(40.0/2+10.0/3);
        assertTrue(LsdCouplingSolver.solveInto(.01, 0, freeSlip, 1, 0, 5.0/6,
                100, 1, 1000, 0, 0, 50, r));
        assertEquals(28, r.differentialTorque, 1e-9);
        assertEquals(0, freeSlip-.01*5.0/6*r.differentialTorque, 1e-9);
    }
    @Test void zeroDifferentialCapacityRetainsMainClutchConstitutiveLaw() {
        var r = new LsdCouplingSolver.Result();
        for (float e : new float[]{0, .2f, 1}) for (float speed : new float[]{-1000, 1, 1000}) {
            var expected = ImplicitCouplingSolver.solveAllocating(.01f, speed, 1, 2, 100, .5f, 20, e, .1f);
            assertTrue(LsdCouplingSolver.solveInto(.01f, speed, 4, 1.5, -.25, .75,
                    100, .5, 20, e, .1f, 0, r));
            assertEquals(expected.torque(), r.clutchTorque, 1e-5);
            assertEquals(expected.angleDifference(), r.clutchTwist, 1e-6);
            assertEquals(0, r.differentialTorque);
        }
    }
    @Test void jointSolveAllowsTheMainClutchToLeaveItsPredictedBound() {
        var r = new LsdCouplingSolver.Result();
        // Main-only torque is 66.66 (>50); holding the differential changes it to 37.5.
        assertTrue(LsdCouplingSolver.solveInto(.1, 20, -12.5, 2, -1, 1,
                100, 0, 50, 1, 0, 1000, r));
        assertEquals(37.5, r.clutchTorque, 1e-9);
        assertEquals(-87.5, r.differentialTorque, 1e-9);
        assertEquals(.375, r.clutchTwist, 1e-9);
    }
    @Test void boundedJointLawsAndLeftRightSymmetryHoldAcrossSyntheticMatrices() {
        Random random = new Random(20261005);
        for (int i = 0; i < 1500; i++) {
            double je = .2+random.nextDouble()*4, jl = .2+random.nextDouble()*4, jr = .2+random.nextDouble()*4;
            double rc = (random.nextBoolean() ? 1 : -1) * (.5+random.nextDouble()*10);
            double dl = .5+random.nextDouble()*2, dr = .5+random.nextDouble()*2;
            double al = rc*dl/2, ar = rc*dr/2;
            double gcc = 1/je+al*al/jl+ar*ar/jr, gcd = -al*dl/jl+ar*dr/jr, gdd = dl*dl/jl+dr*dr/jr;
            double vc = random.nextDouble()*40-20, vd = random.nextDouble()*40-20;
            double k = 100, damping = .4, e = random.nextDouble(), z = random.nextDouble()*.1-.05;
            double capacity = random.nextDouble()*100;
            var r = new LsdCouplingSolver.Result();
            assertTrue(LsdCouplingSolver.solveInto(.01, vc, vd, gcc, gcd, gdd, k, damping, 30, e, z, capacity, r));
            double postC = vc-.01*(gcc*r.clutchTorque+gcd*r.differentialTorque);
            double postD = vd-.01*(gcd*r.clutchTorque+gdd*r.differentialTorque);
            double unconstrained = k*z+e*(k*.01+2*damping*Math.sqrt(k/gcc))*postC;
            assertEquals(Math.clamp(unconstrained,-30*e,30*e),r.clutchTorque,1e-7);
            assertEquals(Math.clamp((vd-.01*gcd*r.clutchTorque)/(.01*gdd),-capacity,capacity),r.differentialTorque,1e-7);
            assertTrue(r.differentialTorque*postD>=-1e-7);
            double expectedTwist = Math.abs(unconstrained)>30*e ? z : z+.01*e*postC;
            assertEquals(expectedTwist,r.clutchTwist,1e-8);
            var swapped = new LsdCouplingSolver.Result();
            assertTrue(LsdCouplingSolver.solveInto(.01,vc,-vd,gcc,-gcd,gdd,k,damping,30,e,z,capacity,swapped));
            assertEquals(r.clutchTorque,swapped.clutchTorque,1e-7);
            assertEquals(-r.differentialTorque,swapped.differentialTorque,1e-7);
        }
    }
    @Test void closedSystemDissipatesKineticAndElasticEnergy() {
        double we=10, wl=3, wr=-2, z=.1, je=1, jl=2, jr=3, al=2, ar=2;
        var r = new LsdCouplingSolver.Result();
        for (int i = 0; i < 500; i++) {
            double before=.5*je*we*we+.5*jl*wl*wl+.5*jr*wr*wr+50*z*z;
            assertTrue(LsdCouplingSolver.solveInto(.01,we-al*wl-ar*wr,wl-wr,
                    1/je+al*al/jl+ar*ar/jr,-al/jl+ar/jr,1/jl+1/jr,100,.2,10000,1,z,50,r));
            we-=.01*r.clutchTorque/je;
            wl+=.01*(al*r.clutchTorque-r.differentialTorque)/jl;
            wr+=.01*(ar*r.clutchTorque+r.differentialTorque)/jr;
            z=r.clutchTwist;
            double after=.5*je*we*we+.5*jl*wl*wl+.5*jr*wr*wr+50*z*z;
            assertTrue(after<=before+1e-10,"coupling generated energy");
        }
    }
    @Test void differentialImpulseConservesMomentumAndCannotGenerateEnergy() {
        for (double capacity : new double[]{0, 5, 200}) for (double slip : new double[]{-100, -1, 0, 1, 100}) {
            var r=new LsdCouplingSolver.Result();
            double jl=2,jr=3,wl=slip,wr=0;
            assertTrue(LsdCouplingSolver.solveInto(.01,0,slip,1,0,1/jl+1/jr,0,0,0,0,0,capacity,r));
            double l=wl-.01*r.differentialTorque/jl, right=wr+.01*r.differentialTorque/jr;
            assertEquals(jl*wl+jr*wr,jl*l+jr*right,1e-9);
            assertTrue(jl*l*l+jr*right*right<=jl*wl*wl+jr*wr*wr+1e-9);
        }
    }
    @Test void invalidInputDoesNotPublishPartialResults() {
        var r=new LsdCouplingSolver.Result(); r.clutchTorque=123; r.clutchTwist=.5;
        assertFalse(LsdCouplingSolver.solveInto(.01,0,1,1,0,0,100,1,20,1,0,50,r));
        assertFalse(LsdCouplingSolver.solveInto(.01,0,1,1,0,1,100,1,20,1,0,Double.POSITIVE_INFINITY,r));
        assertEquals(123,r.clutchTorque); assertEquals(.5,r.clutchTwist);
    }
    @Test void predictionDoesNotAdvanceTheMainClutchMemory() {
        var actual=new FrictionClutchSolver(200,100,.5);
        var control=new FrictionClutchSolver(200,100,.5);
        for (int i=0;i<10;i++) {
            for (int p=0;p<3;p++) actual.predict(.01f,5,2,1,2,.2f,true);
            assertEquals(control.solve(.01f,5,2,1,2,.2f,true),actual.solve(.01f,5,2,1,2,.2f,true));
        }
    }
}

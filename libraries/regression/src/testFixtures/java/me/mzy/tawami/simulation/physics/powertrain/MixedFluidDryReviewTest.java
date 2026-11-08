// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.Random;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/** Independent scalar limits and comparison against the pre-existing three-row kernel. */
class MixedFluidDryReviewTest {
    @Test void fourAndFiveRowsObeyEndStepLawsAndIndependentRotorEnergyIdentity() {
        var random=new Random(50527);
        for(int n:new int[]{4,5})for(int trial=0;trial<150;trial++) {
            int rotors=6;
            double[][] j=new double[n][rotors];
            double[] inverseMass=new double[rotors],omega=new double[rotors],v=new double[n],a=new double[n*n];
            double[] caps=new double[n-1];
            for(int r=0;r<n;r++)for(int w=0;w<rotors;w++)j[r][w]=2*random.nextDouble()-1;
            if(trial%4==0)j[n-1]=j[n-2].clone();
            for(int r=0;r<n-1;r++)caps[r]=(trial+r)%7==0?0:(trial+r)%3==0?1e6:10+random.nextDouble()*200;
            double before=0;
            for(int w=0;w<rotors;w++) {
                inverseMass[w]=.2+random.nextDouble()*2; omega[w]=100*random.nextDouble()-50;
                before+=.5*omega[w]*omega[w]/inverseMass[w];
                for(int r=0;r<n;r++) {
                    v[r]+=j[r][w]*omega[w];
                    for(int c=0;c<n;c++)a[r*n+c]+=j[r][w]*j[c][w]*inverseMass[w];
                }
            }
            double dt=.001,coefficient=.02,fluidCap=trial%3==0?10:Double.POSITIVE_INFINITY;
            var result=new MixedPassiveCouplingSolver.Workspace();
            MixedPassiveCouplingSolver.solveFluidWithDryChannels(dt,n,a,v,coefficient,fluidCap,caps,result);
            double[] end=new double[n];
            double after=0,numericalLoss=0;
            for(int w=0;w<rotors;w++) {
                double moment=0;for(int r=0;r<n;r++)moment+=j[r][w]*result.torque[r];
                double next=omega[w]-dt*inverseMass[w]*moment;
                after+=.5*next*next/inverseMass[w];
                numericalLoss+=.5*dt*dt*inverseMass[w]*moment*moment;
                for(int r=0;r<n;r++)end[r]+=j[r][w]*next;
            }
            double expectedFluid=Math.copySign(Math.min(fluidCap,coefficient*end[0]*end[0]),end[0]);
            assertEquals(expectedFluid,result.torque[0],1e-7*(1+Math.abs(expectedFluid)));
            double dissipated=0;
            for(int r=0;r<n;r++) {
                assertEquals(end[r],result.nextSlip[r],1e-8);
                assertTrue(result.torque[r]*end[r]>=-1e-6,"negative dissipation row="+r);
                dissipated+=dt*result.torque[r]*end[r];
                if(r>0) {
                    assertTrue(Math.abs(result.torque[r])<=caps[r-1]+1e-7);
                    if(caps[r-1]>0 && Math.abs(result.torque[r])<caps[r-1]-1e-6)assertEquals(0,end[r],1e-7);
                }
            }
            assertTrue(after<=before+1e-7);
            assertEquals(before-after,dissipated+numericalLoss,1e-8*(1+before));
        }
    }

    @Test void largeFiniteFluidLimitRetainsScalarRootResolutionInBothDirections() {
        for(double direction:new double[]{-1,1})for(double capacity:new double[]{1e200,Double.POSITIVE_INFINITY}) {
            double free=direction*20,dt=.01,response=2,coefficient=.5;
            double slip=direction*40/(1+Math.sqrt(1+4*dt*response*coefficient*20));
            var result=new MixedPassiveCouplingSolver.Workspace();
            MixedPassiveCouplingSolver.solveFluidWithDryChannels(dt,1,new double[]{response},new double[]{free},
                    coefficient,capacity,new double[0],result);
            assertEquals(coefficient*slip*Math.abs(slip),result.torque[0],1e-9);
            assertEquals(slip,result.nextSlip[0],1e-9);
            assertTrue(result.dissipationPower[0]>=0);
        }
        var result=new MixedPassiveCouplingSolver.Workspace();
        MixedPassiveCouplingSolver.solveFluidWithDryChannels(.01,1,new double[]{0},new double[]{-20},
                .5,30,new double[0],result);
        assertEquals(-30,result.torque[0],1e-10);
        assertEquals(-20,result.nextSlip[0]);
    }

    @Test void smallScaleNegativeInertiaAndAsymmetryAreRejected() {
        var result=new MixedPassiveCouplingSolver.Workspace();
        assertThrows(IllegalArgumentException.class,()->MixedPassiveCouplingSolver.solveFluidWithDryChannels(
                .01,1,new double[]{-1e-14},new double[]{1},1,100,new double[0],result));
        assertThrows(IllegalArgumentException.class,()->MixedPassiveCouplingSolver.solveFluidWithDryChannels(
                .01,2,new double[]{-1e-14,0,0,1},new double[]{1,2},1,100,new double[]{20},result));
        assertThrows(IllegalArgumentException.class,()->MixedPassiveCouplingSolver.solveFluidWithDryChannels(
                .01,2,new double[]{1e-14,1e-15,0,1e-14},new double[]{1,2},1,100,new double[]{20},result));
    }

    @Test void threeRowsMatchExistingKernelIncludingDependentDryCoordinates() {
        var random=new Random(50427);
        for(int trial=0;trial<100;trial++) {
            double[][] j=new double[3][4];
            for(int r=0;r<3;r++)for(int w=0;w<4;w++)j[r][w]=random.nextDouble()*2-1;
            if(trial%3==0)j[2]=j[1].clone();
            double[] a=new double[9],v=new double[3];
            for(int w=0;w<4;w++) {
                double inverseInertia=.2+random.nextDouble()*3,omega=random.nextDouble()*100-50;
                for(int r=0;r<3;r++) {
                    v[r]+=j[r][w]*omega;
                    for(int c=0;c<3;c++)a[r*3+c]+=j[r][w]*j[c][w]*inverseInertia;
                }
            }
            double dt=.0005,coefficient=.02,fluidCap=trial%2==0?1000:Double.POSITIVE_INFINITY;
            double lockCap=trial%5==0?0:100,extraCap=trial%7==0?0:250;
            var previous=new MixedPassiveCouplingSolver.Workspace();
            var composed=new MixedPassiveCouplingSolver.Workspace();
            MixedPassiveCouplingSolver.solve(dt,a,v,coefficient,fluidCap,lockCap,true,0,1,extraCap,previous);
            MixedPassiveCouplingSolver.solveFluidWithDryChannels(dt,3,a,v,coefficient,fluidCap,
                    new double[]{lockCap,extraCap},composed);
            for(int r=0;r<3;r++)assertEquals(previous.nextSlip[r],composed.nextSlip[r],1e-7,"trial="+trial);
            // Dependent dry coordinates admit nonunique individual torques; compare rotor moments.
            for(int w=0;w<4;w++) {
                double expected=0,actual=0;
                for(int r=0;r<3;r++) { expected+=j[r][w]*previous.torque[r]; actual+=j[r][w]*composed.torque[r]; }
                assertEquals(expected,actual,1e-6,"trial="+trial+" rotor="+w);
            }
        }
    }
}

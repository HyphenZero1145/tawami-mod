// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class NonlinearDctPowertrainTest {
    @Test void actualHubStepsSatisfyWeightedNonlinearConstitutiveLawDuringHandoff() {
        for(double exponent:new double[]{.5,1.8,2.4}) {
            var rows=DualClutchPowertrainTest.rows(true,false);
            var center=rows.get(3); rows.set(3,new Device(center.type(),center.name(),center.inputName(),1,CenterPowertrainTest.parameters(3,1000,exponent,.3)));
            var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.05f);
            SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.requestShiftUp();
            CenterPowertrainTest.speed(v,0,12); CenterPowertrainTest.speed(v,1,8);
            CenterPowertrainTest.speed(v,2,-2); CenterPowertrainTest.speed(v,3,-4);
            v.powertrain.solve(.01f);
            double weighted=DualClutchPowertrainTest.weighted(v);
            double lambda=(CenterPowertrainTest.torque(v,2)-.7*weighted)*2;
            SplitPowertrainRuntimeTest.integrate(v);
            double slip=.5*(v.wheels.getAngularVelocity(0)+v.wheels.getAngularVelocity(1)
                    -v.wheels.getAngularVelocity(2)-v.wheels.getAngularVelocity(3));
            assertEquals(Math.copySign(Math.min(1000,3*Math.pow(Math.abs(slip),exponent)),slip),lambda,2e-4);
            assertTrue(v.powertrain.dualClutchEngagement(0,0)>0 && v.powertrain.dualClutchEngagement(0,1)>0);
        }
    }
    @Test void runtimeHandoffAndPowerViscosityCannotCreateMechanicalEnergy() {
        for(double exponent:new double[]{.5,1.8,2.4}) {
            var rows=DualClutchPowertrainTest.rows(true,false);
            var center=rows.get(3); rows.set(3,new Device(center.type(),center.name(),center.inputName(),1,CenterPowertrainTest.parameters(5,80,exponent,.3)));
            var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            v.powertrain.engineState(0).running=false; v.powertrain.engineState(0).angularVelocity=120;
            // Disable combustion explicitly: running is speed feedback, not a fuel-cut command.
            v.powertrain.setEngineTorqueFactor(0, 0);
            for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,w<2?10:-5);
            v.powertrain.requestShiftUp(); double previous=Double.POSITIVE_INFINITY;
            for(int i=0;i<500;i++) {
                if(i==10) v.powertrain.requestShiftUp();
                if(i==30) v.powertrain.requestShiftDown();
                v.powertrain.solve(.01f); SplitPowertrainRuntimeTest.integrate(v);
                double speed=v.powertrain.engineState(0).angularVelocity;
                double energy=.5*1.1*speed*speed+v.powertrain.dualClutchElasticEnergy(0);
                for(int w=0;w<4;w++) { speed=v.wheels.getAngularVelocity(w); energy+=.5*(w<2?4:8)*speed*speed; }
                assertTrue(energy<=previous+2e-4,"exponent="+exponent+" step="+i+" energy="+energy+" previous="+previous);
                previous=energy; SplitPowertrainRuntimeTest.clearForces(v);
            }
        }
    }
}

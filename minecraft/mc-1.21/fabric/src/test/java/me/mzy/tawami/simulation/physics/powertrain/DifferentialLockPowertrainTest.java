// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class DifferentialLockPowertrainTest {
    @Test void activeLockStartsReleasedAndExplicitCommandCouplesInNeutral() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("activeLockTorque",40),1,1,false);
        CenterPowertrainTest.speed(v,0,10); v.powertrain.solve(.01f);
        assertEquals(0,CenterPowertrainTest.torque(v,0));
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.setDifferentialLockRatio(0,.5); v.powertrain.solve(.01f);
        assertEquals(-20,CenterPowertrainTest.torque(v,0),1e-4); assertEquals(20,CenterPowertrainTest.torque(v,1),1e-4);
        assertEquals(20,v.powertrain.differentialLockCapacity(0));
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setDifferentialLockRatio(0,Double.NaN));
        v.powertrain.reset(); assertEquals(0,v.powertrain.differentialLockCapacity(0));
    }
    @Test void lockedDefaultEngagesAndLargeCapacitySticksWithUnequalHubInertias() {
        var v=LsdPowertrainRuntimeTest.rig("locked",Map.of("lockTorque",10000),1,1,true);
        CenterPowertrainTest.speed(v,0,10); v.powertrain.solve(.01f);
        SplitPowertrainRuntimeTest.integrate(v);
        assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-4);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        v.powertrain.setDifferentialLockRatio(0,0); v.powertrain.reset(); assertEquals(10000,v.powertrain.differentialLockCapacity(0));
    }
    @Test void missingCapacityUsesClearlyDefinedRatedCarrierMoment() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of(),1,1,false);
        v.powertrain.setDifferentialLockRatio(0,1); assertEquals(600,v.powertrain.differentialLockCapacity(0));
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("rated base-engine carrier moment"));
        var override=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("lockTorque",500,"activeLockTorque",200,"tawamiLockTorque",70),1,1,false);
        override.powertrain.setDifferentialLockRatio(0,1); assertEquals(70,override.powertrain.differentialLockCapacity(0));
    }
    @Test void singleAndDualClutchUseSameAxleLockCoordinateAndPairMounts() {
        for(boolean dct:new boolean[]{false,true}) {
            var v=LsdPowertrainRuntimeTest.rig("locked",Map.of("lockTorque",100),2,-1,true);
            if(dct) {
                var rows=new ArrayList<>(v.powertrain.inputDevices()); rows.remove(1);
                rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2),"clutchTorque",200)));
                v.powertrain.clear(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            }
            v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
            CenterPowertrainTest.speed(v,0,5); v.powertrain.solve(.05f);
            double sum=CenterPowertrainTest.torque(v,0)/2-CenterPowertrainTest.torque(v,1);
            assertEquals(6*v.powertrain.debugClutchTorque(),sum,1e-3);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void neutralCommandedLockDissipatesAcrossRealHubSteps() {
        var v=LsdPowertrainRuntimeTest.rig("activeLock",Map.of("activeLockTorque",40),1,1,false);
        CenterPowertrainTest.speed(v,0,12); CenterPowertrainTest.speed(v,1,-3);
        double previous=Double.POSITIVE_INFINITY;
        for(int i=0;i<500;i++) {
            v.powertrain.setDifferentialLockRatio(0,(i%4)/3.0); v.powertrain.solve(.01f); SplitPowertrainRuntimeTest.integrate(v);
            double a=v.wheels.getAngularVelocity(0),b=v.wheels.getAngularVelocity(1),energy=.5*4*a*a+.5*8*b*b;
            assertTrue(energy<=previous+1e-4); previous=energy; SplitPowertrainRuntimeTest.clearForces(v);
        }
    }
    @Test void centralLockUsesAxleAveragesWithSingleAndDualClutches() {
        for(boolean dct:new boolean[]{false,true}) {
            var rows=CenterPowertrainTest.devices(Map.of("diffType","activeLock","activeLockTorque",40),true,1,1);
            if(dct) { rows.remove(1); rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2),"clutchTorque",200))); }
            var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
            assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
            v.powertrain.setDifferentialLockRatio(0,1);
            CenterPowertrainTest.speed(v,0,10); CenterPowertrainTest.speed(v,1,6); v.powertrain.solve(.01f);
            assertTrue(CenterPowertrainTest.torque(v,2)>0);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void invalidCapacitiesAndUnknownModesReject() {
        for(var value:List.of(-1,Double.NaN,"$missing")) {
            var v=SplitPowertrainRuntimeTest.body();
            var rows=CenterPowertrainTest.devices(Map.of("diffType","locked","lockTorque",value),false,1,1);
            assertTrue(BaselinePowertrainCompiler.compile(rows,v.wheels).drives().isEmpty());
        }
    }
}

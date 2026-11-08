// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class OtherTransmissionPowertrainTest {
    static List<Device> rows(String coupling,String box,Map<String,Object> couplingParams,Map<String,Object> boxParams,boolean mounts) {
        var rows=CenterPowertrainTest.devices(Map.of("diffType","open"),mounts,1,1);
        rows.set(1,new Device(coupling,"clutch","engine",1,couplingParams));
        rows.set(2,new Device(box,"box","clutch",1,boxParams));
        return rows;
    }
    static SoftBodyVehicle rig(String coupling,String box,Map<String,Object> cp,Map<String,Object> bp,boolean mounts) {
        var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows(coupling,box,cp,bp,mounts)); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString()); return v;
    }
    static final Map<String,Object> DIRECTIONS=Map.of("gearRatios",List.of(-2,0,2,1));
    static final Map<String,Object> CENT=Map.of("engageRPMStart",1300,"engageRPMEnd",2000,"lockTorque",200,"additionalEngineInertia",.04);
    static final Map<String,Object> CVT=Map.of("minGearRatio",1,"maxGearRatio",3,"tawamiCvtAutomatic",false);
    static final Map<String,Object> FLUID=Map.of("converterDiameter",.30,"converterStiffness",10,"stallTorqueRatio",2,
            "couplingAVRatio",.9,"lockupClutchTorque",300,"additionalEngineInertia",.1);
    @Test void centrifugalReleasesAtIdleAndEngagesAboveAuthoredThreshold() {
        var v=rig("centrifugalClutch","cvtGearbox",CENT,CVT,false); v.powertrain.requestShiftUp();
        v.powertrain.solve(.01f); assertEquals(0,v.powertrain.debugClutchTorque());
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.engineState(0).angularVelocity=2500*Math.PI/30;
        v.powertrain.solve(.01f); assertTrue(v.powertrain.debugClutchTorque()>0);
        for(int w=0;w<4;w++) assertEquals(1.5*v.powertrain.debugClutchTorque(),CenterPowertrainTest.torque(v,w),1e-4);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.setControls(1,1); v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.debugClutchTorque());
    }
    @Test void cvtDirectionAndExplicitRatioUseFullSpeedTorqueAndInertiaMapping() {
        var cvt=new HashMap<>(CVT); cvt.put("gearRatios",List.of(-1,0,1));
        var v=rig("frictionClutch","cvtGearbox",Map.of("clutchTorque",200),cvt,true);
        v.powertrain.requestShiftUp(); v.powertrain.setCvtRatio(0,2);
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        assertEquals(2,v.powertrain.debugActiveRatio());
        assertEquals(-2*v.powertrain.debugClutchTorque(),LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.requestShiftDown(); v.powertrain.requestShiftDown();
        v.powertrain.solve(.01f); assertEquals(-2,v.powertrain.debugActiveRatio());
        v.powertrain.reset(); assertEquals(0,v.powertrain.debugActiveRatio());
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setCvtRatio(0,4));
    }
    @Test void autonomousCvtMovesContinuouslyWithinAuthoredBounds() {
        var cvt=new HashMap<>(CVT); cvt.remove("tawamiCvtAutomatic");
        var v=rig("centrifugalClutch","cvtGearbox",CENT,cvt,false); v.powertrain.requestShiftUp();
        for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,100);
        v.powertrain.solve(.1f); assertEquals(2.8,v.powertrain.debugActiveRatio(),1e-5);
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setCvtRatio(0,2));
    }
    @Test void converterKeepsPumpTurbineAndHousingMomentsDistinct() {
        var v=rig("torqueConverter","automaticGearbox",FLUID,DIRECTIONS,true);
        v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
        v.powertrain.solve(.01f);
        assertTrue(v.powertrain.converterTurbineTorque(0)>v.powertrain.debugClutchTorque());
        assertEquals(v.powertrain.debugClutchTorque()-v.powertrain.converterTurbineTorque(0),v.powertrain.converterHousingTorque(0),1e-4);
        assertEquals(-2*v.powertrain.converterTurbineTorque(0),LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.requestShiftDown(); v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.debugClutchTorque()); assertEquals(0,v.powertrain.converterTurbineTorque(0));
    }
    @Test void converterLockupIsJointAndResetsToOff() {
        var fluid=new HashMap<>(FLUID); fluid.put("converterStiffness",0);
        var v=rig("torqueConverter","automaticGearbox",fluid,DIRECTIONS,false); v.powertrain.requestShiftUp();
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.setConverterLockup(0,1); v.powertrain.solve(.01f);
        assertTrue(v.powertrain.debugClutchTorque()>0);
        assertEquals(v.powertrain.debugClutchTorque(),v.powertrain.converterTurbineTorque(0),1e-4);
        v.powertrain.reset(); v.powertrain.requestShiftUp(); v.powertrain.solve(.01f); assertEquals(0,v.powertrain.debugClutchTorque());
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setConverterLockup(0,Double.NaN));
    }
    @Test void converterCvtCombinationAndAdditionalCouplingCompile() {
        var v=rig("torqueConverter","cvtGearbox",FLUID,CVT,false); v.powertrain.requestShiftUp(); v.powertrain.setCvtRatio(0,2);
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        for(int w=0;w<4;w++) assertEquals(v.powertrain.converterTurbineTorque(0),CenterPowertrainTest.torque(v,w),1e-4);
        var rows=rows("torqueConverter","automaticGearbox",FLUID,DIRECTIONS,false); var center=rows.get(4);
        rows.set(4,new Device(center.type(),center.name(),center.inputName(),1,CenterPowertrainTest.parameters(10,50,1,.5)));
        var build=BaselinePowertrainCompiler.compile(rows,v.wheels); assertEquals(1,build.drives().size(),build.diagnostics().toString());
    }
    @Test void malformedCoreParametersCannotDisappearIntoFallbacks() {
        for(var pair:List.of(Map.entry("torqueConverter",Map.<String,Object>of("converterDiameter",0)),
                Map.entry("centrifugalClutch",Map.<String,Object>of("engageRPMStart",2000,"engageRPMEnd",1300)))) {
            var rows=rows(pair.getKey(),"automaticGearbox",pair.getValue(),DIRECTIONS,false);
            assertTrue(BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
        }
        var bad=new HashMap<>(CVT); bad.put("minGearRatio",4);
        assertTrue(BaselinePowertrainCompiler.compile(rows("centrifugalClutch","cvtGearbox",CENT,bad,false),SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
    }
}

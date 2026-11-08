// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class CouplingCapacityDefaultsTest {
    private static SoftBodyVehicle rig(boolean fluid,Double authored,int boost) {
        var cp=new LinkedHashMap<String,Object>();
        if(!fluid){cp.put("engageRPMStart",1300);cp.put("engageRPMEnd",2000);}
        if(authored!=null)cp.put(fluid?"lockupClutchTorque":"lockTorque",authored);
        var rows=OtherTransmissionPowertrainTest.rows(fluid?"torqueConverter":"centrifugalClutch",
                "automaticGearbox",cp,OtherTransmissionPowertrainTest.DIRECTIONS,false);
        var root=new LinkedHashMap<String,Object>();var table=new ArrayList<Object>();
        table.add(List.of("type","name","inputName","inputIndex"));
        for(var d:rows){var p=new LinkedHashMap<>(d.parameters());
            if(d.name().equals("engine")){
                p.putAll(Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",200,"friction",5,"dynamicFriction",.01));
                if(boost>0)p.put(boost==1?"turbocharger":"supercharger",boost==1?"turbo":"sc");
            }
            table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex()));root.put(d.name(),p);
        }
        root.put("powertrain",table);
        root.put("turbo",Map.of("inertia",1.1,"frictionCoef",15.5,"backPressureCoef",2e-6,"maxExhaustPower",5000,
                "wastegateStart",10.3,"wastegateLimit",11.3,"pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(250000,45)),
                "engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(6000,1,1))));
        root.put("sc",Map.of("type","roots","gearRatio",2,"pressurePSIPer1kRPM",5.2,"pressureRatePSI",250,
                "clutchEngageRPM",0,"crankLossPer1kRPM",.04,"maxRPM",16000,
                "boostController",List.of(List.of("throttle","boost"),List.of(0,.2),List.of(100,1))));
        var v=SplitPowertrainRuntimeTest.body();me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(root),Map.of());v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());return v;
    }
    private static void step(SoftBodyVehicle v,boolean fluid){
        v.powertrain.selectGear(0,2);v.powertrain.setControls(.7f,0);
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;
        if(fluid)v.powertrain.setConverterLockup(0,1);
        SplitPowertrainRuntimeTest.clearForces(v);v.powertrain.solve(.0005f);
    }
    @Test void missingAndAuthoredCapacitiesForNAAndBothInductions(){
        for(boolean fluid:new boolean[]{false,true})for(int boost=0;boost<=2;boost++){
            var missing=rig(fluid,null,boost);step(missing,fluid);
            double expected=boost==0?300:boost==1?ProjectTurboClutchCapacity.derive(200,45,11.3):scCapacity();
            assertEquals(expected,missing.powertrain.debugClutchNominalCapacity(),expected*1e-7);
            assertTrue(missing.powertrain.debugClutchTorque()>0);
            if(fluid){
                var p=missing.powertrain.hydraulicParameters(0);
                assertEquals(HydrodynamicCouplingSolver.Parameters.projectDefaults().coefficient(),p.coefficient());
                assertEquals(Double.POSITIVE_INFINITY,p.fluidTorqueCapacity());
                assertEquals(expected,p.lockupTorqueCapacity(),expected*1e-9);
                assertTrue(missing.powertrain.converterLockupTorque(0)>0);
                assertTrue(Math.abs(missing.powertrain.converterLockupTorque(0))<=expected*1.000001);
            }else assertTrue(Math.abs(missing.powertrain.debugClutchTorque())<=expected*1.000001);
            var authored=rig(fluid,120.,boost);step(authored,fluid);
            assertEquals(120,authored.powertrain.debugClutchNominalCapacity());
            assertTrue(authored.powertrain.debugClutchCapacitySource().endsWith("authored"));
            missing.powertrain.reset();assertEquals(300,missing.powertrain.debugClutchNominalCapacity());
            if(fluid)assertEquals(0,missing.powertrain.debugClutchEngagement());
            step(missing,fluid);assertEquals(expected,missing.powertrain.debugClutchNominalCapacity(),expected*1e-7);
        }
    }
    private static double scCapacity(){
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200});
        var d=new ProjectSuperchargerPreparedDriver(new NaturallyAspiratedEngineSolver.State(),p,
                new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,16000.,.04,new double[]{0,100},new double[]{.2,1}));
        return 300*d.maximumCombustionGain();
    }
    @Test void explicitZeroLockupAndDisabledCompanionRemainSafe(){
        var zero=rig(true,0.,1);step(zero,true);assertEquals(0,zero.powertrain.hydraulicParameters(0).lockupTorqueCapacity());
        var v=rig(true,null,1);step(v,true);v.powertrain.solve(.001f);assertFalse(v.powertrain.turboObservationActive(0));
        step(v,true);assertEquals(300,v.powertrain.hydraulicParameters(0).lockupTorqueCapacity());
        v.powertrain.clear();assertEquals(0,v.powertrain.driveCount());
    }
    @Test void authoredFluidGeometryAndBoundAreUntouched(){
        var cp=Map.<String,Object>of("converterDiameter",.322,"converterStiffness",12,
                "stallTorqueRatio",2.1,"couplingAVRatio",.86,"converterTorque",77,"lockupClutchTorque",0);
        var v=OtherTransmissionPowertrainTest.rig("torqueConverter","automaticGearbox",cp,
                OtherTransmissionPowertrainTest.DIRECTIONS,false);
        assertEquals(HydrodynamicCouplingSolver.Parameters.calibrated(.322,12,2.1,.86,77,0),v.powertrain.hydraulicParameters(0));
    }
}

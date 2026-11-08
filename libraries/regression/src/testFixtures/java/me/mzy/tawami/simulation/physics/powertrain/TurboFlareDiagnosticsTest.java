// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class TurboFlareDiagnosticsTest {
    private static final float DT=.0005f;
    static SoftBodyVehicle rig(boolean authored){return rig(authored?600:null);}
    static SoftBodyVehicle rig(Integer capacity){return rig(capacity,false);}
    static SoftBodyVehicle rig(Integer capacity,boolean manual){
        var v=SplitPowertrainRuntimeTest.body();var root=new LinkedHashMap<String,Object>();
        root.put("powertrain",List.of(List.of("type","name","inputName","inputIndex"),List.of("combustionEngine","engine","dummy",0),List.of("dctGearbox","box","engine",1),List.of("differential","diff","box",1),List.of("shaft","left","diff",1),List.of("shaft","right","diff",2)));
        if(manual){
            root.put("powertrain",List.of(List.of("type","name","inputName","inputIndex"),List.of("combustionEngine","engine","dummy",0),List.of("frictionClutch","clutch","engine",1),List.of("manualGearbox","box","clutch",1),List.of("differential","diff","box",1),List.of("shaft","left","diff",1),List.of("shaft","right","diff",2)));
            root.put("clutch",capacity==null?Map.of():Map.of("clutchTorque",capacity));
        }
        root.put("engine",Map.of("inertia",.3,"idleRPM",800,"maxRPM",6000,"friction",5,"dynamicFriction",.01,"torque",200,"turbocharger","turbo"));
        var box=new LinkedHashMap<String,Object>();box.put("gearRatios",List.of(-2,0,3,2,1.5,1.2,1,.9));box.put("clutchStiffness",10000);if(capacity!=null)box.put("clutchTorque",capacity);root.put("box",box);
        root.put("diff",Map.of("diffType","open","gearRatio",3));root.put("left",Map.of("wheelName","W0"));root.put("right",Map.of("wheelName","W1"));
        root.put("turbo",Map.of("inertia",1.1,"frictionCoef",15.5,"backPressureCoef",2e-6,"maxExhaustPower",5000,"wastegateStart",10.3,"wastegateLimit",11.3,
                "pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(250000,45)),"engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(6000,1,1))));
        me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(root),Map.of());v.powertrain.finalizeSetup();assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;
        v.electrics.set(me.mzy.tawami.simulation.physics.electrics.ElectricSignals.THROTTLE_INPUT,1);v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,false);return v;
    }
    static void step(SoftBodyVehicle v){SplitPowertrainRuntimeTest.clearForces(v);v.powertrain.solve(DT,v.electrics.snapshot());LsdPowertrainRuntimeTest.integrate(v,DT);}
    @Test void automaticCapacityClosesPlainTwoChannelSixthGearFlare(){
        var missing=rig(false);var old=rig(200);var authored=rig(true);double oldAtOriginalWindow=Double.NaN;
        for(var v:List.of(missing,old,authored)){
            v.powertrain.selectGear(0,1);for(int i=0;i<1000;i++)step(v);
            v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;
            LsdPowertrainRuntimeTest.speed(v,0,3000*Math.PI/30/2.7);LsdPowertrainRuntimeTest.speed(v,1,3000*Math.PI/30/2.7);
            v.powertrain.selectGear(0,7);v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,true);
            for(int i=0;i<3000;i++){
                double omega0=v.wheels.getAngularVelocity(0),omega1=v.wheels.getAngularVelocity(1);
                step(v);double target=2.7*.5*(omega0+omega1)*30/Math.PI;
                assertEquals(target,v.powertrain.debugTargetInputRPM(),.02);
                assertEquals(v.powertrain.engineState(0).angularVelocity*30/Math.PI-target,v.powertrain.debugSelectedSlipRPM(),.02);
                if(v==old&&i==999)oldAtOriginalWindow=v.powertrain.debugSelectedSlipRPM();
            }
        }
        assertEquals("boost reserve default",missing.powertrain.debugClutchCapacitySource());
        assertEquals(ProjectTurboClutchCapacity.derive(200,45,11.3),missing.powertrain.debugClutchNominalCapacity(),.001);
        assertEquals("authored",old.powertrain.debugClutchCapacitySource());assertEquals(200,old.powertrain.debugClutchNominalCapacity());
        assertEquals("authored",authored.powertrain.debugClutchCapacitySource());assertEquals(600,authored.powertrain.debugClutchNominalCapacity());
        System.out.printf(Locale.ROOT,"capacity sixth auto=%.6f autoSlip=%.6f old200Slip=%.6f explicit600Slip=%.6f targetRPM=%.6f engineRPM=%.6f%n",missing.powertrain.debugClutchNominalCapacity(),missing.powertrain.debugSelectedSlipRPM(),old.powertrain.debugSelectedSlipRPM(),authored.powertrain.debugSelectedSlipRPM(),missing.powertrain.debugTargetInputRPM(),missing.powertrain.debugEngineRPM());
        System.out.printf(Locale.ROOT,"capacity old200 original0.5s slipRPM=%.6f%n",oldAtOriginalWindow);
        assertTrue(Math.abs(missing.powertrain.debugSelectedSlipRPM())<100);assertTrue(oldAtOriginalWindow>=500,"retain original T2750.5s flare witness; extended free wheels later approach limiter");assertTrue(old.powertrain.debugSelectedSlipRPM()-missing.powertrain.debugSelectedSlipRPM()>=300);
    }
    @Test void nominalTreadAndCOMReadoutsDistinguishKnownRollingAndSpin(){
        var v=rig(false);v.powertrain.selectGear(0,1);
        for(int w=0;w<4;w++)LsdPowertrainRuntimeTest.speed(v,w,5);
        v.sampleMotion(.05);v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals(0,v.bodySpeedMps,1e-6);assertEquals(10,v.powertrain.debugMaxTreadSpeedMps(),1e-5);assertTrue(Float.isNaN(v.powertrain.debugTargetInputRPM()));
        for(int i=0;i<v.nodes.count;i++)v.nodes.velX[i]+=10;
        v.sampleMotion(.05);v.powertrain.solve(DT,v.electrics.snapshot());assertEquals(10,v.bodySpeedMps,1e-5);assertEquals(10,v.powertrain.debugMaxTreadSpeedMps(),1e-5);
        v.resetMotionSample();assertEquals(0,v.bodySpeedMps);v.powertrain.clear();assertTrue(Float.isNaN(v.powertrain.debugClutchNominalCapacity()));
    }
}

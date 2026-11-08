// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;

/** Weighted central Coulomb LSD on the shared local-slip solve. */
class CentralLsdPowertrainTest {
    private static final double SHARE=.65, DT=.01;
    private static Map<String,Object> lsd(double preload,double drive,double coast) {
        return Map.of("diffType","lsd","lsdPreload",preload,"lsdLockCoef",drive,"lsdRevLockCoef",coast);
    }
    static List<Device> devices(Map<String,Object> center,Map<String,Object> axle,boolean mounts,boolean dct) {
        var rows=new ArrayList<>(CenterPowertrainTest.devices(center,mounts,2,-1));
        for(int i=0;i<rows.size();i++) {
            Device d=rows.get(i);
            if(d.name().equals("axle0")||d.name().equals("axle1")) {
                var merged=new java.util.LinkedHashMap<String,Object>(d.parameters()); merged.putAll(axle);
                rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),merged));
            }
        }
        if(dct) {
            rows.remove(1);
            rows.set(1,new Device("dctGearbox","box","engine",1,
                    Map.of("gearRatios",List.of(-2,0,2,1),"clutchTorque",200,"clutchStiffness",10000,"clutchDampingRatio",1)));
        }
        return rows;
    }
    static SoftBodyVehicle rig(List<Device> rows,double[] speeds) {
        var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        for(int i=0;i<4;i++)SplitPowertrainRuntimeTest.speed(v,i,speeds[i]);
        return v;
    }
    private static double hubTorque(SoftBodyVehicle v,int w) { return SplitPowertrainRuntimeTest.torque(v,w); }
    private static double energy(SoftBodyVehicle v) {
        double e=0; for(int i=0;i<4;i++){double x=v.wheels.getAngularVelocity(i);e+=.5*v.wheels.getDriveRotationalInertia(i)*x*x;}return e;
    }
    private static double mechanicalEnergy(SoftBodyVehicle v) {
        double crank=v.powertrain.engineState(0).angularVelocity;
        return energy(v)+.5*crank*crank+v.powertrain.dualClutchElasticEnergy(0); // fixture crank inertia = 1
    }
    private static double carrierReference(SoftBodyVehicle v,Drive d) {
        double t=0; double rc=d.center().carrierRatio();
        for(WheelLink w:d.wheels()) t+=hubTorque(v,w.wheelIndex())/(w.ratio()/rc);
        return t;
    }
    private static double carrierSpeed(SoftBodyVehicle v,Drive d) {
        double speed=0; for(WheelLink w:d.wheels())speed+=w.ratio()*w.share()*v.wheels.getAngularVelocity(w.wheelIndex());
        return speed/d.center().carrierRatio();
    }
    private static double centralLambda(SoftBodyVehicle v,Drive d) {
        double left=0,rc=d.center().carrierRatio();
        for(int i=d.center().firstLeft();i<d.center().firstRight();i++) {
            WheelLink w=d.wheels().get(i); left+=hubTorque(v,w.wheelIndex())/(w.ratio()/rc);
        }
        double main=v.powertrain.debugActiveRatio()*v.powertrain.debugClutchTorque()*rc*d.center().leftShare();
        return main-left;
    }
    private static double axleLambda(SoftBodyVehicle v,Drive d,LsdLink axle,double central) {
        WheelLink l=d.wheels().get(axle.leftLink());
        double branchWeight=l.wheelIndex()<2?d.center().leftShare():1-d.center().leftShare();
        boolean leftBranch=l.wheelIndex()<2;
        double centerMap=LocalDifferentialMap.branch(l.ratio(),l.share(),d.center().carrierRatio(),branchWeight,leftBranch);
        double main=v.powertrain.debugActiveRatio()*v.powertrain.debugClutchTorque()*l.ratio()*l.share();
        return (main-centerMap*central-hubTorque(v,l.wheelIndex()))/axle.leftRatio();
    }
    private static double axleCapacityFromRelease(SoftBodyVehicle released,Drive d,LsdLink axle,double preload,double drive,double coast) {
        WheelLink l=d.wheels().get(axle.leftLink()),r=d.wheels().get(axle.rightLink());
        double lt=hubTorque(released,l.wheelIndex())/axle.leftRatio();
        double rt=hubTorque(released,r.wheelIndex())/axle.rightRatio();
        double speed=.5*(axle.leftRatio()*released.wheels.getAngularVelocity(l.wheelIndex())
                +axle.rightRatio()*released.wheels.getAngularVelocity(r.wheelIndex()));
        return LsdCouplingSolver.capacity(preload,drive,coast,lt+rt,speed);
    }

    @Test void zeroCapacityIsWeightedOpenDifferentialLimit() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(0,0,0)); center.put("diffTorqueSplit",SHARE);
        var rows=devices(center,Map.of("diffType","open"),false,false);
        var v=rig(rows,new double[]{0,0,0,0});
        v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve((float)DT);
        var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels); var d=build.drives().getFirst();
        double input=v.powertrain.debugActiveRatio()*v.powertrain.debugClutchTorque();
        for(WheelLink w:d.wheels()) assertEquals(input*w.ratio()*w.share(),hubTorque(v,w.wheelIndex()),2e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),2e-2);
    }

    @Test void preloadOnlyCentralLsdSaturatesInTheWeightedCarrierCoordinate() {
        for(double weight:new double[]{.3,.65}) {
            var center=new java.util.LinkedHashMap<String,Object>(lsd(20,0,0)); center.put("diffTorqueSplit",weight);
            var rows=devices(center,Map.of("diffType","open"),false,false);
            var v=rig(rows,new double[]{120,-80,-10,10});
            double before=energy(v); v.powertrain.solve((float)DT);
            var d=BaselinePowertrainCompiler.compile(rows,v.wheels).drives().getFirst();
            assertEquals(20,centralLambda(v,d),2e-3,"large positive local slip reaches the preload-only bound");
            // Local output ratios 2/-1 produce slip coefficients [1,1,.5,.5], independent of share.
            assertArrayEquals(new double[]{-20,-20,-10,-10},
                    new double[]{hubTorque(v,0),hubTorque(v,1),hubTorque(v,2),hubTorque(v,3)},2e-3);
            SplitPowertrainRuntimeTest.integrate(v);
            assertTrue(energy(v)<before,"neutral central LSD must dissipate hub energy");
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),2e-2);
        }
    }

    @Test void centralAndBothAxleLsdsUseOneReleasedCapacityPreview() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(3,.4,.1)); center.put("diffTorqueSplit",SHARE);
        var axle=lsd(2,.2,.05);
        var releaseCenter=new java.util.LinkedHashMap<String,Object>(lsd(0,0,0)); releaseCenter.put("diffTorqueSplit",SHARE);
        var releaseRows=devices(releaseCenter,lsd(0,0,0),false,false);
        var released=rig(releaseRows,new double[]{120,-80,-50,10});
        released.powertrain.setEngineTorqueFactor(0,0);
        released.powertrain.requestShiftUp(); released.powertrain.engineState(0).angularVelocity=200;
        released.powertrain.solve((float)DT);
        var releasedDrive=BaselinePowertrainCompiler.compile(releaseRows,released.wheels).drives().getFirst();
        double releasedCarrierTorque=carrierReference(released,releasedDrive);
        assertTrue(releasedCarrierTorque*carrierSpeed(released,releasedDrive)>0,"nonzero drive-side preview");
        double expectedCenterCapacity=3+.4*Math.abs(releasedCarrierTorque);
        double[] expectedAxleCapacity=new double[2];
        for(int i=0;i<2;i++) expectedAxleCapacity[i]=axleCapacityFromRelease(released,releasedDrive,releasedDrive.axles().get(i),2,.2,.05);

        var actual=rig(devices(center,axle,false,false),new double[]{120,-80,-50,10});
        actual.powertrain.setEngineTorqueFactor(0,0);
        actual.powertrain.requestShiftUp(); actual.powertrain.engineState(0).angularVelocity=200;
        double before=mechanicalEnergy(actual); actual.powertrain.solve((float)DT);
        var actualDrive=BaselinePowertrainCompiler.compile(devices(center,axle,false,false),actual.wheels).drives().getFirst();
        double centerTorque=centralLambda(actual,actualDrive);
        assertEquals(expectedCenterCapacity,Math.abs(centerTorque),2e-2,
                "large local slip should reach the central capacity from the all-LSD-released preview");
        for(int i=0;i<2;i++) assertEquals(expectedAxleCapacity[i],Math.abs(axleLambda(actual,actualDrive,actualDrive.axles().get(i),centerTorque)),3e-2,
                "each axle LSD capacity must use the same released preview");
        SplitPowertrainRuntimeTest.integrate(actual);
        assertTrue(mechanicalEnergy(actual)<=before+1e-3,"passive coupled LSD network generated mechanical energy");
        assertEquals(0,LsdPowertrainRuntimeTest.moment(actual,0,actual.nodes.count-1),3e-2);
    }

    @Test void forwardAndReverseDriveAndCoastUseSignedCarrierPower() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(1,.05,.35)); center.put("diffTorqueSplit",SHARE);
        var rows=devices(center,Map.of("diffType","open"),false,false);
        var releasedCenter=new java.util.LinkedHashMap<String,Object>(lsd(0,0,0)); releasedCenter.put("diffTorqueSplit",SHARE);
        var releaseRows=devices(releasedCenter,Map.of("diffType","open"),false,false);
        for(boolean reverse:new boolean[]{false,true})for(boolean coast:new boolean[]{false,true}) {
            double[] speed={120,-80,-50,10};
            if(reverse)for(int i=0;i<speed.length;i++)speed[i]=-speed[i];
            var actual=rig(rows,speed); var released=rig(releaseRows,speed);
            for(var v:List.of(actual,released)) {
                v.powertrain.setEngineTorqueFactor(0,0);
                if(reverse)v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
                v.powertrain.engineState(0).angularVelocity=coast?0:200;
            }
            double before=mechanicalEnergy(actual);
            released.powertrain.solve((float)DT); actual.powertrain.solve((float)DT);
            var d=BaselinePowertrainCompiler.compile(rows,actual.wheels).drives().getFirst();
            double torque=carrierReference(released,d), localSpeed=carrierSpeed(released,d);
            String label="reverse="+reverse+" coast="+coast;
            assertTrue(Math.abs(torque)>1,label+" requires a loaded preview");
            assertEquals(reverse?-1.0:1.0,Math.signum(localSpeed),label);
            assertEquals(coast,torque*localSpeed<0,label);
            assertEquals(1+(coast?.35:.05)*Math.abs(torque),Math.abs(centralLambda(actual,d)),3e-2,label);
            SplitPowertrainRuntimeTest.integrate(actual);
            assertTrue(mechanicalEnergy(actual)<=before+1e-3,label+" generated mechanical energy");
            assertEquals(0,LsdPowertrainRuntimeTest.moment(actual,0,actual.nodes.count-1),3e-2,label);
        }
    }

    @Test void negativeRatiosDctMountReactionsAndDeviceOrderRemainConsistent() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(2,.2,.1)); center.put("diffTorqueSplit",SHARE);
        var rows=devices(center,lsd(0,0,0),true,true);
        var reordered=new ArrayList<>(rows); Collections.shuffle(reordered,new Random(4129));
        var a=rig(rows,new double[]{0,0,20,20}); var b=rig(reordered,new double[]{0,0,20,20});
        a.powertrain.requestShiftUp(); b.powertrain.requestShiftUp();
        a.powertrain.engineState(0).angularVelocity=100; b.powertrain.engineState(0).angularVelocity=100;
        a.powertrain.solve((float)DT); b.powertrain.solve((float)DT);
        for(int i=0;i<4;i++) assertEquals(hubTorque(a,i),hubTorque(b,i),1e-4);
        for(int i=52;i<61;i++) {
            assertEquals(a.nodes.forceX[i],b.nodes.forceX[i],1e-4);
            assertEquals(a.nodes.forceY[i],b.nodes.forceY[i],1e-4);
            assertEquals(a.nodes.forceZ[i],b.nodes.forceZ[i],1e-4);
        }
        double trunk=a.powertrain.dualClutchRatio(0,0)*a.powertrain.dualClutchTorque(0,0)
                +a.powertrain.dualClutchRatio(0,1)*a.powertrain.dualClutchTorque(0,1);
        assertEquals(-trunk,LsdPowertrainRuntimeTest.moment(a,52,54),2e-2);
        for(int branch=0;branch<2;branch++) {
            double output=(hubTorque(a,branch*2)+hubTorque(a,branch*2+1))/(branch==0?6:-5);
            double returned=trunk*(branch==0?SHARE:1-SHARE);
            assertEquals(-output+returned,LsdPowertrainRuntimeTest.moment(a,55+branch*3,57+branch*3),3e-2);
        }
        assertEquals(0,LsdPowertrainRuntimeTest.moment(a,0,a.nodes.count-1),3e-2);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(b,0,b.nodes.count-1),3e-2);
    }

    @Test void sequentialGearboxAndCentralLsdTransmitFiniteForwardTorque() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(5,.15,.08)); center.put("diffTorqueSplit",SHARE);
        var rows=devices(center,Map.of("diffType","open"),true,false);
        for(int i=0;i<rows.size();i++) if("manualGearbox".equals(rows.get(i).type())) {
            Device d=rows.get(i); rows.set(i,new Device("sequentialGearbox",d.name(),d.inputName(),d.inputIndex(),d.parameters()));
        }
        var v=rig(rows,new double[]{0,0,0,0}); v.powertrain.requestShiftUp();
        v.powertrain.engineState(0).angularVelocity=200; v.powertrain.solve((float)DT);
        assertTrue(v.powertrain.transmittedTorque(0)>0);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),3e-2);
    }

    @Test void dctBothChannelsBackdriveThroughCentralAndLeafLsdsDuringHandoff() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(2,.2,.1)); center.put("diffTorqueSplit",SHARE);
        var v=rig(devices(center,lsd(5,.2,.1),false,true),new double[]{20,20,-40,-40});
        v.powertrain.setEngineTorqueFactor(0,0); v.powertrain.engineState(0).angularVelocity=0;
        for(double engagement:new double[]{.8,.6,.4,.2}) {
            v.powertrain.setDualClutchChannel(0,0,2,engagement);
            v.powertrain.setDualClutchChannel(0,1,3,1-engagement);
            v.powertrain.solve((float)DT);
            assertTrue(v.powertrain.dualClutchTorque(0,0)+v.powertrain.dualClutchTorque(0,1)<0,
                    "rolling hubs must supply the crank through both handoff channels");
            assertTrue(v.powertrain.engineState(0).angularVelocity>0);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),3e-2);
            SplitPowertrainRuntimeTest.integrate(v); SplitPowertrainRuntimeTest.clearForces(v);
        }
    }

    @Test void centralLsdIsNotSilentlyRoutedIntoTheUnextendedHydraulicSolver() {
        var rows=devices(lsd(5,.2,.1),Map.of("diffType","open"),false,false);
        Device clutch=rows.get(1);
        rows.set(1,new Device("torqueConverter",clutch.name(),clutch.inputName(),clutch.inputIndex(),Map.of()));
        var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(s->s.contains("central LSD is not integrated into the hydraulic solve")));
    }

    @Test void unmodeledViscousAndLockFieldsDoNotTurnCentralLsdIntoAnotherConstitutiveLaw() {
        var baseline=new java.util.LinkedHashMap<String,Object>(lsd(10,.2,.1)); baseline.put("diffTorqueSplit",SHARE);
        var decorated=new java.util.LinkedHashMap<String,Object>(baseline);
        decorated.put("splitType","viscous"); decorated.put("viscousCoef",1000); decorated.put("viscousTorque",500);
        decorated.put("viscousExponent",2); decorated.put("activeLockTorque",400);
        var a=rig(devices(baseline,Map.of("diffType","open"),false,false),new double[]{40,-20,-10,5});
        var b=rig(devices(decorated,Map.of("diffType","open"),false,false),new double[]{40,-20,-10,5});
        a.powertrain.solve((float)DT); b.powertrain.solve((float)DT);
        for(int i=0;i<4;i++) assertEquals(hubTorque(a,i),hubTorque(b,i),1e-5);
        var build=BaselinePowertrainCompiler.compile(devices(decorated,Map.of("diffType","open"),false,false),b.wheels);
        assertTrue(build.diagnostics().stream().anyMatch(d->d.contains("activeLockTorque")),build.diagnostics().toString());
        assertEquals(0,b.powertrain.differentialLockCount(0));
    }

    @Test void invalidHubDoesNotCommitAndRecoveryMatchesAnUninterruptedCentralLsd() {
        var center=new java.util.LinkedHashMap<String,Object>(lsd(10,.2,.1)); center.put("diffTorqueSplit",SHARE);
        var rows=devices(center,lsd(5,.2,.1),false,false);
        var v=rig(rows,new double[]{120,-80,-50,10});
        var reference=rig(rows,new double[]{120,-80,-50,10});
        for(var body:List.of(v,reference)) {
            body.powertrain.requestShiftUp(); body.powertrain.engineState(0).angularVelocity=200;
            body.powertrain.setEngineTorqueFactor(0,0); body.powertrain.solve((float)DT);
            SplitPowertrainRuntimeTest.clearForces(body);
        }
        double engine=v.powertrain.engineState(0).angularVelocity, memory=v.powertrain.dualClutchElasticEnergy(0);
        assertTrue(memory>0,"failure must preserve nonzero committed memory");
        for(int node=31;node<=34;node++)v.nodes.mass[node]=0;
        v.powertrain.solve((float)DT);
        assertEquals(engine,v.powertrain.engineState(0).angularVelocity,0);
        assertEquals(memory,v.powertrain.dualClutchElasticEnergy(0),0);
        assertEquals(0,v.powertrain.debugClutchTorque(),0);
        for(int i=0;i<v.nodes.count;i++) {
            assertEquals(0,v.nodes.forceX[i],0); assertEquals(0,v.nodes.forceY[i],0); assertEquals(0,v.nodes.forceZ[i],0);
        }
        for(int node=31;node<=34;node++)v.nodes.mass[node]=2;
        v.powertrain.solve((float)DT); reference.powertrain.solve((float)DT);
        assertEquals(reference.powertrain.engineState(0).angularVelocity,v.powertrain.engineState(0).angularVelocity,1e-5);
        assertEquals(reference.powertrain.dualClutchElasticEnergy(0),v.powertrain.dualClutchElasticEnergy(0),1e-5);
        for(int wheel=0;wheel<4;wheel++)assertEquals(hubTorque(reference,wheel),hubTorque(v,wheel),1e-4);
    }
}

// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class DualClutchPowertrainTest {
    static List<Device> rows(boolean center,boolean mounts) {
        var rows=CenterPowertrainTest.devices(CenterPowertrainTest.parameters(center?10:0,100,1,.5),mounts,1,1);
        rows.remove(1);
        rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2,1),
                "clutchTorque",200,"clutchStiffness",10000,"additionalEngineInertia",.1)));
        return rows;
    }
    static SoftBodyVehicle rig(boolean center,boolean mounts) {
        var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows(center,mounts)); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString()); return v;
    }
    static double weighted(SoftBodyVehicle v) {
        return v.powertrain.dualClutchTorque(0,0)*v.powertrain.dualClutchRatio(0,0)
                +v.powertrain.dualClutchTorque(0,1)*v.powertrain.dualClutchRatio(0,1);
    }
    @Test void twoChannelsMapOnceAndHandoffRetainsSharedCrankResponse() {
        var v=rig(false,false); v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
        v.powertrain.solve(.05f); assertEquals(1,v.powertrain.dualClutchEngagement(0,0));
        for(int w=0;w<4;w++) assertEquals(.5*weighted(v),CenterPowertrainTest.torque(v,w),1e-4);
        SplitPowertrainRuntimeTest.clearForces(v);
        v.powertrain.requestShiftUp(); v.powertrain.solve(.01f);
        assertTrue(v.powertrain.dualClutchEngagement(0,0)>0); assertTrue(v.powertrain.dualClutchEngagement(0,1)>0);
        for(int w=0;w<4;w++) assertEquals(.5*weighted(v),CenterPowertrainTest.torque(v,w),1e-4);
        assertEquals(v.powertrain.dualClutchTorque(0,0)+v.powertrain.dualClutchTorque(0,1),v.powertrain.debugClutchTorque(),1e-4);
    }
    @Test void centerSharesOneThreeChannelSolveAndMountPairBalances() {
        var v=rig(true,true); v.powertrain.requestShiftUp();
        CenterPowertrainTest.speed(v,0,12); CenterPowertrainTest.speed(v,1,8);
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.05f);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.requestShiftUp();
        v.powertrain.solve(.01f);
        assertEquals(-weighted(v),LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        assertTrue(v.powertrain.dualClutchEngagement(0,0)>0 && v.powertrain.dualClutchEngagement(0,1)>0);
    }
    @Test void neutralStillCouplesAxlesAndResetReleasesBothChannels() {
        var v=rig(true,false); CenterPowertrainTest.speed(v,0,10); CenterPowertrainTest.speed(v,1,10);
        v.powertrain.solve(.01f); assertTrue(CenterPowertrainTest.torque(v,2)>0);
        assertEquals(0,v.powertrain.debugClutchTorque());
        v.powertrain.requestShiftUp(); v.powertrain.solve(.05f); v.powertrain.reset();
        assertEquals(0,v.powertrain.dualClutchEngagement(0,0)); assertEquals(0,v.powertrain.dualClutchEngagement(0,1));
    }
    @Test void implicitResponseIncludesAuthoredAdditionalCrankInertia() {
        var v=rig(false,false); v.powertrain.requestShiftUp();
        v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.05f);
        double a=1/1.1+2/4.0+2/8.0;
        double c=2*Math.sqrt(10000/a);
        assertEquals(Math.min(200,(.05*10000+c)*100/(1+.05*a*(.05*10000+c))),v.powertrain.debugClutchTorque(),1e-4);
    }
    @Test void invalidInertiaCommitsNothingAndNonlinearCenterIsSupported() {
        var v=rig(true,false); v.powertrain.requestShiftUp();
        for(int i=31;i<=34;i++) v.nodes.mass[i]=0;
        double before=v.powertrain.engineState(0).angularVelocity; v.powertrain.solve(.01f);
        assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        for(float force:v.nodes.forceY) assertEquals(0,force);
        var rows=rows(true,false); var d=rows.get(3);
        rows.set(3,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),CenterPowertrainTest.parameters(10,100,1.8,.5)));
        var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,build.drives().size());
        var nonlinear=SplitPowertrainRuntimeTest.body(); nonlinear.powertrain.addSpecs(rows); nonlinear.powertrain.finalizeSetup();
        CenterPowertrainTest.speed(nonlinear,0,10); CenterPowertrainTest.speed(nonlinear,1,10);
        nonlinear.powertrain.solve(.01f); assertTrue(CenterPowertrainTest.torque(nonlinear,2)>0);
    }
    @Test void lsdAndPrimaryThroughSplitUseTheirActualJacobians() {
        var lsd=LsdPowertrainRuntimeTest.rig("lsd",Map.of("lsdPreload",20,"lsdLockCoef",.2),1,1,false);
        var rows=new ArrayList<>(lsd.powertrain.inputDevices()); rows.remove(1);
        rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2,1),"clutchTorque",200)));
        lsd.powertrain.clear(); lsd.powertrain.addSpecs(rows); lsd.powertrain.finalizeSetup();
        lsd.powertrain.requestShiftUp(); lsd.powertrain.engineState(0).angularVelocity=100;
        lsd.powertrain.solve(.05f); lsd.powertrain.requestShiftUp();
        SplitPowertrainRuntimeTest.clearForces(lsd); lsd.powertrain.solve(.01f);
        assertEquals(3*weighted(lsd),CenterPowertrainTest.torque(lsd,0)+CenterPowertrainTest.torque(lsd,1),1e-3);
        var split=SplitPowertrainRuntimeTest.body();
        rows=new ArrayList<>(SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",30),false,1,1));
        rows.remove(1); rows.set(1,new Device("dctGearbox","box","engine",1,Map.of("gearRatios",List.of(-2,0,2,1),"clutchTorque",200)));
        split.powertrain.addSpecs(rows); split.powertrain.finalizeSetup(); split.powertrain.requestShiftUp();
        split.powertrain.engineState(0).angularVelocity=100; split.powertrain.solve(.05f);
        double total=0; for(int w=0;w<4;w++) total+=CenterPowertrainTest.torque(split,w);
        assertEquals(2*weighted(split),total,1e-3);
    }
}

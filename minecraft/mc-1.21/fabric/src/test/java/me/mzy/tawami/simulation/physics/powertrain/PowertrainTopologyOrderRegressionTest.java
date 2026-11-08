// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/** Graph discovery and local mapping must depend on port semantics, not row order. */
class PowertrainTopologyOrderRegressionTest {
    private static List<Device> central(boolean viscousCenter, boolean axleLocks) {
        var rows = new ArrayList<>(CenterPowertrainTest.devices(viscousCenter
                ? Map.of("diffType","viscous","viscousCoef",15,"viscousTorque",50,"viscousExponent",1,"diffTorqueSplit",.3)
                : Map.of("diffType","open"), true, 2, -1));
        for (int i=0;axleLocks && i<rows.size();i++) {
            Device d=rows.get(i);
            if (d.name().equals("axle0") || d.name().equals("axle1"))
                rows.set(i,new Device(d.type(),d.name(),d.inputName(),d.inputIndex(),
                        Map.of("diffType","activeLock","activeLockTorque",1000)));
        }
        return rows;
    }

    private static SoftBodyVehicle run(List<Device> rows) {
        SoftBodyVehicle v=SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        for(int i=0;i<v.powertrain.differentialLockCount(0);i++)
            v.powertrain.setDifferentialLockRatio(0,v.powertrain.differentialLockName(0,i),1);
        v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
        for(int i=0;i<4;i++) SplitPowertrainRuntimeTest.speed(v,i,10+i*3);
        v.powertrain.solve(.01f);
        return v;
    }

    private static void assertSameTopologyAndSolve(List<Device> base,List<Device> reordered) {
        var a=BaselinePowertrainCompiler.compile(base,SplitPowertrainRuntimeTest.body().wheels);
        var b=BaselinePowertrainCompiler.compile(reordered,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,a.drives().size(),a.diagnostics().toString());
        assertEquals(1,b.drives().size(),b.diagnostics().toString());
        var x=a.drives().getFirst(); var y=b.drives().getFirst();
        assertEquals(x.center()!=null,y.center()!=null);
        assertEquals(x.lsd()!=null,y.lsd()!=null);
        assertEquals(x.axles().stream().map(q->q.device().name()).toList(),y.axles().stream().map(q->q.device().name()).toList());
        for(var p:x.wheels()) {
            var q=y.wheels().stream().filter(w->w.wheelIndex()==p.wheelIndex()).findFirst().orElseThrow();
            assertEquals(p.wheelIndex(),q.wheelIndex()); assertEquals(p.ratio(),q.ratio()); assertEquals(p.share(),q.share());
        }
        var va=run(base); var vb=run(reordered);
        for(int i=0;i<4;i++) assertEquals(SplitPowertrainRuntimeTest.torque(va,i),SplitPowertrainRuntimeTest.torque(vb,i),1e-5);
        for(int i=52;i<61;i++) {
            assertEquals(va.nodes.forceX[i],vb.nodes.forceX[i],1e-5);
            assertEquals(va.nodes.forceY[i],vb.nodes.forceY[i],1e-5);
            assertEquals(va.nodes.forceZ[i],vb.nodes.forceZ[i],1e-5);
        }
        assertEquals(0,LsdPowertrainRuntimeTest.moment(va,0,va.nodes.count-1),2e-2);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(vb,0,vb.nodes.count-1),2e-2);
    }

    @Test void centralAndLeafLockMappingsIgnoreInputRowOrdering() {
        for(boolean centerViscous:new boolean[]{true,false}) {
            var base=central(centerViscous,centerViscous);
            var reverse=new ArrayList<>(base); Collections.reverse(reverse);
            var shuffled=new ArrayList<>(base); Collections.shuffle(shuffled,new Random(8127));
            assertSameTopologyAndSolve(base,reverse);
            assertSameTopologyAndSolve(base,shuffled);
        }
    }

    @Test void centralOpenWithOpenAxlesRemainsSupported() {
        var build=BaselinePowertrainCompiler.compile(central(false,false),SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        assertNull(build.drives().getFirst().center());
        assertTrue(build.drives().getFirst().axles().isEmpty());
    }

    @Test void standaloneLsdThroughDownstreamMountRetainsPortSignsAndReactionsWhenReordered() {
        SoftBodyVehicle reference=null;
        for(int order=0;order<3;order++) {
            var vehicle=LsdPowertrainRuntimeTest.rig("lsd",Map.of("lsdPreload",50),2,-1,true);
            var rows=new ArrayList<>(vehicle.powertrain.inputDevices());
            if(order==1)Collections.reverse(rows);
            if(order==2)Collections.shuffle(rows,new Random(923));
            vehicle.powertrain.clear(); vehicle.powertrain.addSpecs(rows); vehicle.powertrain.finalizeSetup();
            assertEquals(1,vehicle.powertrain.driveCount(),vehicle.powertrain.configurationDiagnostics().toString());
            var drive=BaselinePowertrainCompiler.compile(rows,vehicle.wheels).drives().getFirst();
            assertNotNull(drive.lsd());
            assertEquals(0,drive.wheels().get(drive.lsd().leftLink()).wheelIndex());
            assertEquals(1,drive.wheels().get(drive.lsd().rightLink()).wheelIndex());
            assertEquals(2,drive.lsd().leftRatio()); assertEquals(-1,drive.lsd().rightRatio());
            vehicle.powertrain.requestShiftUp(); vehicle.powertrain.engineState(0).angularVelocity=100;
            SplitPowertrainRuntimeTest.speed(vehicle,0,12); SplitPowertrainRuntimeTest.speed(vehicle,1,3);
            vehicle.powertrain.solve(.01f);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(vehicle,0,vehicle.nodes.count-1),2e-2);
            if(reference!=null) {
                for(int w=0;w<2;w++)assertEquals(SplitPowertrainRuntimeTest.torque(reference,w),SplitPowertrainRuntimeTest.torque(vehicle,w),1e-5);
                for(int node=26;node<32;node++) {
                    assertEquals(reference.nodes.forceX[node],vehicle.nodes.forceX[node],1e-5);
                    assertEquals(reference.nodes.forceY[node],vehicle.nodes.forceY[node],1e-5);
                    assertEquals(reference.nodes.forceZ[node],vehicle.nodes.forceZ[node],1e-5);
                }
            }
            reference=vehicle;
        }
    }

    @Test void unsupportedNonOpenOtherTopologyAndAsymmetricAxleLocksAreRejected() {
        var malformed=new ArrayList<>(central(false,false));
        int axleOutput=malformed.indexOf(malformed.stream().filter(d->d.name().equals("axle0")).findFirst().orElseThrow());
        Device axle=malformed.get(axleOutput);
        malformed.set(axleOutput,new Device(axle.type(),axle.name(),axle.inputName(),axle.inputIndex(),Map.of("diffType","lsd","diffTorqueSplit",.65)));
        assertTrue(BaselinePowertrainCompiler.compile(malformed,SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());

        var nonOpen=new ArrayList<>(CenterPowertrainTest.devices(Map.of("diffType","lsd"),false,1,1));
        nonOpen.add(new Device("differential","nested","axle0",1,Map.of("diffType","locked","lockTorque",20)));
        var unsupported=BaselinePowertrainCompiler.compile(nonOpen,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(unsupported.drives().isEmpty(),unsupported.diagnostics().toString());
        assertTrue(unsupported.diagnostics().stream().anyMatch(d->d.contains("unsupported topology for mode lsd")),unsupported.diagnostics().toString());

        for(String mode:List.of("locked","activeLock")) {
            var rows=new ArrayList<>(CenterPowertrainTest.devices(Map.of("diffType","open"),false,1,1));
            Device leaf=rows.get(5);
            rows.set(5,new Device(leaf.type(),leaf.name(),leaf.inputName(),leaf.inputIndex(),
                    Map.of("diffType",mode,"diffTorqueSplit",.65,"lockTorque",100,"activeLockTorque",100)));
            assertTrue(BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty(),mode);
        }
    }
}

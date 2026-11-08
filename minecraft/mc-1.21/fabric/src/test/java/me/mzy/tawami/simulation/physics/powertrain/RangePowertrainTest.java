// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class RangePowertrainTest {
    static List<Device> rows(boolean sequential, boolean mounts) {
        var rows=CenterPowertrainTest.devices(CenterPowertrainTest.parameters(0,100,1,.5),mounts,1,1);
        var box=rows.get(2);
        rows.set(2,new Device(sequential?"sequentialGearbox":box.type(),box.name(),box.inputName(),box.inputIndex(),box.parameters()));
        var prop=rows.get(3);
        rows.set(3,new Device(prop.type(),prop.name(),"range",prop.inputIndex(),prop.parameters()));
        rows.add(new Device("rangeBox","range",box.name(),1,Map.of("gearRatios",List.of(2.23,4.56))));
        return rows;
    }
    static SoftBodyVehicle rig(boolean sequential) {
        var v=SplitPowertrainRuntimeTest.body(); v.powertrain.addSpecs(rows(sequential,false)); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString()); return v;
    }
    @Test void highAndLowBothMapTorqueAndPairedMounts() {
        for(int range=0;range<2;range++) {
            var v=rig(false); v.powertrain.setRange(0,0,range); v.powertrain.requestShiftUp();
            v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
            double total=4*(range==0?2.23:4.56), input=v.powertrain.debugClutchTorque();
            assertEquals(total/2,v.powertrain.debugActiveRatio(),1e-5);
            for(int w=0;w<4;w++) assertEquals(total*.25*input,CenterPowertrainTest.torque(v,w),2e-4);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void wheelSpeedAndSquaredResponseUseTheSelectedRatio() {
        var v=rig(false); v.powertrain.setRange(0,0,1); v.powertrain.requestShiftUp();
        for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,5);
        v.powertrain.engineState(0).angularVelocity=4*4.56*5;
        v.powertrain.solve(.01f); assertEquals(0,v.powertrain.debugClutchTorque(),1e-3);
        // Independent response formula; compare a new body with changed crank slip.
        var other=rig(false); other.powertrain.setRange(0,0,1); other.powertrain.requestShiftUp();
        other.powertrain.engineState(0).angularVelocity=100; other.powertrain.solve(.01f);
        double inv=1+2*Math.pow(4*4.56*.25,2)/4+2*Math.pow(4*4.56*.25,2)/8;
        var clutch=new FrictionClutchSolver(200,10000,1);
        assertEquals(clutch.solve(.01f,100,0,1,1/(inv-1),0,true),other.powertrain.debugClutchTorque(),1e-4);
    }
    @Test void rangeChangeDiscardsOldElasticCoordinateAndResetRestoresHigh() {
        var v=rig(false); v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        SplitPowertrainRuntimeTest.clearForces(v);
        v.powertrain.setRange(0,0,1);
        for(int w=0;w<4;w++) CenterPowertrainTest.speed(v,w,5);
        v.powertrain.engineState(0).angularVelocity=4*4.56*5; v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.debugClutchTorque(),1e-3);
        v.powertrain.reset(); assertEquals(2.23,v.powertrain.rangeRatio(0,0)); assertEquals("N",v.powertrain.debugCurrentGearName());
        assertThrows(IllegalArgumentException.class,()->v.powertrain.setRange(0,0,2));
    }
    @Test void sequentialUsesSameMechanicalRatiosAndCommandEvents() {
        var v=rig(true); v.powertrain.requestShiftUp(); v.powertrain.solve(.01f);
        assertEquals("1",v.powertrain.debugCurrentGearName()); assertEquals(2*2.23,v.powertrain.debugActiveRatio(),1e-5);
        v.powertrain.requestShiftDown(); v.powertrain.requestShiftDown(); v.powertrain.solve(.01f);
        assertEquals("R",v.powertrain.debugCurrentGearName()); assertTrue(v.powertrain.debugActiveRatio()<0);
    }
    @Test void malformedAndBranchRangesFailAndCommonRangesHaveOrderedPrefixes() {
        var v=SplitPowertrainRuntimeTest.body();
        for(var values:List.of(List.of(0,2),List.of(1),List.of(1,2,3),List.of(Double.NaN,2))) {
            var rows=rows(false,false); var old=rows.getLast(); rows.set(rows.size()-1,new Device(old.type(),old.name(),old.inputName(),1,Map.of("gearRatios",values)));
            assertTrue(BaselinePowertrainCompiler.compile(rows,v.wheels).drives().isEmpty());
        }
        var rows=rows(false,true); var old=rows.getLast(); rows.set(rows.size()-1,new Device(old.type(),old.name(),"axle0",1,old.parameters()));
        assertTrue(BaselinePowertrainCompiler.compile(rows,v.wheels).drives().isEmpty());
        var build=BaselinePowertrainCompiler.compile(rows(false,true),v.wheels);
        assertEquals(1,build.drives().getFirst().ranges().size());
        for(var reaction:build.drives().getFirst().reactions()) assertEquals(1,reaction.rangeDepth());
    }
    @Test void mountBeforeRangeUsesItsOwnInputSideRatio() {
        var rows=rows(false,true);
        var up=rows.get(3); rows.set(3,new Device(up.type(),up.name(),"box",1,up.parameters()));
        var center=rows.get(4); rows.set(4,new Device(center.type(),center.name(),"range",1,center.parameters()));
        rows.set(rows.size()-1,new Device("rangeBox","range","up",1,Map.of("gearRatios",List.of(2.23,4.56))));
        var v=SplitPowertrainRuntimeTest.body();
        var build=BaselinePowertrainCompiler.compile(rows,v.wheels);
        for(var reaction:build.drives().getFirst().reactions())
            assertEquals(reaction.device().name().equals("up")?0:1,reaction.rangeDepth());
        v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup(); v.powertrain.setRange(0,0,1);
        v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100; v.powertrain.solve(.01f);
        assertEquals(-2*v.powertrain.debugClutchTorque(),LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
    }
}

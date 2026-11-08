/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class PowertrainControlPortTest {
    @Test void perDriveSelectionAndControlsOwnOnlyTheirChainAndReleaseToInput() {
        var v = SplitPowertrainRuntimeTest.body();
        var rows = new ArrayList<Device>();
        for (int i=0;i<2;i++) {
            String e="engine"+i,c="clutch"+i,b="box"+i;
            rows.add(new Device("combustionEngine",e,"dummy",0,Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100)));
            rows.add(new Device("frictionClutch",c,e,1,Map.of("clutchTorque",200)));
            rows.add(new Device("manualGearbox",b,c,1,Map.of("gearRatios",List.of(-2,0,2,1))));
            rows.add(new Device("shaft","wheel"+i,b,1,Map.of("wheelName","W"+i)));
        }
        v.powertrain.addSpecs(rows); v.powertrain.finalizeSetup();
        PowertrainControlPort p=v.powertrain.controlPort(); assertEquals(2,p.driveCount());
        p.selectGear(0,2); p.setDriveControls(0,1,1,false); p.setEngineTorqueFactor(0,0);
        v.electrics.set(ElectricSignals.SHIFT_UP_EVENT,1);
        v.powertrain.solve(.01f,v.electrics.snapshot());
        assertEquals(2,p.selectedGear(0)); assertEquals(2,p.selectedGear(1));
        assertEquals(0,p.engineCombustionTorque(0)); assertEquals(0,p.transmittedTorque(0));
        p.releaseGearControl(0); p.releaseDriveControls(0); p.setEngineTorqueFactor(0,1);
        v.electrics.set(ElectricSignals.SHIFT_UP_EVENT,2);
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,1);
        v.powertrain.solve(.01f,v.electrics.snapshot());
        assertEquals(3,p.selectedGear(0)); assertTrue(p.engineCombustionTorque(0)>0);
        assertThrows(IllegalArgumentException.class,()->p.selectGear(0,100));
        assertThrows(IllegalArgumentException.class,()->p.setDriveControls(0,Float.NaN,0,false));
        assertThrows(IllegalArgumentException.class,()->p.setEngineTorqueFactor(0,-1));
        v.powertrain.reset(); assertEquals(1,p.selectedGear(0));
        v.powertrain.setControls(1,1); v.powertrain.solve(.01f); assertTrue(p.engineCombustionTorque(0)>0);
    }
    @Test void dctExternalCommandsSurvivePolicyStepsAndReleaseWithoutStaleTorque() {
        var v=DualClutchPowertrainTest.rig(false,false); var p=v.powertrain.controlPort();
        p.setDualClutchChannel(0,0,2,.6); p.setDualClutchChannel(0,1,3,.4);
        assertTrue(p.dualClutchExternallyControlled(0)); assertEquals(2,p.dualClutchGear(0,0));
        assertEquals(1,p.selectedGear(0));
        assertThrows(IllegalStateException.class,()->p.releaseGearControl(0));
        assertThrows(IllegalStateException.class,()->p.selectGear(0,2));
        assertThrows(IllegalStateException.class,()->p.shiftGear(0,1));
        v.powertrain.solve(.01f);
        assertEquals(.6,v.powertrain.dualClutchEngagement(0,0));
        assertEquals("EXT",v.powertrain.debugCurrentGearName());
        assertEquals(1,v.powertrain.debugClutchEngagement(),1e-6);
        assertEquals(.4,v.powertrain.dualClutchEngagement(0,1));
        assertNotEquals(0,v.powertrain.dualClutchTorque(0,0));
        p.setDualClutchChannel(0,0,1,1); p.setDualClutchChannel(0,1,1,1);
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.solve(.01f);
        assertEquals(0,v.powertrain.dualClutchTorque(0,0)); assertEquals(0,v.powertrain.dualClutchTorque(0,1));
        p.releaseDualClutchControl(0); assertEquals(1,p.selectedGear(0));
        v.powertrain.requestShiftUp(); v.powertrain.solve(.1f); assertTrue(v.powertrain.dualClutchEngagement(0,0)>0);
        v.powertrain.reset(); assertEquals(0,v.powertrain.dualClutchEngagement(0,0));
    }
    @Test void cvtOwnershipChangesAtRuntimeAndResetRestoresAuthoredPolicy() {
        var v=OtherTransmissionPowertrainTest.rig("frictionClutch","cvtGearbox",Map.of("clutchTorque",200),
                Map.of("minGearRatio",1,"maxGearRatio",3),false);
        var p=v.powertrain.controlPort(); assertTrue(p.hasCvt(0)); assertFalse(p.hasConverter(0));
        p.setCvtAutomatic(0,false); p.setCvtRatio(0,1.5); p.selectGear(0,1);
        v.powertrain.solve(.01f); assertEquals(1.5,v.powertrain.debugActiveRatio());
        v.powertrain.reset(); assertThrows(IllegalArgumentException.class,()->p.setCvtRatio(0,2));
        assertThrows(IllegalArgumentException.class,()->p.setDualClutchChannel(0,0,1,.5));
    }
}

// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.simulation.physics.*;
import org.junit.jupiter.api.Test;
import java.io.File;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

class TransmissionCorpusTest {
    static SoftBodyVehicle load(String name,String configuration) {
        String root=System.getenv("TAWAMI_POWERTRAIN_CORPUS");
        org.junit.jupiter.api.Assumptions.assumeTrue(root!=null && new File(root).isDirectory());
        var parts=new java.util.HashMap<String,com.google.gson.JsonObject>();
        var selection=new java.util.HashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(List.of(new File(root)),name,configuration,parts,selection));
        var v=new SoftBodyVehicle(null); assertTrue(new JBeamAssembler().assembleVehicle(name,selection,parts,v));
        return v;
    }
    @Test void userSuppliedAutomaticCovetTransfersFiniteTurbineTorque() {
        var v=load("covet","15le_A.pc");
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        v.powertrain.requestShiftUp(); v.powertrain.setControls(1,0); v.powertrain.solve(.001f);
        assertTrue(v.powertrain.converterTurbineTorque(0)>0);
        assertTrue(Float.isFinite(v.powertrain.debugClutchTorque()));
    }
    @Test void userSuppliedSunburstCvtWithCentralCouplingTransfersFiniteTorque() {
        var v=load("sunburst2","comfort_CVT.pc");
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        assertTrue(v.powertrain.hasConverter(0)); assertTrue(v.powertrain.hasCvt(0));
        v.powertrain.selectGear(0,1); v.powertrain.setDriveControls(0,1,0,false);
        v.powertrain.solve(.001f);
        assertTrue(v.powertrain.converterTurbineTorque(0)>0);
        assertTrue(Double.isFinite(v.powertrain.transmittedTorque(0)));
    }
    @Test void userSuppliedDctCompilesWithExplicitActiveLockControlAndBoostFallback() {
        var v=load("etk800","856_ttsport_DCT.pc");
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        assertEquals(0,v.powertrain.differentialLockCapacity(0));
        v.powertrain.setDifferentialLockRatio(0,1); assertTrue(v.powertrain.differentialLockCapacity(0)>0);
        v.powertrain.requestShiftUp(); v.powertrain.setControls(1,0); v.powertrain.solve(.001f);
        assertTrue(v.powertrain.debugClutchTorque()>0);
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("activeLock initial release"));
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("naturally aspirated"));
    }
    @Test void inspectSunburstEffectiveRatios() {
        String root=System.getenv("TAWAMI_POWERTRAIN_CORPUS");
        org.junit.jupiter.api.Assumptions.assumeTrue(root!=null && new File(root).isDirectory());
        var parts=new java.util.HashMap<String,com.google.gson.JsonObject>();
        var selection=new java.util.HashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(List.of(new File(root)),"sunburst2","comfort_M.pc",parts,selection));
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("sunburst2",selection,parts,v));
        for(var d:v.powertrain.inputDevices()) {
            var ratios=new java.util.LinkedHashMap<String,Object>();
            for(String key:List.of("gearRatio","gearRatios","diffTorqueSplit","wheelName","connectedWheel"))
                if(d.parameters().containsKey(key)) ratios.put(key,d.parameters().get(key));
            System.out.println("GEARING "+d.type()+" "+d.name()+" <- "+d.inputName()+":"+d.inputIndex()+" "+ratios);
        }
        var drive=BaselinePowertrainCompiler.compile(v.powertrain.inputDevices(),v.wheels).drives().getFirst();
        var ratios=(List<?>)drive.gearbox().parameters().get("gearRatios");
        assertArrayEquals(new double[]{-3.545,0,3.45,2.111,1.428,1.088,0.785},
                ratios.stream().mapToDouble(r->((Number)r).doubleValue()).toArray(),1e-9);
        for(var link:drive.wheels()) assertEquals(4.11,link.ratio(),1e-9);
        assertEquals(1,v.powertrain.driveCount());
    }
}

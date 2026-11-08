// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import java.nio.file.*;
import java.util.*;
import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.simulation.physics.*;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Optional read-only local assets; no vehicle data is copied into the project. */
class EtkAwdPowertrainCompatibilityTest {
    @Test void rennspechtAutomaticBuildsFiveChannelDriveAndTransmitsInBothDirections() {
        String root=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(root!=null && Files.isDirectory(Path.of(root)),"requires locally owned vehicle assets");
        var roots=List.of(Path.of(root).toFile());
        var parts=new LinkedHashMap<String,JsonObject>();
        var configuration=JBeamLoader.loadConfiguration(roots,"etk800","rennspecht_8r_A.pc",parts);
        assertNotNull(configuration);
        parts.values().forEach(part->part.remove("props"));
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("etk800",configuration,parts,v));
        var pt=v.powertrain;
        assertEquals(1,pt.driveCount(),pt.configurationDiagnostics().toString());
        assertTrue(pt.hasConverter(0));assertTrue(pt.hasSplitClutch(0));assertEquals(2,pt.differentialLockCount(0));
        // This PC selects the naturally aspirated Rennspecht intake, not its turbo variant.
        assertFalse(pt.inputDevices().stream().filter(d->d.type().equals("combustionEngine"))
                .findFirst().orElseThrow().parameters().containsKey("turbocharger"));
        assertFalse(pt.turboObservationActive(0));
        for(int i=0;i<2;i++) {
            String name=pt.differentialLockName(0,i);
            assertEquals(0,pt.differentialLockCapacity(0,name));
            pt.setDifferentialLockRatio(0,name,1);assertTrue(pt.differentialLockCapacity(0,name)>0);
        }
        pt.reset();pt.engineState(0).angularVelocity=0;pt.engineState(0).running=false;
        pt.setControls(0,0,true);
        for(int i=0;i<4000;i++)rotorStep(v);
        assertTrue(pt.engineState(0).running);assertTrue(pt.engineAngularVelocity(0)>0);
        for(boolean locked:new boolean[]{false,true})for(int gear:new int[]{2,0}) {
            pt.reset();
            Arrays.fill(v.nodes.velX,0);Arrays.fill(v.nodes.velY,0);Arrays.fill(v.nodes.velZ,0);
            pt.setControls(1,0,false);pt.selectGear(0,gear);
            if(locked) {
                pt.setConverterLockup(0,.5);
                for(int i=0;i<2;i++)pt.setDifferentialLockRatio(0,pt.differentialLockName(0,i),1);
            }
            boolean[] driven=new boolean[v.wheels.count];
            for(int step=0;step<1000;step++) {
                rotorStep(v);
                for(int w=0;w<v.wheels.count;w++) {
                    double speed=v.wheels.getAngularVelocity(w);
                    assertTrue(Double.isFinite(speed));
                    if(Math.signum(speed)==Math.signum(pt.debugActiveRatio()))driven[w]=true;
                }
            }
            assertEquals(4,v.wheels.count);
            for(boolean value:driven)assertTrue(value,"all four hubs must receive signed drive in gear "+gear);
            assertTrue(pt.converterTurbineTorque(0)>0);
            assertFalse(pt.turboObservationActive(0));
            System.out.println("[etk-8r] gear="+gear+" commandedLocks="+locked+" drives="+pt.driveCount()+" locks="+pt.differentialLockCount(0)
                    +" rpm="+pt.debugEngineRPM()+" turbineTorque="+pt.converterTurbineTorque(0));
        }
        pt.clear();
    }
    private static void rotorStep(SoftBodyVehicle v) {
        Arrays.fill(v.nodes.forceX,0);Arrays.fill(v.nodes.forceY,0);Arrays.fill(v.nodes.forceZ,0);
        v.powertrain.solve(.0005f);
        for(int i=0;i<v.nodes.count;i++)if(v.nodes.mass[i]>0) {
            float scale=.0005f/v.nodes.mass[i];
            v.nodes.velX[i]+=v.nodes.forceX[i]*scale;
            v.nodes.velY[i]+=v.nodes.forceY[i]*scale;
            v.nodes.velZ[i]+=v.nodes.forceZ[i]*scale;
        }
    }
    @Test void ttSportPlusDctBuildsBoostedDriveAndRestartsWithoutAssetChanges() {
        String root=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(root!=null && Files.isDirectory(Path.of(root)),"set TAWAMI_TEST_VEHICLES to locally owned vehicle assets");
        var roots=List.of(Path.of(root).toFile());
        var parts=new LinkedHashMap<String,JsonObject>(); var selection=new LinkedHashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(roots,"etk800","846x_ttsport_plus_DCT.pc",parts,selection));
        // Rendering props need bootstrapped Minecraft registries; keep the whole mechanical selection.
        parts.values().forEach(part->part.remove("props"));
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("etk800",selection,parts,v));
        var pt=v.powertrain;
        assertEquals(1,pt.driveCount(),pt.configurationDiagnostics().toString());
        assertTrue(pt.hasDualClutch(0)); assertTrue(pt.hasSplitClutch(0));
        assertEquals(2,pt.differentialLockCount(0));
        assertTrue(pt.turboObservationActive(0),pt.turboObservationDiagnostic(0));
        for(int i=0;i<pt.differentialLockCount(0);i++) {
            String name=pt.differentialLockName(0,i);
            assertEquals(0,pt.differentialLockCapacity(0,name));
            pt.setDifferentialLockRatio(0,name,1);
            assertTrue(pt.differentialLockCapacity(0,name)>0);
        }
        pt.reset();
        var engine=pt.engineState(0); engine.angularVelocity=0; engine.running=false;
        pt.setControls(0,0,true);
        for(int i=0;i<4000;i++)pt.solve(.0005f);
        assertTrue(engine.running,"Starter must restart the actual selected engine");
        assertTrue(Double.isFinite(engine.angularVelocity) && engine.angularVelocity>0);
        assertTrue(Float.isFinite(pt.debugClutchNominalCapacity()) && pt.debugClutchNominalCapacity()>0);
        pt.setControls(1,0,false); pt.requestShiftUp();
        for(int i=0;i<100;i++) {
            for(int node=0;node<v.nodes.count;node++)if(v.nodes.mass[node]>0) {
                float scale=.0005f/v.nodes.mass[node];
                v.nodes.velX[node]+=v.nodes.forceX[node]*scale;
                v.nodes.velY[node]+=v.nodes.forceY[node]*scale;
                v.nodes.velZ[node]+=v.nodes.forceZ[node]*scale;
            }
            Arrays.fill(v.nodes.forceX,0); Arrays.fill(v.nodes.forceY,0); Arrays.fill(v.nodes.forceZ,0);
            pt.solve(.0005f);
        }
        assertTrue(pt.transmittedTorque(0)>0,"rpm="+pt.debugEngineRPM()+" torque="+pt.transmittedTorque(0)
                +" ratios="+pt.dualClutchRatio(0,0)+","+pt.dualClutchRatio(0,1));
        assertTrue(pt.turboObservationActive(0));
        for(int i=0;i<v.nodes.count;i++) {
            assertTrue(Float.isFinite(v.nodes.forceX[i])); assertTrue(Float.isFinite(v.nodes.forceY[i])); assertTrue(Float.isFinite(v.nodes.forceZ[i]));
        }
        System.out.println("[etk-awd] drives="+pt.driveCount()+" locks="+pt.differentialLockCount(0)
                +" started="+engine.running+" rpm="+pt.debugEngineRPM()+" turbo="+pt.turboObservationActive(0)
                +" clutchCapacity="+pt.debugClutchNominalCapacity()+" source="+pt.debugClutchCapacitySource());
        pt.clear();
    }
}

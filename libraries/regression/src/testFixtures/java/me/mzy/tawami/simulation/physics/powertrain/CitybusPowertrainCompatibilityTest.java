// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Read-only local PC/JBeam assembly and fixed-geometry rotor smoke check, not a road test. */
class CitybusPowertrainCompatibilityTest {
    @Test void citySelectionRetainsAccessoryAndTransmitsThroughAllFourRearHubs() {
        String directory=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(directory!=null && Files.isDirectory(Path.of(directory)),
                "set TAWAMI_TEST_VEHICLES to locally owned vehicle assets");
        var roots=List.of(Path.of(directory).toFile());
        var registry=new HashMap<String,JsonObject>();
        var configuration=JBeamLoader.loadConfiguration(roots,"citybus","city.pc",registry);
        assertNotNull(configuration);
        registry.values().forEach(part->part.remove("props"));
        var vehicle=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("citybus",configuration,registry,vehicle));
        var pt=vehicle.powertrain;
        String diagnostic=String.join("; ",pt.configurationDiagnostics());
        assertEquals(1,pt.driveCount(),diagnostic);
        assertTrue(pt.hasConverter(0),diagnostic);
        assertEquals(2,pt.differentialLockCount(0),diagnostic);
        var compressor=pt.inputDevices().stream().filter(d->d.name().equals("airCompressor1"))
                .findFirst().orElseThrow();
        assertEquals("compressor",compressor.type());
        assertEquals("mainEngine",compressor.inputName());
        assertEquals(2,compressor.inputIndex());
        assertEquals(.00045,((Number)compressor.parameters().get("pumpDisplacement")).doubleValue(),1e-12);
        assertTrue(diagnostic.contains("airCompressor1"),diagnostic);
        for(String side:List.of("differential_RL","differential_RR")) {
            var device=pt.inputDevices().stream().filter(d->d.name().equals(side)).findFirst().orElseThrow();
            assertEquals("dually",device.parameters().get("diffType"));
            assertEquals(2_000_000,((Number)device.parameters().get("lockTorque")).doubleValue());
            assertEquals(2_000_000,pt.differentialLockCapacity(0,side));
        }
        for(boolean reverse:new boolean[]{false,true}) {
            pt.reset();
            Arrays.fill(vehicle.nodes.velX,0); Arrays.fill(vehicle.nodes.velY,0); Arrays.fill(vehicle.nodes.velZ,0);
            clearForces(vehicle);
            var engine=pt.engineState(0); engine.angularVelocity=0; engine.running=false;
            pt.setControls(0,0,true);
            for(int i=0;i<4000;i++) { clearForces(vehicle); pt.solve(.0005f); }
            assertTrue(engine.running,"citybus starter failed: "+diagnostic);
            pt.setControls(1,0,false);
            if(reverse)pt.requestShiftDown(); else pt.requestShiftUp();
            double maxTransferred=0;
            double[] maxSpeed=new double[4];
            double[] speeds=new double[4];
            var names=List.of("RL1","RL2","RR1","RR2");
            for(int i=0;i<1000;i++) {
                integrateForces(vehicle);
                clearForces(vehicle);
                pt.solve(.0005f);
                assertTrue(Double.isFinite(engine.angularVelocity));
                maxTransferred=Math.max(maxTransferred,Math.abs(pt.transmittedTorque(0)));
                for(int w=0;w<names.size();w++) {
                    int index=vehicle.wheels.nameToIndex.get(names.get(w));
                    double speed=vehicle.wheels.predictDriveAngularVelocity(index,.0005f);
                    assertTrue(Double.isFinite(speed),names.get(w));
                    speeds[w]=speed;
                    maxSpeed[w]=Math.max(maxSpeed[w],reverse?-speed:speed);
                }
                assertEquals(speeds[0],speeds[1],.001,"left dually slip");
                assertEquals(speeds[2],speeds[3],.001,"right dually slip");
                for(int node=0;node<vehicle.nodes.count;node++) {
                    assertTrue(Float.isFinite(vehicle.nodes.forceX[node]));
                    assertTrue(Float.isFinite(vehicle.nodes.forceY[node]));
                    assertTrue(Float.isFinite(vehicle.nodes.forceZ[node]));
                }
            }
            assertTrue(maxTransferred>1,"no citybus transfer");
            for(int w=0;w<names.size();w++)assertTrue(maxSpeed[w]>.001,
                    names.get(w)+" reverse="+reverse+" speed="+maxSpeed[w]);
            System.out.println("[citybus-drive] reverse="+reverse+" rpm="+pt.debugEngineRPM()
                    +" transferred="+maxTransferred+" rearAV="+Arrays.toString(maxSpeed));
        }
        System.out.println("[citybus-topology] "+diagnostic);
        pt.clear();
    }

    private static void clearForces(SoftBodyVehicle vehicle) {
        Arrays.fill(vehicle.nodes.forceX,0); Arrays.fill(vehicle.nodes.forceY,0); Arrays.fill(vehicle.nodes.forceZ,0);
    }
    private static void integrateForces(SoftBodyVehicle vehicle) {
        for(int i=0;i<vehicle.nodes.count;i++)if(vehicle.nodes.mass[i]>0) {
            float scale=.0005f/vehicle.nodes.mass[i];
            vehicle.nodes.velX[i]+=vehicle.nodes.forceX[i]*scale;
            vehicle.nodes.velY[i]+=vehicle.nodes.forceY[i]*scale;
            vehicle.nodes.velZ[i]+=vehicle.nodes.forceZ[i]*scale;
        }
    }
}

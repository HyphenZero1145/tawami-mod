// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Arrays;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Optional local PC/JBeam checks; no vehicle assets are copied or changed. */
class SunburstTopologyCompatibilityTest {
    @Test void centralLsdAndAxleViscousSelectionsStartAndTransmitWithAuthoredTuning() {
        String directory = System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(directory != null && Files.isDirectory(Path.of(directory)));
        var roots = List.of(Path.of(directory).toFile());
        for (String pc : List.of("track_attack.pc", "trackday_M.pc", "sport_RS2_DCT.pc", "sport_EU_DCT.pc")) {
            var registry = new HashMap<String, JsonObject>();
            var configuration = JBeamLoader.loadConfiguration(roots, "sunburst2", pc, registry);
            assertNotNull(configuration, pc);
            registry.values().forEach(part -> part.remove("props"));
            var vehicle = new SoftBodyVehicle(null);
            assertTrue(new JBeamAssembler(roots).assembleVehicle("sunburst2", configuration, registry, vehicle), pc);
            String diagnostics = String.join("; ", vehicle.powertrain.configurationDiagnostics());
            assertEquals(1, vehicle.powertrain.driveCount(), pc + ": " + diagnostics);
            if (pc.equals("sport_EU_DCT.pc")) {
                assertFalse(diagnostics.contains("central coupling requires"), pc + ": " + diagnostics);
                var axle = vehicle.powertrain.inputDevices().stream()
                        .filter(d -> d.name().equals("differential_F")).findFirst().orElseThrow();
                assertEquals(1.8, axle.parameters().get("viscousExponent"));
                assertEquals(2.4, axle.parameters().get("viscousCoef"));
                assertEquals(2200L, ((Number)axle.parameters().get("viscousTorque")).longValue());
            } else {
                assertFalse(diagnostics.contains("central LSD is not integrated"), pc + ": " + diagnostics);
                assertFalse(diagnostics.contains("LSD subset supports only symmetric"), pc + ": " + diagnostics);
                var center = vehicle.powertrain.inputDevices().stream()
                        .filter(d -> d.name().equals("transfercase")).findFirst().orElseThrow();
                assertEquals(pc.equals("track_attack.pc") ? 0.5 : 0.65, center.parameters().get("diffTorqueSplit"));
            }
            assertStartsAndDrives(vehicle, pc);
            System.out.println("[sunburst-topology] " + pc + ": " + diagnostics);
            vehicle.powertrain.clear();
        }
    }

    private static void assertStartsAndDrives(SoftBodyVehicle vehicle, String pc) {
        var pt=vehicle.powertrain;
        var engine=pt.engineState(0);
        engine.angularVelocity=0; engine.running=false;
        pt.setControls(0,0,true);
        for(int i=0;i<4000;i++)pt.solve(.0005f);
        assertTrue(engine.running,pc+": starter failed");
        assertTrue(Double.isFinite(engine.angularVelocity) && engine.angularVelocity>0,pc);
        pt.setControls(1,0,false); pt.requestShiftUp();
        double maxTransferred=0;
        for(int i=0;i<1000;i++) {
            for(int node=0;node<vehicle.nodes.count;node++)if(vehicle.nodes.mass[node]>0) {
                float scale=.0005f/vehicle.nodes.mass[node];
                vehicle.nodes.velX[node]+=vehicle.nodes.forceX[node]*scale;
                vehicle.nodes.velY[node]+=vehicle.nodes.forceY[node]*scale;
                vehicle.nodes.velZ[node]+=vehicle.nodes.forceZ[node]*scale;
            }
            Arrays.fill(vehicle.nodes.forceX,0); Arrays.fill(vehicle.nodes.forceY,0); Arrays.fill(vehicle.nodes.forceZ,0);
            pt.solve(.0005f);
            maxTransferred=Math.max(maxTransferred,pt.transmittedTorque(0));
            assertTrue(Double.isFinite(engine.angularVelocity),pc);
            for(int node=0;node<vehicle.nodes.count;node++) {
                assertTrue(Float.isFinite(vehicle.nodes.forceX[node]),pc);
                assertTrue(Float.isFinite(vehicle.nodes.forceY[node]),pc);
                assertTrue(Float.isFinite(vehicle.nodes.forceZ[node]),pc);
            }
        }
        assertTrue(maxTransferred>0,pc+": no positive transferred torque");
        System.out.println("[sunburst-drive] "+pc+" started="+engine.running+" rpm="+pt.debugEngineRPM()
                +" maxTransferred="+maxTransferred);
    }
}

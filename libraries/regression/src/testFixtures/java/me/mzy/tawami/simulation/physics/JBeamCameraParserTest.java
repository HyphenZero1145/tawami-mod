package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamCameraParser;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.simulation.physics.electrics.ElectricSnapshot;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class JBeamCameraParserTest {
    @Test
    void missingPhysicalPropertiesUseThePublishedExampleProfile() {
        SoftBodyVehicle vehicle = anchoredCameraVehicle();
        parseCameras(vehicle, """
                [
                  ["type","x","y","z","fov","id1:","id2:","id3:","id4:","id5:","id6:"],
                  ["probe",0,0,0,63,"anchor0","anchor1","anchor2","anchor3","anchor4","anchor5"]
                ]
                """);

        assertEquals(7, vehicle.nodes.count);
        assertEquals(6, vehicle.normalBeams.count);
        // The public Camera hood example supplies this chosen project fallback;
        // these assertions do not stand in for a measured native missing-field default.
        assertEquals(1.24f, vehicle.nodes.mass[6]);
        assertFalse(vehicle.nodes.collision[6]);
        assertFalse(vehicle.nodes.selfCollision[6]);
        assertProfile(vehicle.normalBeams, 0, 46_000, 435, 5_001_000, Float.MAX_VALUE);
    }

    @Test
    void authoredScopeAndInlinePropertiesOverrideIndependentlyWithoutLeaking() {
        SoftBodyVehicle vehicle = anchoredCameraVehicle();
        parseCameras(vehicle, """
                [
                  ["type","x","y","z","fov","id1:","id2:","id3:","id4:","id5:","id6:"],
                  {"nodeWeight":2.5,"beamSpring":15000,"beamDamp":120,"beamDeform":54321,"beamStrength":76543},
                  ["scope",0.1,0.2,0.3,63,"anchor0","anchor1","anchor2","anchor3","anchor4","anchor5"],
                  ["inline",0.2,0.3,0.1,63,"anchor0","anchor1","anchor2","anchor3","anchor4","anchor5",
                    {"nodeWeight":3.5,"beamSpring":24000,"beamDamp":210,"beamDeform":65432,"beamStrength":87654}],
                  ["afterInline",0.3,0.1,0.2,63,"anchor0","anchor1","anchor2","anchor3","anchor4","anchor5",
                    {"beamDamp":75}]
                ]
                """);

        assertEquals(9, vehicle.nodes.count);
        assertEquals(18, vehicle.normalBeams.count);
        assertEquals(2.5f, vehicle.nodes.mass[6]);
        assertEquals(3.5f, vehicle.nodes.mass[7]);
        assertEquals(2.5f, vehicle.nodes.mass[8]);
        assertProfile(vehicle.normalBeams, 0, 15_000, 120, 54_321, 76_543);
        assertProfile(vehicle.normalBeams, 6, 24_000, 210, 65_432, 87_654);
        assertProfile(vehicle.normalBeams, 12, 15_000, 75, 54_321, 76_543);
    }

    @Test
    void fallbackCameraDissipatesSmallPerturbationThroughTheActualSolverAt2000Hz() {
        SoftBodyVehicle vehicle = anchoredCameraVehicle();
        parseCameras(vehicle, """
                [
                  ["type","x","y","z","fov","id1:","id2:","id3:","id4:","id5:","id6:"],
                  ["probe",0,0,0,63,"anchor0","anchor1","anchor2","anchor3","anchor4","anchor5"]
                ]
                """);
        vehicle.finalizePhysicsSetup();
        NodeContainer nodes = vehicle.nodes;
        int camera = 6;
        nodes.posX[camera] += 0.005f;
        nodes.posY[camera] -= 0.004f;
        nodes.posZ[camera] += 0.003f;
        double initialEnergy = cameraEnergy(vehicle, camera);
        assertTrue(initialEnergy > 0.1, "the fixture must excite a nontrivial camera response");

        // Controlled zero-gravity fixture: the six supports are prescribed at rest,
        // with no terrain/contact/powertrain input. The generated camera and beams
        // still go through setup's stability limiter and the production force solver.
        for (int step = 0; step < 4_000; step++) {
            holdAnchorsAtRest(nodes, camera);
            vehicle.solveInternalForces(0.0005f, 0.0f, ElectricSnapshot.EMPTY, 0.0f);
            holdAnchorsAtRest(nodes, camera);
            double energy = cameraEnergy(vehicle, camera);
            assertTrue(Double.isFinite(energy), "camera state must remain finite at step " + step);
            assertTrue(energy <= initialEnergy * 1.05,
                    "a passive camera must not amplify the perturbation at step " + step);
            for (int beam = 0; beam < vehicle.normalBeams.count; beam++) {
                assertFalse(vehicle.normalBeams.broken[beam], "small motion must not break a camera attachment");
                assertEquals(vehicle.normalBeams.baseRestLength[beam], vehicle.normalBeams.restLength[beam],
                        "the small perturbation must remain elastic");
            }
        }
        assertTrue(cameraEnergy(vehicle, camera) < initialEnergy * 1.0e-4,
                "camera motion should decay over the two-second controlled run");
    }

    @Test
    void createsPhysicalCameraNodeAndSixBeams() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        for (int i = 1; i <= 6; i++) {
            vehicle.addNode(new PhysicsSpecs.NodeSpec(
                    "n" + i, i, 0.0f, 0.0f, 10.0f,
                    0.5f, -1.0f, 0, false, false, List.of()));
        }
        JsonArray cameras = JsonParser.parseString("""
                [
                  ["type", "x", "y", "z", "fov", "id1:", "id2:", "id3:", "id4:", "id5:", "id6:"],
                  {"nodeWeight":1.24,"beamSpring":46000,"beamDamp":435},
                  ["hood",0.0,-0.5,1.2,65,"n1","n2","n3","n4","n5","n6"],
                  ["driver",0.2,0.1,1.1,55,"n1","n2","n3","n4","n5","n6"]
                ]
                """).getAsJsonArray();
        JBeamAssembler.PartEntry entry = new JBeamAssembler.PartEntry(
                new JsonObject(), 7, "body", new SlotTransform(), new HashMap<>());

        JBeamCameraParser.parseInternal(cameras, vehicle, entry);

        assertEquals(8, vehicle.nodes.count);
        assertEquals(12, vehicle.normalBeams.count);
        VehicleCameraData.InternalCamera preferred = vehicle.cameras.preferredInternal();
        assertNotNull(preferred);
        assertEquals("driver", preferred.type());
        assertEquals(55.0f, preferred.fov());
    }

    @Test
    void readsRefNodesAndExteriorCameraMetadata() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        for (String name : List.of("ref", "back", "left", "up")) {
            vehicle.addNode(new PhysicsSpecs.NodeSpec(
                    name, 0.0f, 0.0f, 0.0f, 1.0f,
                    0.5f, -1.0f, 0, false, false, List.of()));
        }
        JsonObject part = JsonParser.parseString("""
                {
                  "refNodes":[
                    ["ref:","back:","left:","up:"],
                    ["ref","back","left","up"]
                  ],
                  "cameraExternal":{
                    "distance":7.5,
                    "offset":{"x":1.0,"y":2.0,"z":3.0}
                  }
                }
                """).getAsJsonObject();
        JBeamAssembler.PartEntry entry = new JBeamAssembler.PartEntry(
                part, 0, "body", new SlotTransform(), new HashMap<>());

        JBeamCameraParser.parseMetadata(part, vehicle, entry);

        assertNotNull(vehicle.cameras.refNodes());
        VehicleCameraData.ExternalCamera external = vehicle.cameras.exteriorFallback();
        assertNotNull(external);
        assertEquals(7.5f, external.distance());
        assertEquals(1.0f, external.offsetX());
        assertEquals(3.0f, external.offsetY());
        assertEquals(-2.0f, external.offsetZ());
    }

    private static SoftBodyVehicle anchoredCameraVehicle() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        // Original unit-octahedron supports, unrelated to stock vehicle geometry.
        float[][] anchors = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (int i = 0; i < anchors.length; i++) {
            vehicle.addNode(new PhysicsSpecs.NodeSpec(
                    "anchor" + i, anchors[i][0], anchors[i][1], anchors[i][2], 100,
                    0.5f, -1, 0, false, false, List.of()));
        }
        return vehicle;
    }

    private static void parseCameras(SoftBodyVehicle vehicle, String json) {
        JBeamAssembler.PartEntry entry = new JBeamAssembler.PartEntry(
                new JsonObject(), 0, "syntheticCamera", new SlotTransform(), new HashMap<>());
        JBeamCameraParser.parseInternal(JsonParser.parseString(json).getAsJsonArray(), vehicle, entry);
    }

    private static void assertProfile(BeamContainer beams, int start,
                                      float spring, float damp, float deform, float strength) {
        for (int beam = start; beam < start + 6; beam++) {
            assertEquals(spring, beams.spring[beam]);
            assertEquals(damp, beams.damp[beam]);
            assertEquals(deform, beams.deform[beam]);
            assertEquals(strength, beams.strength[beam]);
        }
    }

    private static void holdAnchorsAtRest(NodeContainer nodes, int camera) {
        for (int node = 0; node < camera; node++) {
            nodes.posX[node] = nodes.baseX[node];
            nodes.posY[node] = nodes.baseY[node];
            nodes.posZ[node] = nodes.baseZ[node];
            nodes.velX[node] = nodes.velY[node] = nodes.velZ[node] = 0;
        }
    }

    private static double cameraEnergy(SoftBodyVehicle vehicle, int camera) {
        NodeContainer nodes = vehicle.nodes;
        double vx = nodes.velX[camera], vy = nodes.velY[camera], vz = nodes.velZ[camera];
        double energy = 0.5 * nodes.mass[camera] * (vx * vx + vy * vy + vz * vz);
        BeamContainer beams = vehicle.normalBeams;
        for (int beam = 0; beam < beams.count; beam++) {
            int first = beams.node1[beam], second = beams.node2[beam];
            double dx = nodes.posX[first] - nodes.posX[second];
            double dy = nodes.posY[first] - nodes.posY[second];
            double dz = nodes.posZ[first] - nodes.posZ[second];
            double extension = Math.sqrt(dx * dx + dy * dy + dz * dz) - beams.restLength[beam];
            energy += 0.5 * beams.spring[beam] * extension * extension;
        }
        return energy;
    }
}

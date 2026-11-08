package me.mzy.tawami.visuals.model;

import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import org.joml.Vector3d;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Opt-in user-supplied CCF data; no vehicle assets are distributed. */
class CcfFlexbodyBindingIntegrationTest {
    @Test
    void rookieRearCalipersHaveRotatingLocators() {
        String roots = System.getenv("TAWAMI_CCF_ROOTS");
        Assumptions.assumeTrue(roots != null && !roots.isBlank());
        List<File> files = Arrays.stream(roots.split(";")).map(File::new).toList();
        Map<String, JsonObject> registry = new HashMap<>();
        Map<String, String> config = new HashMap<>();
        assertTrue(JBeamLoader.loadVehicle(files, "ccf", "rookie.pc", registry, config));
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("ccf", config, registry, vehicle));
        FlexbodyContainer flex = vehicle.flexbodies;
        DaeMeshLoader.requireMeshes(files, "ccf", Arrays.asList(Arrays.copyOf(flex.meshName, flex.meshCount)));
        FlexbodyBindingUtil.performBinding(flex, vehicle);
        Vector3d[] rotated = new Vector3d[vehicle.nodes.count];
        for (int node = 0; node < rotated.length; node++) {
            rotated[node] = rotate(restNode(vehicle.nodes, node));
        }
        int offset = 0, rearCalipers = 0;
        for (int mesh = 0; mesh < flex.meshCount; mesh++) {
            String name = flex.meshName[mesh];
            var geometry = name.isEmpty() ? null : DaeMeshLoader.resolveMesh("ccf", name);
            if (geometry == null) continue;
            if (name.contains("caliper")) {
                System.out.println("CCF mesh=" + name + " groups=" + flex.targetGroups[mesh]);
                for (String group : flex.targetGroups[mesh]) {
                    Integer id = flex.groupNameToId.get(group);
                    if (id == null) continue;
                    for (int i = 0; i < flex.groupNodeCounts[id]; i++) {
                        int node = flex.flatGroupNodes[flex.groupNodeOffsets[id] + i];
                        System.out.println("CCF group=" + group + " node=" + vehicle.nodes.names[node]
                                + " rest=" + vehicle.nodes.baseX[node] + "," + vehicle.nodes.baseY[node] + "," + vehicle.nodes.baseZ[node]);
                    }
                }
                int rigid = 0;
                for (int v = offset; v < offset + geometry.vertexCount; v++) {
                    if (!flex.vUseCrossZ[v] && flex.vVzNode[v] < 0) rigid++;
                }
                System.out.println("CCF vertices=" + geometry.vertexCount + " rigid=" + rigid);
                if (flex.targetGroups[mesh].stream().anyMatch(g -> g.startsWith("ccf_hub_R"))) {
                    rearCalipers++;
                    assertEquals(0, rigid, "Rear caliper must follow rotation");
                    double maximumError = 0;
                    for (int v = offset; v < offset + geometry.vertexCount; v++) {
                        Vector3d expected = rotate(new Vector3d(flex.skinnedPosX[v], flex.skinnedPosY[v], flex.skinnedPosZ[v]));
                        maximumError = Math.max(maximumError, expected.distance(skin(flex, v, rotated)));
                    }
                    System.out.println("CCF rear caliper maximum rigid-transform error=" + maximumError);
                    assertTrue(maximumError < 2.0e-6, "Every rear-caliper vertex must follow a compound body rotation");
                }
            }
            if (!name.contains("caliper") && flex.targetGroups[mesh] != null
                    && flex.targetGroups[mesh].stream().anyMatch(g -> g.contains("_RR") || g.contains("_RL"))) {
                int rigid = 0;
                for (int v = offset; v < offset + geometry.vertexCount; v++) {
                    if (!flex.vUseCrossZ[v] && flex.vVzNode[v] < 0) rigid++;
                }
                System.out.println("CCF rear mesh=" + name + " groups=" + flex.targetGroups[mesh]
                        + " vertices=" + geometry.vertexCount + " rigid=" + rigid);
            }
            for (String side : List.of("RR", "RL")) {
                if (flex.targetGroups[mesh] != null && flex.targetGroups[mesh].contains("wheel_" + side)) {
                    verifyIdealWheelSpin(vehicle, mesh, offset, geometry.vertexCount, side);
                }
            }
            offset += geometry.vertexCount;
        }
        assertEquals(2, rearCalipers);
    }

    private static Vector3d restNode(NodeContainer nodes, int node) {
        return new Vector3d(nodes.baseX[node], nodes.baseY[node], nodes.baseZ[node]);
    }

    private static void verifyIdealWheelSpin(SoftBodyVehicle vehicle, int mesh, int offset, int count, String side) {
        WheelContainer wheels = vehicle.wheels;
        Integer wheel = wheels.nameToIndex.get(side);
        assertNotNull(wheel, "Configured rear wheel " + side);
        Vector3d center = restNode(vehicle.nodes, wheels.node1[wheel]);
        Vector3d axis = restNode(vehicle.nodes, wheels.node2[wheel]).sub(center).normalize();
        boolean[] generated = new boolean[vehicle.nodes.count];
        for (int ray = 0; ray < wheels.numRays[wheel]; ray++) {
            int index = wheel * WheelContainer.MAX_RAYS + ray;
            for (int node : new int[]{wheels.hubInnerNodes[index], wheels.hubOuterNodes[index],
                    wheels.tireInnerNodes[index], wheels.tireOuterNodes[index]}) {
                if (node >= 0) generated[node] = true;
            }
        }
        FlexbodyContainer flex = vehicle.flexbodies;
        double maximumError = 0;
        for (int phase = 0; phase < 24; phase++) {
            double angle = phase * Math.PI / 12;
            Vector3d[] positions = new Vector3d[vehicle.nodes.count];
            for (int node = 0; node < positions.length; node++) {
                positions[node] = restNode(vehicle.nodes, node);
                if (generated[node]) spin(positions[node], center, axis, angle);
            }
            for (int vertex = offset; vertex < offset + count; vertex++) {
                assertTrue(flex.vUseCrossZ[vertex] || flex.vVzNode[vertex] >= 0);
                Vector3d expected = spin(new Vector3d(flex.skinnedPosX[vertex], flex.skinnedPosY[vertex],
                        flex.skinnedPosZ[vertex]), center, axis, angle);
                maximumError = Math.max(maximumError, expected.distance(skin(flex, vertex, positions)));
            }
        }
        System.out.println("CCF ideal spin mesh=" + flex.meshName[mesh] + " side=" + side + " maxError=" + maximumError);
        assertTrue(maximumError < 2.0e-6, "Rear wheel binding must preserve ideal circular rotation");
    }

    private static Vector3d spin(Vector3d point, Vector3d center, Vector3d axis, double angle) {
        return point.sub(center).rotateAxis(angle, axis.x, axis.y, axis.z).add(center);
    }

    private static Vector3d rotate(Vector3d point) {
        return point.rotateX(0.7).rotateY(-0.4).rotateZ(1.1).add(12, -3, 7);
    }

    /** Independent CPU evaluation of the shader's non-collapsed positional basis. */
    private static Vector3d skin(FlexbodyContainer flex, int vertex, Vector3d[] positions) {
        Vector3d center = positions[flex.vCenterNode[vertex]];
        Vector3d x = new Vector3d(positions[flex.vVxNode[vertex]]).sub(center);
        Vector3d y = new Vector3d(positions[flex.vVyNode[vertex]]).sub(center);
        Vector3d z = flex.vUseCrossZ[vertex] ? new Vector3d(x).cross(y).normalize()
                : new Vector3d(positions[flex.vVzNode[vertex]]).sub(center);
        return new Vector3d(center).fma(flex.vWeightX[vertex], x)
                .fma(flex.vWeightY[vertex], y).fma(flex.vWeightZ[vertex], z);
    }
}

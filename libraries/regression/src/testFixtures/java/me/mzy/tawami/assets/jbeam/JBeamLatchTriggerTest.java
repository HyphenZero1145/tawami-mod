package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.simulation.physics.CouplerContainer;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.joml.Vector3d;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class JBeamLatchTriggerTest {
    @Test
    void triggerTablesResolveActionsAndFollowTheMovingFrame(@TempDir Path assets) throws IOException {
        JsonObject root = JsonParser.parseString("""
                {
                  "nodes": [
                    ["id", "posX", "posY", "posZ"],
                    ["bodyLatch", 0, 0, 0], ["flapLatch", 0, 0, 0],
                    ["ref", 0, 0, 1], ["side", 1, 0, 1], ["up", 0, 0, 2]
                  ],
                  "controller": [
                    ["fileName"], ["advancedCouplerControl", {"name":"door"}]
                  ],
                  "door": {
                    "couplerNodes": [
                      ["cid1", "cid2", "couplingStartRadius"], ["bodyLatch", "flapLatch", 0.1]
                    ]
                  },
                  "triggers": [
                    ["id", "idRef:", "idX:", "idY:", "type", "size", "baseTranslation"],
                    ["handle", "ref", "side", "up", "box", {"x":0.2,"y":-0.1,"z":0.05}, {"x":0.2}],
                    ["other", "ref", "side", "up", "sphere", 0.2, {}],
                    ["disabled", "ref", "side", "up", "box", {"x":0.2,"y":0.1,"z":0.1}, {}],
                    ["disabled", "ref", "side", "up", "box", {"x":0,"y":0,"z":0}, {}]
                  ],
                  "triggerEventLinks": [
                    ["triggerId:triggers", "action", "targetEventId:events"],
                    ["handle", "action0", "toggle"], ["other", "action0", "other"],
                    ["disabled", "action0", "toggle"]
                  ],
                  "triggers2": [
                    ["id", "idRef:", "idX:", "idY:", "type", "size"],
                    ["newHandle", "ref", "side", "up", "sphere", 0.1],
                    ["unsupportedHandle", "ref", "side", "up", "sphere", 0.1]
                  ],
                  "triggerEventLinks2": [
                    ["triggerId:triggers2", "triggerInput", "inputAction"],
                    ["newHandle", "action0", "toggle"], ["unsupportedHandle", "action0", "unsupported"]
                  ],
                  "events": [
                    ["id", "title", "desc"],
                    ["toggle", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup()"}],
                    ["other", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup(); other()"}]
                  ]
                }
                """).getAsJsonObject();
        Path common = Files.createDirectories(assets.resolve("vehicles/common"));
        Files.writeString(common.resolve("common.interaction.json"), """
                {"fileversion":2,"actions":{
                  "toggle":{"onDown":"controller.getControllerSafe('door').toggleGroup()"},
                  "unsupported":{"onDown":"controller.getControllerSafe('door').toggleGroup()"}
                }}
                """);
        Path model = Files.createDirectories(assets.resolve("vehicles/root"));
        Files.writeString(model.resolve("root.interaction.json"), """
                {"fileversion":2,"actions":{"unsupported":{"onDown":"other()"}}}
                """);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(List.of(assets.toFile()))
                .assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        assertEquals(2, vehicle.latchTriggers().size());
        LatchTrigger trigger = vehicle.latchTriggers().getFirst();
        assertEquals("door", trigger.handle().latchGroup());
        assertTrue(vehicle.latchTriggers().getLast().sphere());

        var ref = new Vector3d(5, 6, 7);
        var x = new Vector3d(5, 7, 7);
        var y = new Vector3d(4, 6, 7);
        var start = new Vector3d(4.95, 6.3, 8);
        var ray = new Vector3d(0, 0, -1);
        var volume = trigger.volume(ref, x, y);
        assertEquals(0.875, volume.hitDistance(start, ray, 2.0), 1e-6);
        assertEquals(6.975, volume.corner(6).z(), 1e-6);
        assertEquals(Double.POSITIVE_INFINITY, volume.hitDistance(start, ray, 0.8));
        assertEquals(Double.POSITIVE_INFINITY, volume.hitDistance(new Vector3d(4.95, 6.7, 8), ray, 2.0));

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(trigger);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
    }

    @Test
    void ccfRookieSideRaysReachTheImportedDoorLatches() {
        verifyExteriorLatches(System.getenv("TAWAMI_CCF_ROOTS"), "ccf", "rookie.pc", 0.68, -0.75,
                "door%sCoupler");
    }

    @Test
    void etkCStageOneSideRaysReachTheImportedDoorLatches() {
        verifyExteriorLatches(System.getenv("TAWAMI_ETKC_ROOTS"), "etkc", "2.0t-stage1.pc", 0.88, -0.61,
                "door_%s_coupler");
    }

    @Test
    void etkCUsesTheInteriorReleaseBeforeTheExteriorHoodCatch() {
        var vehicle = loadVehicle(System.getenv("TAWAMI_ETKC_ROOTS"), "etkc", "2.0t-stage1.pc");
        verifyTrunkTargets(vehicle);
        verifyHoodTargets(vehicle, "f15", "h6", "h7");
    }

    @Test
    void sunburstUsesTheInteriorReleaseBeforeTheExteriorHoodCatch() {
        var vehicle = loadVehicle(System.getenv("TAWAMI_SUNBURST2_ROOTS"), "sunburst2", "sport_S_DCT.pc");
        verifyTrunkTargets(vehicle);
        verifyHoodTargets(vehicle, "f15", "h7", "h8");
    }

    @Test
    void ccfUsesTheInteriorReleaseBeforeTheExteriorHoodCatch() {
        var vehicle = loadVehicle(System.getenv("TAWAMI_CCF_ROOTS"), "ccf", "rookie.pc");
        assertTrue(vehicle.couplers.hasLatchGroup("hoodLatchCoupler"), "Primary CCF hood latch");
        assertTrue(vehicle.nodes.nameToIndex.containsKey("int1"), "CCF interior anchor");
        assertTrue(vehicle.nodes.nameToIndex.containsKey("intb2"), "CCF body anchor");
        verifyHoodTargets(vehicle, "f16", "h7", "h8");
    }

    private static void verifyHoodTargets(SoftBodyVehicle vehicle, String bodyNode, String latchNode, String catchNode) {
        LatchTrigger release = trigger(vehicle, "hood_int");
        LatchTrigger safetyCatch = trigger(vehicle, "hood");
        Vector3d lever = center(vehicle, release);
        assertTrue(Math.abs(lever.x) < 0.79, "Release should sit inside the cabin: " + lever);
        assertTrue(center(vehicle, safetyCatch).z > lever.z, "Catch should sit at the front of the hood");
        assertEquals(release.handle().latchGroup(), safetyCatch.mustReleaseFirst());

        int main = coupler(vehicle, bodyNode, latchNode);
        int secondary = coupler(vehicle, "h4", catchNode);
        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(safetyCatch);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[secondary]);
        vehicle.queueLatchToggle(release);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[main]);
        for (int step = 0; step < 1200; step++) {
            vehicle.solveInternalForces(0.0005f, 1.0f);
        }
        assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[secondary]);
        vehicle.queueLatchToggle(safetyCatch);
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[secondary]);
        for (int step = 0; step < 3000; step++) {
            vehicle.solveInternalForces(0.0005f, 1.0f);
        }
        assertEquals(CouplerContainer.OPEN, vehicle.couplers.state[secondary], "Hood should lift off its catch");
        world.removeVehicle(vehicle);
    }

    private static void verifyTrunkTargets(SoftBodyVehicle vehicle) {
        Vector3d outer = center(vehicle, trigger(vehicle, "trunk"));
        Vector3d inner = center(vehicle, trigger(vehicle, "trunk_int"));
        assertTrue(outer.distance(inner) > 0.05, "The trunk lid has distinct inner and outer controls");
    }

    private static void verifyExteriorLatches(String paths, String model, String pc, double height, double depth,
                                             String expectedGroup) {
        SoftBodyVehicle vehicle = loadVehicle(paths, model, pc);
        assertTrue(vehicle.latchHandles().isEmpty(), "Use the asset's native triggers directly");
        var left = restVolume(vehicle, trigger(vehicle, "door_L_int"));
        var right = restVolume(vehicle, trigger(vehicle, "door_R_int"));
        for (int corner = 0; corner < 8; corner++) {
            Vector3d reflected = left.corner(corner).mul(-1, 1, 1);
            assertTrue(right.corner(corner ^ 2).distance(reflected) < 0.015, "Interior handle box should mirror");
        }
        assertTrue(left.corner(0).lerp(left.corner(7), 0.5).x < center(vehicle, trigger(vehicle, "door_L")).x);
        assertTrue(right.corner(0).lerp(right.corner(7), 0.5).x > center(vehicle, trigger(vehicle, "door_R")).x);
        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        for (String side : new String[]{"L", "R"}) {
            double sign = "L".equals(side) ? 1.0 : -1.0;
            Vector3d from = new Vector3d(sign * 2.2, height, depth);
            Vector3d direction = new Vector3d(-sign, 0, 0);
            LatchTrigger target = null;
            LatchTrigger.Volume closest = null;
            double reach = 3.0;
            for (LatchTrigger trigger : vehicle.latchTriggers()) {
                var volume = trigger.volume(
                        rest(vehicle, trigger.refNode()), rest(vehicle, trigger.xNode()), rest(vehicle, trigger.yNode()));
                if (volume == null) continue;
                double distance = volume.hitDistance(from, direction, reach);
                if (distance < reach) {
                    target = trigger;
                    closest = volume;
                    reach = distance;
                }
            }
            assertNotNull(target, "An exterior ray should reach the " + side + " door handle");
            assertEquals(expectedGroup.formatted(side), target.handle().latchGroup());
            assertTrue(target.handle().pushFrom() >= 0);
            assertTrue(closest.outward().x() * sign > 0.5);

            vehicle.queueLatchToggle(target);
            world.prepareStep(0.0005);
            int flap = target.handle().node();
            int body = target.handle().pushFrom();
            int pair = -1;
            for (int i = 0; i < vehicle.couplers.count; i++) {
                if ((vehicle.couplers.node1[i] == flap && vehicle.couplers.node2[i] == body)
                        || (vehicle.couplers.node2[i] == flap && vehicle.couplers.node1[i] == body)) {
                    pair = i;
                    break;
                }
            }
            assertTrue(pair >= 0);
            assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[pair]);
            String sideSuffix = side.toLowerCase(java.util.Locale.ROOT);
            // CCF's secondary link reaches extension before its stiffer detent stop.
            boolean ccf = "ccf".equals(model);
            int limitFlap = vehicle.nodes.nameToIndex.get((ccf ? "d6" : "d5") + sideSuffix);
            int limitBody = vehicle.nodes.nameToIndex.get((ccf ? "q5" : "f7") + sideSuffix);
            double fullLength = extensionStopLength(vehicle, limitFlap, limitBody);
            double closedLength = live(vehicle, limitFlap).distance(live(vehicle, limitBody));
            assertTrue(fullLength > closedLength);
            for (int step = 0; step < 7000; step++) {
                vehicle.solveInternalForces(0.0005f, 1.0f);
            }
            double heldLength = live(vehicle, limitFlap).distance(live(vehicle, limitBody));
            assertEquals(fullLength, heldLength, 0.07 * (fullLength - closedLength),
                    "The " + side + " door should stay near the authored extension stop");
            assertEquals(CouplerContainer.OPEN, vehicle.couplers.state[pair], "Door should stay unlatched");

            vehicle.queueLatchToggle(target);
            world.prepareStep(0.0005);
            assertEquals(CouplerContainer.LATCHING, vehicle.couplers.state[pair]);
            for (int step = 0; step < 5000 && vehicle.couplers.state[pair] == CouplerContainer.LATCHING; step++) {
                vehicle.solveInternalForces(0.0005f, 1.0f);
            }
            assertEquals(CouplerContainer.ATTACHED, vehicle.couplers.state[pair],
                    "Manual close from full extension should recouple the door within 2.5 seconds");
            vehicle.reset();
        }
        world.removeVehicle(vehicle);
    }

    private static SoftBodyVehicle loadVehicle(String paths, String model, String pc) {
        Assumptions.assumeTrue(paths != null && !paths.isBlank());
        var roots = Arrays.stream(paths.split(";")).map(File::new).toList();
        Map<String, JsonObject> parts = new LinkedHashMap<>();
        var config = JBeamLoader.loadConfiguration(roots, model, pc, parts);
        assertNotNull(config);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle(model, config, parts, vehicle));
        return vehicle;
    }

    private static LatchTrigger trigger(SoftBodyVehicle vehicle, String id) {
        return vehicle.latchTriggers().stream().filter(trigger -> id.equals(trigger.id())).findFirst()
                .orElseThrow(() -> new AssertionError("Missing trigger " + id));
    }

    private static Vector3d center(SoftBodyVehicle vehicle, LatchTrigger trigger) {
        var volume = restVolume(vehicle, trigger);
        return volume.radius() > 0 ? new Vector3d(volume.origin()) : volume.corner(0).lerp(volume.corner(7), 0.5);
    }

    private static LatchTrigger.Volume restVolume(SoftBodyVehicle vehicle, LatchTrigger trigger) {
        var volume = trigger.volume(rest(vehicle, trigger.refNode()), rest(vehicle, trigger.xNode()),
                rest(vehicle, trigger.yNode()));
        assertNotNull(volume);
        return volume;
    }

    private static int coupler(SoftBodyVehicle vehicle, String first, String second) {
        int a = vehicle.nodes.nameToIndex.get(first), b = vehicle.nodes.nameToIndex.get(second);
        for (int i = 0; i < vehicle.couplers.count; i++) {
            int n1 = vehicle.couplers.node1[i], n2 = vehicle.couplers.node2[i];
            if ((n1 == a && n2 == b) || (n1 == b && n2 == a)) return i;
        }
        throw new AssertionError("Missing coupler " + first + " / " + second);
    }

    private static Vector3d rest(SoftBodyVehicle vehicle, int node) {
        return new Vector3d(vehicle.nodes.baseX[node], vehicle.nodes.baseY[node], vehicle.nodes.baseZ[node]);
    }

    private static Vector3d live(SoftBodyVehicle vehicle, int node) {
        return new Vector3d(vehicle.nodes.posX[node], vehicle.nodes.posY[node], vehicle.nodes.posZ[node]);
    }

    private static double extensionStopLength(SoftBodyVehicle vehicle, int flap, int body) {
        var beams = vehicle.boundedBeams;
        for (int i = 0; i < beams.count; i++) {
            if (beams.spring[i] != 0.0f || beams.limitSpring[i] <= 0.0f) continue;
            if ((beams.node1[i] == flap && beams.node2[i] == body)
                    || (beams.node1[i] == body && beams.node2[i] == flap)) {
                return beams.baseRestLength[i] * (1.0 + beams.longBound[i]);
            }
        }
        throw new AssertionError("Missing authored door stop");
    }
}

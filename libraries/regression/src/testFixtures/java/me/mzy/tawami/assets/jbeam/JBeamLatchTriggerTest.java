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

import java.io.File;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class JBeamLatchTriggerTest {
    @Test
    void legacyActionResolvesToTheCorrectGroupAndFollowsTheMovingFrame() {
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
                    ["other", "ref", "side", "up", "sphere", 0.2, {}]
                  ],
                  "triggerEventLinks": [
                    ["triggerId:triggers", "action", "targetEventId:events"],
                    ["handle", "action0", "toggle"], ["other", "action0", "other"]
                  ],
                  "events": [
                    ["id", "title", "desc"],
                    ["toggle", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup()"}],
                    ["other", "", "", {"onDown":"controller.getControllerSafe('door').toggleGroup(); other()"}]
                  ]
                }
                """).getAsJsonObject();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", root), vehicle));
        assertEquals(1, vehicle.latchTriggers().size());
        LatchTrigger trigger = vehicle.latchTriggers().getFirst();
        assertEquals("door", trigger.handle().latchGroup());

        var ref = new Vector3d(5, 6, 7);
        var x = new Vector3d(5, 7, 7);
        var y = new Vector3d(4, 6, 7);
        var start = new Vector3d(5.05, 6.3, 8);
        var ray = new Vector3d(0, 0, -1);
        var hit = trigger.pick(start, ray, 2.0, ref, x, y);
        assertNotNull(hit);
        assertEquals(0.925, hit.distance(), 1e-6);
        assertNull(trigger.pick(start, ray, 0.8, ref, x, y));
        assertNull(trigger.pick(new Vector3d(5.05, 6.7, 8), ray, 2.0, ref, x, y));

        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        vehicle.queueLatchToggle(trigger.handle(), hit.outward());
        world.prepareStep(0.0005);
        assertEquals(CouplerContainer.RELEASED, vehicle.couplers.state[0]);
    }

    @Test
    void ccfRookieSideRaysReachTheImportedDoorLatches() {
        String paths = System.getenv("TAWAMI_CCF_ROOTS");
        Assumptions.assumeTrue(paths != null && !paths.isBlank());
        var roots = Arrays.stream(paths.split(";")).map(File::new).toList();
        Map<String, JsonObject> parts = new LinkedHashMap<>();
        var config = JBeamLoader.loadConfiguration(roots, "ccf", "rookie.pc", parts);
        assertNotNull(config);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("ccf", config, parts, vehicle));
        assertTrue(vehicle.latchHandles().isEmpty(), "Use the asset's legacy triggers directly");
        PhysicsWorld world = new PhysicsWorld();
        world.addVehicle(vehicle);
        for (String side : new String[]{"L", "R"}) {
            double sign = "L".equals(side) ? 1.0 : -1.0;
            Vector3d from = new Vector3d(sign * 2.2, 0.68, -0.75);
            Vector3d direction = new Vector3d(-sign, 0, 0);
            LatchTrigger target = null;
            LatchTrigger.Hit closest = null;
            for (LatchTrigger trigger : vehicle.latchTriggers()) {
                var hit = trigger.pick(from, direction, closest == null ? 3.0 : closest.distance(),
                        rest(vehicle, trigger.refNode()), rest(vehicle, trigger.xNode()), rest(vehicle, trigger.yNode()));
                if (hit != null) {
                    target = trigger;
                    closest = hit;
                }
            }
            assertNotNull(target, "An exterior ray should reach the " + side + " door handle");
            assertEquals("door" + side + "Coupler", target.handle().latchGroup());
            assertTrue(target.handle().pushFrom() >= 0);
            assertTrue(closest.outward().x() * sign > 0.5);

            vehicle.queueLatchToggle(target.handle(), closest.outward());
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
            assertTrue((vehicle.nodes.velX[flap] - vehicle.nodes.velX[body]) * sign > 1.0);
            double initialGap = (vehicle.nodes.posX[flap] - vehicle.nodes.posX[body]) * sign;
            double largestGap = initialGap;
            for (int step = 0; step < 500; step++) {
                vehicle.solveInternalForces(0.0005f, 1.0f);
                largestGap = Math.max(largestGap, (vehicle.nodes.posX[flap] - vehicle.nodes.posX[body]) * sign);
            }
            assertTrue(largestGap - initialGap > 0.01, "Released door should move outward: " + largestGap);
            vehicle.reset();
        }
        world.removeVehicle(vehicle);
    }

    private static Vector3d rest(SoftBodyVehicle vehicle, int node) {
        return new Vector3d(vehicle.nodes.baseX[node], vehicle.nodes.baseY[node], vehicle.nodes.baseZ[node]);
    }
}

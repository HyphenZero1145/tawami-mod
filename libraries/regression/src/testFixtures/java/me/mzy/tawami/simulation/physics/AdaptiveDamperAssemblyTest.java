package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import me.mzy.tawami.assets.material.RelaxedJson;
import org.junit.jupiter.api.Test;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** End-to-end adaptive damper lifecycle coverage with a hand-authored synthetic part. */
class AdaptiveDamperAssemblyTest {

    private static final float TOL = 1.0e-2f;
    private static final String CONTROLLER = "testDamperBank";

    private static final String SYNTHETIC_DAMPER_PART = """
            {
              "nodes": [
                ["id", "posX", "posY", "posZ"],
                ["anchor_A", 0.0, 0.0, 0.0],
                ["slider_A", 0.0, 0.0, -0.3],
                ["anchor_B", 0.8, 0.0, 0.0],
                ["slider_B", 0.8, 0.0, -0.3]
              ],
              "beams": [
                ["id1:", "id2:"],
                {"beamPrecompression":1, "beamType":"|BOUNDED", "beamLongBound":1, "beamShortBound":1},
                {"beamDeform":2000,"beamStrength":25000},
                {"beamLimitSpring":0,"beamLimitDamp":0},
                {"beamSpring":0,"beamDamp":240},
                ["anchor_A", "slider_A", {"name":"link_A", "beamDampFast":90,"beamDampRebound":360,
                                  "beamDampReboundFast":120,"beamDampVelocitySplit":0.4,"dampCutoffHz":60}],
                ["anchor_B", "slider_B", {"name":"link_B", "beamDampFast":90,"beamDampRebound":360,
                                  "beamDampReboundFast":120,"beamDampVelocitySplit":0.4,"dampCutoffHz":60}]
              ],
              "controller": [
                ["fileName"],
                ["drivingDynamics/actuators/adaptiveDampers" {"name":"testDamperBank", "dampBeamNames":["link_A", "link_B"]}]
              ],
              "testDamperBank": {
                "modes": [
                  ["name",    "beamDampCoef", "beamDampFastCoef", "beamDampReboundCoef", "beamDampReboundFastCoef","beamDampVelocitySplitCoef"],
                  ["gentle",  0.65,           0.75,               0.6,                   0.8,                      0.9],
                  ["regular", 1,              1,                  1,                     1,                        1],
                  ["firm",    1.35,           1.1,                1.25,                  1.15,                     1.2]
                ]
              }
            }
            """;

    private static SoftBodyVehicle assembleSyntheticDamperPart() {
        // The production loader cleans this relaxed inline-options syntax before assembly.
        JsonObject root = RelaxedJson.parse(SYNTHETIC_DAMPER_PART);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle(
                "root", Map.of(), Map.of("root", root), vehicle));
        return vehicle;
    }

    @Test
    void controllerIsRegisteredOnlyOnceTheNamedBeamsExist() {
        SoftBodyVehicle vehicle = assembleSyntheticDamperPart();

        assertEquals(2, vehicle.boundedBeams.count);
        assertArrayEquals(new int[]{0}, vehicle.boundedBeams.indicesForName("link_A"));
        assertArrayEquals(new int[]{1}, vehicle.boundedBeams.indicesForName("link_B"));

        assertTrue(vehicle.adaptiveDampers.hasController(CONTROLLER));
        assertEquals(2, vehicle.adaptiveDampers.controller(CONTROLLER).beamIndices().length);
    }

    @Test
    void theAuthoredDampingSurvivesParsingAndAssembly() {
        SoftBeamView beams = new SoftBeamView(assembleSyntheticDamperPart());
        assertEquals(240.0f, beams.damp(0), TOL);
        assertEquals(90.0f, beams.dampFast(0), TOL);
        assertEquals(360.0f, beams.dampRebound(0), TOL);
        assertEquals(120.0f, beams.dampReboundFast(0), TOL);
        assertEquals(0.4f, beams.dampVelocitySplit(0), TOL);
        assertEquals(240.0f, beams.authoredDamp(0), TOL);
        assertEquals(360.0f, beams.authoredDampRebound(0), TOL);
    }

    @Test
    void regularIsTheDefaultAndModeCommandsReachTheBeams() {
        SoftBodyVehicle vehicle = assembleSyntheticDamperPart();
        assertEquals("regular", vehicle.adaptiveDampers.currentMode(CONTROLLER));

        assertTrue(vehicle.adaptiveDampers.applyDamperMode(CONTROLLER, "firm"));
        SoftBeamView beams = new SoftBeamView(vehicle);
        assertEquals(324.0f, beams.damp(0), TOL);
        assertEquals(450.0f, beams.dampRebound(0), TOL);
        assertEquals(0.48f, beams.dampVelocitySplit(0), TOL);

        assertTrue(vehicle.adaptiveDampers.applyDamperMode(CONTROLLER, "gentle"));
        assertEquals(156.0f, beams.damp(0), TOL);
        assertEquals(216.0f, beams.dampRebound(0), TOL);
        assertEquals(0.36f, beams.dampVelocitySplit(0), TOL);
    }

    @Test
    void queuedCommandsAreAppliedByThePhysicsSubstep() {
        SoftBodyVehicle vehicle = assembleSyntheticDamperPart();
        assertTrue(vehicle.adaptiveDampers.setDamperMode(CONTROLLER, "gentle"));

        vehicle.solveInternalForces(1.0f / PhysicsWorld.invPhysicsDT, 1.0f);

        assertEquals("gentle", vehicle.adaptiveDampers.currentMode(CONTROLLER));
        assertEquals(156.0f, new SoftBeamView(vehicle).damp(0), TOL);
    }

    @Test
    void unknownModesAreRejectedAndResetKeepsTheSelection() {
        SoftBodyVehicle vehicle = assembleSyntheticDamperPart();
        assertFalse(vehicle.adaptiveDampers.applyDamperMode(CONTROLLER, "unknown"));
        assertFalse(vehicle.adaptiveDampers.setDamperMode(CONTROLLER, "unknown"));

        vehicle.adaptiveDampers.applyDamperMode(CONTROLLER, "firm");
        float firm = new SoftBeamView(vehicle).damp(0);
        vehicle.reset();
        assertEquals("firm", vehicle.adaptiveDampers.currentMode(CONTROLLER));
        assertEquals(firm, new SoftBeamView(vehicle).damp(0), TOL);
    }

    @Test
    void aPartWithoutControllersAssemblesWithNoActuators() {
        JsonObject plain = JsonParser.parseString("""
                {
                  "nodes": [["id","posX","posY","posZ"], ["a",0,0,0], ["b",1,0,0]],
                  "beams": [["id1:","id2:"], ["a","b"]]
                }
                """).getAsJsonObject();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle("root", Map.of(), Map.of("root", plain), vehicle));

        assertTrue(vehicle.adaptiveDampers.controllerNames().isEmpty());
        assertFalse(vehicle.adaptiveDampers.setDamperMode(CONTROLLER, "firm"));
        assertArrayEquals(new int[0], vehicle.boundedBeams.indicesForName("link_A"));
    }

    /** Small read-only view of the beam state asserted by this fixture. */
    private record SoftBeamView(BoundedBeamContainer beams) {
        SoftBeamView(SoftBodyVehicle vehicle) {
            this(vehicle.boundedBeams);
        }

        float damp(int i) { return beams.damp[i]; }
        float dampFast(int i) { return beams.dampFast[i]; }
        float dampRebound(int i) { return beams.dampRebound[i]; }
        float dampReboundFast(int i) { return beams.dampReboundFast[i]; }
        float dampVelocitySplit(int i) { return beams.dampVelocitySplit[i]; }
        float authoredDamp(int i) { return beams.authoredDamp[i]; }
        float authoredDampRebound(int i) { return beams.authoredDampRebound[i]; }
    }
}

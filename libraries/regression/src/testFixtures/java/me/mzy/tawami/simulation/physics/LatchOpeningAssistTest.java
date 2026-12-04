package me.mzy.tawami.simulation.physics;

import org.joml.Vector3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class LatchOpeningAssistTest {
    @Test
    void axialDriveBalancesForcesAndHoldingSlipsUnderClosingLoad() {
        var vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("body", 1, 2, 0, 3, 0, 0, 1, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("flap", 4, 6, 0, 2, 0, 0, 2, false, false, List.of()));
        vehicle.boundedBeams.addBeam(new PhysicsSpecs.BeamSpec(
                BeamContainer.BEAM_BOUNDED, "body", "flap", null, List.of(), 0, List.of(), 0, false,
                0, 0, 0, 10000, 20000, 1, 0, false, 0,
                0.2f, 0.2f, -1, -1, 0.01f, 20000, 150, -1,
                -1, -1, -1, -1, -1, 0, 0, 0, 0, null), 0, 1, 5);
        var assist = LatchOpeningAssist.find(vehicle, 1);
        assertNotNull(assist);
        var nodes = vehicle.nodes;
        float dt = 0.0005f;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        Vector3d bodyForce = new Vector3d(nodes.forceX[0], nodes.forceY[0], nodes.forceZ[0]);
        Vector3d flapForce = new Vector3d(nodes.forceX[1], nodes.forceY[1], nodes.forceZ[1]);
        assertTrue(flapForce.dot(3, 4, 0) > 0.0);
        assertEquals(0.0, bodyForce.add(flapForce, new Vector3d()).length(), 1e-6);
        Vector3d torque = new Vector3d(1, 2, 0).cross(bodyForce).add(new Vector3d(4, 6, 0).cross(flapForce));
        assertEquals(0.0, torque.length(), 1e-4);

        nodes.posX[1] = 4.6f;
        nodes.posY[1] = 6.8f;
        nodes.forceX[0] = 0;
        nodes.forceY[0] = 0;
        nodes.forceX[1] = -12;
        nodes.forceY[1] = -16;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        assertEquals(nodes.forceX[0] / nodes.mass[0], nodes.forceX[1] / nodes.mass[1], 1e-5);
        assertEquals(nodes.forceY[0] / nodes.mass[0], nodes.forceY[1] / nodes.mass[1], 1e-5);

        nodes.velX[1] = -0.6f;
        nodes.velY[1] = -0.8f;
        assertTrue(assist.apply(nodes, vehicle.boundedBeams, dt));
        assertTrue(nodes.velX[1] + dt * nodes.forceX[1] / nodes.mass[1] < 0);
        nodes.posX[1] = 4.5f;
        nodes.posY[1] = 6.65f;
        assertFalse(assist.apply(nodes, vehicle.boundedBeams, dt));
    }
}

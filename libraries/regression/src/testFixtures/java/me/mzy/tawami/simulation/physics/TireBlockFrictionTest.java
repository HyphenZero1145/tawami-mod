package me.mzy.tawami.simulation.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

class TireBlockFrictionTest {
    private static final float DT = 0.0005f;

    @Test
    void treadDoesNotReduceGripOnBlocks() {
        VoxelSnapshot terrain = new VoxelSnapshot();
        terrain.cacheBlock(VoxelSnapshot.asLong(0, -1, 0), VoxelSnapshot.TYPE_FULL, null);
        CollisionPipeline pipeline = new CollisionPipeline(terrain, new SoftBodyCollisionManager());

        assertEquals(0.0f, speedAfterContact(pipeline, 0.0f, 0.09f));

        float slidingSpeed = speedAfterContact(pipeline, 1.0f, 1.0f);
        assertTrue(slidingSpeed > 0.0f && slidingSpeed < 1.0f);
        assertEquals(slidingSpeed, speedAfterContact(pipeline, 0.0f, 1.0f));
        assertEquals(slidingSpeed, speedAfterContact(pipeline, 0.7f, 1.0f));
    }

    private static float speedAfterContact(CollisionPipeline pipeline, float tread, float speed) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle("test");
        NodeContainer nodes = vehicle.nodes;
        int node = nodes.addNode(new PhysicsSpecs.NodeSpec(
                "tire", 0.25f, 0.000025f, 0.25f, 1.0f, 1.0f, 0.8f, 0, true, false, List.of()));
        nodes.bindToTire(node, 0);
        nodes.prevPosX[node] = nodes.posX[node];
        nodes.prevPosY[node] = nodes.posY[node];
        nodes.prevPosZ[node] = nodes.posZ[node];
        nodes.posX[node] += speed * DT;
        nodes.posY[node] -= 0.1f * DT;
        nodes.velX[node] = speed;
        nodes.velY[node] = -0.1f;

        WheelContainer wheels = vehicle.wheels;
        wheels.count = 1;
        wheels.frictionCoef[0] = 1.0f;
        wheels.slidingFrictionCoef[0] = 0.8f;
        wheels.noLoadCoef[0] = 1.0f;
        wheels.fullLoadCoef[0] = 1.0f;
        wheels.stribeckVelMult[0] = 1.0f;
        wheels.stribeckExponent[0] = 1.75f;
        wheels.treadCoef[0] = tread;

        pipeline.solveEnvironmentCollisions(vehicle, DT);
        return nodes.velX[node];
    }
}

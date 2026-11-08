// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Lifecycle checks for the opt-in delayed-contact stage used by PhysicsWorld. */
class DelayedContactStageTest {
    private static final float DT = 0.0005f;

    @Test
    void physicsWorldCreatesTheStageOnlyWhenThePropertyIsEnabled() {
        String previous = System.getProperty(DelayedContactStage.ENABLE_PROPERTY);
        try {
            System.clearProperty(DelayedContactStage.ENABLE_PROPERTY);
            assertNull(new PhysicsWorld().delayedContactStage());
            System.setProperty(DelayedContactStage.ENABLE_PROPERTY, "true");
            assertNotNull(new PhysicsWorld().delayedContactStage());
        } finally {
            if (previous == null) System.clearProperty(DelayedContactStage.ENABLE_PROPERTY);
            else System.setProperty(DelayedContactStage.ENABLE_PROPERTY, previous);
        }
    }

    @Test
    void preparesAfterRebuildAndAppliesAfterInternalMotion() {
        SoftBodyVehicle point = pointVehicle();
        SoftBodyVehicle triangle = triangleVehicle();
        List<SoftBodyVehicle> vehicles = List.of(point, triangle);
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        DelayedContactStage stage = new DelayedContactStage(new VoxelSnapshot(), manager);

        // First substep has no candidates yet: this is the empty seed step.
        stage.beginSubstep(vehicles, DT);
        assertEquals(0L, stage.applyAfterInternal(vehicles, DT));

        // The candidate rebuild feeds one point-triangle pair.
        stage.beginCandidateRebuild();
        CollisionCandidateBuffer buffer = new CollisionCandidateBuffer();
        assertTrue(buffer.add(point, 0, triangle, 0, 1, 2));
        stage.appendGeneratedCandidate(buffer);
        assertEquals(1, manager.contactCount.get());
        assertEquals(1, stage.candidateCount());

        // Preparation sees the previous (static) segment and records the contact;
        // internal forces then move the point through the face before apply.
        stage.beginSubstep(vehicles, DT);
        point.nodes.prevPosZ[0] = 0.01f;
        point.nodes.posZ[0] = -0.02f;
        point.nodes.velZ[0] = -2.0f;
        long stats = stage.applyAfterInternal(vehicles, DT);

        assertEquals(1L, (stats >>> CollisionPipeline.NARROW_STAT_BITS) & CollisionPipeline.NARROW_STAT_MASK);
        assertTrue(point.nodes.posZ[0] > 0.0f, "the delayed response must push the point back to its side");

        // Rebuilding keeps an eligible active identity instead of dropping it.
        stage.beginCandidateRebuild();
        assertEquals(1, manager.contactCount.get());
        assertEquals(1, stage.candidateCount());

        // A changed vehicle list must reset the stage and the contact list.
        stage.beginSubstep(List.of(point), DT);
        assertEquals(0, manager.contactCount.get());
        assertEquals(0L, stage.applyAfterInternal(List.of(point), DT));
    }

    private static SoftBodyVehicle pointVehicle() {
        SoftBodyVehicle point = new SoftBodyVehicle(null);
        point.globalNodeOffset = 0;
        point.nodes.count = 1;
        point.nodes.mass[0] = 1.0f;
        point.nodes.collision[0] = true;
        point.nodes.friction[0] = 0.0f;
        point.nodes.slidingFriction[0] = 0.0f;
        point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
        point.nodes.posY[0] = point.nodes.prevPosY[0] = 0.25f;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = 0.01f;
        return point;
    }

    private static SoftBodyVehicle triangleVehicle() {
        SoftBodyVehicle triangle = new SoftBodyVehicle(null);
        triangle.globalNodeOffset = 1_000;
        triangle.nodes.count = 3;
        for (int i = 0; i < 3; i++) {
            triangle.nodes.mass[i] = 1.0f;
            triangle.nodes.collision[i] = true;
            triangle.nodes.friction[i] = 0.0f;
            triangle.nodes.slidingFriction[i] = 0.0f;
        }
        triangle.nodes.posX[1] = triangle.nodes.prevPosX[1] = 1.0f;
        triangle.nodes.posY[2] = triangle.nodes.prevPosY[2] = 1.0f;
        triangle.triangles.count = 1;
        triangle.triangles.node1[0] = 0;
        triangle.triangles.node2[0] = 1;
        triangle.triangles.node3[0] = 2;
        triangle.triangles.collision[0] = true;
        return triangle;
    }
}

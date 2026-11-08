// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Regression checks for E8 geometry repairs and its explicit delayed-detection boundary. */
class CollisionE8ReviewTest {
    private static final float DT = 0.0005f;

    @Test
    void historicalOrdinaryContactDoesNotPushPointAfterItHasLeftFiniteTriangle() {
        Fixture delayed = new Fixture(0.74f, 0.25f, 0.01f);
        DelayedContactBatch batch = delayed.prepare();
        assertTrue(batch.active[0]);
        // Move 3 cm sideways, beyond even the baseline's barycentric tolerance.
        delayed.point.nodes.posX[0] = 0.77f;
        delayed.pipeline.applyDelayedContacts(delayed.vehicles, batch, DT, 0);
        assertEquals(0.01f, delayed.point.nodes.posZ[0]);
        assertFalse(batch.active[0]);

        Fixture live = new Fixture(0.74f, 0.25f, 0.01f);
        live.point.nodes.posX[0] = 0.77f;
        live.pipeline.solveSoftBodyContacts(live.vehicles, DT);
        assertEquals(0.01f, live.point.nodes.posZ[0]);
        System.out.printf("E8 edge: delayed point z=%.8f, live z=%.8f%n",
                delayed.point.nodes.posZ[0], live.point.nodes.posZ[0]);
    }

    @Test
    void currentWeightsPreserveAngularMomentumWhilePointRemainsInsideFace() {
        Fixture delayed = new Fixture(0.25f, 0.25f, 0.01f);
        DelayedContactBatch batch = delayed.prepare();
        delayed.point.nodes.posX[0] = 0.27f;
        delayed.point.nodes.velZ[0] = -1.0f;
        float before = angularMomentumY(delayed);
        delayed.pipeline.applyDelayedContacts(delayed.vehicles, batch, DT, 0);
        float delayedError = angularMomentumY(delayed) - before;
        assertEquals(0.0f, delayedError, 1e-6f);

        Fixture live = new Fixture(0.25f, 0.25f, 0.01f);
        live.point.nodes.posX[0] = 0.27f;
        live.point.nodes.velZ[0] = -1.0f;
        float liveBefore = angularMomentumY(live);
        live.pipeline.solveSoftBodyContacts(live.vehicles, DT);
        float liveError = angularMomentumY(live) - liveBefore;
        assertEquals(0.0f, liveError, 1e-6f);
        System.out.printf("E8 angular momentum error: delayed=%.8f, live=%.8f%n", delayedError, liveError);
    }

    @Test
    void historicalSweptContactUsesCurrentWeightsWhileStillInsideFace() {
        Fixture delayed = new Fixture(0.25f, 0.25f, -0.01f);
        delayed.point.nodes.prevPosZ[0] = 0.01f;
        DelayedContactBatch batch = delayed.prepare();
        assertTrue(batch.swept[0]);
        delayed.point.nodes.posX[0] = 0.27f;
        delayed.point.nodes.velZ[0] = -1.0f;
        float before = angularMomentumY(delayed);
        delayed.pipeline.applyDelayedContacts(delayed.vehicles, batch, DT, 0);
        assertEquals(before, angularMomentumY(delayed), 1e-6f);
        assertTrue(batch.appliedCount > 0);
        assertEquals(0.27f, batch.weightB[0], 1e-6f);
    }

    @Test
    void provenHistoricalSweepIsNotLostWhenPointSlidesOutOfFaceBeforeApply() {
        Fixture delayed = new Fixture(0.74f, 0.25f, -0.01f);
        delayed.point.nodes.prevPosZ[0] = 0.01f;
        DelayedContactBatch batch = delayed.prepare();
        assertTrue(batch.swept[0]);
        float hitWeight = batch.weightB[0];
        delayed.point.nodes.posX[0] = 0.77f;
        delayed.point.nodes.velZ[0] = -1.0f;
        delayed.pipeline.applyDelayedContacts(delayed.vehicles, batch, DT, 0);
        assertEquals(1, batch.appliedCount);
        assertEquals(hitWeight, batch.weightB[0]);
        assertTrue(delayed.point.nodes.posZ[0] > -0.01f);
    }

    @Test
    void newContactInsideCurrentThicknessIsNotSolvedUntilNextSubstep() {
        Fixture delayed = new Fixture(0.25f, 0.25f, 0.031f);
        DelayedContactBatch batch = delayed.prepare();
        assertFalse(batch.active[0]);
        delayed.point.nodes.posZ[0] = 0.024f;
        delayed.point.nodes.velZ[0] = -14.0f;
        delayed.pipeline.applyDelayedContacts(delayed.vehicles, batch, DT, 0);
        assertEquals(0.024f, delayed.point.nodes.posZ[0]);
        assertEquals(-14.0f, delayed.point.nodes.velZ[0]);

        Fixture live = new Fixture(0.25f, 0.25f, 0.031f);
        live.point.nodes.posZ[0] = 0.024f;
        live.point.nodes.velZ[0] = -14.0f;
        live.pipeline.solveSoftBodyContacts(live.vehicles, DT);
        assertTrue(live.point.nodes.posZ[0] > 0.024f);
        assertTrue(live.point.nodes.velZ[0] > -14.0f);
    }

    private static float angularMomentumY(Fixture fixture) {
        float sum = 0;
        for (SoftBodyVehicle vehicle : fixture.vehicles) {
            NodeContainer n = vehicle.nodes;
            for (int i = 0; i < n.count; i++) {
                sum += n.mass[i] * (n.posZ[i] * n.velX[i] - n.posX[i] * n.velZ[i]);
            }
        }
        return sum;
    }

    private static final class Fixture {
        final SoftBodyVehicle point = new SoftBodyVehicle(null);
        final SoftBodyVehicle triangle = new SoftBodyVehicle(null);
        final List<SoftBodyVehicle> vehicles = List.of(point, triangle);
        final CollisionPipeline pipeline;

        Fixture(float x, float y, float z) {
            point.nodes.count = 1;
            triangle.nodes.count = 3;
            triangle.globalNodeOffset = 1000;
            for (SoftBodyVehicle vehicle : vehicles) {
                for (int i = 0; i < vehicle.nodes.count; i++) {
                    vehicle.nodes.mass[i] = 1;
                    vehicle.nodes.friction[i] = vehicle.nodes.slidingFriction[i] = 0;
                }
            }
            point.nodes.posX[0] = point.nodes.prevPosX[0] = x;
            point.nodes.posY[0] = point.nodes.prevPosY[0] = y;
            point.nodes.posZ[0] = point.nodes.prevPosZ[0] = z;
            triangle.nodes.posX[1] = triangle.nodes.prevPosX[1] = 1;
            triangle.nodes.posY[2] = triangle.nodes.prevPosY[2] = 1;
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            manager.addContact(point, 0, triangle, 0, 1, 2);
            pipeline = new CollisionPipeline(new VoxelSnapshot(), manager,
                    CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512);
        }

        DelayedContactBatch prepare() {
            CollisionGeometrySnapshot snapshot = new CollisionGeometrySnapshot(vehicles);
            snapshot.capture(false);
            DelayedContactBatch batch = new DelayedContactBatch();
            pipeline.prepareDelayedContacts(snapshot, batch, DT, 0);
            return batch;
        }
    }
}

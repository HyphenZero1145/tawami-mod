// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class DelayedCandidateCacheTest {
    @Test
    void onlyActiveEntriesCarrySidesAcrossGeneratedCandidateReordering() {
        Fixture fixture = new Fixture();
        for (int node = 0; node < 3; node++) fixture.add(node);
        DelayedContactBatch batch = activeBatch(fixture.manager, 1);
        batch.side[1] = -1.0f;
        fixture.cache.captureActive(fixture.manager, batch);
        fixture.cache.beginRebuild(fixture.manager);
        assertEquals(1, fixture.cache.carried);
        assertEquals(1, fixture.manager.contactCount.get());
        CollisionCandidateBuffer source = fixture.buffer(2, 1, 0);
        fixture.cache.appendGenerated(fixture.manager, source);
        assertEquals(3, fixture.manager.contactCount.get());
        assertEquals(1, fixture.manager.contactNodeId[0]);
        assertEquals(-1.0f, fixture.manager.contactSide(0));
        assertEquals(2, fixture.manager.contactNodeId[1]);
        assertEquals(0.0f, fixture.manager.contactSide(1));
        assertEquals(0, fixture.manager.contactNodeId[2]);
        assertEquals(2, fixture.cache.generated);
        assertEquals(0L, fixture.cache.dropped);
    }

    @Test
    void eitherVehicleResetDiscardsTheActiveEntry() {
        Fixture fixture = new Fixture();
        fixture.add(0);
        fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0));
        fixture.point.collisionResetRevision++;
        fixture.cache.beginRebuild(fixture.manager);
        assertEquals(0, fixture.manager.contactCount.get());
        assertEquals(0, fixture.cache.carried);
        assertEquals(0L, fixture.cache.dropped);

        fixture.add(0);
        fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0));
        fixture.triangle.collisionResetRevision++;
        fixture.cache.beginRebuild(fixture.manager);
        assertEquals(0, fixture.manager.contactCount.get());
        assertEquals(0, fixture.cache.carried);
    }

    @Test
    void generatedDuplicatesKeepMaximumMultiplicityAcrossMultipleBuffersAndEpochs() {
        Fixture fixture = new Fixture();
        fixture.add(0); fixture.add(0);
        fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0, 1));
        fixture.cache.beginRebuild(fixture.manager);
        fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0));
        fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0, 0, 1, 1));
        assertEquals(5, fixture.manager.contactCount.get());
        assertEquals(2, fixture.cache.carried);
        assertEquals(3, fixture.cache.generated);
        assertEquals(0L, fixture.cache.dropped);

        fixture.cache.beginRebuild(fixture.manager);
        fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0));
        assertEquals(2, fixture.manager.contactCount.get(), "two old occurrences remain despite only one new occurrence");
        assertEquals(2, fixture.cache.carried);
        assertEquals(0, fixture.cache.generated);
        assertEquals(0L, fixture.cache.dropped);
    }

    @Test
    void capacityAndSourceDropsAreCountedWithoutOverflowingTheManager() {
        Fixture fixture = new Fixture();
        for (int id = 0; id < SoftBodyCollisionManager.MAX_CONTACTS; id++) fixture.add(0);
        DelayedContactBatch batch = activeBatch(fixture.manager);
        for (int id = 0; id < batch.count; id++) markActive(fixture.manager, batch, id);
        fixture.cache.captureActive(fixture.manager, batch);
        fixture.cache.beginRebuild(fixture.manager);
        CollisionCandidateBuffer source = fixture.buffer();
        for (int id = 0; id < SoftBodyCollisionManager.MAX_CONTACTS; id++) {
            assertTrue(source.add(fixture.point, 1, fixture.triangle, 0, 1, 2));
        }
        assertFalse(source.add(fixture.point, 1, fixture.triangle, 0, 1, 2));
        fixture.cache.appendGenerated(fixture.manager, source);
        assertEquals(SoftBodyCollisionManager.MAX_CONTACTS, fixture.manager.contactCount.get());
        assertEquals(SoftBodyCollisionManager.MAX_CONTACTS, fixture.cache.carried);
        assertEquals(0, fixture.cache.generated);
        assertEquals(SoftBodyCollisionManager.MAX_CONTACTS + 1L, fixture.cache.dropped);
    }

    @Test
    void globalOffsetsCanBeReassignedButOutOfRangeAndInvalidLocalIdsAreRejected() {
        Fixture fixture = new Fixture();
        fixture.add(0);
        fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0));
        fixture.point.globalNodeOffset = 100;
        fixture.triangle.globalNodeOffset = 32_765;
        fixture.cache.beginRebuild(fixture.manager);
        fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0));
        assertEquals(1, fixture.manager.contactCount.get());
        assertEquals(0, fixture.cache.generated);
        fixture.triangle.globalNodeOffset++;
        assertThrows(IllegalArgumentException.class, () -> fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0)));
        fixture.triangle.globalNodeOffset = 1_000;
        assertThrows(IllegalArgumentException.class, () -> fixture.cache.appendGenerated(fixture.manager, fixture.buffer(-1)));
    }

    @Test
    void zeroPackedKeyIsAValidSeedAndGeneratedDuplicatesRemain() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = 1;
        vehicle.nodes.collision[0] = vehicle.nodes.selfCollision[0] = true;
        vehicle.triangles.count = 1;
        vehicle.triangles.collision[0] = true;
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        assertTrue(manager.addContact(vehicle, 0, vehicle, 0, 0, 0));
        DelayedContactBatch batch = activeBatch(manager, 0);
        DelayedCandidateCache cache = new DelayedCandidateCache();
        cache.captureActive(manager, batch);
        cache.beginRebuild(manager);
        CollisionCandidateBuffer source = new CollisionCandidateBuffer();
        source.reset(vehicle);
        source.add(vehicle, 0, vehicle, 0, 0, 0);
        source.add(vehicle, 0, vehicle, 0, 0, 0);
        cache.appendGenerated(manager, source);
        assertEquals(2, manager.contactCount.get());
        assertEquals(1, cache.generated);
    }

    @Test
    void fullDistinctSeedTableMatchesReverseGeneratedOrderWithoutDrops() {
        Fixture fixture = new Fixture();
        fixture.point.nodes.count = SoftBodyCollisionManager.MAX_CONTACTS;
        fixture.point.nodes.collision = new boolean[fixture.point.nodes.count];
        java.util.Arrays.fill(fixture.point.nodes.collision, true);
        fixture.triangle.globalNodeOffset = 32_765;
        for (int node = 0; node < SoftBodyCollisionManager.MAX_CONTACTS; node++) fixture.add(node);
        DelayedContactBatch batch = activeBatch(fixture.manager);
        for (int id = 0; id < batch.count; id++) markActive(fixture.manager, batch, id);
        fixture.cache.captureActive(fixture.manager, batch);
        fixture.cache.beginRebuild(fixture.manager);
        CollisionCandidateBuffer source = fixture.buffer();
        for (int node = SoftBodyCollisionManager.MAX_CONTACTS - 1; node >= 0; node--) {
            assertTrue(source.add(fixture.point, node, fixture.triangle, 0, 1, 2));
        }
        fixture.cache.appendGenerated(fixture.manager, source);
        assertEquals(SoftBodyCollisionManager.MAX_CONTACTS, fixture.manager.contactCount.get());
        assertEquals(SoftBodyCollisionManager.MAX_CONTACTS, fixture.cache.carried);
        assertEquals(0, fixture.cache.generated);
        assertEquals(0L, fixture.cache.dropped);
    }

    @Test
    void disabledPointBrokenOrDisabledFaceAndRemappedFaceStopCarrying() {
        for (int fault = 0; fault < 4; fault++) {
            Fixture fixture = new Fixture();
            fixture.add(0);
            fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0));
            switch (fault) {
                case 0 -> fixture.point.nodes.collision[0] = false;
                case 1 -> fixture.triangle.triangles.collision[0] = false;
                case 2 -> fixture.triangle.triangles.broken[0] = true;
                case 3 -> {
                    fixture.triangle.triangles.node2[0] = 2;
                    fixture.triangle.triangles.node3[0] = 1;
                }
                default -> throw new AssertionError("Unexpected test fault");
            }
            fixture.cache.beginRebuild(fixture.manager);
            assertEquals(0, fixture.manager.contactCount.get(), "eligibility fault " + fault);
            assertEquals(0, fixture.cache.carried);
            assertEquals(0L, fixture.cache.dropped, "eligibility invalidation is not a capacity drop");
        }
    }

    @Test
    void sameVehiclePointMustStillAllowSelfCollision() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = 4;
        vehicle.nodes.collision[3] = vehicle.nodes.selfCollision[3] = true;
        vehicle.triangles.count = 1;
        vehicle.triangles.node1[0] = 0;
        vehicle.triangles.node2[0] = 1;
        vehicle.triangles.node3[0] = 2;
        vehicle.triangles.collision[0] = true;
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        assertTrue(manager.addContact(vehicle, 3, vehicle, 0, 1, 2));
        DelayedCandidateCache cache = new DelayedCandidateCache();
        cache.captureActive(manager, activeBatch(manager, 0));
        vehicle.nodes.selfCollision[3] = false;
        cache.beginRebuild(manager);
        assertEquals(0, manager.contactCount.get());
        assertEquals(0, cache.carried);
    }

    @Test
    void duplicateFaceCarryRequiresAtLeastOneMatchingEligibleFace() {
        Fixture fixture = new Fixture();
        fixture.triangle.triangles.count = 2;
        fixture.triangle.triangles.node1[1] = 0;
        fixture.triangle.triangles.node2[1] = 1;
        fixture.triangle.triangles.node3[1] = 2;
        fixture.triangle.triangles.collision[1] = true;
        fixture.add(0);
        fixture.cache.captureActive(fixture.manager, activeBatch(fixture.manager, 0));
        fixture.triangle.triangles.broken[0] = true;
        fixture.cache.beginRebuild(fixture.manager);
        assertEquals(1, fixture.cache.carried, "a later matching unbroken face still qualifies");
        fixture.triangle.triangles.broken[1] = true;
        fixture.cache.beginRebuild(fixture.manager);
        assertEquals(0, fixture.cache.carried, "no eligible matching face may leave a permanent contact");
    }

    @Test
    void staleBatchIdentityCountAndAppendBeforeBeginAreRejected() {
        Fixture fixture = new Fixture();
        fixture.add(0);
        DelayedContactBatch batch = new DelayedContactBatch();
        assertThrows(IllegalArgumentException.class, () -> fixture.cache.captureActive(fixture.manager, batch));
        assertThrows(IllegalStateException.class, () -> fixture.cache.appendGenerated(fixture.manager, fixture.buffer(0)));
    }

    private static DelayedContactBatch activeBatch(SoftBodyCollisionManager manager, int... ids) {
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.beginStep(manager.contactCount.get(), 0L);
        for (int id : ids) markActive(manager, batch, id);
        return batch;
    }

    private static void markActive(SoftBodyCollisionManager manager, DelayedContactBatch batch, int id) {
        batch.active[id] = true;
        batch.side[id] = -1.0f;
        batch.pointRevision[id] = manager.contactNodeVeh[id].collisionResetRevision;
        batch.triangleRevision[id] = manager.contactTriVeh[id].collisionResetRevision;
    }

    private static final class Fixture {
        final SoftBodyVehicle point = new SoftBodyVehicle(null), triangle = new SoftBodyVehicle(null);
        final SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        final DelayedCandidateCache cache = new DelayedCandidateCache();

        Fixture() {
            point.nodes.count = triangle.nodes.count = 3;
            for (int node = 0; node < point.nodes.count; node++) point.nodes.collision[node] = true;
            triangle.globalNodeOffset = 1_000;
            triangle.triangles.count = 1;
            triangle.triangles.node1[0] = 0;
            triangle.triangles.node2[0] = 1;
            triangle.triangles.node3[0] = 2;
            triangle.triangles.collision[0] = true;
        }

        void add(int node) { assertTrue(manager.addContact(point, node, triangle, 0, 1, 2)); }

        CollisionCandidateBuffer buffer(int... nodes) {
            CollisionCandidateBuffer result = new CollisionCandidateBuffer();
            result.reset(triangle);
            for (int node : nodes) assertTrue(result.add(point, node, triangle, 0, 1, 2));
            return result;
        }
    }
}

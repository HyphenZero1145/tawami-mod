package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CollisionDelayedResponseTest {
    private static final float DT = 0.0005f;
    private static final CollisionPipeline.SoftContactMode MODE =
            CollisionPipeline.SoftContactMode.BUFFERED_PARALLEL_512;

    @Test
    void staleGeometryCanCrossUndetectedThenHistoricalSweepIsCorrectedAfterIntegration() {
        Fixture f = separatedFixture(0.06f);
        CollisionGeometrySnapshot snapshot = f.snapshot();
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.collectMetrics = true;

        snapshot.capture(false);
        long firstDetection = f.pipeline.prepareDelayedContacts(snapshot, batch, DT, 0L);
        assertEquals(0, resolved(firstDetection));
        assertFalse(batch.active[0]);

        // Simulate the internal-force stage moving the point completely through
        // the triangle. The prepared batch has no entry and application must not
        // rescan candidates or retroactively catch this first crossing.
        f.point.nodes.prevPosZ[0] = 0.06f;
        f.point.nodes.posZ[0] = -0.06f;
        f.point.nodes.velZ[0] = -2.0f;
        long firstApply = f.pipeline.applyDelayedContacts(f.vehicles(), batch, DT, 0L);
        assertEquals(0, resolved(firstApply));
        assertEquals(-0.06f, f.point.nodes.posZ[0]);

        // The next prepare sees the prior segment and records a swept contact.
        snapshot.capture(false);
        long secondDetection = f.pipeline.prepareDelayedContacts(snapshot, batch, DT, 1L);
        assertEquals(1, resolved(secondDetection));
        assertTrue(batch.active[0]);
        assertTrue(batch.swept[0]);
        assertEquals(1.0f, f.manager.contactSide(0));

        // Internal integration continues to push the point into the triangle.
        // Applying the saved contact uses current geometry and velocity while
        // retaining the historical side and barycentric weights.
        f.point.nodes.prevPosZ[0] = -0.06f;
        f.point.nodes.posZ[0] = -0.12f;
        f.point.nodes.velX[0] = 0.7f;
        f.point.nodes.velY[0] = -0.4f;
        f.point.nodes.velZ[0] = -2.0f;
        float momentumZBefore = momentumZ(f);
        long secondApply = f.pipeline.applyDelayedContacts(f.vehicles(), batch, DT, 1L);
        assertEquals(1, resolved(secondApply));
        assertEquals(1L, batch.appliedCount);
        assertEquals(0L, batch.invalidCount);
        assertTrue(batch.maxPush > 0.0f);
        assertTrue(batch.maxResidual < 1.0e-5f, "the projected contact should remove its normal residual");
        assertTrue(f.point.nodes.posZ[0] > -0.12f, "point must be pushed back toward its captured side");
        float triangleNormalVelocity = batch.weightA[0] * f.triangle.nodes.velZ[0]
                + batch.weightB[0] * f.triangle.nodes.velZ[1]
                + batch.weightC[0] * f.triangle.nodes.velZ[2];
        assertTrue(f.point.nodes.velZ[0] - triangleNormalVelocity >= -1.0e-5f,
                "relative normal approach velocity must be stopped");
        assertEquals(0.7f, f.point.nodes.velX[0], 1.0e-6f, "frictionless tangential velocity is retained");
        assertEquals(-0.4f, f.point.nodes.velY[0], 1.0e-6f, "frictionless tangential velocity is retained");
        assertEquals(momentumZBefore, momentumZ(f), 2.0e-5f, "four-node impulse must conserve momentum");

        float pointZAfter = f.point.nodes.posZ[0];
        float pointVzAfter = f.point.nodes.velZ[0];
        long repeated = f.pipeline.applyDelayedContacts(f.vehicles(), batch, DT, 1L);
        assertEquals(0, repeated);
        assertEquals(pointZAfter, f.point.nodes.posZ[0]);
        assertEquals(pointVzAfter, f.point.nodes.velZ[0]);
        assertEquals(1L, batch.appliedCount, "a prepared batch can be consumed only once");
    }

    @Test
    void nearThicknessClearanceIsRetainedWithoutApplyingAResponse() {
        Fixture f = separatedFixture(CollisionPipeline.SOFT_CONTACT_THICKNESS + 0.002f);
        CollisionGeometrySnapshot snapshot = f.snapshot();
        DelayedContactBatch batch = new DelayedContactBatch();
        snapshot.capture(false);

        long detection = f.pipeline.prepareDelayedContacts(snapshot, batch, DT, 3L);
        assertEquals(1, resolved(detection), "the delayed query margin retains a near-clearance candidate");
        assertTrue(batch.active[0]);
        assertFalse(batch.swept[0]);

        float z = f.point.nodes.posZ[0];
        long apply = f.pipeline.applyDelayedContacts(f.vehicles(), batch, DT, 3L);
        assertEquals(0, resolved(apply), "positive clearance needs no positional or velocity response");
        assertEquals(z, f.point.nodes.posZ[0]);
        assertEquals(0L, batch.appliedCount);
    }

    @Test
    void resetAndNewSelfCouplerInvalidateOnlyPreparedContact() {
        Fixture reset = penetratingFixture();
        CollisionGeometrySnapshot resetSnapshot = reset.snapshot();
        DelayedContactBatch resetBatch = new DelayedContactBatch();
        resetSnapshot.capture(false);
        reset.pipeline.prepareDelayedContacts(resetSnapshot, resetBatch, DT, 4L);
        assertTrue(resetBatch.active[0]);
        reset.point.reset();
        float resetZ = reset.point.nodes.posZ[0];
        long resetStats = reset.pipeline.applyDelayedContacts(reset.vehicles(), resetBatch, DT, 4L);
        assertEquals(0, resolved(resetStats));
        assertEquals(1L, resetBatch.invalidCount);
        assertFalse(resetBatch.active[0]);
        assertEquals(resetZ, reset.point.nodes.posZ[0], "invalid reset contact must not roll back reset state");

        SoftBodyVehicle self = selfContactVehicle();
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(self, 3, self, 0, 1, 2);
        CollisionPipeline pipeline = new CollisionPipeline(new VoxelSnapshot(), manager, MODE);
        List<SoftBodyVehicle> vehicles = List.of(self);
        CollisionGeometrySnapshot snapshot = new CollisionGeometrySnapshot(vehicles);
        DelayedContactBatch batch = new DelayedContactBatch();
        snapshot.capture(false);
        pipeline.prepareDelayedContacts(snapshot, batch, DT, 5L);
        assertTrue(batch.active[0]);

        int coupler = self.couplers.add(new PhysicsSpecs.CouplerSpec(
                "test", "test", 1.0e9f, 0.1f, 0.005f, 0.2f, "test"), 3, 4);
        self.couplers.state[coupler] = CouplerContainer.ATTACHED;
        float pointZ = self.nodes.posZ[3];
        long couplerStats = pipeline.applyDelayedContacts(vehicles, batch, DT, 5L);
        assertEquals(0, resolved(couplerStats));
        assertEquals(1L, batch.invalidCount);
        assertFalse(batch.active[0]);
        assertEquals(pointZ, self.nodes.posZ[3], "new coupler eligibility invalidates the old response");
    }

    @Test
    void candidateRebuildRejectsPreparedBatchAndHistoricalEndpointInvalidatesCertificate() {
        Fixture rebuilt = penetratingFixture();
        CollisionGeometrySnapshot rebuildSnapshot = rebuilt.snapshot();
        DelayedContactBatch rebuildBatch = new DelayedContactBatch();
        rebuildSnapshot.capture(false);
        rebuilt.pipeline.prepareDelayedContacts(rebuildSnapshot, rebuildBatch, DT, 6L);
        assertTrue(rebuildBatch.active[0]);
        rebuilt.manager.clearContacts();
        rebuilt.manager.addContact(rebuilt.point, 0, rebuilt.triangle, 0, 1, 2);
        assertEquals(0.0f, rebuilt.manager.contactSide(0), "rebuilding the candidate clears its retained side");
        assertThrows(IllegalStateException.class,
                () -> rebuilt.pipeline.applyDelayedContacts(rebuilt.vehicles(), rebuildBatch, DT, 6L));

        Fixture cert = separatedFixture(0.2f);
        // Seed an AABB separation certificate from an ordinary solve at a static
        // separated position. The next current endpoint is unchanged, but its
        // previous endpoint crosses the plane; the prepared path must check both.
        cert.pipeline.solveSoftBodyContacts(cert.vehicles(), DT);
        cert.point.nodes.prevPosZ[0] = -0.2f;
        cert.point.nodes.posZ[0] = 0.2f;
        CollisionGeometrySnapshot certSnapshot = cert.snapshot();
        DelayedContactBatch certBatch = new DelayedContactBatch();
        certSnapshot.capture(false);
        long detection = cert.pipeline.prepareDelayedContacts(certSnapshot, certBatch, DT, 7L);
        assertEquals(1, resolved(detection), "a valid-current/stale-previous certificate cannot hide CCD");
        assertTrue(certBatch.active[0]);
        assertTrue(certBatch.swept[0]);
    }

    @Test
    void duplicateActiveCandidatesDoNotDoubleProjectTheSamePair() {
        Fixture single = penetratingFixture(1);
        Fixture duplicate = penetratingFixture(2);
        setFaceCenteredEqualMass(single);
        setFaceCenteredEqualMass(duplicate);
        DelayedContactBatch singleBatch = prepareThenPushFurther(single, 8L);
        DelayedContactBatch duplicateBatch = prepareThenPushFurther(duplicate, 8L);

        long singleStats = single.pipeline.applyDelayedContacts(single.vehicles(), singleBatch, DT, 8L);
        long duplicateStats = duplicate.pipeline.applyDelayedContacts(duplicate.vehicles(), duplicateBatch, DT, 8L);
        assertEquals(1, resolved(singleStats));
        assertTrue(resolved(duplicateStats) >= 1 && resolved(duplicateStats) <= 2,
                "second copy must not redo a finite response after the first correction");
        assertEquals(1L, singleBatch.appliedCount);
        assertTrue(duplicateBatch.appliedCount >= 1L && duplicateBatch.appliedCount <= 2L,
                "a float-sized residual may enter the response path once more, but cannot double the correction");

        assertEquals(single.point.nodes.posX[0], duplicate.point.nodes.posX[0], 1.0e-6f);
        assertEquals(single.point.nodes.posY[0], duplicate.point.nodes.posY[0], 1.0e-6f);
        assertEquals(single.point.nodes.posZ[0], duplicate.point.nodes.posZ[0], 1.0e-6f);
        assertEquals(single.triangle.nodes.posZ[0], duplicate.triangle.nodes.posZ[0], 1.0e-6f);
        assertEquals(single.triangle.nodes.posZ[1], duplicate.triangle.nodes.posZ[1], 1.0e-6f);
        assertEquals(single.triangle.nodes.posZ[2], duplicate.triangle.nodes.posZ[2], 1.0e-6f);
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS, currentNormalGap(single), 1.0e-5f);
        assertEquals(CollisionPipeline.SOFT_CONTACT_THICKNESS, currentNormalGap(duplicate), 1.0e-5f);
    }

    @Test
    void activeResponseUsesCurrentSlightlyRotatedTriangleNormal() {
        Fixture f = penetratingFixture();
        CollisionGeometrySnapshot snapshot = f.snapshot();
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.collectMetrics = true;
        snapshot.capture(false);
        f.pipeline.prepareDelayedContacts(snapshot, batch, DT, 9L);
        assertTrue(batch.active[0]);
        assertEquals(0.0f, batch.ny[0]);

        // Rotate the current face slightly about its first edge after historical
        // detection. Its new normal has a negative Y component. Projection along
        // that normal must move the point in Y as well as Z.
        f.triangle.nodes.posZ[2] = 0.1f;
        long stats = f.pipeline.applyDelayedContacts(f.vehicles(), batch, DT, 9L);

        assertEquals(1, resolved(stats));
        assertEquals(1L, batch.appliedCount);
        assertEquals(0L, batch.invalidCount, "small rotation preserves the captured side");
        assertTrue(batch.ny[0] < -0.09f && batch.ny[0] > -0.11f,
                "application must refresh the normal from the current triangle");
        assertTrue(f.point.nodes.posY[0] < 0.25f - 1.0e-4f,
                "current tilted normal must contribute a Y correction");
        assertTrue(f.point.nodes.posZ[0] > 0.01f);
        assertTrue(batch.maxResidual < 1.0e-5f);
    }

    private static Fixture separatedFixture(float z) {
        SoftBodyVehicle point = pointVehicle(z);
        SoftBodyVehicle triangle = unitTriangle();
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        manager.addContact(point, 0, triangle, 0, 1, 2);
        return new Fixture(point, triangle, manager);
    }

    private static Fixture penetratingFixture() {
        return penetratingFixture(1);
    }

    private static Fixture penetratingFixture(int copies) {
        SoftBodyVehicle point = pointVehicle(0.01f);
        SoftBodyVehicle triangle = unitTriangle();
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        for (int i = 0; i < copies; i++) manager.addContact(point, 0, triangle, 0, 1, 2);
        return new Fixture(point, triangle, manager);
    }

    private static DelayedContactBatch prepareThenPushFurther(Fixture fixture, long step) {
        CollisionGeometrySnapshot snapshot = fixture.snapshot();
        DelayedContactBatch batch = new DelayedContactBatch();
        snapshot.capture(false);
        long detection = fixture.pipeline.prepareDelayedContacts(snapshot, batch, DT, step);
        assertEquals(batch.count, resolved(detection));
        for (int id = 0; id < batch.count; id++) assertTrue(batch.active[id]);
        fixture.point.nodes.prevPosZ[0] = 0.01f;
        fixture.point.nodes.posZ[0] = -0.02f;
        return batch;
    }

    private static void setFaceCenteredEqualMass(Fixture fixture) {
        float center = 1.0f / 3.0f;
        fixture.point.nodes.posX[0] = fixture.point.nodes.prevPosX[0] = center;
        fixture.point.nodes.posY[0] = fixture.point.nodes.prevPosY[0] = center;
        for (int node = 0; node < fixture.triangle.nodes.count; node++) fixture.triangle.nodes.mass[node] = 3.0f;
    }

    private static float currentNormalGap(Fixture fixture) {
        float abx = fixture.triangle.nodes.posX[1] - fixture.triangle.nodes.posX[0];
        float aby = fixture.triangle.nodes.posY[1] - fixture.triangle.nodes.posY[0];
        float abz = fixture.triangle.nodes.posZ[1] - fixture.triangle.nodes.posZ[0];
        float acx = fixture.triangle.nodes.posX[2] - fixture.triangle.nodes.posX[0];
        float acy = fixture.triangle.nodes.posY[2] - fixture.triangle.nodes.posY[0];
        float acz = fixture.triangle.nodes.posZ[2] - fixture.triangle.nodes.posZ[0];
        float nx = aby * acz - abz * acy;
        float ny = abz * acx - abx * acz;
        float nz = abx * acy - aby * acx;
        float invLength = 1.0f / (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
        float px = fixture.point.nodes.posX[0] - fixture.triangle.nodes.posX[0];
        float py = fixture.point.nodes.posY[0] - fixture.triangle.nodes.posY[0];
        float pz = fixture.point.nodes.posZ[0] - fixture.triangle.nodes.posZ[0];
        return px * nx * invLength + py * ny * invLength + pz * nz * invLength;
    }

    private static SoftBodyVehicle pointVehicle(float z) {
        SoftBodyVehicle point = new SoftBodyVehicle(null);
        point.globalNodeOffset = 0;
        point.nodes.count = 1;
        point.nodes.mass[0] = 1.0f;
        point.nodes.friction[0] = 0.0f;
        point.nodes.slidingFriction[0] = 0.0f;
        point.nodes.posX[0] = point.nodes.prevPosX[0] = 0.25f;
        point.nodes.posY[0] = point.nodes.prevPosY[0] = 0.25f;
        point.nodes.posZ[0] = point.nodes.prevPosZ[0] = z;
        return point;
    }

    private static SoftBodyVehicle unitTriangle() {
        SoftBodyVehicle triangle = new SoftBodyVehicle(null);
        triangle.globalNodeOffset = 1_000;
        triangle.nodes.count = 3;
        triangle.nodes.mass[0] = 2.0f;
        triangle.nodes.mass[1] = 3.0f;
        triangle.nodes.mass[2] = 4.0f;
        triangle.nodes.friction[0] = triangle.nodes.friction[1] = triangle.nodes.friction[2] = 0.0f;
        triangle.nodes.slidingFriction[0] = triangle.nodes.slidingFriction[1]
                = triangle.nodes.slidingFriction[2] = 0.0f;
        triangle.nodes.posX[1] = triangle.nodes.prevPosX[1] = 1.0f;
        triangle.nodes.posY[2] = triangle.nodes.prevPosY[2] = 1.0f;
        return triangle;
    }

    private static SoftBodyVehicle selfContactVehicle() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.globalNodeOffset = 0;
        vehicle.nodes.count = 5;
        for (int i = 0; i < vehicle.nodes.count; i++) vehicle.nodes.mass[i] = 1.0f;
        vehicle.nodes.posX[1] = vehicle.nodes.prevPosX[1] = 1.0f;
        vehicle.nodes.posY[2] = vehicle.nodes.prevPosY[2] = 1.0f;
        vehicle.nodes.posX[3] = vehicle.nodes.prevPosX[3] = 0.25f;
        vehicle.nodes.posY[3] = vehicle.nodes.prevPosY[3] = 0.25f;
        vehicle.nodes.posZ[3] = vehicle.nodes.prevPosZ[3] = 0.01f;
        vehicle.nodes.posX[4] = vehicle.nodes.prevPosX[4] = 2.0f;
        return vehicle;
    }

    private static long resolved(long packedStats) {
        return (packedStats >>> CollisionPipeline.NARROW_STAT_BITS) & CollisionPipeline.NARROW_STAT_MASK;
    }

    private static float momentumZ(Fixture fixture) {
        float momentum = fixture.point.nodes.mass[0] * fixture.point.nodes.velZ[0];
        for (int i = 0; i < fixture.triangle.nodes.count; i++) {
            momentum += fixture.triangle.nodes.mass[i] * fixture.triangle.nodes.velZ[i];
        }
        return momentum;
    }

    private record Fixture(SoftBodyVehicle point, SoftBodyVehicle triangle,
                           SoftBodyCollisionManager manager, CollisionPipeline pipeline) {
        private Fixture(SoftBodyVehicle point, SoftBodyVehicle triangle, SoftBodyCollisionManager manager) {
            this(point, triangle, manager,
                    new CollisionPipeline(new VoxelSnapshot(), manager, MODE));
        }

        private List<SoftBodyVehicle> vehicles() { return List.of(point, triangle); }

        private CollisionGeometrySnapshot snapshot() { return new CollisionGeometrySnapshot(vehicles()); }
    }
}

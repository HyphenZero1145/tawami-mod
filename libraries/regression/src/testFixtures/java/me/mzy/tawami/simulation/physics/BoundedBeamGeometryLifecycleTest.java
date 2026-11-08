package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class BoundedBeamGeometryLifecycleTest {
    @Test
    void relativeBoundsFollowTimedPrecompressionAndReset() {
        BoundedBeamContainer beams = new BoundedBeamContainer();
        beams.addBeam(TestBeamBuilder.bounded().precomp(0.5f).precompTime(2.0f)
                .bounds(0.25f, 0.5f, 0.1f).build(), 0, 1, 2.0f);
        assertEquals(1.5f, beams.shortBoundary(0, beams.restLength[0]));
        assertEquals(3.0f, beams.longBoundary(0, beams.restLength[0]));
        beams.updatePrecompression(1.0f);
        assertEquals(1.125f, beams.shortBoundary(0, beams.restLength[0]));
        assertEquals(2.25f, beams.longBoundary(0, beams.restLength[0]));
        beams.reset();
        assertEquals(1.5f, beams.shortBoundary(0, beams.restLength[0]));
        assertEquals(3.0f, beams.longBoundary(0, beams.restLength[0]));
    }

    @Test
    void authoredReconfigurationAbsoluteRangesGrowthAndClearRemainValid() {
        BoundedBeamContainer beams = new BoundedBeamContainer();
        for (int i = 0; i < 600; i++) {
            beams.addBeam(TestBeamBuilder.bounded().bounds(0.25f, 0.5f, 0.1f).build(), 0, 1, 2.0f);
        }
        for (int i : new int[]{0, 255, 256, 511, 599}) {
            assertEquals(1.5f, beams.shortBoundary(i, 2.0f));
            assertEquals(3.0f, beams.longBoundary(i, 2.0f));
        }
        beams.configureBounds(599, -1.0f, -1.0f, 0.5f, 0.25f, 0.2f);
        assertEquals(1.0f, beams.shortBoundary(599, 2.0f));
        assertEquals(2.5f, beams.longBoundary(599, 2.0f));
        beams.configureBounds(599, 0.1f, 0.2f, 0.5f, 0.25f, 0.2f);
        assertEquals(1.9f, beams.shortBoundary(599, 2.0f));
        assertEquals(2.2f, beams.longBoundary(599, 2.0f));
        beams.clear();
        beams.addBeam(TestBeamBuilder.bounded().bounds(0.5f, 0.25f, 0.1f).build(), 0, 1, 4.0f);
        assertEquals(2.0f, beams.shortBoundary(0, 4.0f));
        assertEquals(5.0f, beams.longBoundary(0, 4.0f));
    }

    @Test
    void relativeBoundsMoveWithPlasticRestLength() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(TestBeamBuilder.masslessNode("a", 0, 0, 0));
        vehicle.addNode(TestBeamBuilder.masslessNode("b", 1, 0, 0));
        TestBeamBuilder builder = TestBeamBuilder.bounded().spring(100.0f).deform(5.0f)
                .bounds(0.1f, 0.1f, 0.1f);
        builder.limitSpring = 100.0f;
        vehicle.addBeam(builder.build());
        vehicle.nodes.posX[1] = 1.4f;
        vehicle.solveInternalForces(0.0005f, 1.0f);
        BoundedBeamContainer beams = vehicle.boundedBeams;
        assertEquals(1.175f, beams.restLength[0], 1.0e-6f);
        assertEquals(1.0575f, beams.shortBoundary(0, beams.restLength[0]), 1.0e-6f);
        assertEquals(1.2925f, beams.longBoundary(0, beams.restLength[0]), 1.0e-6f);
        assertEquals(40.0f, vehicle.nodes.forceX[0], 1.0e-5f,
                "current force must still use the pre-plastic rest length");
    }
}

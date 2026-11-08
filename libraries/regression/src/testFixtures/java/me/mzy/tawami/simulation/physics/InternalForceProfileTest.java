package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static me.mzy.tawami.simulation.physics.InternalForceProfile.Metric.*;
import static org.junit.jupiter.api.Assertions.*;

class InternalForceProfileTest {
    @Test
    void capturePreservesPlasticityForcesAndFractureAndResetsCountersEachSubstep() {
        SoftBodyVehicle plain = vehicle();
        SoftBodyVehicle traced = vehicle();
        traced.physicsEventTraceEnabled = true;

        for (float separation : new float[]{1.2f, 1.5f, 1.5f, 2.0f}) {
            plain.nodes.posX[1] = traced.nodes.posX[1] = separation;
            plain.solveInternalForces(0.0005f, 1.0f);
            traced.solveInternalForces(0.0005f, 1.0f);
            assertArrayEquals(plain.nodes.forceX, traced.nodes.forceX);
            assertArrayEquals(plain.nodes.posX, traced.nodes.posX);
            assertArrayEquals(plain.normalBeams.restLength, traced.normalBeams.restLength);
            assertArrayEquals(plain.normalBeams.deform, traced.normalBeams.deform);
            assertArrayEquals(plain.normalBeams.broken, traced.normalBeams.broken);
            assertArrayEquals(plain.boundedBeams.restLength, traced.boundedBeams.restLength);
            assertArrayEquals(plain.boundedBeams.deform, traced.boundedBeams.deform);
            assertArrayEquals(plain.boundedBeams.broken, traced.boundedBeams.broken);
            assertEquals(1L, traced.internalForceProfile.values[WORKER_SAMPLES.ordinal()]);
            if (separation == 1.2f) {
                assertEquals(2L, traced.internalForceProfile.values[PLASTIC_CANDIDATES.ordinal()]);
                assertEquals(1L, traced.internalForceProfile.values[NORMAL_PLASTIC.ordinal()]);
                assertEquals(1L, traced.internalForceProfile.values[BOUNDED_PLASTIC.ordinal()]);
            }
        }
        assertTrue(traced.normalBeams.broken[0]);
        assertTrue(traced.boundedBeams.broken[0]);
        assertEquals(0L, traced.internalForceProfile.values[PLASTIC_CANDIDATES.ordinal()],
                "directly failed beams skip plasticity; counters must not retain earlier substeps");
    }

    @Test
    void ringOwnsCopiesOfWorkerDetailsAfterAggregation() {
        PhysicsEventTrace trace = new PhysicsEventTrace(1);
        trace.configure(true);
        trace.start();
        InternalForceProfile worker = new InternalForceProfile();
        worker.values[NORMAL.ordinal()] = 1200L;
        worker.values[NORMAL_PLASTIC.ordinal()] = 7L;
        InternalForceProfile totals = new InternalForceProfile();
        totals.add(worker);
        trace.record(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, totals);
        totals.reset();
        worker.reset();
        String[] lines = trace.stop().formatCsv().split("\n");
        String[] headers = lines[1].split(",");
        String[] row = lines[2].split(",");
        assertEquals(headers.length, row.length);
        assertEquals("1.200", row[List.of(headers).indexOf("normal_beam_us")]);
        assertEquals("7", row[List.of(headers).indexOf("normal_plastic_updates")]);
    }

    private static SoftBodyVehicle vehicle() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.addNode(new PhysicsSpecs.NodeSpec("a", 0, 0, 0,
                0, 1, 1, 0, false, false, List.of()));
        vehicle.addNode(new PhysicsSpecs.NodeSpec("b", 1, 0, 0,
                0, 1, 1, 0, false, false, List.of()));
        vehicle.addBeam(TestBeamBuilder.normal().spring(200).deform(1).strength(80).build());
        vehicle.addBeam(TestBeamBuilder.bounded().spring(200).deform(1).strength(80).build());
        vehicle.normalBeams.maxDeform[0] = vehicle.boundedBeams.maxDeform[0] = 100;
        return vehicle;
    }
}

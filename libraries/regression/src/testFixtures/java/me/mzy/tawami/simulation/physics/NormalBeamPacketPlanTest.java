package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.HashSet;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class NormalBeamPacketPlanTest {
    @Test
    void packetsAreEndpointDisjointAndEveryEligibleBeamIsRetainedOnce() {
        BeamContainer beams = new BeamContainer();
        for (int i = 0; i < 12; i++) {
            beams.addBeam(TestBeamBuilder.normal().build(), i * 2, i * 2 + 1, 1.0f);
        }
        beams.addBeam(TestBeamBuilder.normal().build(), 0, 1, 1.0f); // duplicate physical edge
        beams.addBeam(TestBeamBuilder.normal().dampCutoffHz(20.0f).build(), 100, 101, 1.0f);
        beams.addBeam(TestBeamBuilder.normal().build(), 200, 200, 0.0f); // self edge stays scalar

        NormalBeamPacketPlan plan = NormalBeamPacketPlan.compile(beams, 201, 4);
        int[] appearances = new int[beams.count];
        for (int[] packet : plan.beamIds) {
            assertEquals(4, packet.length);
            Set<Integer> endpoints = new HashSet<>();
            for (int id : packet) {
                appearances[id]++;
                assertTrue(endpoints.add(beams.node1[id]));
                assertTrue(endpoints.add(beams.node2[id]));
                assertFalse(beams.dampingCutoffEnabled(id));
            }
        }
        for (int id : plan.scalarIds) appearances[id]++;
        for (int i = 0; i < 13; i++) assertEquals(1, appearances[i], "eligible beam " + i);
        assertEquals(1, appearances[13], "filtered beam stays in scalar remainder");
        assertEquals(1, appearances[14], "self edge stays in scalar remainder");
        assertTrue(plan.matches(beams));
        beams.dampCutoffHz[0] = 10.0f;
        assertFalse(plan.matches(beams), "a changed filter qualification invalidates the compiled plan");
    }

    @Test
    void supportsBothPlannedWidthsAndRejectsOtherWidths() {
        BeamContainer beams = new BeamContainer();
        assertEquals(4, NormalBeamPacketPlan.compile(beams, 201, 4).width);
        assertEquals(8, NormalBeamPacketPlan.compile(beams, 201, 8).width);
        assertThrows(IllegalArgumentException.class, () -> NormalBeamPacketPlan.compile(beams, 201, 16));
    }

    @Test void bothWidthsKeepWindowBoundariesAndAllScalarExceptionsExactlyOnce() {
        for (int width : new int[]{4, 8}) {
            BeamContainer beams = new BeamContainer();
            for (int i = 0; i < 300; i++) beams.addBeam(TestBeamBuilder.normal().build(), i * 2, i * 2 + 1, 1);
            beams.node1[4] = -1; beams.node2[5] = 600;
            beams.node2[6] = beams.node1[6]; beams.dampCutoffHz[7] = 10;
            beams.node1[8] = beams.node2[0]; // cross-endpoint conflict
            NormalBeamPacketPlan plan = NormalBeamPacketPlan.compile(beams, 600, width);
            int[] seen = new int[300];
            for (int[] packet : plan.beamIds) {
                assertEquals(width, packet.length);
                Set<Integer> endpoints = new HashSet<>();
                for (int id : packet) {
                    assertEquals(packet[0] / 128, id / 128);
                    assertTrue(endpoints.add(beams.node1[id])); assertTrue(endpoints.add(beams.node2[id]));
                    assertTrue(beams.node1[id] >= 0 && beams.node2[id] < 600);
                    assertFalse(beams.dampingCutoffEnabled(id)); seen[id]++;
                }
            }
            for (int id : plan.scalarIds) seen[id]++;
            for (int count : seen) assertEquals(1, count);
            assertTrue(plan.beamIds.length > 0);
        }
    }
}

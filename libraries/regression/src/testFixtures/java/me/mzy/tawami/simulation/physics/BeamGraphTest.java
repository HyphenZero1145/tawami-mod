package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class BeamGraphTest {

    @Test
    void bindingIndexMatchesDirectAndTwoHopQueriesIncludingSeams() {
        SoftBodyVehicle vehicle = vehicleWithNodes(24);
        Random random = new Random(84931);
        for (int edge = 0; edge < 90; edge++) {
            addEdge(edge % 5 == 0 ? vehicle.supportBeams : vehicle.normalBeams,
                    random.nextInt(24), random.nextInt(24), edge % 4 == 0 ? List.of("seam") : null);
        }
        BeamGraph graph = BeamGraph.from(vehicle);
        var index = graph.createCohesiveBindingIndex();
        for (int fourth = 0; fourth < 24; fourth++) {
            for (int center = 0; center < 24; center++) {
                for (int x = 0; x < 24; x++) {
                    int y = (x + center) % 24;
                    int direct = 0;
                    boolean reachable = true;
                    for (int anchor : new int[]{center, x, y}) {
                        if (graph.cohesivelyConnected(fourth, anchor)) direct++;
                        reachable &= graph.hopDistance(fourth, anchor, 2, true) >= 0;
                    }
                    int expected = reachable && direct > 0 ? 3 - direct : Integer.MAX_VALUE;
                    assertEquals(expected, index.localCageScore(fourth, center, x, y));
                }
            }
        }
        assertEquals(Integer.MAX_VALUE, index.localCageScore(-1, 0, 1, 2));
        assertEquals(Integer.MAX_VALUE, index.localCageScore(0, 24, 1, 2));
    }

    @Test
    void distinguishesCohesiveEdgesFromDetachableAndSupportEdges() {
        SoftBodyVehicle vehicle = vehicleWithNodes(5);
        addEdge(vehicle.normalBeams, 0, 1, null);
        addEdge(vehicle.normalBeams, 1, 2, List.of("bumper"));
        addEdge(vehicle.supportBeams, 2, 3, null);
        addEdge(vehicle.normalBeams, 0, 4, null);
        addEdge(vehicle.normalBeams, 4, 2, null);

        BeamGraph graph = BeamGraph.from(vehicle);

        assertTrue(graph.directlyConnected(0, 1));
        assertTrue(graph.cohesivelyConnected(0, 1));
        assertTrue(graph.connectedOnlyAcrossBreakGroup(1, 2));
        assertTrue(graph.directlyConnected(2, 3));
        assertFalse(graph.cohesivelyConnected(2, 3));
        assertEquals(2, graph.hopDistance(0, 2, 2, true));
        assertEquals(-1, graph.hopDistance(0, 3, 3, true));
    }

    private static SoftBodyVehicle vehicleWithNodes(int count) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = count;
        return vehicle;
    }

    private static void addEdge(BeamContainer container, int first, int second, List<String> breakGroups) {
        int beam = container.count++;
        container.node1[beam] = first;
        container.node2[beam] = second;
        container.assignedBreakGroups[beam] = breakGroups;
    }
}

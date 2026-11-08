// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.ReactionLink;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.WheelLink;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Independent synthetic force/moment checks; no upstream vehicle data or implementation fixtures. */
class TorsionMountReactionSolverTest {
    private static final double EPSILON = 1e-3;

    private static SoftBodyVehicle fixture() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        NodeContainer nodes = vehicle.nodes;
        nodes.count = 9;
        // Three spatially separated triangles; the authored mount axis is +X.
        float[][] positions = {
                {0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                {4, 0, 0}, {5, 0, 0}, {4, 1, 0},
                {7, 0, 0}, {8, 0, 0}, {7, 1, 0}
        };
        for (int i = 0; i < nodes.count; i++) {
            nodes.posX[i] = positions[i][0];
            nodes.posY[i] = positions[i][1];
            nodes.posZ[i] = positions[i][2];
            nodes.mass[i] = 1 + i % 3;
            nodes.names[i] = "n" + i;
            nodes.nameToIndex.put(nodes.names[i], i);
        }
        vehicle.wheels.count = 2;
        for (int w = 0; w < 2; w++) {
            vehicle.wheels.name[w] = "wheel" + w;
            vehicle.wheels.torqueCouplingNode[w] = 3 + 3 * w;
            vehicle.wheels.torqueArmNode[w] = 4 + 3 * w;
            vehicle.wheels.torqueArm2Node[w] = 5 + 3 * w;
            vehicle.wheels.node2[w] = 5 + 3 * w;
        }
        return vehicle;
    }

    private static ReactionLink link(double ownRatio, double inputRatio, double inputShare,
                                     List<WheelLink> wheels) {
        Device device = new Device("torsionReactor", "mount", "upstream", 1,
                Map.of("gearRatio", ownRatio, "torqueReactionNodes:", List.of("n0", "n1", "n2")));
        return new ReactionLink(device, inputRatio, inputShare, wheels);
    }

    private static TorsionMountReactionSolver build(ReactionLink link, SoftBodyVehicle vehicle) {
        List<String> diagnostics = new ArrayList<>();
        TorsionMountReactionSolver solver = TorsionMountReactionSolver.build(link, vehicle, diagnostics);
        assertNotNull(solver, diagnostics.toString());
        assertEquals(1, diagnostics.size(), diagnostics.toString());
        assertTrue(diagnostics.getFirst().contains("inferred reaction axis"), diagnostics.toString());
        return solver;
    }

    @Test void inputSideTorqueExcludesReactorAndWheelEndReductions() {
        for (double ownRatio : new double[]{1, 4, -7}) {
            for (double wheelRatio : new double[]{2, 28, -13}) {
                SoftBodyVehicle vehicle = fixture();
                ReactionLink link = link(ownRatio, 2, 1, List.of(new WheelLink(0, wheelRatio, 1)));
                build(link, vehicle).apply(vehicle.nodes, 3, 10);
                // Tin = 10 clutch * 3 gearbox * 2 upstream = 60, independently of final gearing.
                assertGroup(vehicle.nodes, 0, 3, -60, 0, 0);
                assertGroup(vehicle.nodes, 3, 6, 60, 0, 0);
                assertBalanced(vehicle.nodes);
            }
        }
    }

    @Test void differentialSharesScaleInputTorqueThenPartitionReturnMoments() {
        SoftBodyVehicle vehicle = fixture();
        ReactionLink link = link(5, 2, .5,
                List.of(new WheelLink(0, 40, .25), new WheelLink(1, 40, .25)));
        build(link, vehicle).apply(vehicle.nodes, 3, 10);
        // An upstream split halves Tin; each downstream branch returns wheel.share/inputShare = .5.
        assertGroup(vehicle.nodes, 0, 3, -30, 0, 0);
        assertGroup(vehicle.nodes, 3, 6, 15, 0, 0);
        assertGroup(vehicle.nodes, 6, 9, 15, 0, 0);
        assertBalanced(vehicle.nodes);
    }

    @Test void nestedReactorsEndEachReturnAtTheNextMountInsteadOfRepeatingItAtTheWheel() {
        SoftBodyVehicle vehicle = fixture();
        vehicle.wheels.setReactionNodes(0, 6, 7, 8);
        List<WheelLink> path = List.of(new WheelLink(0, 6, 1));
        ReactionLink outer = link(2, 1, 1, path);
        ReactionLink inner = new ReactionLink(new Device("torsionReactor", "inner", "mount", 1,
                Map.of("gearRatio", 3, "torqueReactionNodes:", List.of("n3", "n4", "n5"))), 2, 1, path);
        List<ReactionLink> postorder = List.of(inner, outer);
        List<String> diagnostics = new ArrayList<>();
        for (ReactionLink link : postorder) {
            var solver = TorsionMountReactionSolver.build(link, postorder, vehicle, diagnostics);
            assertNotNull(solver, diagnostics.toString());
            solver.apply(vehicle.nodes, 3, 10);
        }
        assertEquals(2, diagnostics.size(), diagnostics.toString());
        assertTrue(diagnostics.stream().allMatch(message -> message.contains("inferred reaction axis")));
        assertGroup(vehicle.nodes, 0, 3, -30, 0, 0);
        assertGroup(vehicle.nodes, 3, 6, 30 - 60, 0, 0);
        assertGroup(vehicle.nodes, 6, 9, 60, 0, 0);
        assertBalanced(vehicle.nodes);
    }

    @Test void reverseGearAndBackdrivePreserveTorqueSigns() {
        double[][] cases = {{-3, 10, -60}, {3, -10, -60}, {-3, -10, 60}};
        for (double[] scenario : cases) {
            SoftBodyVehicle vehicle = fixture();
            build(link(4, 2, 1, List.of(new WheelLink(0, 8, 1))), vehicle)
                    .apply(vehicle.nodes, scenario[0], scenario[1]);
            assertGroup(vehicle.nodes, 0, 3, -scenario[2], 0, 0);
            assertGroup(vehicle.nodes, 3, 6, scenario[2], 0, 0);
            assertBalanced(vehicle.nodes);
        }
    }

    @Test void movingAuthoredAxisRotatesMomentByNinetyDegrees() {
        SoftBodyVehicle vehicle = fixture();
        TorsionMountReactionSolver solver = build(
                link(3, 2, 1, List.of(new WheelLink(0, 24, 1))), vehicle);
        // Rotate all current positions +90 degrees about Z after construction, then translate.
        for (int i = 0; i < vehicle.nodes.count; i++) {
            float oldX = vehicle.nodes.posX[i], oldY = vehicle.nodes.posY[i];
            vehicle.nodes.posX[i] = -oldY + 2;
            vehicle.nodes.posY[i] = oldX - 3;
            vehicle.nodes.posZ[i] = 4;
        }
        solver.apply(vehicle.nodes, 3, 10);
        assertGroup(vehicle.nodes, 0, 3, 0, -60, 0);
        assertGroup(vehicle.nodes, 3, 6, 0, 60, 0);
        assertBalanced(vehicle.nodes);
    }

    @Test void explicitAxisSeparatesSupportOrderFromSignedTorqueDirection() {
        for (List<String> support : List.of(List.of("n0", "n1", "n2"), List.of("n2", "n0", "n1"))) {
            for (int sign : new int[]{-1, 1}) {
                SoftBodyVehicle vehicle = fixture();
                // Separate massless direction locators are allowed; no force acts on them.
                vehicle.nodes.count = 11;
                for (int node = 9; node < 11; node++) {
                    vehicle.nodes.nameToIndex.put("n" + node, node);
                    vehicle.nodes.posZ[node] = node - 9;
                    vehicle.nodes.mass[node] = 0;
                }
                Device device = new Device("torsionReactor", "mount", "upstream", 1,
                        Map.of("torqueReactionNodes:", support, "reactionAxisNodes:", List.of("n9", "n10"),
                                "reactionDirection", sign));
                List<String> diagnostics = new ArrayList<>();
                var solver = TorsionMountReactionSolver.build(new ReactionLink(device, 2, 1,
                        List.of(new WheelLink(0, 8, 1))), vehicle, diagnostics);
                assertNotNull(solver, diagnostics.toString());
                assertTrue(diagnostics.isEmpty(), diagnostics.toString());
                solver.apply(vehicle.nodes, -3, 10);
                assertGroup(vehicle.nodes, 0, 3, 0, 0, 60 * sign);
                assertGroup(vehicle.nodes, 3, 6, 0, 0, -60 * sign);
                assertGroup(vehicle.nodes, 9, 11, 0, 0, 0);
                assertBalanced(vehicle.nodes);
            }
        }
    }

    @Test void invalidExplicitAxisDisablesRoutingInsteadOfInferringADirection() {
        List<Object> invalidAxes = List.of("n0", List.of("n0"), List.of("n0", "n1", "n2"),
                List.of("n0", "n0"), List.of("n0", "missing"), List.of("n0", "n9"));
        for (Object axis : invalidAxes) {
            SoftBodyVehicle vehicle = fixture();
            vehicle.nodes.count = 10;
            vehicle.nodes.nameToIndex.put("n9", 9); // Same position as n0: zero-length axis.
            Device device = new Device("torsionReactor", "mount", "upstream", 1,
                    Map.of("torqueReactionNodes:", List.of("n0", "n1", "n2"), "reactionAxisNodes:", axis));
            List<String> diagnostics = new ArrayList<>();
            assertNull(TorsionMountReactionSolver.build(new ReactionLink(device, 1, 1,
                    List.of(new WheelLink(0, 4, 1))), vehicle, diagnostics));
            assertTrue(diagnostics.stream().anyMatch(message -> message.contains("reactionAxisNodes:")),
                    diagnostics.toString());
            assertNoForces(vehicle.nodes);
        }
    }

    @Test void explicitAxisTracksMotionAndBecomesInactiveAsACompletePairWhenInvalid() {
        SoftBodyVehicle vehicle = fixture();
        Device device = new Device("torsionReactor", "mount", "upstream", 1,
                Map.of("torqueReactionNodes:", List.of("n0", "n1", "n2"),
                        "reactionAxisNodes:", List.of("n6", "n7")));
        List<String> diagnostics = new ArrayList<>();
        var solver = TorsionMountReactionSolver.build(new ReactionLink(device, 1, 1,
                List.of(new WheelLink(0, 4, 1))), vehicle, diagnostics);
        assertNotNull(solver, diagnostics.toString());
        vehicle.nodes.posX[7] = vehicle.nodes.posX[6];
        vehicle.nodes.posY[7] = vehicle.nodes.posY[6] + 1;
        solver.apply(vehicle.nodes, 1, 10);
        assertGroup(vehicle.nodes, 0, 3, 0, -10, 0);
        assertGroup(vehicle.nodes, 3, 6, 0, 10, 0);
        assertBalanced(vehicle.nodes);
        for (int i = 0; i < vehicle.nodes.count; i++) {
            vehicle.nodes.forceX[i] = vehicle.nodes.forceY[i] = vehicle.nodes.forceZ[i] = 0;
        }
        vehicle.nodes.posY[7] = vehicle.nodes.posY[6];
        solver.apply(vehicle.nodes, 1, 10);
        assertNoForces(vehicle.nodes);
        vehicle.nodes.posX[7] = Float.NaN;
        solver.apply(vehicle.nodes, 1, 10);
        assertNoForces(vehicle.nodes);
    }

    @Test void missingDuplicateCollinearAndMasslessMountsDisableCompleteRouting() {
        for (int invalid = 0; invalid < 4; invalid++) {
            SoftBodyVehicle vehicle = fixture();
            ReactionLink original = link(1, 2, 1, List.of(new WheelLink(0, 8, 1)));
            List<String> names = List.of("n0", "n1", "n2");
            if (invalid == 0) names = List.of("missing", "n1", "n2");
            if (invalid == 1) names = List.of("n0", "n0", "n2");
            if (invalid == 2) {
                vehicle.nodes.posX[2] = 2;
                vehicle.nodes.posY[2] = 0;
            }
            if (invalid == 3) vehicle.nodes.mass[1] = 0;
            Device bad = new Device("torsionReactor", "mount", "upstream", 1,
                    Map.of("torqueReactionNodes:", names));
            ReactionLink link = new ReactionLink(bad, original.inputRatio(), original.inputShare(), original.wheels());
            List<String> diagnostics = new ArrayList<>();
            assertNull(TorsionMountReactionSolver.build(link, vehicle, diagnostics));
            assertFalse(diagnostics.isEmpty());
            assertNoForces(vehicle.nodes);
        }
    }

    @Test void unusableSecondWheelCounterSupportDisablesBothReturnBranches() {
        for (int invalid = 0; invalid < 3; invalid++) {
            SoftBodyVehicle vehicle = fixture();
            ReactionLink link = link(1, 1, 1,
                    List.of(new WheelLink(0, 4, .5), new WheelLink(1, 4, .5)));
            if (invalid == 0) vehicle.wheels.torqueCouplingNode[1] = -1;
            if (invalid == 1) vehicle.wheels.torqueArmNode[1] = vehicle.wheels.torqueCouplingNode[1];
            if (invalid == 2) {
                vehicle.nodes.posX[8] = 9;
                vehicle.nodes.posY[8] = 0;
            }
            List<String> diagnostics = new ArrayList<>();
            assertNull(TorsionMountReactionSolver.build(link, vehicle, diagnostics));
            assertFalse(diagnostics.isEmpty(), "An unusable support must be reported at setup");
            assertNoForces(vehicle.nodes);
        }
    }

    @Test void supportDeformationAfterBuildCannotApplyOneHalfOfReactionPair() {
        for (boolean invalidateMount : new boolean[]{false, true}) {
            SoftBodyVehicle vehicle = fixture();
            TorsionMountReactionSolver solver = build(link(1, 1, 1,
                    List.of(new WheelLink(0, 4, .5), new WheelLink(1, 4, .5))), vehicle);
            // Invalidate the last return support to catch application before checking all supports.
            int third = invalidateMount ? 2 : 8;
            vehicle.nodes.posX[third] = invalidateMount ? 2 : 9;
            vehicle.nodes.posY[third] = 0;
            solver.apply(vehicle.nodes, 3, 10);
            assertNoForces(vehicle.nodes);
        }
    }

    @Test void missingMountDeclarationAndNeutralProduceNoForces() {
        SoftBodyVehicle vehicle = fixture();
        Device noMount = new Device("torsionReactor", "mount", "upstream", 1, Map.of());
        assertNull(TorsionMountReactionSolver.build(new ReactionLink(noMount, 1, 1,
                List.of(new WheelLink(0, 4, 1))), vehicle, new ArrayList<>()));
        TorsionMountReactionSolver solver = build(link(1, 1, 1,
                List.of(new WheelLink(0, 4, 1))), vehicle);
        solver.apply(vehicle.nodes, 0, 100);
        assertNoForces(vehicle.nodes);
    }

    private static void assertNoForces(NodeContainer nodes) {
        for (int i = 0; i < nodes.count; i++) {
            assertEquals(0, nodes.forceX[i], 0, "forceX node " + i);
            assertEquals(0, nodes.forceY[i], 0, "forceY node " + i);
            assertEquals(0, nodes.forceZ[i], 0, "forceZ node " + i);
        }
    }

    private static void assertBalanced(NodeContainer nodes) { assertGroup(nodes, 0, nodes.count, 0, 0, 0); }

    private static void assertGroup(NodeContainer nodes, int first, int end, double mx, double my, double mz) {
        double[] force = new double[3];
        double[] moment = new double[3];
        for (int i = first; i < end; i++) {
            double x = nodes.posX[i], y = nodes.posY[i], z = nodes.posZ[i];
            double fx = nodes.forceX[i], fy = nodes.forceY[i], fz = nodes.forceZ[i];
            force[0] += fx; force[1] += fy; force[2] += fz;
            moment[0] += y * fz - z * fy;
            moment[1] += z * fx - x * fz;
            moment[2] += x * fy - y * fx;
        }
        assertArrayEquals(new double[]{0, 0, 0}, force, EPSILON, "net support force");
        assertArrayEquals(new double[]{mx, my, mz}, moment, EPSILON, "support moment about world origin");
    }
}

package me.mzy.tawami.simulation.physics;

import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import com.google.gson.JsonObject;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.HashMap;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Diagnostic test: measures the body pitch moment each assembled torque-reaction
 * path produces for the same driveline torque.
 *
 * <p>A reaction is a zero-net-force couple, so its moment is the same about every
 * reference point and the differential/normal split below is exact.
 *
 * <p>Run with {@code TAWAMI_JBEAM_CORPUS=<...>/content/vehicles}.
 */
class TorqueReactionAuditTest {

    private static final float TORQUE = 1_000.0f;

    @Test
    void measureReactionPitchContributions() {
        String corpus = System.getenv("TAWAMI_JBEAM_CORPUS");
        Assumptions.assumeTrue(corpus != null && !corpus.isBlank(),
                "set TAWAMI_JBEAM_CORPUS to explicitly opt into local vehicle data");
        File corpusRoot = new File(corpus);
        assertTrue(corpusRoot.isDirectory(), "configured JBeam corpus directory must exist");

        audit(corpusRoot, "etk800", "846x_ttsport_plus_DCT.pc");
        audit(corpusRoot, "vivace", "vivace_S_410q_DCT.pc");
    }

    @Test
    void reactionNodesFollowEachDeviceInConfiguredOrder() {
        var first = Map.<String, Object>of("torqueReactionNodes:", List.of("west", "east", "upper"));
        var second = Map.<String, Object>of("torqueReactionNodes:", List.of("east", "west", "lower"));
        var result = reactionNodes(List.of(
                new Device("shaft", "ignored", "input", 1, first),
                new Device("torsionReactor", "alpha", "input", 1, first),
                new Device("torsionReactor", "unset", "input", 1, Map.of()),
                new Device("torsionReactor", "beta", "input", 1, second)));
        assertEquals(2, result.size());
        assertArrayEquals(new String[]{"alpha", "west", "east", "upper"}, result.get(0));
        assertArrayEquals(new String[]{"beta", "east", "west", "lower"}, result.get(1));
    }

    private static List<String[]> reactionNodes(List<Device> devices) {
        List<String[]> reactors = new ArrayList<>();
        for (Device device : devices) {
            if (!"torsionReactor".equals(device.type())) continue;
            Object configuredNodes = device.parameters().get("torqueReactionNodes:");
            if (configuredNodes == null) continue;
            if (!(configuredNodes instanceof List<?> names) || names.size() != 3
                    || names.stream().anyMatch(name -> !(name instanceof String))) {
                throw new AssertionError("Invalid reaction nodes on " + device.name());
            }
            reactors.add(new String[]{device.name(), (String) names.get(0),
                    (String) names.get(1), (String) names.get(2)});
        }
        return reactors;
    }

    private void audit(File corpusRoot, String model, String pcFile) {
        Map<String, JsonObject> registry = new HashMap<>();
        Map<String, String> config = new HashMap<>();
        JBeamLoader.loadVehicle(corpusRoot, model, pcFile, registry, config);
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler().assembleVehicle(model, config, registry, vehicle),
                "configured corpus vehicle must assemble: " + model);

        System.out.println();
        System.out.println("================================================================");
        System.out.println("TORQUE REACTION: " + model + "   applied driveline torque = " + TORQUE + " Nm");
        System.out.println("X = lateral (pitch), Y = up (yaw), Z = longitudinal (roll)");
        System.out.println("================================================================");
        System.out.printf(Locale.ROOT, "%-26s %14s %14s %14s%n",
                "path", "M.x pitch", "M.y yaw", "M.z roll");

        for (int w = 0; w < vehicle.wheels.count; w++) {
            final int wheel = w;
            report(vehicle, vehicle.wheels.name[wheel] + " wheel drive reaction",
                    () -> vehicle.wheels.applyDriveReaction(wheel, TORQUE));
            report(vehicle, vehicle.wheels.name[wheel] + " wheel brake reaction",
                    () -> vehicle.wheels.applyBrakeReaction(wheel, TORQUE));
        }

        List<String[]> reactors = reactionNodes(vehicle.powertrain.inputDevices());
        assertFalse(reactors.isEmpty(), "assembled vehicle has no torsion reactor with three configured reaction nodes: " + model);
        for (String[] reactor : reactors) {
            int[] idx = new int[reactor.length - 1];
            boolean ok = true;
            for (int i = 1; i < reactor.length; i++) {
                Integer node = vehicle.nodes.nameToIndex.get(reactor[i]);
                if (node == null) { ok = false; break; }
                idx[i - 1] = node;
            }
            assertTrue(ok, "configured reaction nodes must resolve for " + reactor[0]);
            for (int node : idx) {
                System.out.printf(Locale.ROOT, "      node %-6s pos=(%7.3f %7.3f %7.3f)%n",
                        vehicle.nodes.names[node], vehicle.nodes.posX[node],
                        vehicle.nodes.posY[node], vehicle.nodes.posZ[node]);
            }
            int n1 = idx[0], n2 = idx[1];
            double dx = vehicle.nodes.posX[n2] - vehicle.nodes.posX[n1];
            double dy = vehicle.nodes.posY[n2] - vehicle.nodes.posY[n1];
            double dz = vehicle.nodes.posZ[n2] - vehicle.nodes.posZ[n1];
            double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
            assertTrue(len >= 1.0e-9, "configured reaction axis must be nondegenerate for " + reactor[0]);
            // Mirrors PowertrainSystem.applyReactionTorque: the torque runs along n1 -> n2.
            float tx = (float) (TORQUE * dx / len);
            float ty = (float) (TORQUE * dy / len);
            float tz = (float) (TORQUE * dz / len);
            report(vehicle, reactor[0] + " reactor", () -> TorqueReactionSolver.apply(
                    vehicle.nodes, idx, 0, idx.length, tx, ty, tz));
        }
    }

    /** Runs one reaction application and prints the couple it produced. */
    private static void report(SoftBodyVehicle vehicle, String label, Runnable apply) {
        NodeContainer nodes = vehicle.nodes;
        for (int i = 0; i < nodes.count; i++) {
            nodes.forceX[i] = 0.0f;
            nodes.forceY[i] = 0.0f;
            nodes.forceZ[i] = 0.0f;
        }
        apply.run();

        double mx = 0.0, my = 0.0, mz = 0.0, sumX = 0.0, sumY = 0.0, sumZ = 0.0;
        for (int i = 0; i < nodes.count; i++) {
            double fx = nodes.forceX[i], fy = nodes.forceY[i], fz = nodes.forceZ[i];
            if (fx == 0.0 && fy == 0.0 && fz == 0.0) continue;
            double px = nodes.posX[i], py = nodes.posY[i], pz = nodes.posZ[i];
            mx += py * fz - pz * fy;
            my += pz * fx - px * fz;
            mz += px * fy - py * fx;
            sumX += fx; sumY += fy; sumZ += fz;
        }
        System.out.printf(Locale.ROOT, "%-26s %14.1f %14.1f %14.1f   net force (%6.1f %6.1f %6.1f)%n",
                label, mx, my, mz, sumX, sumY, sumZ);
    }
}

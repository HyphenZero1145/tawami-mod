package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.Arrays;

/** Immutable endpoint-disjoint NORMAL beam batches compiled after vehicle assembly. */
final class NormalBeamPacketPlan {
    static final int WINDOW_SIZE = 128;
    final int width;
    final int[][] beamIds;
    final int[][] node1;
    final int[][] node2;
    final int[] scalarIds;
    final boolean[] packetMember;
    final int beamCount;

    private NormalBeamPacketPlan(int width, int[][] beamIds, int[][] node1, int[][] node2,
                                 int[] scalarIds, boolean[] packetMember, int beamCount) {
        this.width = width;
        this.beamIds = beamIds;
        this.node1 = node1;
        this.node2 = node2;
        this.scalarIds = scalarIds;
        this.packetMember = packetMember;
        this.beamCount = beamCount;
    }

    static NormalBeamPacketPlan compile(BeamContainer beams, int nodeCount, int width) {
        if (width != 4 && width != 8) throw new IllegalArgumentException("SIMD width must be 4 or 8");
        ArrayList<int[]> packets = new ArrayList<>();
        ArrayList<Integer> scalar = new ArrayList<>();
        int[] selected = new int[width];
        int[] endpoints = new int[width * 2];
        for (int start = 0; start < beams.count; start += WINDOW_SIZE) {
            int end = Math.min(beams.count, start + WINDOW_SIZE);
            boolean[] scheduled = new boolean[end - start];
            for (int seed = start; seed < end; seed++) {
                if (scheduled[seed - start] || beams.dampingCutoffEnabled(seed)
                        || !eligibleEndpoints(beams, seed, nodeCount)) continue;
                int count = 0;
                for (int candidate = seed; candidate < end && count < width; candidate++) {
                    if (scheduled[candidate - start] || beams.dampingCutoffEnabled(candidate)
                            || !eligibleEndpoints(beams, candidate, nodeCount)) continue;
                    int a = beams.node1[candidate], b = beams.node2[candidate];
                    boolean conflict = false;
                    for (int e = 0; e < count * 2; e++) {
                        if (endpoints[e] == a || endpoints[e] == b) { conflict = true; break; }
                    }
                    if (!conflict) {
                        selected[count] = candidate;
                        endpoints[count * 2] = a;
                        endpoints[count * 2 + 1] = b;
                        count++;
                    }
                }
                if (count == width) {
                    int[] packet = Arrays.copyOf(selected, width);
                    packets.add(packet);
                    for (int id : packet) scheduled[id - start] = true;
                }
            }
            for (int i = start; i < end; i++) {
                if (!scheduled[i - start]) scalar.add(i);
            }
        }
        int[][] ids = packets.toArray(int[][]::new);
        int[][] n1 = new int[ids.length][width], n2 = new int[ids.length][width];
        for (int p = 0; p < ids.length; p++) for (int lane = 0; lane < width; lane++) {
            n1[p][lane] = beams.node1[ids[p][lane]];
            n2[p][lane] = beams.node2[ids[p][lane]];
        }
        int[] scalarIds = scalar.stream().mapToInt(Integer::intValue).toArray();
        boolean[] packetMember = new boolean[beams.count];
        for (int[] packet : ids) for (int id : packet) packetMember[id] = true;
        return new NormalBeamPacketPlan(width, ids, n1, n2, scalarIds, packetMember, beams.count);
    }

    private static boolean eligibleEndpoints(BeamContainer beams, int id, int nodeCount) {
        int a = beams.node1[id], b = beams.node2[id];
        return a >= 0 && b >= 0 && a < nodeCount && b < nodeCount && a != b;
    }

    boolean matches(BeamContainer beams) {
        if (beams.count != beamCount) return false;
        for (int[] packet : beamIds) for (int id : packet) {
            if (beams.dampingCutoffEnabled(id) || beams.node1[id] == beams.node2[id]) return false;
        }
        for (int p = 0; p < beamIds.length; p++) for (int lane = 0; lane < width; lane++) {
            int id = beamIds[p][lane];
            if (node1[p][lane] != beams.node1[id] || node2[p][lane] != beams.node2[id]) return false;
        }
        return true;
    }
}

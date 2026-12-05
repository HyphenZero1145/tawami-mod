// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/**
 * Offline delayed-contact experiment: retain active contact identities/sides
 * across a candidate rebuild. This does not discover contacts outside the
 * generator's cached-candidate policy. Call only at joined stage boundaries.
 * Duplicate vertex triples retain multiplicity, but do not retain individual
 * triangle IDs: at least one currently eligible matching face must remain.
 */
final class DelayedCandidateCache {
    private static final int CAPACITY = SoftBodyCollisionManager.MAX_CONTACTS;
    private static final int TABLE_CAPACITY = CAPACITY * 2;
    private static final int TABLE_MASK = TABLE_CAPACITY - 1;

    private final SoftBodyVehicle[] pointOwners = new SoftBodyVehicle[CAPACITY];
    private final SoftBodyVehicle[] triangleOwners = new SoftBodyVehicle[CAPACITY];
    private final int[] pointIds = new int[CAPACITY];
    private final int[] triangleA = new int[CAPACITY], triangleB = new int[CAPACITY], triangleC = new int[CAPACITY];
    private final float[] sides = new float[CAPACITY];
    private final float[] thicknesses = new float[CAPACITY];
    private final long[] pointRevisions = new long[CAPACITY], triangleRevisions = new long[CAPACITY];
    private int capturedCount;

    private final long[] keys = new long[TABLE_CAPACITY];
    private final int[] remainingSeedCount = new int[TABLE_CAPACITY];
    private final int[] epochs = new int[TABLE_CAPACITY];
    private int epoch;
    private boolean rebuilding;

    /** Successfully retained active entries and successfully appended generated entries. */
    int carried, generated;
    /** Capacity drops, including drops already reported by a generated source buffer. */
    long dropped;

    void captureActive(SoftBodyCollisionManager manager, DelayedContactBatch batch) {
        int count = manager.contactCount.get();
        if (count < 0 || count > CAPACITY || batch.count != count) {
            throw new IllegalArgumentException("Delayed batch and candidate identities must have the same count");
        }
        rebuilding = false;
        int oldCount = capturedCount;
        capturedCount = 0;
        for (int id = 0; id < count; id++) {
            if (!batch.active[id]) continue;
            SoftBodyVehicle point = manager.contactNodeVeh[id], triangle = manager.contactTriVeh[id];
            int p = manager.contactNodeId[id];
            int a = manager.contactTriA[id], b = manager.contactTriB[id], c = manager.contactTriC[id];
            key(point, p, triangle, a, b, c); // Validate identity before retaining it.
            if (!Float.isFinite(batch.side[id])) {
                throw new IllegalArgumentException("Delayed contact side must be finite");
            }
            int target = capturedCount++;
            pointOwners[target] = point; triangleOwners[target] = triangle;
            pointIds[target] = p;
            triangleA[target] = a; triangleB[target] = b; triangleC[target] = c;
            sides[target] = batch.side[id];
            thicknesses[target] = manager.contactThickness[id];
            pointRevisions[target] = batch.pointRevision[id];
            triangleRevisions[target] = batch.triangleRevision[id];
        }
        Arrays.fill(pointOwners, capturedCount, Math.max(capturedCount, oldCount), null);
        Arrays.fill(triangleOwners, capturedCount, Math.max(capturedCount, oldCount), null);
    }

    /** Clear the destination, then seed it with still-valid active identities and sides. */
    void beginRebuild(SoftBodyCollisionManager manager) {
        manager.clearContacts();
        carried = generated = 0;
        dropped = 0L;
        if (epoch == Integer.MAX_VALUE) {
            Arrays.fill(epochs, 0);
            epoch = 1;
        } else {
            epoch++;
        }
        rebuilding = true;
        for (int id = 0; id < capturedCount; id++) {
            SoftBodyVehicle point = pointOwners[id], triangle = triangleOwners[id];
            if (point.collisionResetRevision != pointRevisions[id]
                    || triangle.collisionResetRevision != triangleRevisions[id]) continue;
            int p = pointIds[id], a = triangleA[id], b = triangleB[id], c = triangleC[id];
            if (!validLocalNode(point, p) || !validLocalNode(triangle, a)
                    || !validLocalNode(triangle, b) || !validLocalNode(triangle, c)) continue;
            if (!point.nodes.collision[p] || (point == triangle && !point.nodes.selfCollision[p])
                    || !hasEligibleFace(triangle, a, b, c)) continue;
            long contactKey = key(point, p, triangle, a, b, c);
            if (!manager.addContact(point, p, triangle, a, b, c, thicknesses[id])) {
                dropped++;
                continue;
            }
            int target = manager.contactCount.get() - 1;
            if (sides[id] != 0.0f) manager.rememberContactSide(target, sides[id]);
            carried++;
            int slot = findSlot(contactKey, true);
            remainingSeedCount[slot]++;
        }
    }

    /**
     * Consume matching seeds, then retain every additional generated occurrence.
     * For each identity, result multiplicity is max(active seeds, generated),
     * rather than their sum or a set-like single occurrence.
     */
    void appendGenerated(SoftBodyCollisionManager manager, CollisionCandidateBuffer source) {
        if (!rebuilding) throw new IllegalStateException("Begin candidate rebuilding before appending");
        if (source.count < 0 || source.count > CAPACITY || source.dropped < 0) {
            throw new IllegalArgumentException("Invalid generated candidate buffer accounting");
        }
        dropped += source.dropped;
        for (int id = 0; id < source.count; id++) {
            SoftBodyVehicle point = source.nodeVehicles[id], triangle = source.triangleVehicles[id];
            int p = source.nodeIds[id], a = source.triangleA[id], b = source.triangleB[id], c = source.triangleC[id];
            long contactKey = key(point, p, triangle, a, b, c);
            int slot = findSlot(contactKey, false);
            if (slot >= 0 && remainingSeedCount[slot] > 0) {
                remainingSeedCount[slot]--;
                continue;
            }
            if (manager.addContact(point, p, triangle, a, b, c, source.thicknesses[id])) generated++;
            else dropped++;
        }
    }

    private int findSlot(long key, boolean insert) {
        long folded = key ^ (key >>> 15) ^ (key >>> 30) ^ (key >>> 45);
        int slot = (int) (folded * 0x9E3779B97F4A7C15L ^ (folded >>> 17)) & TABLE_MASK;
        for (int probe = 0; probe < TABLE_CAPACITY; probe++) {
            if (epochs[slot] != epoch) {
                if (!insert) return -1;
                epochs[slot] = epoch;
                keys[slot] = key;
                remainingSeedCount[slot] = 0;
                return slot;
            }
            if (keys[slot] == key) return slot;
            slot = (slot + 1) & TABLE_MASK;
        }
        throw new IllegalStateException("Delayed candidate seed table exceeded its fixed capacity");
    }

    private static long key(SoftBodyVehicle point, int p, SoftBodyVehicle triangle, int a, int b, int c) {
        return ((long) globalNode(point, p) << 45) | ((long) globalNode(triangle, a) << 30)
                | ((long) globalNode(triangle, b) << 15) | globalNode(triangle, c);
    }

    private static int globalNode(SoftBodyVehicle owner, int node) {
        if (!validLocalNode(owner, node)) throw new IllegalArgumentException("Invalid local contact node identity");
        long global = (long) owner.globalNodeOffset + node;
        if (global < 0 || global >= SoftBodyCollisionManager.MAX_GLOBAL_NODES || global >= (1 << 15)) {
            throw new IllegalArgumentException("Delayed candidate node identity exceeds 15-bit global capacity");
        }
        return (int) global;
    }

    private static boolean validLocalNode(SoftBodyVehicle owner, int node) {
        return owner != null && node >= 0 && node < owner.nodes.count;
    }

    private static boolean hasEligibleFace(SoftBodyVehicle owner, int a, int b, int c) {
        TriangleContainer triangles = owner.triangles;
        for (int face = 0; face < triangles.count; face++) {
            if (triangles.collision[face] && !triangles.broken[face]
                    && triangles.node1[face] == a && triangles.node2[face] == b && triangles.node3[face] == c) {
                return true;
            }
        }
        return false;
    }
}

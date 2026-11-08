// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.List;

/**
 * Optional, reusable snapshot of the collision geometry boundary around the
 * internal-force stage. Construct only for experiments that need change
 * classification; ordinary physics does not create this object.
 */
final class CollisionGeometrySnapshot {
    private final Entry[] entries;

    CollisionGeometrySnapshot(List<SoftBodyVehicle> vehicles) {
        entries = new Entry[vehicles.size()];
        for (int i = 0; i < entries.length; i++) {
            SoftBodyVehicle vehicle = vehicles.get(i);
            for (int previous = 0; previous < i; previous++) {
                if (entries[previous].vehicle == vehicle) {
                    throw new IllegalArgumentException("Duplicate vehicle in geometry snapshot");
                }
            }
            entries[i] = new Entry(vehicle);
        }
    }

    /** Capture serially before internal forces; arrays are fixed at construction capacity. */
    void capture(boolean anticipateIntegration) {
        for (Entry entry : entries) entry.capture(anticipateIntegration);
    }

    /** Frozen node geometry for the given vehicle, with only count/pos/prev populated. */
    NodeContainer nodes(SoftBodyVehicle vehicle) {
        return entry(vehicle).frozenNodes;
    }

    double entityX(SoftBodyVehicle vehicle) { return entry(vehicle).entityX; }
    double entityY(SoftBodyVehicle vehicle) { return entry(vehicle).entityY; }
    double entityZ(SoftBodyVehicle vehicle) { return entry(vehicle).entityZ; }
    long resetRevision(SoftBodyVehicle vehicle) { return entry(vehicle).resetRevision; }

    boolean suppressesSelfCollision(SoftBodyVehicle vehicle, int node) {
        Entry entry = entry(vehicle);
        return node >= 0 && node < entry.count && entry.suppressedSelf[node];
    }

    /** Classify after the internal-force stage has joined and live coupler states have settled. */
    void classifyChanges() {
        for (Entry entry : entries) entry.classifyChanges();
    }

    /** True only when this node and all vehicle-wide invalidation inputs match the captured state. */
    boolean unchanged(SoftBodyVehicle vehicle, int node) {
        Entry entry = entry(vehicle);
        return node >= 0 && node < entry.count && entry.unchanged[node];
    }

    private Entry entry(SoftBodyVehicle vehicle) {
        for (Entry entry : entries) if (entry.vehicle == vehicle) return entry;
        throw new IllegalArgumentException("Vehicle is not part of this geometry snapshot");
    }

    private static final class Entry {
        private final SoftBodyVehicle vehicle;
        private final NodeContainer frozenNodes = new NodeContainer();
        private final boolean[] suppressedSelf;
        private final boolean[] unchanged;
        private int count;
        private long resetRevision;
        private double entityX, entityY, entityZ;
        private boolean captured;
        private boolean vehicleGeometryUnchanged;

        private Entry(SoftBodyVehicle vehicle) {
            this.vehicle = vehicle;
            int capacity = vehicle.nodes.count;
            frozenNodes.count = capacity;
            frozenNodes.posX = new float[capacity];
            frozenNodes.posY = new float[capacity];
            frozenNodes.posZ = new float[capacity];
            frozenNodes.prevPosX = new float[capacity];
            frozenNodes.prevPosY = new float[capacity];
            frozenNodes.prevPosZ = new float[capacity];
            suppressedSelf = new boolean[capacity];
            unchanged = new boolean[capacity];
        }

        private void capture(boolean anticipateIntegration) {
            NodeContainer live = vehicle.nodes;
            if (live.count > suppressedSelf.length) {
                throw new IllegalStateException("Node count grew beyond the geometry snapshot's construction capacity");
            }
            count = live.count;
            frozenNodes.count = count;
            vehicle.couplers.prepareSelfCollisionMask();
            for (int node = 0; node < count; node++) {
                frozenNodes.posX[node] = live.posX[node];
                frozenNodes.posY[node] = live.posY[node];
                frozenNodes.posZ[node] = live.posZ[node];
                frozenNodes.prevPosX[node] = anticipateIntegration ? live.posX[node] : live.prevPosX[node];
                frozenNodes.prevPosY[node] = anticipateIntegration ? live.posY[node] : live.prevPosY[node];
                frozenNodes.prevPosZ[node] = anticipateIntegration ? live.posZ[node] : live.prevPosZ[node];
                suppressedSelf[node] = vehicle.couplers.suppressesSelfCollision(node);
                unchanged[node] = false;
            }
            resetRevision = vehicle.collisionResetRevision;
            entityX = vehicle.entityX;
            entityY = vehicle.entityY;
            entityZ = vehicle.entityZ;
            captured = true;
            vehicleGeometryUnchanged = false;
        }

        private void classifyChanges() {
            if (!captured) throw new IllegalStateException("Capture geometry before classifying changes");
            vehicle.couplers.prepareSelfCollisionMask();
            NodeContainer live = vehicle.nodes;
            vehicleGeometryUnchanged = live.count == count
                    && vehicle.collisionResetRevision == resetRevision
                    && Double.doubleToRawLongBits(vehicle.entityX) == Double.doubleToRawLongBits(entityX)
                    && Double.doubleToRawLongBits(vehicle.entityY) == Double.doubleToRawLongBits(entityY)
                    && Double.doubleToRawLongBits(vehicle.entityZ) == Double.doubleToRawLongBits(entityZ);
            for (int node = 0; node < count; node++) {
                unchanged[node] = vehicleGeometryUnchanged
                        && Float.floatToRawIntBits(live.posX[node]) == Float.floatToRawIntBits(frozenNodes.posX[node])
                        && Float.floatToRawIntBits(live.posY[node]) == Float.floatToRawIntBits(frozenNodes.posY[node])
                        && Float.floatToRawIntBits(live.posZ[node]) == Float.floatToRawIntBits(frozenNodes.posZ[node])
                        && Float.floatToRawIntBits(live.prevPosX[node]) == Float.floatToRawIntBits(frozenNodes.prevPosX[node])
                        && Float.floatToRawIntBits(live.prevPosY[node]) == Float.floatToRawIntBits(frozenNodes.prevPosY[node])
                        && Float.floatToRawIntBits(live.prevPosZ[node]) == Float.floatToRawIntBits(frozenNodes.prevPosZ[node])
                        && vehicle.couplers.suppressesSelfCollision(node) == suppressedSelf[node];
            }
        }
    }
}

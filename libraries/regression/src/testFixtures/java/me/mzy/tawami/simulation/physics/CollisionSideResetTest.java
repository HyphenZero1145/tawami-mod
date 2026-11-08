package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class CollisionSideResetTest {
    @Test
    void repairingEitherVehicleDiscardsPreRepairContactSides() {
        for (boolean resetNodeVehicle : new boolean[]{true, false}) {
            SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
            SoftBodyVehicle node = new SoftBodyVehicle(null);
            SoftBodyVehicle triangle = new SoftBodyVehicle(null);
            manager.addContact(node, 0, triangle, 0, 1, 2);
            manager.rememberContactSide(0, -1);
            (resetNodeVehicle ? node : triangle).reset();
            assertEquals(0, manager.contactSide(0),
                    "restored geometry must choose its contact side again instead of using the damaged shape's side");
            manager.rememberContactSide(0, 1);
            assertEquals(1, manager.contactSide(0), "new post-repair sides persist within the current list");
        }
    }

    @Test
    void repairingOneVehiclePreservesUnrelatedContactSides() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        SoftBodyVehicle repaired = new SoftBodyVehicle(null);
        SoftBodyVehicle unchanged = new SoftBodyVehicle(null);
        manager.addContact(repaired, 0, repaired, 0, 1, 2);
        manager.rememberContactSide(0, -1);
        manager.addContact(unchanged, 0, unchanged, 0, 1, 2);
        manager.rememberContactSide(1, 1);
        repaired.reset();
        assertEquals(0, manager.contactSide(0));
        assertEquals(1, manager.contactSide(1));
    }

    @Test
    void reassemblingTheSameVehicleDiscardsOldNodeIndexContactSides() {
        SoftBodyCollisionManager manager = new SoftBodyCollisionManager();
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        manager.addContact(vehicle, 0, vehicle, 0, 1, 2);
        manager.rememberContactSide(0, -1);
        vehicle.clear();
        assertEquals(0, manager.contactSide(0));
    }
}

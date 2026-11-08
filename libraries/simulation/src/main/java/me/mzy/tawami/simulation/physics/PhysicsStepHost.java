package me.mzy.tawami.simulation.physics;

import java.util.List;

/** Host-thread boundary. Neither method runs in a simulation worker. */
public interface PhysicsStepHost {
    PhysicsStepHost HEADLESS = new PhysicsStepHost() {
        @Override public void capture(List<SoftBodyVehicle> vehicles, VoxelSnapshot terrain, double dt) {}
        @Override public void publish(List<SoftBodyVehicle> vehicles) {
            for (SoftBodyVehicle vehicle : vehicles) vehicle.nodes.writeRenderBuffer();
        }
    };

    void capture(List<SoftBodyVehicle> vehicles, VoxelSnapshot terrain, double dt);
    void publish(List<SoftBodyVehicle> vehicles);
}

package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

class CollisionSoftnessTest {
    @Test
    void softnessClampsAndDefaultsToAuthoredBeamResponse() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        assertEquals(1.0f, vehicle.collisionSoftness());
        vehicle.setCollisionSoftness(2.5f);
        assertEquals(2.0f, vehicle.collisionSoftness());
        vehicle.setCollisionSoftness(0.1f);
        assertEquals(0.5f, vehicle.collisionSoftness());
        vehicle.setCollisionSoftness(Float.NaN);
        assertEquals(1.0f, vehicle.collisionSoftness());
        vehicle.setCollisionSoftness(1.5f);
        vehicle.resetCollisionSoftness();
        assertEquals(1.0f, vehicle.collisionSoftness());
    }

    @Test
    void softerSettingReducesBodyBeamForceAndYieldsEarlier() {
        SoftBodyVehicle defaultVehicle = rig();
        defaultVehicle.solveInternalForces(1.0e-3f, 1.0f);
        float defaultForce = Math.abs(defaultVehicle.nodes.forceX[0]);

        SoftBodyVehicle softVehicle = rig();
        softVehicle.setCollisionSoftness(2.0f);
        softVehicle.solveInternalForces(1.0e-3f, 1.0f);
        float softForce = Math.abs(softVehicle.nodes.forceX[0]);

        assertEquals(defaultForce * 0.5f, softForce, 1.0e-3f,
                "2x softness must halve the body beam's elastic force");
        assertFalse(softVehicle.normalBeams.broken[0]);
        assertFalse(defaultVehicle.normalBeams.broken[0]);
    }

    @Test
    void wheelBoundBeamsAreNotSoftened() {
        SoftBodyVehicle defaultVehicle = rig();
        defaultVehicle.normalBeams.wheelId[0] = 0;
        defaultVehicle.solveInternalForces(1.0e-3f, 1.0f);

        SoftBodyVehicle softVehicle = rig();
        softVehicle.normalBeams.wheelId[0] = 0;
        softVehicle.setCollisionSoftness(2.0f);
        softVehicle.solveInternalForces(1.0e-3f, 1.0f);

        assertEquals(Math.abs(defaultVehicle.nodes.forceX[0]),
                Math.abs(softVehicle.nodes.forceX[0]), 1.0e-4f);
    }

    @Test
    void worldRelaxationsClampToValidRange() {
        PhysicsWorld world = new PhysicsWorld();
        world.setContactRelaxation(0.0f);
        world.setPlasticRelaxation(2.0f);
        assertEquals(0.05f, world.contactRelaxation());
        assertEquals(1.0f, world.plasticRelaxation());
        world.setContactRelaxation(0.4f);
        world.setPlasticRelaxation(0.25f);
        assertEquals(0.4f, world.contactRelaxation());
        assertEquals(0.25f, world.plasticRelaxation());
    }

    private static SoftBodyVehicle rig() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = 2;
        vehicle.nodes.posX[0] = 0.0f;
        vehicle.nodes.posX[1] = 1.2f;
        BeamContainer beams = vehicle.normalBeams;
        beams.count = 1;
        beams.node1[0] = 0;
        beams.node2[0] = 1;
        beams.restLength[0] = 1.0f;
        beams.actuationRatio[0] = 1.0f;
        beams.spring[0] = 200.0f;
        beams.damp[0] = 0.0f;
        beams.deform[0] = 1.0e9f;
        beams.maxDeform[0] = 1.0e9f;
        beams.strength[0] = 1.0e12f;
        beams.broken[0] = false;
        beams.breakGroupType[0] = 0;
        beams.disableTriangleBreaking[0] = false;
        beams.wheelId[0] = -1;
        return vehicle;
    }
}

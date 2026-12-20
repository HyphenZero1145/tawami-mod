package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class WheelAbsTest {
    private static final float RADIUS = 0.3f;

    @Test
    void absDumpsPressureWhenWheelIsLockedButVehicleStillMoves() {
        // Wheel turning far too slowly for the road speed: surface = 10 * 0.3 = 3 m/s vs 10 m/s ground.
        SoftBodyVehicle withAbs = wheelVehicle(10.0f, 10.0f, true);
        SoftBodyVehicle withoutAbs = wheelVehicle(10.0f, 10.0f, false);

        withAbs.wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        withoutAbs.wheels.applyBrakes(1.0f, 0.0f, 0.01f);

        assertTrue(withAbs.wheels.absActive[0], "ABS must notice the lock-up");
        // One 10 ms step at 10 Hz dumps the valve by releaseRate * dt = 60 * 0.01 = 0.6.
        assertEquals(0.4f, withAbs.wheels.absModulation[0], 1.0e-4f);
        assertFalse(withoutAbs.wheels.absActive[0]);
        assertEquals(1.0f, withoutAbs.wheels.absModulation[0], 1.0e-6f);
        // The ABS car winds up less brake torque than the locked one, so its wheel can spin back up.
        assertTrue(withAbs.wheels.brakeAngle[0] < withoutAbs.wheels.brakeAngle[0],
                "ABS must cap the brake torque while the wheel is locked");
    }

    @Test
    void absStaysIdleWhileWheelMatchesRoadSpeed() {
        // Rolling freely: surface speed = omega * r = 33.33 * 0.3 = 10 m/s = ground speed.
        SoftBodyVehicle vehicle = wheelVehicle(10.0f / RADIUS, 10.0f, true);

        vehicle.wheels.applyBrakes(1.0f, 0.0f, 0.01f);

        assertFalse(vehicle.wheels.absActive[0]);
        assertEquals(1.0f, vehicle.wheels.absModulation[0], 1.0e-6f);
    }

    @Test
    void absIgnoresLockupBelowWalkingPace() {
        SoftBodyVehicle vehicle = wheelVehicle(0.0f, 1.5f, true);

        vehicle.wheels.applyBrakes(1.0f, 0.0f, 0.01f);

        assertFalse(vehicle.wheels.absActive[0], "below 2.5 m/s the pedal owns the brakes");
        assertEquals(1.0f, vehicle.wheels.absModulation[0], 1.0e-6f);
    }

    @Test
    void absRebuildsPressureOnceTheWheelTurnsAgain() {
        SoftBodyVehicle vehicle = wheelVehicle(0.0f, 10.0f, true);
        WheelContainer wheels = vehicle.wheels;

        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertEquals(0.4f, wheels.absModulation[0], 1.0e-4f);
        assertTrue(wheels.absActive[0]);

        // The wheel has spun back up to road speed: slip drops under the release hysteresis.
        wheels.applyBrakes(1.0f, 0.0f, 0.01f); // still locked in this sample -> keep dumping
        setWheelMotion(vehicle, 10.0f / RADIUS, 10.0f);
        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertTrue(wheels.absModulation[0] > 0.0f);
        float dumped = wheels.absModulation[0];
        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertTrue(wheels.absModulation[0] > dumped, "pressure must build back up at the ABS cycle rate");

        // Once full pressure is restored with grip intact, the lamp goes out.
        for (int i = 0; i < 20; i++) {
            setWheelMotion(vehicle, 10.0f / RADIUS, 10.0f);
            wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        }
        assertEquals(1.0f, wheels.absModulation[0], 1.0e-6f);
        assertFalse(wheels.absActive[0]);
    }

    @Test
    void absFollowsVehicleDataAndCanBeOverriddenPerVehicle() {
        SoftBodyVehicle vehicle = wheelVehicle(0.0f, 10.0f, false);
        WheelContainer wheels = vehicle.wheels;
        assertFalse(wheels.hasAbs());

        wheels.absPartRequested = true; // active *_ABS part
        assertTrue(wheels.hasAbs());
        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertTrue(wheels.absActive[0]);

        wheels.absMode = -1; // forced off from the menu
        assertFalse(wheels.hasAbs());
        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertFalse(wheels.absActive[0]);
        assertEquals(1.0f, wheels.absModulation[0], 1.0e-6f);

        wheels.absMode = 1; // forced on for a car without an ABS part
        assertTrue(wheels.hasAbs());
        wheels.applyBrakes(1.0f, 0.0f, 0.01f);
        assertTrue(wheels.absActive[0]);
    }

    @Test
    void handbrakeTorqueIsNotModulatedByAbs() {
        SoftBodyVehicle vehicle = wheelVehicle(10.0f, 10.0f, true);
        WheelContainer wheels = vehicle.wheels;
        wheels.brakeTorque[0] = 0.0f;
        wheels.parkingTorque[0] = 1500.0f;

        wheels.applyBrakes(0.0f, 1.0f, 0.01f);
        assertFalse(wheels.absActive[0]);
        assertEquals(1.0f, wheels.absModulation[0], 1.0e-6f);
        assertTrue(wheels.brakeAngle[0] > 0.0f, "the parking brake still engages the wheel");
    }

    private static SoftBodyVehicle wheelVehicle(float rotationRadPerSec, float groundSpeed, boolean abs) {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        NodeContainer nodes = vehicle.nodes;
        nodes.count = 6;
        nodes.posX[0] = 0.0f;
        nodes.posX[1] = 1.0f;
        nodes.mass[0] = nodes.mass[1] = 1.0f;
        for (int i = 0; i < 4; i++) nodes.mass[i + 2] = 1.0f;

        WheelContainer wheels = vehicle.wheels;
        wheels.count = 1;
        wheels.node1[0] = 1;
        wheels.node2[0] = 0;
        wheels.wheelDir[0] = 1;
        wheels.numRays[0] = 2;
        wheels.hubInnerNodes[0] = 2;
        wheels.hubOuterNodes[0] = 3;
        wheels.hubInnerNodes[1] = 4;
        wheels.hubOuterNodes[1] = 5;
        wheels.tireRadius[0] = RADIUS;
        wheels.brakeTorque[0] = 10_000.0f;
        wheels.parkingTorque[0] = 0.0f;
        wheels.brakeSpring[0] = 10.0f;
        wheels.brakeInputSplit[0] = 1.0f;
        wheels.brakeSplitCoef[0] = 1.0f;
        wheels.enableABS[0] = abs;
        wheels.absSlipRatioTarget[0] = 0.15f;
        wheels.absHz[0] = 10.0f;
        wheels.absModulation[0] = 1.0f;
        setWheelMotion(vehicle, rotationRadPerSec, groundSpeed);
        return vehicle;
    }

    /** Places the hub ring nodes at y = +-1 so that velZ = -y * omega + v rolls forward. */
    private static void setWheelMotion(SoftBodyVehicle vehicle, float rotationRadPerSec, float groundSpeed) {
        NodeContainer nodes = vehicle.nodes;
        float[] y = {1.0f, 1.0f, -1.0f, -1.0f};
        for (int i = 0; i < 4; i++) {
            int node = i + 2;
            nodes.posY[node] = y[i];
            nodes.posZ[node] = 0.0f;
            nodes.velX[node] = 0.0f;
            nodes.velY[node] = 0.0f;
            nodes.velZ[node] = -y[i] * rotationRadPerSec + groundSpeed;
        }
    }
}
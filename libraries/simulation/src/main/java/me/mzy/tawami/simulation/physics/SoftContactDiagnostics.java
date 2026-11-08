package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/**
 * Optional stage-owned observation slots. Each detector writes only its own ID;
 * callers inspect IDs below the current candidate count after the whole solve
 * joins. Slots above that count are unspecified. No per-contact objects.
 * dp is the mass-weighted position-correction numerator, dv the velocity impulse;
 * divide by node mass / use barycentric mass factors to obtain node deltas.
 */
final class SoftContactDiagnostics {
    private static final int CAPACITY = SoftBodyCollisionManager.MAX_CONTACTS;
    final boolean[] active = new boolean[CAPACITY];
    final boolean[] swept = new boolean[CAPACITY];
    final float[] penetration = new float[CAPACITY], side = new float[CAPACITY];
    final float[] nx = new float[CAPACITY], ny = new float[CAPACITY], nz = new float[CAPACITY];
    final float[] approachSpeed = new float[CAPACITY], normalImpulse = new float[CAPACITY];
    final float[] equivalentNormalImpulse = new float[CAPACITY];
    final float[] dpX = new float[CAPACITY], dpY = new float[CAPACITY], dpZ = new float[CAPACITY];
    final float[] dvX = new float[CAPACITY], dvY = new float[CAPACITY], dvZ = new float[CAPACITY];
    final float[] weightA = new float[CAPACITY], weightB = new float[CAPACITY], weightC = new float[CAPACITY];

    void beginStep(int count) {
        Arrays.fill(active, 0, count, false);
    }

    void record(int id, float depth, float chosenSide, float normalX, float normalY, float normalZ,
                float speed, float jn, float equivalentJn,
                float px, float py, float pz, float vx, float vy, float vz,
                float a, float b, float c, boolean sweptHit) {
        penetration[id] = depth; side[id] = chosenSide;
        nx[id] = normalX; ny[id] = normalY; nz[id] = normalZ;
        approachSpeed[id] = speed; normalImpulse[id] = jn; equivalentNormalImpulse[id] = equivalentJn;
        dpX[id] = px; dpY[id] = py; dpZ[id] = pz;
        dvX[id] = vx; dvY[id] = vy; dvZ[id] = vz;
        weightA[id] = a; weightB[id] = b; weightC[id] = c;
        swept[id] = sweptHit;
        active[id] = true;
    }
}

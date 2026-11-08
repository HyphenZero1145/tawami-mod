// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.Arrays;

/** One-step prepared contact metadata, owned by a single collision-stage pipeline. */
final class DelayedContactBatch {
    int count;
    long preparedStep = -1L;
    long consumedStep = -1L;
    long candidateGeneration;
    long appliedCount, invalidCount;
    float maxPush, maxResidual;
    boolean collectMetrics;

    final boolean[] active = new boolean[SoftBodyCollisionManager.MAX_CONTACTS];
    final boolean[] swept = new boolean[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] nx = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] ny = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] nz = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] weightA = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] weightB = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] weightC = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final float[] side = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    final long[] pointRevision = new long[SoftBodyCollisionManager.MAX_CONTACTS];
    final long[] triangleRevision = new long[SoftBodyCollisionManager.MAX_CONTACTS];

    void beginStep(int count, long step) {
        if (count < 0 || count > SoftBodyCollisionManager.MAX_CONTACTS) {
            throw new IllegalArgumentException("Invalid delayed contact count: " + count);
        }
        if (step < 0L) throw new IllegalArgumentException("Delayed contact step must be nonnegative");
        Arrays.fill(active, 0, count, false);
        this.count = count;
        preparedStep = step;
        consumedStep = -1L;
        appliedCount = invalidCount = 0;
        maxPush = maxResidual = 0.0f;
    }

    void record(int id, float normalX, float normalY, float normalZ,
                float baryA, float baryB, float baryC, float contactSide,
                boolean wasSwept, long pointResetRevision, long triangleResetRevision) {
        if (id < 0 || id >= count) {
            throw new IndexOutOfBoundsException("Delayed contact id outside active range: " + id);
        }
        nx[id] = normalX;
        ny[id] = normalY;
        nz[id] = normalZ;
        weightA[id] = baryA;
        weightB[id] = baryB;
        weightC[id] = baryC;
        side[id] = contactSide;
        swept[id] = wasSwept;
        pointRevision[id] = pointResetRevision;
        triangleRevision[id] = triangleResetRevision;
        active[id] = true;
    }

    /** Returns true once for the prepared step; mismatched or repeated consumes are rejected. */
    boolean consume(long step) {
        if (step != preparedStep || step < 0L || consumedStep == preparedStep) return false;
        consumedStep = step;
        return true;
    }
}

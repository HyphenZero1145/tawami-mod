// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DelayedContactBatchTest {
    @Test
    void recordsAllPreparedContactMetadataById() {
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.beginStep(3, 17L);
        batch.record(1, 0.25f, -0.5f, 0.75f,
                0.1f, 0.2f, 0.7f, -1.0f, true, 42L, 84L);

        assertEquals(3, batch.count);
        assertEquals(17L, batch.preparedStep);
        assertTrue(batch.active[1]);
        assertEquals(0.25f, batch.nx[1], 0.0f);
        assertEquals(-0.5f, batch.ny[1], 0.0f);
        assertEquals(0.75f, batch.nz[1], 0.0f);
        assertEquals(0.1f, batch.weightA[1], 0.0f);
        assertEquals(0.2f, batch.weightB[1], 0.0f);
        assertEquals(0.7f, batch.weightC[1], 0.0f);
        assertEquals(-1.0f, batch.side[1], 0.0f);
        assertTrue(batch.swept[1]);
        assertEquals(42L, batch.pointRevision[1]);
        assertEquals(84L, batch.triangleRevision[1]);
        assertFalse(batch.active[0]);
    }

    @Test
    void beginStepClearsOnlyTheNewActiveRange() {
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.beginStep(4, 1L);
        batch.record(0, 0, 0, 1, 1, 0, 0, 1, false, 1L, 1L);
        batch.record(3, 0, 1, 0, 0, 1, 0, -1, true, 2L, 2L);

        batch.beginStep(2, 2L);
        assertEquals(2, batch.count);
        assertFalse(batch.active[0]);
        assertFalse(batch.active[1]);
        assertTrue(batch.active[3], "beginStep must not scan or clear beyond its active count");
        assertEquals(-1L, batch.consumedStep);
        assertThrows(IndexOutOfBoundsException.class,
                () -> batch.record(2, 0, 0, 1, 1, 0, 0, 1, false, 0L, 0L));
    }

    @Test
    void consumesExactlyOnceForTheMatchingPreparedStep() {
        DelayedContactBatch batch = new DelayedContactBatch();
        batch.beginStep(1, 9L);

        assertFalse(batch.consume(8L), "a different step cannot consume this batch");
        assertEquals(-1L, batch.consumedStep,
                "a rejected step must not poison the matching consume");
        assertTrue(batch.consume(9L));
        assertEquals(9L, batch.consumedStep);
        assertFalse(batch.consume(9L), "the same prepared step is consumable only once");

        batch.beginStep(0, 10L);
        assertEquals(-1L, batch.consumedStep);
        assertTrue(batch.consume(10L), "an empty prepared batch is still consumed once");
    }

    @Test
    void rejectsInvalidCapacityAndStepValues() {
        DelayedContactBatch batch = new DelayedContactBatch();
        assertThrows(IllegalArgumentException.class, () -> batch.beginStep(-1, 0L));
        assertThrows(IllegalArgumentException.class,
                () -> batch.beginStep(SoftBodyCollisionManager.MAX_CONTACTS + 1, 0L));
        assertThrows(IllegalArgumentException.class, () -> batch.beginStep(0, -1L));

        batch.beginStep(1, 3L);
        assertThrows(IndexOutOfBoundsException.class,
                () -> batch.record(-1, 0, 0, 1, 1, 0, 0, 1, false, 0L, 0L));
        assertThrows(IndexOutOfBoundsException.class,
                () -> batch.record(1, 0, 0, 1, 1, 0, 0, 1, false, 0L, 0L));
    }
}

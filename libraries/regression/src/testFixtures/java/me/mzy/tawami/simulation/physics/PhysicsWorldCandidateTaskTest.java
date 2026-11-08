package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

class PhysicsWorldCandidateTaskTest {
    /** Two vehicles at roughly a hundred meshlets each, the measured scene. */
    private static final int SCENE_MESHLETS = 208;

    @Test
    void finerTaskRangesOnMachinesWithMoreProcessors() {
        assertEquals(4, PhysicsWorld.candidateMeshletsPerTask(SCENE_MESHLETS, 32),
                "the measured optimum was taken on a 32-thread machine and must stay reproduced");
        assertEquals(13, PhysicsWorld.candidateMeshletsPerTask(SCENE_MESHLETS, 8));
        assertEquals(16, PhysicsWorld.candidateMeshletsPerTask(SCENE_MESHLETS, 4));
    }

    @Test
    void keepsAtLeastOneMeshletPerTask() {
        assertEquals(1, PhysicsWorld.candidateMeshletsPerTask(3, 32));
        assertEquals(1, PhysicsWorld.candidateMeshletsPerTask(0, 32));
    }
}

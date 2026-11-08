package me.mzy.tawami.minecraft.client;

import net.minecraft.util.math.Box;
import org.junit.jupiter.api.Test;

import java.util.HashSet;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ClientVehicleChunkAvailabilityTest {

    @Test
    void checksOnlyChunksOverlappedByEntityAabb() {
        Set<Long> requested = new HashSet<>();
        assertTrue(ClientVehicleManager.hasRequiredChunks(
                new Box(7, 0, 7, 9, 2, 9), (x, z) -> {
                    requested.add(key(x, z));
                    return x == 0 && z == 0;
                }));
        assertEquals(Set.of(key(0, 0)), requested);
    }

    @Test
    void requiresEveryChunkWhenAabbCrossesBothAxes() {
        Box bounds = new Box(15, 0, 15, 17, 2, 17);
        Set<Long> loaded = Set.of(key(0, 0), key(1, 0), key(0, 1), key(1, 1));
        assertTrue(ClientVehicleManager.hasRequiredChunks(
                bounds, (x, z) -> loaded.contains(key(x, z))));
        for (long missing : loaded) {
            assertFalse(ClientVehicleManager.hasRequiredChunks(
                    bounds, (x, z) -> loaded.contains(key(x, z)) && key(x, z) != missing));
        }
    }

    @Test
    void touchingChunkBoundaryDoesNotRequireNeighbour() {
        assertTrue(ClientVehicleManager.hasRequiredChunks(
                new Box(14, 0, 7, 16, 2, 9), (x, z) -> x == 0 && z == 0));
        assertTrue(ClientVehicleManager.hasRequiredChunks(
                new Box(-2, 0, 7, 0, 2, 9), (x, z) -> x == -1 && z == 0));
    }

    @Test
    void usesFloorSemanticsForNegativeWorldCoordinates() {
        assertTrue(ClientVehicleManager.hasRequiredChunks(
                new Box(-0.25, 0, 7, 0.25, 2, 9),
                (x, z) -> (x == -1 || x == 0) && z == 0));
        assertFalse(ClientVehicleManager.hasRequiredChunks(
                new Box(-0.25, 0, 7, 0.25, 2, 9), (x, z) -> x == 0 && z == 0));
    }

    @Test
    void resumesWhenAabbChunksBecomeAvailableAgain() {
        Box bounds = new Box(7, 0, 7, 9, 2, 9);
        assertFalse(ClientVehicleManager.hasRequiredChunks(bounds, (x, z) -> false));
        assertTrue(ClientVehicleManager.hasRequiredChunks(bounds, (x, z) -> true));
    }

    @Test
    void rejectsNonFiniteHorizontalBounds() {
        assertFalse(ClientVehicleManager.hasRequiredChunks(
                new Box(Double.NaN, 0, 7, 9, 2, 9), (x, z) -> true));
        assertFalse(ClientVehicleManager.hasRequiredChunks(
                new Box(7, 0, 7, Double.POSITIVE_INFINITY, 2, 9), (x, z) -> true));
    }

    private static long key(int x, int z) {
        return ((long) x << 32) ^ (z & 0xffffffffL);
    }
}

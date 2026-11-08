package me.mzy.tawami.minecraft.client.physics;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VoxelSnapshot;
import net.minecraft.util.math.BlockPos;
import net.minecraft.util.math.Box;
import net.minecraft.util.shape.VoxelShape;
import net.minecraft.world.World;

import java.util.List;

/** Reads Minecraft collision shapes into the physics world's reusable voxel snapshot. */
public final class MinecraftVoxelSampler implements SoftBodyVehicle.VoxelBlockSampler {
    private World world;
    private VoxelSnapshot snapshot;
    private BlockPos.Mutable mutablePos;

    public void capture(World world, SoftBodyVehicle vehicle, VoxelSnapshot snapshot,
                        BlockPos.Mutable mutablePos, double dt) {
        this.world = world;
        this.snapshot = snapshot;
        this.mutablePos = mutablePos;
        try {
            vehicle.scanVoxelSnapshot(dt, this);
        } finally {
            this.world = null;
            this.snapshot = null;
            this.mutablePos = null;
        }
    }

    @Override
    public void sampleBlock(int x, int y, int z) {
        long posLong = VoxelSnapshot.asLong(x, y, z);
        if (snapshot.hasCache(posLong)) return;

        mutablePos.set(x, y, z);
        VoxelShape shape = world.getBlockState(mutablePos).getCollisionShape(world, mutablePos);
        if (shape.isEmpty()) {
            snapshot.cacheBlock(posLong, VoxelSnapshot.TYPE_AIR, null);
            return;
        }

        List<Box> boxes = shape.getBoundingBoxes();
        boolean isFull = boxes.size() == 1
                && boxes.get(0).minX <= 0.01 && boxes.get(0).minY <= 0.01 && boxes.get(0).minZ <= 0.01
                && boxes.get(0).maxX >= 0.99 && boxes.get(0).maxY >= 0.99 && boxes.get(0).maxZ >= 0.99;
        if (isFull) {
            snapshot.cacheBlock(posLong, VoxelSnapshot.TYPE_FULL, null);
            return;
        }

        float[] aabbs = new float[boxes.size() * 6];
        int ptr = 0;
        for (Box box : boxes) {
            aabbs[ptr++] = (float) box.minX;
            aabbs[ptr++] = (float) box.minY;
            aabbs[ptr++] = (float) box.minZ;
            aabbs[ptr++] = (float) box.maxX;
            aabbs[ptr++] = (float) box.maxY;
            aabbs[ptr++] = (float) box.maxZ;
        }
        snapshot.cacheBlock(posLong, VoxelSnapshot.TYPE_COMPLEX, aabbs);
    }
}

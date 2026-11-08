package me.mzy.tawami.minecraft.client.minecraft;

/** Spawn/reset rotations retain Minecraft coordinate and trigonometry conventions. */
public final class MinecraftVehicleTransforms {
    private MinecraftVehicleTransforms() {}
    public static void rotateNodes(me.mzy.tawami.simulation.physics.NodeContainer nodes, float deltaYawDeg, float deltaPitchDeg, float deltaRollDeg) {

        // 转换为弧度
        float radYaw = (float) Math.toRadians(-deltaYawDeg); // MC 的 Yaw 顺逆时针是反的
        float radPitch = (float) Math.toRadians(-deltaPitchDeg);
        float radRoll = (float) Math.toRadians(deltaRollDeg);

        net.minecraft.util.math.Vec3d pos;

        for (int i = 0; i < nodes.count; i++) {
            // 1. 旋转当前坐标
            pos = new net.minecraft.util.math.Vec3d(nodes.posX[i], nodes.posY[i], nodes.posZ[i]);
            pos = pos.rotateZ(radRoll).rotateX(radPitch).rotateY(radYaw);

            nodes.posX[i] = (float) pos.x;
            nodes.posY[i] = (float) pos.y;
            nodes.posZ[i] = (float) pos.z;
        }
    }
}

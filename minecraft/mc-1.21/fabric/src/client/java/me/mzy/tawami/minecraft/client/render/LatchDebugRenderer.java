package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import net.fabricmc.fabric.api.client.rendering.v1.WorldRenderEvents;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.render.RenderLayer;
import net.minecraft.client.render.VertexConsumer;
import org.joml.Matrix4f;
import org.joml.Vector3d;
import org.joml.Vector3dc;

/** Draws the same volumes used by the Use action. */
public final class LatchDebugRenderer {
    private static final int AVAILABLE = 0xFFFFB84D;
    private static final int AIMED = 0xFF67FF91;
    private static final int CIRCLE_SEGMENTS = 24;
    private static boolean enabled;

    private LatchDebugRenderer() {}

    public static void setEnabled(boolean value) {
        enabled = value;
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(context -> {
            MinecraftClient client = MinecraftClient.getInstance();
            if (!enabled || client.player == null) return;
            float tickDelta = context.tickCounter().getTickDelta(true);
            var targets = ClientVehicleManager.latchTargets(client.player, tickDelta);
            var aimed = VehicleInputHandler.findAimedLatch(client, tickDelta, targets);
            var cameraPos = context.camera().getPos();
            Vector3d camera = new Vector3d(cameraPos.x, cameraPos.y, cameraPos.z);
            Matrix4f matrix = context.matrixStack().peek().getPositionMatrix();
            VertexConsumer lines = context.consumers().getBuffer(RenderLayer.getLines());
            for (var target : targets) {
                var volume = target.volume();
                if (volume.origin().distanceSquared(camera) > 32.0 * 32.0) continue;
                int color = target == aimed ? AIMED : AVAILABLE;
                if (volume.radius() > 0) {
                    sphere(lines, matrix, volume, camera, color);
                } else {
                    box(lines, matrix, volume, camera, color);
                }
            }
        });
    }

    private static void box(VertexConsumer lines, Matrix4f matrix, LatchTrigger.Volume volume,
                            Vector3dc camera, int color) {
        Vector3d[] corners = new Vector3d[8];
        for (int i = 0; i < corners.length; i++) corners[i] = volume.corner(i).sub(camera);
        for (int i = 0; i < corners.length; i++) {
            for (int bit = 1; bit < 8; bit <<= 1) {
                if ((i & bit) == 0) line(lines, matrix, corners[i], corners[i | bit], color);
            }
        }
    }

    private static void sphere(VertexConsumer lines, Matrix4f matrix, LatchTrigger.Volume volume,
                               Vector3dc camera, int color) {
        Vector3d center = volume.origin().sub(camera, new Vector3d());
        for (int axis = 0; axis < 3; axis++) {
            Vector3d last = circlePoint(center, axis, volume.radius(), 0);
            for (int step = 1; step <= CIRCLE_SEGMENTS; step++) {
                Vector3d next = circlePoint(center, axis, volume.radius(), step);
                line(lines, matrix, last, next, color);
                last = next;
            }
        }
    }

    private static Vector3d circlePoint(Vector3dc center, int axis, double radius, int step) {
        double angle = 2 * Math.PI * step / CIRCLE_SEGMENTS;
        Vector3d point = new Vector3d(center);
        int first = (axis + 1) % 3;
        int second = (axis + 2) % 3;
        point.setComponent(first, center.get(first) + radius * Math.cos(angle));
        point.setComponent(second, center.get(second) + radius * Math.sin(angle));
        return point;
    }

    private static void line(VertexConsumer lines, Matrix4f matrix, Vector3dc from, Vector3dc to, int color) {
        Vector3d direction = to.sub(from, new Vector3d()).normalize();
        if (!direction.isFinite()) return;
        lines.vertex(matrix, (float) from.x(), (float) from.y(), (float) from.z())
                .color(color).normal((float) direction.x, (float) direction.y, (float) direction.z);
        lines.vertex(matrix, (float) to.x(), (float) to.y(), (float) to.z())
                .color(color).normal((float) direction.x, (float) direction.y, (float) direction.z);
    }
}

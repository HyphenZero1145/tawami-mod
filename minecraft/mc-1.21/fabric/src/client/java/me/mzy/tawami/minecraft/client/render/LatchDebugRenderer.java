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
import org.joml.Vector3f;

import java.util.List;

/** Draws the same volumes used by the Use action plus always-on interaction markers. */
public final class LatchDebugRenderer {
    private static final int AVAILABLE = 0xFFFFB84D;
    private static final int AIMED = 0xFF67FF91;
    private static final int MARKER_AVAILABLE = 0xFF9C7138;
    private static final int MARKER_HIGHLIGHT = 0xFF67FF91;
    private static final int CIRCLE_SEGMENTS = 24;
    private static final int MARKER_SEGMENTS = 12;
    private static final double MARKER_RANGE = 6.0;
    private static boolean enabled;

    private LatchDebugRenderer() {}

    public static void setEnabled(boolean value) {
        enabled = value;
    }

    public static void register() {
        WorldRenderEvents.AFTER_ENTITIES.register(context -> {
            MinecraftClient client = MinecraftClient.getInstance();
            if (client.player == null || client.world == null) return;
            float tickDelta = context.tickCounter().getTickDelta(true);
            var targets = ClientVehicleManager.latchTargets(client.player, tickDelta);
            if (targets.isEmpty()) return;
            var aimed = VehicleInputHandler.findAimedLatch(client, tickDelta, targets);
            var cameraPos = context.camera().getPos();
            Vector3d camera = new Vector3d(cameraPos.x, cameraPos.y, cameraPos.z);
            Matrix4f matrix = context.matrixStack().peek().getPositionMatrix();
            VertexConsumer lines = context.consumers().getBuffer(RenderLayer.getLines());

            if (!enabled) {
                if (client.currentScreen != null) return;
                Vector3f forward = new Vector3f(0.0f, 0.0f, 1.0f)
                        .rotate(context.camera().getRotation());
                Vector3d ray = new Vector3d(forward.x, forward.y, forward.z);
                if (ray.lengthSquared() > 1.0e-10) ray.normalize();
                double reach = client.player.getEntityInteractionRange() + 0.75;
                ClientVehicleManager.LatchTarget highlighted = aimed != null ? aimed
                        : findNearbyLatch(targets, camera, ray, reach);
                renderMarkers(lines, matrix, camera, targets, aimed, highlighted);
                return;
            }

            ClientVehicleManager.LatchTarget hovered = aimed != null ? aimed
                    : findNearbyLatch(targets, camera, ray(context.camera()),
                            client.player.getEntityInteractionRange() + 0.75);
            for (var target : targets) {
                var volume = target.volume();
                if (volume.origin().distanceSquared(camera) > 32.0 * 32.0) continue;
                int color = target == aimed || target == hovered ? AIMED : AVAILABLE;
                if (volume.radius() > 0) {
                    sphere(lines, matrix, volume, camera, color, CIRCLE_SEGMENTS,
                            volume.radius());
                } else {
                    box(lines, matrix, volume, camera, color);
                }
            }
        });
    }

    private static Vector3d ray(net.minecraft.client.render.Camera camera) {
        Vector3f forward = new Vector3f(0.0f, 0.0f, 1.0f).rotate(camera.getRotation());
        Vector3d ray = new Vector3d(forward.x, forward.y, forward.z);
        return ray.lengthSquared() > 1.0e-10 ? ray.normalize() : new Vector3d(0.0, 0.0, 1.0);
    }

    /**
     * Always-on interaction button display: nearby latch triggers get a small
     * world-space ring at their center, and the trigger under/near the crosshair
     * is enlarged and switched to the bright highlight color.
     */
    private static void renderMarkers(VertexConsumer lines, Matrix4f matrix, Vector3dc camera,
                                      List<ClientVehicleManager.LatchTarget> targets,
                                      ClientVehicleManager.LatchTarget aimed,
                                      ClientVehicleManager.LatchTarget highlighted) {
        double pulse = 0.5 + 0.5 * Math.sin(System.nanoTime() * 1.0e-8);
        for (var target : targets) {
            LatchTrigger.Volume volume = target.volume();
            Vector3d center = volume.center();
            double distance = center.distance(camera);
            if (distance > MARKER_RANGE || distance < 1.0e-4) continue;
            boolean active = target == aimed || (highlighted != null && target == highlighted);
            // Constant-ish screen size, clamped so close/far triggers stay readable.
            double markerRadius = active
                    ? Math.max(0.055, Math.min(0.16, distance * 0.032))
                    : Math.max(0.035, Math.min(0.10, distance * 0.020));
            if (active) {
                markerRadius *= 1.0 + 0.08 * pulse;
            }
            int color = active ? MARKER_HIGHLIGHT : MARKER_AVAILABLE;
            sphere(lines, matrix, center, camera, markerRadius, color, MARKER_SEGMENTS);
            if (active) {
                // Inner dot + outer pulse ring reinforce the hovered button.
                sphere(lines, matrix, center, camera, markerRadius * 0.42, MARKER_HIGHLIGHT,
                        MARKER_SEGMENTS);
                sphere(lines, matrix, center, camera, markerRadius * 1.45, MARKER_HIGHLIGHT,
                        MARKER_SEGMENTS);
            }
        }
    }

    private static ClientVehicleManager.LatchTarget findNearbyLatch(
            List<ClientVehicleManager.LatchTarget> targets,
            Vector3dc origin, Vector3dc direction, double reach) {
        ClientVehicleManager.LatchTarget best = null;
        double bestScore = Double.MAX_VALUE;
        for (var target : targets) {
            LatchTrigger.Volume volume = target.volume();
            Vector3d toCenter = volume.center().sub(origin, new Vector3d());
            double along = toCenter.dot(direction);
            if (!(along > 0.0) || along > reach) continue;
            double perpendicularSq = Math.max(0.0, toCenter.lengthSquared() - along * along);
            double tolerance = Math.max(0.28, volume.boundingRadius() * 0.75 + 0.18);
            if (perpendicularSq > tolerance * tolerance) continue;
            double score = perpendicularSq / (tolerance * tolerance);
            if (score < bestScore) {
                bestScore = score;
                best = target;
            }
        }
        return best;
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
                               Vector3dc camera, int color, int segments, double radius) {
        Vector3d center = volume.origin().sub(camera, new Vector3d());
        sphere(lines, matrix, center, camera, radius, color, segments);
    }

    private static void sphere(VertexConsumer lines, Matrix4f matrix, Vector3dc worldCenter,
                               Vector3dc camera, double radius, int color, int segments) {
        Vector3d center = worldCenter.sub(camera, new Vector3d());
        for (int axis = 0; axis < 3; axis++) {
            Vector3d last = circlePoint(center, axis, radius, 0, segments);
            for (int step = 1; step <= segments; step++) {
                Vector3d next = circlePoint(center, axis, radius, step, segments);
                line(lines, matrix, last, next, color);
                last = next;
            }
        }
    }

    private static Vector3d circlePoint(Vector3dc center, int axis, double radius, int step, int segments) {
        double angle = 2 * Math.PI * step / segments;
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

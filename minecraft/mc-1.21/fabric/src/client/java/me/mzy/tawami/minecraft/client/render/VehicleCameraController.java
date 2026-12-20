package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.VehicleCameraData;
import net.minecraft.client.render.Camera;
import net.minecraft.util.math.Vec3d;
import org.joml.Vector3f;

/** Resolves the best available BeamNG camera into Minecraft world space. */
public final class VehicleCameraController {
    /**
     * Small downward driver-eye offset: the seat occupant anchor sits slightly
     * high relative to the windshield opening, so lower the eye a little.
     */
    static final double DRIVER_EYE_LIFT = -0.08;
    /**
     * Raises the third-person chase camera above the vehicle's mass centre so
     * the car is viewed from above its roof instead of at bumper height.
     */
    static final double EXTERIOR_CAMERA_LIFT_MIN = 0.30;
    static final double EXTERIOR_CAMERA_LIFT_MAX = 0.80;
    static final double EXTERIOR_CAMERA_LIFT_FACTOR = 0.35;

    private VehicleCameraController() {
    }

    public static Vec3d resolve(Camera camera, SoftBodyVehicle vehicle, boolean thirdPerson, float tickDelta) {
        float[] eye = new float[3];
        if (!thirdPerson && sampleSeatDriver(vehicle, tickDelta, eye)) {
            Vec3d seatEye = seatEyePosition(
                    me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getPos(), eye);
            return applySeatOffset(vehicle, tickDelta, seatEye);
        }
        VehicleCameraData.InternalCamera internal = vehicle.cameras.preferredInternal();
        if (!thirdPerson && internal != null) {
            Vec3d internalPosition = sampleWorldNode(vehicle, internal.nodeIndex(), tickDelta);
            return internalPosition == null
                    ? null
                    : applySeatOffset(vehicle, tickDelta,
                            internalPosition.add(0.0, DRIVER_EYE_LIFT, 0.0));
        }
        return resolveExterior(camera, vehicle, tickDelta);
    }

    /**
     * Adds the saved per-series seat offset (forward/left/up) to a first-person
     * eye position, expressed along the vehicle's deformed local axes.
     */
    static Vec3d applySeatOffset(SoftBodyVehicle vehicle, float tickDelta, Vec3d position) {
        if (position == null || vehicle == null) return position;
        TawamiConfig.SeatOffset offset = savedSeatOffset(vehicle);
        if (offset == null) return position;
        double[] delta = seatOffsetDelta(vehicle, tickDelta, offset.forward, offset.left, offset.up);
        return position.add(delta[0], delta[1], delta[2]);
    }

    private static TawamiConfig.SeatOffset savedSeatOffset(SoftBodyVehicle vehicle) {
        if (!TawamiConfigManager.isInitialized() || vehicle.flexbodies == null) return null;
        TawamiConfig.SeatOffset offset =
                TawamiConfigManager.get().seatOffset(vehicle.flexbodies.vehicleNamespace);
        if (offset == null) return null;
        if (!Double.isFinite(offset.forward) || !Double.isFinite(offset.left) || !Double.isFinite(offset.up)) {
            return null;
        }
        if (offset.forward == 0.0 && offset.left == 0.0 && offset.up == 0.0) return null;
        return offset;
    }

    /**
     * Converts an offset in blocks (positive forward/left/up) into the same
     * local frame as the sampled render nodes: {@code forward = ref - back},
     * {@code left = left - ref}, {@code up = up - ref}, falling back to the
     * undeformed world-aligned axes when the vehicle exposes no reference nodes.
     */
    static double[] seatOffsetDelta(SoftBodyVehicle vehicle, float tickDelta,
                                    double forward, double left, double up) {
        if (forward == 0.0 && left == 0.0 && up == 0.0) return new double[3];
        double[] forwardAxis = new double[3];
        double[] leftAxis = new double[3];
        double[] upAxis = new double[3];
        if (!sampleReferenceFrame(vehicle, tickDelta, forwardAxis, leftAxis, upAxis)) {
            // Undeformed node space: +Z is forward, +X is left, +Y is up.
            forwardAxis[2] = 1.0;
            leftAxis[0] = 1.0;
            upAxis[1] = 1.0;
        }
        return new double[]{
                forwardAxis[0] * forward + leftAxis[0] * left + upAxis[0] * up,
                forwardAxis[1] * forward + leftAxis[1] * left + upAxis[1] * up,
                forwardAxis[2] * forward + leftAxis[2] * left + upAxis[2] * up
        };
    }

    private static boolean sampleReferenceFrame(SoftBodyVehicle vehicle, float tickDelta,
                                                double[] forwardAxis, double[] leftAxis, double[] upAxis) {
        VehicleCameraData.RefNodes refs = vehicle.cameras.refNodes();
        if (refs == null) return false;
        float[] ref = new float[3], back = new float[3], left = new float[3], up = new float[3];
        if (!sampleLocalNode(vehicle, refs.ref(), tickDelta, ref)
                || !sampleLocalNode(vehicle, refs.back(), tickDelta, back)
                || !sampleLocalNode(vehicle, refs.left(), tickDelta, left)) {
            return false;
        }
        if (!normalized(ref[0] - back[0], ref[1] - back[1], ref[2] - back[2], forwardAxis)
                || !normalized(left[0] - ref[0], left[1] - ref[1], left[2] - ref[2], leftAxis)) {
            return false;
        }
        if (!sampleLocalNode(vehicle, refs.up(), tickDelta, up)
                || !normalized(up[0] - ref[0], up[1] - ref[1], up[2] - ref[2], upAxis)) {
            upAxis[0] = 0.0;
            upAxis[1] = 1.0;
            upAxis[2] = 0.0;
        }
        return true;
    }

    private static boolean normalized(double x, double y, double z, double[] out) {
        double length = Math.sqrt(x * x + y * y + z * z);
        if (!Double.isFinite(length) || length <= 1.0e-8) return false;
        out[0] = x / length;
        out[1] = y / length;
        out[2] = z / length;
        return true;
    }

    static Vec3d seatEyePosition(Vec3d entityPos, float[] eye) {
        return entityPos.add(eye[0], eye[1] + DRIVER_EYE_LIFT, eye[2]);
    }

    static double exteriorCameraLift(double vehicleHeight) {
        double basis = Double.isFinite(vehicleHeight) ? Math.max(0.0, vehicleHeight) : 0.0;
        return Math.max(EXTERIOR_CAMERA_LIFT_MIN,
                Math.min(EXTERIOR_CAMERA_LIFT_MAX, basis * EXTERIOR_CAMERA_LIFT_FACTOR));
    }

    /** Uses the same render timeline and origin as the vehicle skinning path. */
    static boolean sampleSeatDriver(SoftBodyVehicle vehicle, float tickDelta, float[] eye) {
        var seat = vehicle.cameras.seatDriver();
        if (seat == null) return false;
        float[] ref = new float[3], left = new float[3], back = new float[3];
        return sampleLocalNode(vehicle, seat.ref(), tickDelta, ref)
                && sampleLocalNode(vehicle, seat.left(), tickDelta, left)
                && sampleLocalNode(vehicle, seat.back(), tickDelta, back)
                && seat.sample(ref[0], ref[1], ref[2], left[0], left[1], left[2], back[0], back[1], back[2], eye);
    }

    /** Returns Minecraft yaw derived from BeamNG's deforming ref/back axis. */
    public static Float resolveVehicleYaw(SoftBodyVehicle vehicle, float tickDelta) {
        VehicleCameraData.RefNodes refs = vehicle.cameras.refNodes();
        if (refs == null) {
            return null;
        }
        float[] ref = new float[3];
        float[] back = new float[3];
        if (!sampleLocalNode(vehicle, refs.ref(), tickDelta, ref)
                || !sampleLocalNode(vehicle, refs.back(), tickDelta, back)) {
            return null;
        }
        double forwardX = ref[0] - back[0];
        double forwardZ = ref[2] - back[2];
        if (forwardX * forwardX + forwardZ * forwardZ <= 1.0e-8) {
            return null;
        }
        return (float) Math.toDegrees(Math.atan2(-forwardX, forwardZ));
    }

    private static Vec3d resolveExterior(Camera camera, SoftBodyVehicle vehicle, float tickDelta) {
        if (vehicle.nodes.count == 0) {
            return null;
        }

        Bounds bounds = bounds(vehicle, tickDelta);
        Vec3d center = bounds.center();
        VehicleCameraData.ExternalCamera metadata = vehicle.cameras.exteriorFallback();
        if (metadata != null) {
            VehicleCameraData.RefNodes refs = vehicle.cameras.refNodes();
            if (refs != null) {
                Vec3d ref = sampleWorldNode(vehicle, refs.ref(), tickDelta);
                Vec3d back = sampleWorldNode(vehicle, refs.back(), tickDelta);
                Vec3d left = sampleWorldNode(vehicle, refs.left(), tickDelta);
                Vec3d up = sampleWorldNode(vehicle, refs.up(), tickDelta);
                if (ref != null && back != null && left != null && up != null) {
                    Vec3d leftVector = left.subtract(ref);
                    Vec3d backVector = back.subtract(ref);
                    Vec3d upVector = up.subtract(ref);
                    if (leftVector.lengthSquared() > 1.0e-8
                            && backVector.lengthSquared() > 1.0e-8
                            && upVector.lengthSquared() > 1.0e-8) {
                        center = ref
                                .add(leftVector.normalize().multiply(metadata.offsetX()))
                                .add(upVector.normalize().multiply(metadata.offsetY()))
                                .add(backVector.normalize().multiply(-metadata.offsetZ()));
                    }
                }
            } else {
                center = center.add(metadata.offsetX(), metadata.offsetY(), metadata.offsetZ());
            }
        } else {
            center = center.add(0.0, Math.max(1.0, bounds.height() * 0.75), 0.0);
        }

        double distance = metadata != null
                ? Math.max(1.0, metadata.distance())
                : Math.max(3.0, bounds.horizontalLength() * 1.25);
        center = center.add(0.0, exteriorCameraLift(bounds.height()), 0.0);
        Vector3f forward = camera.getHorizontalPlane();
        return center.subtract(forward.x * distance, forward.y * distance, forward.z * distance);
    }

    private static Vec3d sampleWorldNode(SoftBodyVehicle vehicle, int node, float tickDelta) {
        float[] local = new float[3];
        if (!sampleLocalNode(vehicle, node, tickDelta, local)) {
            return null;
        }
        return new Vec3d(
                me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getX() + local[0],
                me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getY() + local[1],
                me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getZ() + local[2]
        );
    }

    private static boolean sampleLocalNode(SoftBodyVehicle vehicle, int node, float tickDelta, float[] out) {
        if (node < 0 || node >= vehicle.nodes.count) {
            return false;
        }
        boolean sampledTimeline;
        if (me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle) == null) {
            sampledTimeline = vehicle.renderTimeline.sampleNodeAtTickDelta(tickDelta, node, out);
        } else {
            Vec3d currentOrigin = me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getPos();
            sampledTimeline = vehicle.renderTimeline.sampleNodeAtTickDeltaRelativeTo(
                    tickDelta,
                    node,
                    currentOrigin.x,
                    currentOrigin.y,
                    currentOrigin.z,
                    out
            );
        }
        if (!sampledTimeline) {
            NodeContainer nodes = vehicle.nodes;
            out[0] = nodes.posX[node];
            out[1] = nodes.posY[node];
            out[2] = nodes.posZ[node];
        }
        return true;
    }

    private static Bounds bounds(SoftBodyVehicle vehicle, float tickDelta) {
        float[] point = new float[3];
        sampleLocalNode(vehicle, 0, tickDelta, point);
        double minBaseX = vehicle.nodes.baseX[0];
        double minBaseY = vehicle.nodes.baseY[0];
        double minBaseZ = vehicle.nodes.baseZ[0];
        double maxBaseX = minBaseX;
        double maxBaseY = minBaseY;
        double maxBaseZ = minBaseZ;
        double weightedX = 0.0;
        double weightedY = 0.0;
        double weightedZ = 0.0;
        double totalMass = 0.0;

        for (int node = 0; node < vehicle.nodes.count; node++) {
            sampleLocalNode(vehicle, node, tickDelta, point);
            minBaseX = Math.min(minBaseX, vehicle.nodes.baseX[node]);
            minBaseY = Math.min(minBaseY, vehicle.nodes.baseY[node]);
            minBaseZ = Math.min(minBaseZ, vehicle.nodes.baseZ[node]);
            maxBaseX = Math.max(maxBaseX, vehicle.nodes.baseX[node]);
            maxBaseY = Math.max(maxBaseY, vehicle.nodes.baseY[node]);
            maxBaseZ = Math.max(maxBaseZ, vehicle.nodes.baseZ[node]);
            double mass = Math.max(0.0, vehicle.nodes.mass[node]);
            weightedX += point[0] * mass;
            weightedY += point[1] * mass;
            weightedZ += point[2] * mass;
            totalMass += mass;
        }

        Vec3d entity = me.mzy.tawami.minecraft.client.ClientVehicleManager.entityFor(vehicle).getPos();
        Vec3d center = totalMass > 1.0e-8
                ? entity.add(weightedX / totalMass, weightedY / totalMass, weightedZ / totalMass)
                : entity;
        return new Bounds(
                center,
                maxBaseY - minBaseY,
                Math.max(maxBaseX - minBaseX, maxBaseZ - minBaseZ));
    }

    private record Bounds(Vec3d center, double height, double horizontalLength) {}
}

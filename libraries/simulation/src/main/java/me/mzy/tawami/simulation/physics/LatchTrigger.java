package me.mzy.tawami.simulation.physics;

import org.joml.Quaterniond;
import org.joml.Vector3d;
import org.joml.Vector3dc;

/** A legacy JBeam latch target attached to three moving nodes. */
public record LatchTrigger(
        SoftBodyVehicle.LatchHandle handle, int refNode, int xNode, int yNode,
        boolean sphere, PhysicsSpecs.Vec3 size, PhysicsSpecs.Vec3 offset, PhysicsSpecs.Vec3 rotation,
        double outwardSign
) {
    // Thin authored targets get a small aiming tolerance.
    private static final double PICK_MARGIN = 0.025;

    public record Hit(double distance, Vector3dc outward) {}

    public Hit pick(Vector3dc start, Vector3dc direction, double reach,
                    Vector3dc ref, Vector3dc x, Vector3dc y) {
        Vector3d axisX = x.sub(ref, new Vector3d()).normalize();
        Vector3d authoredY = y.sub(ref, new Vector3d()).normalize();
        Vector3d axisZ = axisX.cross(authoredY, new Vector3d());
        if (!(axisZ.lengthSquared() > 1e-10)) return null;
        axisZ.normalize();
        Vector3d axisY = axisZ.cross(axisX, new Vector3d());
        Vector3d origin = new Vector3d(ref).fma(offset.x(), axisX)
                .fma(offset.y(), authoredY).fma(offset.z(), axisZ);
        Vector3d delta = start.sub(origin, new Vector3d());
        Vector3d localStart = new Vector3d(delta.dot(axisX), delta.dot(axisY), delta.dot(axisZ));
        Vector3d localRay = new Vector3d(direction.dot(axisX), direction.dot(axisY), direction.dot(axisZ));
        double hit;
        if (sphere) {
            double radius = size.x() + PICK_MARGIN;
            double alongRay = -localStart.dot(localRay);
            double discriminant = radius * radius - (localStart.lengthSquared() - alongRay * alongRay);
            if (!(discriminant >= 0.0) || alongRay + Math.sqrt(discriminant) < 0.0) return null;
            hit = Math.max(0.0, alongRay - Math.sqrt(discriminant));
        } else {
            Quaterniond toBox = new Quaterniond()
                    .rotateX(Math.toRadians(-rotation.x()))
                    .rotateZ(Math.toRadians(-rotation.z()))
                    .rotateY(Math.toRadians(-rotation.y())).conjugate();
            toBox.transform(localStart);
            toBox.transform(localRay);
            hit = boxEntry(localStart, localRay, reach);
        }
        return hit < reach ? new Hit(hit, axisZ.mul(outwardSign)) : null;
    }

    private double boxEntry(Vector3dc start, Vector3dc ray, double reach) {
        double entry = 0.0;
        double exit = reach;
        double[] extents = {size.x(), size.y(), size.z()};
        for (int axis = 0; axis < 3; axis++) {
            double min = Math.min(0.0, extents[axis]) - PICK_MARGIN;
            double max = Math.max(0.0, extents[axis]) + PICK_MARGIN;
            double origin = start.get(axis);
            double direction = ray.get(axis);
            if (Math.abs(direction) < 1e-10) {
                if (origin < min || origin > max) return Double.POSITIVE_INFINITY;
                continue;
            }
            double first = (min - origin) / direction;
            double second = (max - origin) / direction;
            entry = Math.max(entry, Math.min(first, second));
            exit = Math.min(exit, Math.max(first, second));
            if (entry > exit) return Double.POSITIVE_INFINITY;
        }
        return entry;
    }
}

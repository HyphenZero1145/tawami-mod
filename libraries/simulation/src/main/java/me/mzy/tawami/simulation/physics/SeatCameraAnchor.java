package me.mzy.tawami.simulation.physics;

import org.joml.Vector3d;

/** A render/rider eye anchored to three real seat nodes, with no simulated occupant. */
public record SeatCameraAnchor(int ref, int left, int back, double u, double v, double height) {
    public static SeatCameraAnchor bind(NodeContainer nodes, int ref, int left, int back,
                                        double x, double y, double z) {
        Vector3d origin = new Vector3d(nodes.baseX[ref], nodes.baseY[ref], nodes.baseZ[ref]);
        Vector3d a = new Vector3d(nodes.baseX[left], nodes.baseY[left], nodes.baseZ[left]).sub(origin);
        Vector3d b = new Vector3d(nodes.baseX[back], nodes.baseY[back], nodes.baseZ[back]).sub(origin);
        Vector3d normal = new Vector3d(a).cross(b);
        double aa = a.dot(a), ab = a.dot(b), bb = b.dot(b);
        double determinant = aa * bb - ab * ab;
        if (!Double.isFinite(determinant) || determinant <= 1e-12) return null;
        normal.normalize();
        Vector3d offset = new Vector3d(x, y, z).sub(origin);
        double da = offset.dot(a), db = offset.dot(b);
        SeatCameraAnchor result = new SeatCameraAnchor(ref, left, back,
                (da * bb - db * ab) / determinant, (db * aa - da * ab) / determinant, offset.dot(normal));
        return Double.isFinite(result.u + result.v + result.height) ? result : null;
    }

    public boolean sample(float[] x, float[] y, float[] z, float[] out) {
        return sample(x[ref], y[ref], z[ref], x[left], y[left], z[left], x[back], y[back], z[back], out);
    }

    public boolean sample(double rx, double ry, double rz, double lx, double ly, double lz,
                          double bx, double by, double bz, float[] out) {
        double ax = lx - rx, ay = ly - ry, az = lz - rz;
        bx -= rx; by -= ry; bz -= rz;
        double nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        double length = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (!Double.isFinite(length) || length < 1e-8) return false;
        out[0] = (float) (rx + u * ax + v * bx + height * nx / length);
        out[1] = (float) (ry + u * ay + v * by + height * ny / length);
        out[2] = (float) (rz + u * az + v * bz + height * nz / length);
        return Float.isFinite(out[0]) && Float.isFinite(out[1]) && Float.isFinite(out[2]);
    }
}

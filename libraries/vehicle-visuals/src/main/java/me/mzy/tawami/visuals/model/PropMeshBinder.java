// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.simulation.physics.SlotTransform;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.PropContainer;
import me.mzy.tawami.simulation.physics.PropRuntime;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;

/** Binds a non-deforming prop mesh to its owner's three synthetic render nodes. */
final class PropMeshBinder {
    private PropMeshBinder() {}

    static int bind(FlexbodyContainer flex, SoftBodyVehicle vehicle, NodeContainer nodes,
                    int mesh, int propIndex, DaeMeshLoader.RawGeometry geom, int ptr) {
        if (geom == null || propIndex < 0 || propIndex >= vehicle.props.count) return ptr;
        PropContainer props = vehicle.props;
        int center = props.syntheticNodeBase(nodes.count, propIndex);
        props.originBound[propIndex]=false;
        props.originLocalX[propIndex]=props.originLocalY[propIndex]=props.originLocalZ[propIndex]=0;
        if (geom.positions == null || geom.vertexCount < 0
                || (long) geom.vertexCount * 3 > geom.positions.length
                || (geom.normals != null && (long) geom.vertexCount * 3 > geom.normals.length)
                || (geom.uvs != null && (long) geom.vertexCount * 2 > geom.uvs.length)) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        if (!validObjectAxes(geom)) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        int r = props.refNode[propIndex];
        int xn = props.xNode[propIndex];
        int yn = props.yNode[propIndex];
        if (!valid(r, nodes.count) || !valid(xn, nodes.count) || !valid(yn, nodes.count)) {
            flex.meshName[mesh] = "";
            return ptr;
        }

        double ax = nodes.baseX[xn] - nodes.baseX[r];
        double ay = nodes.baseY[xn] - nodes.baseY[r];
        double az = nodes.baseZ[xn] - nodes.baseZ[r];
        double bx = nodes.baseX[yn] - nodes.baseX[r];
        double by = nodes.baseY[yn] - nodes.baseY[r];
        double bz = nodes.baseZ[yn] - nodes.baseZ[r];
        double xLength = Math.sqrt(ax * ax + ay * ay + az * az);
        double yLength = Math.sqrt(bx * bx + by * by + bz * bz);
        if (!(xLength > 1.0e-12) || !(yLength > 1.0e-12)) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        double sine = Math.sqrt((ay * bz - az * by) * (ay * bz - az * by)
                + (az * bx - ax * bz) * (az * bx - ax * bz)
                + (ax * by - ay * bx) * (ax * by - ay * bx)) / (xLength * yLength);
        if (!(sine > 1.0e-5) || !Double.isFinite(sine)) {
            flex.meshName[mesh] = "";
            return ptr;
        }

        ax /= xLength;
        ay /= xLength;
        az /= xLength;
        double cx = ay * bz - az * by;
        double cy = az * bx - ax * bz;
        double cz = ax * by - ay * bx;
        double crossLength = Math.sqrt(cx * cx + cy * cy + cz * cz);
        cx /= crossLength;
        cy /= crossLength;
        cz /= crossLength;
        double[] ex = {ax, ay, az};
        double[] ez = {cx, cy, cz};
        double[] ey = {cy * az - cz * ay, cz * ax - cx * az, cx * ay - cy * ax};
        double[] origin = enginePoint(geom.originX, geom.originY, geom.originZ, flex.slotContext[mesh]);
        if (!renderable(origin[0]) || !renderable(origin[1]) || !renderable(origin[2])) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        double ox = origin[0] - nodes.baseX[r];
        double oy = origin[1] - nodes.baseY[r];
        double oz = origin[2] - nodes.baseZ[r];
        double offsetAlongX = ox * ax + oy * ay + oz * az;
        double offsetAlongY = ox * ey[0] + oy * ey[1] + oz * ey[2];
        double rawYAlongX = bx * ax + by * ay + bz * az;
        double rawYAlongY = bx * ey[0] + by * ey[1] + bz * ey[2];
        if (!(Math.abs(rawYAlongY) > 1.0e-12)) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        double localY = offsetAlongY / rawYAlongY;
        double localX = (offsetAlongX - localY * rawYAlongX) / xLength;
        props.originLocalX[propIndex] = (float) localX;
        props.originLocalY[propIndex] = (float) localY;
        props.originLocalZ[propIndex] = (float) (ox * cx + oy * cy + oz * cz);
        props.originBound[propIndex] = Float.isFinite(props.originLocalX[propIndex])
                && Float.isFinite(props.originLocalY[propIndex])
                && Float.isFinite(props.originLocalZ[propIndex]);
        if (!props.originBound[propIndex]) {
            flex.meshName[mesh] = "";
            return ptr;
        }
        for (int i = 0; i < geom.vertexCount; i++) {
            int out = ptr + i;
            int k = 3 * i;
            double dx = geom.positions[k] - geom.originX;
            double dy = geom.positions[k + 1] - geom.originY;
            double dz = geom.positions[k + 2] - geom.originZ;
            if (!renderable(dx) || !renderable(dy) || !renderable(dz)) {
                flex.meshName[mesh] = "";
                props.originBound[propIndex] = false;
                return ptr;
            }
            // Recover object-local coordinates from DaeMeshLoader's baked scene axes.
            flex.vCenterNode[out] = center;
            flex.vVxNode[out] = center + 1;
            flex.vVyNode[out] = center + 2;
            flex.vVzNode[out] = -1;
            flex.vUseCrossZ[out] = true;
            flex.vRestCrossLength[out] = 1.0f;
            flex.vWeightX[out] = (float) (dx * geom.axisXX + dy * geom.axisXY + dz * geom.axisXZ);
            flex.vWeightY[out] = (float) (dx * geom.axisYX + dy * geom.axisYY + dz * geom.axisYZ);
            flex.vWeightZ[out] = (float) (dx * geom.axisZX + dy * geom.axisZY + dz * geom.axisZZ);
            if (!Float.isFinite(flex.vWeightX[out]) || !Float.isFinite(flex.vWeightY[out])
                    || !Float.isFinite(flex.vWeightZ[out])) {
                flex.meshName[mesh] = "";
                props.originBound[propIndex] = false;
                return ptr;
            }
            if (flex.vNormWeightX != null) {
                double nx = geom.normals != null ? geom.normals[k] : 0;
                double ny = geom.normals != null ? geom.normals[k + 1] : 1;
                double nz = geom.normals != null ? geom.normals[k + 2] : 0;
                double lnx = nx * geom.axisXX + ny * geom.axisXY + nz * geom.axisXZ;
                double lny = nx * geom.axisYX + ny * geom.axisYY + nz * geom.axisYZ;
                double lnz = nx * geom.axisZX + ny * geom.axisZY + nz * geom.axisZZ;
                double n = Math.sqrt(lnx * lnx + lny * lny + lnz * lnz);
                if (Double.isFinite(n) && n > 1.0e-12) {
                    lnx /= n;
                    lny /= n;
                    lnz /= n;
                } else {
                    lnx = 0.0;
                    lny = 1.0;
                    lnz = 0.0;
                }
                flex.vNormWeightX[out] = (float) lnx;
                flex.vNormWeightY[out] = (float) lny;
                flex.vNormWeightZ[out] = (float) lnz;
            }
            if (flex.uvU != null && geom.uvs != null) {
                flex.uvU[out] = geom.uvs[i * 2];
                flex.uvV[out] = geom.uvs[i * 2 + 1];
            }
        }
        if (!seedRestPose(flex, vehicle, nodes, mesh, propIndex, ptr, geom.vertexCount)) return ptr;
        return ptr+geom.vertexCount;
    }

    private static boolean seedRestPose(FlexbodyContainer flex, SoftBodyVehicle vehicle, NodeContainer nodes,
                                        int mesh, int propIndex, int start, int count) {
        int size = vehicle.props.renderNodeCount(nodes.count);
        float[] x = new float[size];
        float[] y = new float[size];
        float[] z = new float[size];
        for (int i = 0; i < nodes.count; i++) {
            x[i] = nodes.posX[i];
            y[i] = nodes.posY[i];
            z[i] = nodes.posZ[i];
        }
        PropRuntime.appendRenderNodes(vehicle.props, vehicle, x, y, z, nodes.count);
        int center = vehicle.props.syntheticNodeBase(nodes.count, propIndex);
        double vx = x[center + 1] - x[center];
        double vy = y[center + 1] - y[center];
        double vz = z[center + 1] - z[center];
        double wx = x[center + 2] - x[center];
        double wy = y[center + 2] - y[center];
        double wz = z[center + 2] - z[center];
        double nx = vy * wz - vz * wy;
        double ny = vz * wx - vx * wz;
        double nz = vx * wy - vy * wx;
        double normalLength = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (normalLength > 1.0e-12) {
            nx /= normalLength;
            ny /= normalLength;
            nz /= normalLength;
        } else {
            nx = 0.0;
            ny = 0.0;
            nz = 0.0;
        }
        for (int i = 0; i < count; i++) {
            int at = start + i;
            double px = x[center] + vx * flex.vWeightX[at] + wx * flex.vWeightY[at] + nx * flex.vWeightZ[at];
            double py = y[center] + vy * flex.vWeightX[at] + wy * flex.vWeightY[at] + ny * flex.vWeightZ[at];
            double pz = z[center] + vz * flex.vWeightX[at] + wz * flex.vWeightY[at] + nz * flex.vWeightZ[at];
            if (!renderable(px) || !renderable(py) || !renderable(pz)) {
                flex.meshName[mesh] = "";
                vehicle.props.originBound[propIndex] = false;
                return false;
            }
            flex.skinnedPosX[at] = (float) px;
            flex.skinnedPosY[at] = (float) py;
            flex.skinnedPosZ[at] = (float) pz;
        }
        return true;
    }

    private static boolean valid(int index, int count) {
        return index >= 0 && index < count;
    }

    private static boolean renderable(double value) {
        return Double.isFinite(value) && Math.abs(value) <= Float.MAX_VALUE;
    }

    private static boolean validObjectAxes(DaeMeshLoader.RawGeometry geometry) {
        double xx = geometry.axisXX, xy = geometry.axisXY, xz = geometry.axisXZ;
        double yx = geometry.axisYX, yy = geometry.axisYY, yz = geometry.axisYZ;
        double zx = geometry.axisZX, zy = geometry.axisZY, zz = geometry.axisZZ;
        double xLength = Math.sqrt(xx * xx + xy * xy + xz * xz);
        double yLength = Math.sqrt(yx * yx + yy * yy + yz * yz);
        double zLength = Math.sqrt(zx * zx + zy * zy + zz * zz);
        if (!renderable(xLength) || !renderable(yLength) || !renderable(zLength)
                || Math.abs(xLength - 1.0) > 1.0e-4
                || Math.abs(yLength - 1.0) > 1.0e-4
                || Math.abs(zLength - 1.0) > 1.0e-4) return false;
        return Math.abs(xx * yx + xy * yy + xz * yz) <= 1.0e-4
                && Math.abs(xx * zx + xy * zy + xz * zz) <= 1.0e-4
                && Math.abs(yx * zx + yy * zy + yz * zz) <= 1.0e-4;
    }

    /** JBeam world coordinates become Minecraft coordinates by C(x,y,z)=(x,z,-y). */
    private static double[] enginePoint(double x, double y, double z, SlotTransform context) {
        if (context != null) {
            double[] transformed = context.transformNode(x, y, z);
            x = transformed[0];
            y = transformed[1];
            z = transformed[2];
        }
        return new double[]{x, z, -y};
    }

}

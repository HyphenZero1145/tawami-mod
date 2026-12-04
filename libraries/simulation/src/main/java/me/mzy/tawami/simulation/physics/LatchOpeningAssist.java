package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.List;

/** Drives the authored extension stop, then applies axial friction near full extension. */
final class LatchOpeningAssist {
    private static final double MAX_DRIVE_FORCE = 650.0;
    private static final double MAX_HOLD_FORCE = 180.0;
    private static final double STALL_TIME = 1.0;
    private static final double CAPTURE_FRACTION = 0.02;
    private static final double RELEASE_FRACTION = 0.07;
    private final List<Stop> stops;
    private final Stop drive;
    private double bestLength;
    private double stalledTime;
    private Stop held;

    private record Stop(int beam, int first, int second, double closed, double stroke) {
        double remaining(NodeContainer nodes, BoundedBeamContainer beams) {
            double dx = nodes.posX[second] - nodes.posX[first];
            double dy = nodes.posY[second] - nodes.posY[first];
            double dz = nodes.posZ[second] - nodes.posZ[first];
            return beams.longBoundary(beam, beams.restLength[beam]) - Math.sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    private LatchOpeningAssist(List<Stop> stops, Stop drive) {
        this.stops = stops;
        this.drive = drive;
        this.bestLength = drive.closed;
    }

    static LatchOpeningAssist find(SoftBodyVehicle vehicle, int flap) {
        var beams = vehicle.boundedBeams;
        var nodes = vehicle.nodes;
        int part = nodes.partId[flap];
        List<Stop> stops = new ArrayList<>();
        Stop drive = null;
        double stiffness = 0.0;
        for (int i = 0; i < beams.count; i++) {
            if (beams.broken[i] || beams.spring[i] > 0.0f || !(beams.limitSpring[i] > 0.0f)) continue;
            int a = beams.node1[i], b = beams.node2[i];
            if ((nodes.partId[a] == part) == (nodes.partId[b] == part)) continue;
            double dx = nodes.baseX[b] - nodes.baseX[a];
            double dy = nodes.baseY[b] - nodes.baseY[a];
            double dz = nodes.baseZ[b] - nodes.baseZ[a];
            double closed = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double stroke = beams.longBoundary(i, beams.baseRestLength[i]) - closed;
            if (!(stroke > PhysicsWorld.KINDA_SMALL_NUMBER) || !Double.isFinite(stroke)) continue;
            Stop stop = new Stop(i, a, b, closed, stroke);
            stops.add(stop);
            if (beams.limitSpring[i] > stiffness) {
                drive = stop;
                stiffness = beams.limitSpring[i];
            }
        }
        return drive == null ? null : new LatchOpeningAssist(stops, drive);
    }

    boolean apply(NodeContainer nodes, BoundedBeamContainer beams, float dt) {
        double remainingFraction = 1.0;
        if (held == null) {
            Stop nearest = null;
            for (int i = 0; i < stops.size(); i++) {
                Stop stop = stops.get(i);
                if (beams.broken[stop.beam]) continue;
                double fraction = stop.remaining(nodes, beams) / stop.stroke;
                if (fraction < remainingFraction) {
                    nearest = stop;
                    remainingFraction = fraction;
                }
            }
            if (remainingFraction <= CAPTURE_FRACTION) held = nearest;
        }
        Stop active = held == null ? drive : held;
        if (beams.broken[active.beam]) return false;
        int first = active.first, second = active.second;
        double stroke = active.stroke;
        double dx = nodes.posX[second] - nodes.posX[first];
        double dy = nodes.posY[second] - nodes.posY[first];
        double dz = nodes.posZ[second] - nodes.posZ[first];
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (!(length > PhysicsWorld.KINDA_SMALL_NUMBER) || !Double.isFinite(length)) return false;
        double x = dx / length, y = dy / length, z = dz / length;
        double speed = x * (nodes.velX[second] - nodes.velX[first])
                + y * (nodes.velY[second] - nodes.velY[first])
                + z * (nodes.velZ[second] - nodes.velZ[first]);
        double force;
        if (held != null) {
            // Friction can balance small disturbances at rest. A stronger closing
            // force can slip past it and clear the detent without restarting the drive.
            double remaining = beams.longBoundary(active.beam, beams.restLength[active.beam]) - length;
            if (remaining > RELEASE_FRACTION * stroke) return false;
            if (!(nodes.mass[first] > PhysicsWorld.KINDA_SMALL_NUMBER)
                    || !(nodes.mass[second] > PhysicsWorld.KINDA_SMALL_NUMBER)) return false;
            double invFirst = 1.0 / nodes.mass[first], invSecond = 1.0 / nodes.mass[second];
            double acceleration =
                    x * (nodes.forceX[second] * invSecond - nodes.forceX[first] * invFirst)
                    + y * (nodes.forceY[second] * invSecond - nodes.forceY[first] * invFirst)
                    + z * (nodes.forceZ[second] * invSecond - nodes.forceZ[first] * invFirst);
            double freeSpeed = speed + dt * acceleration;
            force = Math.clamp(-freeSpeed / (dt * (invFirst + invSecond)), -MAX_HOLD_FORCE, MAX_HOLD_FORCE);
        } else {
            stalledTime += dt;
            if (length > bestLength + 0.005 * stroke) {
                bestLength = length;
                stalledTime = 0.0;
            }
            if (stalledTime >= STALL_TIME) return false;
            double targetSpeed = stroke * Math.min(1.0, remainingFraction * 5.0);
            force = MAX_DRIVE_FORCE * Math.clamp((targetSpeed - speed) / stroke, -1.0, 1.0);
        }
        float fx = (float) (x * force), fy = (float) (y * force), fz = (float) (z * force);
        nodes.forceX[first] -= fx;
        nodes.forceY[first] -= fy;
        nodes.forceZ[first] -= fz;
        nodes.forceX[second] += fx;
        nodes.forceY[second] += fy;
        nodes.forceZ[second] += fz;
        return true;
    }
}

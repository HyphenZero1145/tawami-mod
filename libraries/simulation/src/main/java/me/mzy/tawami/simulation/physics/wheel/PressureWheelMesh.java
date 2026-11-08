/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.wheel;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Independently authored wheel geometry and connectivity, without solver or world state.
 * Inputs: public Pressure Wheels documentation, elementary circle geometry, and the
 * final-output experiments in docs/investigations/wheel-topology-20261027.
 * Historical source exposure is recorded in SOURCE_PROVENANCE.md; no clean-room claim.
 * PressureWheelRuntimeBuilder supplies container registration and coefficients separately.
 */
public final class PressureWheelMesh {
    private PressureWheelMesh() {}

    // Negative references are supplied by the caller, never generated vertices.
    public static final int AXLE_ONE = -1;
    public static final int AXLE_TWO = -2;
    public static final int STABILIZER = -3;

    public record Point(double x, double y, double z) {
        public Point {
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z))
                throw new IllegalArgumentException("Non-finite wheel coordinate");
        }
        public Point plus(Point b) { return new Point(x+b.x, y+b.y, z+b.z); }
        public Point minus(Point b) { return new Point(x-b.x, y-b.y, z-b.z); }
        public Point times(double a) { return new Point(x*a, y*a, z*a); }
        public double dot(Point b) { return x*b.x+y*b.y+z*b.z; }
        public Point cross(Point b) { return new Point(y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x); }
        public double length() { return Math.hypot(Math.hypot(x, y), z); }
        public Point unit() {
            double length = length();
            if (!(length > 1e-12) || !Double.isFinite(length))
                throw new IllegalArgumentException("Degenerate wheel frame vector");
            return times(1/length);
        }
    }

    /** The projected reference fixes angular phase, independent of any world coordinate system. */
    public record Frame(Point axleOne, Point axleTwo, Point radialReference) {
        public Frame {
            Objects.requireNonNull(axleOne);
            Objects.requireNonNull(axleTwo);
            Objects.requireNonNull(radialReference);
            axleTwo.minus(axleOne).unit();
        }
    }

    public record Dimensions(int rays, double hubRadius, double tireRadius,
                             double hubWidth, double tireWidth, double offset, boolean hasTire) {
        public Dimensions {
            if (rays < 4 || (rays & 1) != 0 || rays > 1024)
                throw new IllegalArgumentException("Wheel mesh requires an even ray count in [4,1024]");
            positive(hubRadius, "hub radius");
            positive(hubWidth, "hub width");
            if (!Double.isFinite(offset)) throw new IllegalArgumentException("Non-finite wheel offset");
            if (hasTire) {
                positive(tireRadius, "tire radius");
                positive(tireWidth, "tire width");
                if (tireRadius <= hubRadius) throw new IllegalArgumentException("Tire must enclose the hub");
            }
        }
    }

    /** Ordinary reinforcement wins over L reinforcement, matching the saved combination experiments. */
    public record Options(boolean lReinforcement, boolean ordinaryReinforcement,
                          boolean sideReinforcement, boolean treadReinforcement,
                          boolean peripheryReinforcement, boolean stabilizer) {
        public static final Options NONE = new Options(false, false, false, false, false, false);
    }

    /** Families identify geometry/parameter channels; they do not prescribe coefficients. */
    public enum Family {
        HUB_AXLE, HUB_PERIPHERY, HUB_CROSS, STABILIZER,
        TIRE_PERIPHERY, TIRE_TREAD, TIRE_SIDE,
        ORDINARY_REINFORCEMENT, L_REINFORCEMENT, SIDE_REINFORCEMENT,
        TREAD_REINFORCEMENT, PERIPHERY_REINFORCEMENT
    }
    public enum Kind { STANDARD, SIDEWALL, THREE_ROLE }
    public record Vertex(int ring, int slot, Point position) {}
    /** Two-ended records are undirected; third != null retains all three endpoint roles. */
    public record Link(Family family, Kind kind, int first, int second, Integer third) {}
    /** Ordered vertices describe the saved surface winding, without a solver pressure sign. */
    public record Face(int first, int second, int third) {}
    public record Mesh(int rays, List<Vertex> vertices, List<Link> links, List<Face> faces) {
        public Mesh {
            vertices = List.copyOf(vertices);
            links = List.copyOf(links);
            faces = List.copyOf(faces);
        }
        public int index(int ring, int slot) {
            if (ring < 0 || ring >= vertices.size()/rays) throw new IndexOutOfBoundsException("Wheel ring");
            return ring*rays+Math.floorMod(slot, rays);
        }
    }

    public static Mesh generate(Frame frame, Dimensions dimensions, Options options) {
        Objects.requireNonNull(frame);
        Objects.requireNonNull(dimensions);
        Objects.requireNonNull(options);
        Point axis = frame.axleTwo.minus(frame.axleOne).unit();
        Point radial = frame.radialReference.minus(axis.times(frame.radialReference.dot(axis))).unit();
        Point tangent = axis.cross(radial).unit();
        Point center = frame.axleOne.plus(frame.axleTwo.minus(frame.axleOne).times(.5));
        int n = dimensions.rays;
        double step = 2*Math.PI/n;
        var vertices = new ArrayList<Vertex>();
        for (int ring = 0; ring < (dimensions.hasTire ? 4 : 2); ring++) {
            boolean hub = ring < 2;
            double radius = hub ? dimensions.hubRadius : dimensions.tireRadius;
            double width = hub ? dimensions.hubWidth : dimensions.tireWidth;
            double axial = dimensions.offset + ((ring & 1) == 0 ? -width/2 : width/2);
            // Opposite diagonals use alternate half-step phases. Slot zero is a chosen label.
            double phase = -Math.PI + ((ring == 0 || ring == 3) ? .5 : 1)*step;
            Point ringCenter = center.plus(axis.times(axial));
            for (int slot = 0; slot < n; slot++) {
                double angle = phase + slot*step;
                Point p = ringCenter.plus(radial.times(radius*Math.cos(angle)))
                        .plus(tangent.times(radius*Math.sin(angle)));
                vertices.add(new Vertex(ring, slot, p));
            }
        }
        var output = new Assembly(n);
        for (int k = 0; k < n; k++) {
            for (int ring = 0; ring < 2; ring++) {
                output.fixed(Family.HUB_AXLE, ring, k, AXLE_ONE);
                output.fixed(Family.HUB_AXLE, ring, k, AXLE_TWO);
                output.edge(Family.HUB_PERIPHERY, Kind.STANDARD, ring,k,ring,k+1);
            }
            output.edge(Family.HUB_CROSS, Kind.STANDARD, 0,k,1,k);
            output.edge(Family.HUB_CROSS, Kind.STANDARD, 0,k,1,k-1);
            if (options.stabilizer) output.fixed(Family.STABILIZER, 1,k,STABILIZER);
            if (!dimensions.hasTire) continue;
            output.edge(Family.TIRE_PERIPHERY, Kind.STANDARD, 2,k,2,k+1);
            output.edge(Family.TIRE_PERIPHERY, Kind.STANDARD, 3,k,3,k+1);
            output.edge(Family.TIRE_TREAD, Kind.STANDARD, 2,k,3,k);
            output.edge(Family.TIRE_TREAD, Kind.STANDARD, 2,k,3,k+1);
            output.edge(Family.TIRE_SIDE, Kind.SIDEWALL, 0,k,2,k);
            output.edge(Family.TIRE_SIDE, Kind.SIDEWALL, 0,k,2,k-1);
            output.edge(Family.TIRE_SIDE, Kind.SIDEWALL, 1,k,3,k);
            output.edge(Family.TIRE_SIDE, Kind.SIDEWALL, 1,k,3,k+1);
            if (options.ordinaryReinforcement) {
                output.edge(Family.ORDINARY_REINFORCEMENT, Kind.STANDARD, 0,k,3,k);
                output.edge(Family.ORDINARY_REINFORCEMENT, Kind.STANDARD, 1,k,2,k);
            } else if (options.lReinforcement) {
                output.three(2,k,1,k,0,k);
                output.three(3,k,0,k,1,k);
            }
            if (options.sideReinforcement) {
                output.edge(Family.SIDE_REINFORCEMENT, Kind.SIDEWALL, 0,k,2,k+1);
                output.edge(Family.SIDE_REINFORCEMENT, Kind.SIDEWALL, 0,k,2,k-2);
                output.edge(Family.SIDE_REINFORCEMENT, Kind.SIDEWALL, 1,k,3,k-1);
                output.edge(Family.SIDE_REINFORCEMENT, Kind.SIDEWALL, 1,k,3,k+2);
            }
            if (options.treadReinforcement) {
                output.edge(Family.TREAD_REINFORCEMENT, Kind.STANDARD, 2,k,3,k-1);
                output.edge(Family.TREAD_REINFORCEMENT, Kind.STANDARD, 2,k,3,k+2);
            }
            if (options.peripheryReinforcement) {
                output.edge(Family.PERIPHERY_REINFORCEMENT, Kind.STANDARD, 2,k,2,k+2);
                output.edge(Family.PERIPHERY_REINFORCEMENT, Kind.STANDARD, 3,k,3,k+2);
            }
            output.face(0,k,0,k-1,1,k-1);
            output.face(0,k,0,k+1,2,k);
            output.face(0,k,1,k-1,1,k);
            output.face(0,k,2,k,2,k-1);
            output.face(2,k,3,k,2,k-1);
            output.face(2,k,3,k+1,3,k);
            output.face(3,k,1,k,1,k-1);
            output.face(3,k,1,k-1,3,k-1);
        }
        return new Mesh(n, vertices, output.links, output.faces);
    }

    private static void positive(double value, String name) {
        if (!(value > 0) || !Double.isFinite(value)) throw new IllegalArgumentException("Invalid "+name);
    }

    private static final class Assembly {
        final int rays;
        final List<Link> links = new ArrayList<>();
        final List<Face> faces = new ArrayList<>();
        Assembly(int rays) { this.rays = rays; }
        int at(int ring, int slot) { return ring*rays+Math.floorMod(slot,rays); }
        void fixed(Family family, int ring, int slot, int fixed) {
            links.add(new Link(family, Kind.STANDARD, at(ring,slot), fixed, null));
        }
        void edge(Family family, Kind kind, int r1, int s1, int r2, int s2) {
            links.add(new Link(family, kind, at(r1,s1), at(r2,s2), null));
        }
        void three(int r1, int s1, int r2, int s2, int r3, int s3) {
            links.add(new Link(Family.L_REINFORCEMENT, Kind.THREE_ROLE, at(r1,s1), at(r2,s2), at(r3,s3)));
        }
        void face(int r1, int s1, int r2, int s2, int r3, int s3) {
            faces.add(new Face(at(r1,s1), at(r2,s2), at(r3,s3)));
        }
    }
}

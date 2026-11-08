package me.mzy.tawami.simulation.physics;

import jdk.incubator.vector.FloatVector;
import jdk.incubator.vector.VectorSpecies;
import jdk.incubator.vector.VectorOperators;

/** Isolated incubator-API kernel; callers must tolerate its module being unavailable. */
final class NormalBeamSimdKernel {
    private NormalBeamSimdKernel() {}

    static boolean available(int width) {
        // Preferred width is the JVM's platform recommendation, not a guarantee
        // that indexed gather/scatter is intrinsified. Measure those costs too.
        return (width == 4 || width == 8) && width <= FloatVector.SPECIES_PREFERRED.length();
    }

    // Separate constant-species bodies are intentional: a runtime species phi
    // can prevent C2 from intrinsifying Vector API operations and allocate vectors.
    static void calculate(int width, int[] n1, int[] n2, int[] ids,
                          NodeContainer nodes, BeamContainer beams,
                          float[] springOut, float[] totalOut, float[] invDistOut,
                          float[] dxOut, float[] dyOut, float[] dzOut) {
        if (width == 4) FourLane.calculate(n1, n2, ids, nodes, beams, springOut, totalOut, invDistOut, dxOut, dyOut, dzOut);
        else EightLane.calculate(n1, n2, ids, nodes, beams, springOut, totalOut, invDistOut, dxOut, dyOut, dzOut);
    }

    static void accumulate(int width, int[] n1, int[] n2, NodeContainer nodes,
                           float[] total, float[] invDist, float[] dx, float[] dy, float[] dz,
                           boolean[] active) {
        if (width == 4) FourLane.accumulate(n1, n2, nodes, total, invDist, dx, dy, dz, active);
        else EightLane.accumulate(n1, n2, nodes, total, invDist, dx, dy, dz, active);
    }

    /** Returns only lanes needing the original scalar plastic/fracture path. */
    static long solveFused(int width, int[] n1, int[] n2, int[] ids,
                           NodeContainer nodes, BeamContainer beams, long liveBits) {
        return width == 4 ? FourLane.solveFused(n1, n2, ids, nodes, beams, liveBits)
                : EightLane.solveFused(n1, n2, ids, nodes, beams, liveBits);
    }

    private static final class FourLane {
        /** Fills spring force, total force, and inverse length for one complete packet. */
        static long solveFused(int[] n1, int[] n2, int[] ids,
                               NodeContainer nodes, BeamContainer beams, long liveBits) {
            VectorSpecies<Float> species = FloatVector.SPECIES_128;
            FloatVector x1 = FloatVector.fromArray(species, nodes.posX, 0, n1, 0);
            FloatVector y1 = FloatVector.fromArray(species, nodes.posY, 0, n1, 0);
            FloatVector z1 = FloatVector.fromArray(species, nodes.posZ, 0, n1, 0);
            FloatVector x2 = FloatVector.fromArray(species, nodes.posX, 0, n2, 0);
            FloatVector y2 = FloatVector.fromArray(species, nodes.posY, 0, n2, 0);
            FloatVector z2 = FloatVector.fromArray(species, nodes.posZ, 0, n2, 0);
            FloatVector dx = x2.sub(x1), dy = y2.sub(y1), dz = z2.sub(z1);
            FloatVector distSq = dx.mul(dx).add(dy.mul(dy)).add(dz.mul(dz));
            FloatVector safeDistSq = distSq.blend(1.0f,
                    distSq.compare(VectorOperators.LT, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            FloatVector distance = safeDistSq.sqrt();
            FloatVector invDist = FloatVector.broadcast(species, 1.0f).div(distance);
            FloatVector rest = FloatVector.fromArray(species, beams.restLength, 0, ids, 0)
                    .mul(FloatVector.fromArray(species, beams.actuationRatio, 0, ids, 0));
            FloatVector stiffness = FloatVector.fromArray(species, beams.spring, 0, ids, 0);
            FloatVector spring = stiffness.mul(distance.sub(rest));
            FloatVector vx = FloatVector.fromArray(species, nodes.velX, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velX, 0, n1, 0));
            FloatVector vy = FloatVector.fromArray(species, nodes.velY, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velY, 0, n1, 0));
            FloatVector vz = FloatVector.fromArray(species, nodes.velZ, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velZ, 0, n1, 0));
            FloatVector rel = vx.mul(dx).add(vy.mul(dy)).add(vz.mul(dz)).mul(invDist);
            FloatVector total = spring.add(FloatVector.fromArray(species, beams.damp, 0, ids, 0).mul(rel));
            var live = jdk.incubator.vector.VectorMask.fromLong(species, liveBits)
                    .and(distSq.compare(VectorOperators.GE, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            var fracture = total.abs().compare(VectorOperators.GT,
                    FloatVector.fromArray(species, beams.strength, 0, ids, 0));
            var plastic = stiffness.compare(VectorOperators.GT, SoftBodyVehicle.KINDA_SMALL_NUMBER)
                    .and(spring.abs().compare(VectorOperators.GT,
                            FloatVector.fromArray(species, beams.deform, 0, ids, 0)));
            var exceptional = live.and(fracture.or(plastic));
            var ordinary = live.andNot(exceptional);
            // Ordinary arithmetic stays in vectors. Exceptional lanes are
            // excluded here and solved once by the original scalar formula.
            FloatVector fx = total.mul(dx).mul(invDist);
            FloatVector fy = total.mul(dy).mul(invDist);
            FloatVector fz = total.mul(dz).mul(invDist);
            FloatVector.fromArray(species, nodes.forceX, 0, n1, 0).add(fx).intoArray(nodes.forceX, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceY, 0, n1, 0).add(fy).intoArray(nodes.forceY, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceZ, 0, n1, 0).add(fz).intoArray(nodes.forceZ, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceX, 0, n2, 0).sub(fx).intoArray(nodes.forceX, 0, n2, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceY, 0, n2, 0).sub(fy).intoArray(nodes.forceY, 0, n2, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceZ, 0, n2, 0).sub(fz).intoArray(nodes.forceZ, 0, n2, 0, ordinary);
            return exceptional.toLong();
        }

        static void calculate(int[] n1, int[] n2, int[] ids,
                              NodeContainer nodes, BeamContainer beams,
                              float[] springOut, float[] totalOut, float[] invDistOut,
                              float[] dxOut, float[] dyOut, float[] dzOut) {
            VectorSpecies<Float> species = FloatVector.SPECIES_128;
            FloatVector x1 = FloatVector.fromArray(species, nodes.posX, 0, n1, 0);
            FloatVector y1 = FloatVector.fromArray(species, nodes.posY, 0, n1, 0);
            FloatVector z1 = FloatVector.fromArray(species, nodes.posZ, 0, n1, 0);
            FloatVector x2 = FloatVector.fromArray(species, nodes.posX, 0, n2, 0);
            FloatVector y2 = FloatVector.fromArray(species, nodes.posY, 0, n2, 0);
            FloatVector z2 = FloatVector.fromArray(species, nodes.posZ, 0, n2, 0);
            FloatVector dx = x2.sub(x1), dy = y2.sub(y1), dz = z2.sub(z1);
            FloatVector distSq = dx.mul(dx).add(dy.mul(dy)).add(dz.mul(dz));
            FloatVector safeDistSq = distSq.blend(1.0f,
                    distSq.compare(VectorOperators.LT, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            FloatVector distance = safeDistSq.sqrt();
            FloatVector invDist = FloatVector.broadcast(species, 1.0f).div(distance);
            FloatVector rest = FloatVector.fromArray(species, beams.restLength, 0, ids, 0)
                    .mul(FloatVector.fromArray(species, beams.actuationRatio, 0, ids, 0));
            FloatVector spring = FloatVector.fromArray(species, beams.spring, 0, ids, 0)
                    .mul(distance.sub(rest));
            FloatVector vx = FloatVector.fromArray(species, nodes.velX, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velX, 0, n1, 0));
            FloatVector vy = FloatVector.fromArray(species, nodes.velY, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velY, 0, n1, 0));
            FloatVector vz = FloatVector.fromArray(species, nodes.velZ, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velZ, 0, n1, 0));
            FloatVector rel = vx.mul(dx).add(vy.mul(dy)).add(vz.mul(dz)).mul(invDist);
            FloatVector total = spring.add(FloatVector.fromArray(species, beams.damp, 0, ids, 0).mul(rel));
            spring.intoArray(springOut, 0);
            total.intoArray(totalOut, 0);
            invDist.intoArray(invDistOut, 0);
            dx.intoArray(dxOut, 0); dy.intoArray(dyOut, 0); dz.intoArray(dzOut, 0);
        }


        static void accumulate(int[] n1, int[] n2, NodeContainer nodes,
                               float[] total, float[] invDist, float[] dx, float[] dy, float[] dz,
                               boolean[] active) {
            VectorSpecies<Float> species = FloatVector.SPECIES_128;
            var mask = jdk.incubator.vector.VectorMask.fromArray(species, active, 0);
            FloatVector force = FloatVector.fromArray(species, total, 0);
            FloatVector inv = FloatVector.fromArray(species, invDist, 0);
            FloatVector fx = force.mul(FloatVector.fromArray(species, dx, 0)).mul(inv);
            FloatVector fy = force.mul(FloatVector.fromArray(species, dy, 0)).mul(inv);
            FloatVector fz = force.mul(FloatVector.fromArray(species, dz, 0)).mul(inv);
            FloatVector.fromArray(species, nodes.forceX, 0, n1, 0).add(fx).intoArray(nodes.forceX, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceY, 0, n1, 0).add(fy).intoArray(nodes.forceY, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceZ, 0, n1, 0).add(fz).intoArray(nodes.forceZ, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceX, 0, n2, 0).sub(fx).intoArray(nodes.forceX, 0, n2, 0, mask);
            FloatVector.fromArray(species, nodes.forceY, 0, n2, 0).sub(fy).intoArray(nodes.forceY, 0, n2, 0, mask);
            FloatVector.fromArray(species, nodes.forceZ, 0, n2, 0).sub(fz).intoArray(nodes.forceZ, 0, n2, 0, mask);
        }
    }

    private static final class EightLane {
        /** Fills spring force, total force, and inverse length for one complete packet. */
        static long solveFused(int[] n1, int[] n2, int[] ids,
                               NodeContainer nodes, BeamContainer beams, long liveBits) {
            VectorSpecies<Float> species = FloatVector.SPECIES_256;
            FloatVector x1 = FloatVector.fromArray(species, nodes.posX, 0, n1, 0);
            FloatVector y1 = FloatVector.fromArray(species, nodes.posY, 0, n1, 0);
            FloatVector z1 = FloatVector.fromArray(species, nodes.posZ, 0, n1, 0);
            FloatVector x2 = FloatVector.fromArray(species, nodes.posX, 0, n2, 0);
            FloatVector y2 = FloatVector.fromArray(species, nodes.posY, 0, n2, 0);
            FloatVector z2 = FloatVector.fromArray(species, nodes.posZ, 0, n2, 0);
            FloatVector dx = x2.sub(x1), dy = y2.sub(y1), dz = z2.sub(z1);
            FloatVector distSq = dx.mul(dx).add(dy.mul(dy)).add(dz.mul(dz));
            FloatVector safeDistSq = distSq.blend(1.0f,
                    distSq.compare(VectorOperators.LT, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            FloatVector distance = safeDistSq.sqrt();
            FloatVector invDist = FloatVector.broadcast(species, 1.0f).div(distance);
            FloatVector rest = FloatVector.fromArray(species, beams.restLength, 0, ids, 0)
                    .mul(FloatVector.fromArray(species, beams.actuationRatio, 0, ids, 0));
            FloatVector stiffness = FloatVector.fromArray(species, beams.spring, 0, ids, 0);
            FloatVector spring = stiffness.mul(distance.sub(rest));
            FloatVector vx = FloatVector.fromArray(species, nodes.velX, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velX, 0, n1, 0));
            FloatVector vy = FloatVector.fromArray(species, nodes.velY, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velY, 0, n1, 0));
            FloatVector vz = FloatVector.fromArray(species, nodes.velZ, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velZ, 0, n1, 0));
            FloatVector rel = vx.mul(dx).add(vy.mul(dy)).add(vz.mul(dz)).mul(invDist);
            FloatVector total = spring.add(FloatVector.fromArray(species, beams.damp, 0, ids, 0).mul(rel));
            var live = jdk.incubator.vector.VectorMask.fromLong(species, liveBits)
                    .and(distSq.compare(VectorOperators.GE, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            var fracture = total.abs().compare(VectorOperators.GT,
                    FloatVector.fromArray(species, beams.strength, 0, ids, 0));
            var plastic = stiffness.compare(VectorOperators.GT, SoftBodyVehicle.KINDA_SMALL_NUMBER)
                    .and(spring.abs().compare(VectorOperators.GT,
                            FloatVector.fromArray(species, beams.deform, 0, ids, 0)));
            var exceptional = live.and(fracture.or(plastic));
            var ordinary = live.andNot(exceptional);
            // Ordinary arithmetic stays in vectors. Exceptional lanes are
            // excluded here and solved once by the original scalar formula.
            FloatVector fx = total.mul(dx).mul(invDist);
            FloatVector fy = total.mul(dy).mul(invDist);
            FloatVector fz = total.mul(dz).mul(invDist);
            FloatVector.fromArray(species, nodes.forceX, 0, n1, 0).add(fx).intoArray(nodes.forceX, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceY, 0, n1, 0).add(fy).intoArray(nodes.forceY, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceZ, 0, n1, 0).add(fz).intoArray(nodes.forceZ, 0, n1, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceX, 0, n2, 0).sub(fx).intoArray(nodes.forceX, 0, n2, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceY, 0, n2, 0).sub(fy).intoArray(nodes.forceY, 0, n2, 0, ordinary);
            FloatVector.fromArray(species, nodes.forceZ, 0, n2, 0).sub(fz).intoArray(nodes.forceZ, 0, n2, 0, ordinary);
            return exceptional.toLong();
        }

        static void calculate(int[] n1, int[] n2, int[] ids,
                              NodeContainer nodes, BeamContainer beams,
                              float[] springOut, float[] totalOut, float[] invDistOut,
                              float[] dxOut, float[] dyOut, float[] dzOut) {
            VectorSpecies<Float> species = FloatVector.SPECIES_256;
            FloatVector x1 = FloatVector.fromArray(species, nodes.posX, 0, n1, 0);
            FloatVector y1 = FloatVector.fromArray(species, nodes.posY, 0, n1, 0);
            FloatVector z1 = FloatVector.fromArray(species, nodes.posZ, 0, n1, 0);
            FloatVector x2 = FloatVector.fromArray(species, nodes.posX, 0, n2, 0);
            FloatVector y2 = FloatVector.fromArray(species, nodes.posY, 0, n2, 0);
            FloatVector z2 = FloatVector.fromArray(species, nodes.posZ, 0, n2, 0);
            FloatVector dx = x2.sub(x1), dy = y2.sub(y1), dz = z2.sub(z1);
            FloatVector distSq = dx.mul(dx).add(dy.mul(dy)).add(dz.mul(dz));
            FloatVector safeDistSq = distSq.blend(1.0f,
                    distSq.compare(VectorOperators.LT, SoftBodyVehicle.KINDA_SMALL_NUMBER));
            FloatVector distance = safeDistSq.sqrt();
            FloatVector invDist = FloatVector.broadcast(species, 1.0f).div(distance);
            FloatVector rest = FloatVector.fromArray(species, beams.restLength, 0, ids, 0)
                    .mul(FloatVector.fromArray(species, beams.actuationRatio, 0, ids, 0));
            FloatVector spring = FloatVector.fromArray(species, beams.spring, 0, ids, 0)
                    .mul(distance.sub(rest));
            FloatVector vx = FloatVector.fromArray(species, nodes.velX, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velX, 0, n1, 0));
            FloatVector vy = FloatVector.fromArray(species, nodes.velY, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velY, 0, n1, 0));
            FloatVector vz = FloatVector.fromArray(species, nodes.velZ, 0, n2, 0)
                    .sub(FloatVector.fromArray(species, nodes.velZ, 0, n1, 0));
            FloatVector rel = vx.mul(dx).add(vy.mul(dy)).add(vz.mul(dz)).mul(invDist);
            FloatVector total = spring.add(FloatVector.fromArray(species, beams.damp, 0, ids, 0).mul(rel));
            spring.intoArray(springOut, 0);
            total.intoArray(totalOut, 0);
            invDist.intoArray(invDistOut, 0);
            dx.intoArray(dxOut, 0); dy.intoArray(dyOut, 0); dz.intoArray(dzOut, 0);
        }


        static void accumulate(int[] n1, int[] n2, NodeContainer nodes,
                               float[] total, float[] invDist, float[] dx, float[] dy, float[] dz,
                               boolean[] active) {
            VectorSpecies<Float> species = FloatVector.SPECIES_256;
            var mask = jdk.incubator.vector.VectorMask.fromArray(species, active, 0);
            FloatVector force = FloatVector.fromArray(species, total, 0);
            FloatVector inv = FloatVector.fromArray(species, invDist, 0);
            FloatVector fx = force.mul(FloatVector.fromArray(species, dx, 0)).mul(inv);
            FloatVector fy = force.mul(FloatVector.fromArray(species, dy, 0)).mul(inv);
            FloatVector fz = force.mul(FloatVector.fromArray(species, dz, 0)).mul(inv);
            FloatVector.fromArray(species, nodes.forceX, 0, n1, 0).add(fx).intoArray(nodes.forceX, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceY, 0, n1, 0).add(fy).intoArray(nodes.forceY, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceZ, 0, n1, 0).add(fz).intoArray(nodes.forceZ, 0, n1, 0, mask);
            FloatVector.fromArray(species, nodes.forceX, 0, n2, 0).sub(fx).intoArray(nodes.forceX, 0, n2, 0, mask);
            FloatVector.fromArray(species, nodes.forceY, 0, n2, 0).sub(fy).intoArray(nodes.forceY, 0, n2, 0, mask);
            FloatVector.fromArray(species, nodes.forceZ, 0, n2, 0).sub(fz).intoArray(nodes.forceZ, 0, n2, 0, mask);
        }
    }
}

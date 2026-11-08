// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Checks the real-arithmetic geometric bound for a plane-gap separation certificate.
 * This does not establish equivalence to the resolver's one-sided PBD response or
 * its finite-iteration CCD behavior, and it does not model floating-point roundoff.
 */
class PlaneSeparationCertificateMathTest {
    private static final double TAU = 0.01;
    private static final double THICKNESS = 0.025;
    private static final double EXPANDED_WEIGHT_BOUND = 1.0 + 3.0 * TAU;

    @Test
    void barycentricToleranceDomainHasTheExpectedWeightBound() {
        double[][] vertices = {
                {-TAU, -TAU},
                {-TAU, 1.0 + 2.0 * TAU},
                {1.0 + 2.0 * TAU, -TAU}
        };

        double maximum = 0.0;
        for (double[] vertex : vertices) {
            maximum = Math.max(maximum, Math.abs(vertex[0]) + Math.abs(vertex[1]));
        }
        assertEquals(EXPANDED_WEIGHT_BOUND, maximum, 1.0e-15);
    }

    @Test
    void expandedWeightFactorCannotBeDroppedFromEdgeMotionSlack() {
        double clearance = 0.1;
        double edgeMotion = clearance / (1.0 + 1.5 * TAU);
        double[] vertex = {1.0 + 2.0 * TAU, -TAU};
        Vec b = new Vec(1.0, 0.0, 0.0);
        Vec c = new Vec(0.0, 1.0, 0.0);
        Vec point = new Vec(vertex[0], vertex[1], THICKNESS + clearance);
        Vec bMotion = new Vec(0.0, 0.0, edgeMotion);
        Vec cMotion = new Vec(0.0, 0.0, -edgeMotion);

        // B moves toward the point's plane offset and C moves away. At this expanded
        // vertex, the two edge motions add instead of canceling.
        double expandedPointDisplacement = vertex[0] * edgeMotion + vertex[1] * -edgeMotion;
        Vec movedExpandedPoint = b.add(bMotion).scale(vertex[0])
                .add(c.add(cMotion).scale(vertex[1]));
        double resultingDistance = point.subtract(movedExpandedPoint).length();

        assertTrue(edgeMotion < clearance,
                "an unscaled edge-motion check would accept this displacement");
        assertEquals(EXPANDED_WEIGHT_BOUND * edgeMotion, expandedPointDisplacement, 1.0e-15);
        assertTrue(resultingDistance < THICKNESS,
                "the expanded triangle crosses the thickness boundary without the weight factor");
    }

    @Test
    void planeGapAndRelativeMotionBoundKeepExpandedTriangleSeparated() {
        Random random = new Random(0x51A7ECAFEL);
        double[][] expandedDomainVertices = {
                {-TAU, -TAU},
                {-TAU, 1.0 + 2.0 * TAU},
                {1.0 + 2.0 * TAU, -TAU}
        };

        for (int sample = 0; sample < 600; sample++) {
            Vec a = new Vec(0.0, 0.0, 0.0);
            Vec b;
            Vec c;
            Vec normal;
            Vec cross;
            do {
                b = randomVec(random, 2.0);
                c = randomVec(random, 2.0);
                cross = b.cross(c);
            } while (cross.dot(cross) < 1.0e-5);
            normal = cross.scale(1.0 / Math.sqrt(cross.dot(cross)));

            double clearance = 0.02 + random.nextDouble() * 0.5;
            Vec tangentB = b.scale(1.0 / Math.sqrt(b.dot(b)));
            Vec tangentC = normal.cross(tangentB);
            double side = random.nextBoolean() ? 1.0 : -1.0;
            Vec point = tangentB.scale(randomVec(random, 2.0).x())
                    .add(tangentC.scale(randomVec(random, 2.0).y()))
                    .add(normal.scale(side * (THICKNESS + clearance)));

            // Perturbations are relative to A, matching the stored certificate state.
            Vec pointMotion = randomUnitL1Motion(random);
            Vec bMotion = randomUnitL1Motion(random);
            Vec cMotion = randomUnitL1Motion(random);
            double certificateMotionBound = pointMotion.l1()
                    + Math.max(bMotion.l1(), cMotion.l1());
            double targetMotionBound = clearance / EXPANDED_WEIGHT_BOUND
                    * (0.90 + random.nextDouble() * 0.099);
            double motionScale = targetMotionBound / certificateMotionBound;
            pointMotion = pointMotion.scale(motionScale);
            bMotion = bMotion.scale(motionScale);
            cMotion = cMotion.scale(motionScale);
            certificateMotionBound = pointMotion.l1()
                    + Math.max(bMotion.l1(), cMotion.l1());
            assertTrue(certificateMotionBound < clearance / EXPANDED_WEIGHT_BOUND);
            assertTrue(certificateMotionBound > 0.89 * clearance / EXPANDED_WEIGHT_BOUND);

            for (int timeIndex = 0; timeIndex <= 2; timeIndex++) {
                double time = timeIndex / 2.0;
                Vec movedPoint = point.add(pointMotion.scale(time));
                Vec movedB = b.add(bMotion.scale(time));
                Vec movedC = c.add(cMotion.scale(time));

                for (double[] weights : expandedDomainVertices) {
                    Vec onExpandedTriangle = a
                            .add(movedB.scale(weights[0]))
                            .add(movedC.scale(weights[1]));
                    double distance = movedPoint.subtract(onExpandedTriangle).length();
                    assertTrue(distance > THICKNESS,
                            "sample=" + sample + ", time=" + time
                                    + ", distance=" + distance + ", weights="
                                    + weights[0] + "," + weights[1]);
                }

                for (int barySample = 0; barySample < 2; barySample++) {
                    double[] weights = randomExpandedWeights(random, expandedDomainVertices);
                    Vec onExpandedTriangle = a
                            .add(movedB.scale(weights[0]))
                            .add(movedC.scale(weights[1]));
                    double distance = movedPoint.subtract(onExpandedTriangle).length();
                    assertTrue(distance > THICKNESS,
                            "sample=" + sample + ", time=" + time
                                    + ", distance=" + distance + ", weights="
                                    + weights[0] + "," + weights[1]);
                }
            }
        }
    }

    private static double[] randomExpandedWeights(Random random, double[][] vertices) {
        double x = random.nextDouble();
        double y = random.nextDouble();
        if (x + y > 1.0) {
            x = 1.0 - x;
            y = 1.0 - y;
        }
        double z = 1.0 - x - y;
        return new double[]{
                x * vertices[0][0] + y * vertices[1][0] + z * vertices[2][0],
                x * vertices[0][1] + y * vertices[1][1] + z * vertices[2][1]
        };
    }

    private static Vec randomUnitL1Motion(Random random) {
        Vec raw = randomVec(random, 1.0);
        double l1 = raw.l1();
        return raw.scale(1.0 / l1);
    }

    private static Vec randomVec(Random random, double extent) {
        return new Vec(
                (2.0 * random.nextDouble() - 1.0) * extent,
                (2.0 * random.nextDouble() - 1.0) * extent,
                (2.0 * random.nextDouble() - 1.0) * extent);
    }

    private record Vec(double x, double y, double z) {
        Vec add(Vec other) { return new Vec(x + other.x, y + other.y, z + other.z); }
        Vec subtract(Vec other) { return new Vec(x - other.x, y - other.y, z - other.z); }
        Vec scale(double scalar) { return new Vec(x * scalar, y * scalar, z * scalar); }
        double dot(Vec other) { return x * other.x + y * other.y + z * other.z; }
        Vec cross(Vec other) {
            return new Vec(y * other.z - z * other.y,
                    z * other.x - x * other.z,
                    x * other.y - y * other.x);
        }
        double l1() { return Math.abs(x) + Math.abs(y) + Math.abs(z); }
        double length() { return Math.sqrt(dot(this)); }
    }
}

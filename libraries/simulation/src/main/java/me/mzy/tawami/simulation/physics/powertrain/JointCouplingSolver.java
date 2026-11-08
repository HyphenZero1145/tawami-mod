/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Model derivation and design inputs: docs/powertrain/powertrain-transmission-expansion-spec.md.
 * Current reuse and provenance boundaries: docs/provenance/powertrain-current-dependency-audit.md.
 *
 * Original backward-Euler solve for up to five bounded couplings with shared inertias.
 * The caller supplies A = J M^-1 J^T and free slips J omega; torques oppose those slips.
 * A must be symmetric positive semidefinite. No device, shift, engagement or JBeam policy
 * is embedded here. Coefficients are held fixed during one step.
 *
 * <p>A non-dry channel is a Kelvin element in series with an ideal plastic slider:
 * T = k qNext + c strainRate, qNext = q + dt strainRate, |T| <= capacity.
 * At yield, plastic slip takes the remaining endpoint slip. This preserves elastic
 * memory within the yield surface rather than erasing it or storing damping in a spring.
 * A dry channel is bounded Coulomb friction with no persistent mechanical memory.
 * Disconnected channels (zero capacity, or k=c=0 on a non-dry channel) clear memory.
 * Changing k or engagement between steps is a caller-owned energy/control decision.
 *
 * <p>The equivalent convex box problem has Hessian dt*A + diag(1/(k*dt+c))
 * (zero diagonal contribution for dry friction). All 3^n active sets are tested.
 * Singular free systems are skipped; bounded singular PSD problems still admit an
 * optimal face with nonsingular free coordinates. Workspace makes stepping allocation-free.
 * Linear viscous and dry friction are supported; nonlinear viscosity is not approximated.
 */
public final class JointCouplingSolver {
    public static final int MAX_CHANNELS = 5;
    private static final int AUGMENTED_STRIDE = MAX_CHANNELS + 1;

    private JointCouplingSolver() { }

    /** Passive change of an elastic element's commanded stiffness: increasing stiffness
     * must not create stored energy from unchanged angular memory. Decreasing it may
     * discard energy. A disconnected/previously absent spring has no retained memory. */
    public static double rebaseAngleForStiffness(double angle, double oldStiffness, double newStiffness) {
        if (!Double.isFinite(angle) || !finiteNonnegative(oldStiffness) || !finiteNonnegative(newStiffness))
            throw new IllegalArgumentException("Invalid stiffness state transition");
        if (oldStiffness == 0 || newStiffness == 0) return 0;
        return newStiffness > oldStiffness ? angle*Math.sqrt(oldStiffness/newStiffness) : angle;
    }

    public static final class Workspace {
        public final double[] torque = new double[MAX_CHANNELS];
        public final double[] nextSlip = new double[MAX_CHANNELS];
        public final double[] nextAngle = new double[MAX_CHANNELS];
        private final double[] matrix = new double[MAX_CHANNELS * MAX_CHANNELS];
        private final double[] responsePsd = new double[MAX_CHANNELS * MAX_CHANNELS];
        private final double[] rhs = new double[MAX_CHANNELS];
        private final double[] candidate = new double[MAX_CHANNELS];
        private final double[] limit = new double[MAX_CHANNELS];
        private final double[] h = new double[MAX_CHANNELS];
        private final double[] augmented = new double[MAX_CHANNELS * AUGMENTED_STRIDE];
        private final int[] active = new int[MAX_CHANNELS];
        private final int[] free = new int[MAX_CHANNELS];
        private int cachedActiveSet = -1;
        private int cachedChannelCount;
    }

    /** Arrays use contiguous row-major n*n response and n-element channel vectors. */
    public static void solve(int n, double dt, double[] response, double[] freeSlip,
                             double[] stiffness, double[] damping, double[] capacity,
                             boolean[] dry, double[] angle, Workspace w) {
        if (n < 1 || n > MAX_CHANNELS || !Double.isFinite(dt) || dt <= 0)
            throw new IllegalArgumentException("Invalid coupling count or timestep");
        if (response.length < n * n || freeSlip.length < n || stiffness.length < n
                || damping.length < n || capacity.length < n || dry.length < n || angle.length < n)
            throw new IllegalArgumentException("Short coupling input array");
        validateResponse(n, response, w);
        for (int i = 0; i < n; i++) {
            if (!Double.isFinite(freeSlip[i]) || !Double.isFinite(angle[i])
                    || !finiteNonnegative(stiffness[i]) || !finiteNonnegative(damping[i])
                    || !finiteNonnegative(capacity[i]))
                throw new IllegalArgumentException("Invalid coupling parameter");
            w.h[i] = stiffness[i] * dt + damping[i];
            if (!Double.isFinite(w.h[i])) throw new IllegalArgumentException("Coupling overflow");
            boolean enabled = capacity[i] > 0 && (dry[i] || w.h[i] > 0);
            w.limit[i] = enabled ? capacity[i] : 0;
            double inverseH = enabled && !dry[i] ? 1 / w.h[i] : enabled ? 0 : 1;
            w.rhs[i] = enabled ? freeSlip[i] + (dry[i] ? 0 : stiffness[i] * angle[i] * inverseH) : 0;
            for (int j = 0; j < n; j++) {
                w.matrix[i * n + j] = dt * response[i * n + j] + (i == j ? inverseH : 0);
                if (!Double.isFinite(w.matrix[i * n + j]))
                    throw new IllegalArgumentException("Coupling matrix overflow");
            }
            if (!Double.isFinite(w.rhs[i])) throw new IllegalArgumentException("Coupling demand overflow");
        }
        int combinations = 1;
        for (int i = 0; i < n; i++) combinations *= 3;
        int solution = -1;
        if (w.cachedChannelCount == n && w.cachedActiveSet >= 0
                && tryActiveSet(n, w.cachedActiveSet, w)) solution = w.cachedActiveSet;
        for (int encoded = 0; solution < 0 && encoded < combinations; encoded++) {
            if (w.cachedChannelCount == n && encoded == w.cachedActiveSet) continue;
            if (tryActiveSet(n, encoded, w)) solution = encoded;
        }
        if (solution < 0) throw new ArithmeticException("No bounded joint coupling solution");
        w.cachedChannelCount = n;
        w.cachedActiveSet = solution;
        for (int i = 0; i < n; i++) w.torque[i] = Math.clamp(w.candidate[i], -w.limit[i], w.limit[i]);
        for (int i = 0; i < n; i++) {
            double correction = 0;
            for (int j = 0; j < n; j++) correction += response[i * n + j] * w.torque[j];
            w.nextSlip[i] = freeSlip[i] - dt * correction;
            w.nextAngle[i] = dry[i] || w.limit[i] == 0 ? 0
                    : angle[i] + dt * (w.torque[i] - stiffness[i] * angle[i]) / w.h[i];
            if (!Double.isFinite(w.nextSlip[i]) || !Double.isFinite(w.nextAngle[i]))
                throw new ArithmeticException("Joint coupling state overflow");
        }
    }

    private static boolean tryActiveSet(int n, int encoded, Workspace w) {
        int code = encoded;
        int freeCount = 0;
        for (int i = 0; i < n; i++, code /= 3) {
            w.active[i] = code % 3;
            if (w.active[i] == 0) w.free[freeCount++] = i;
            else w.candidate[i] = w.active[i] == 1 ? -w.limit[i] : w.limit[i];
        }
        return solveFree(n, freeCount, w) && valid(n, w);
    }

    private static boolean solveFree(int n, int count, Workspace w) {
        if (count == 0) return true;
        double scale = 0;
        for (int row = 0; row < count; row++) {
            int i = w.free[row];
            double rhs = w.rhs[i];
            for (int j = 0; j < n; j++) if (w.active[j] != 0)
                rhs -= w.matrix[i * n + j] * w.candidate[j];
            for (int col = 0; col < count; col++) {
                double value = w.matrix[i * n + w.free[col]];
                w.augmented[row * AUGMENTED_STRIDE + col] = value;
                scale = Math.max(scale, Math.abs(value));
            }
            w.augmented[row * AUGMENTED_STRIDE + count] = rhs;
        }
        if (scale == 0) return false;
        for (int col = 0; col < count; col++) {
            int pivot = col;
            for (int row = col + 1; row < count; row++)
                if (Math.abs(w.augmented[row * AUGMENTED_STRIDE + col]) > Math.abs(w.augmented[pivot * AUGMENTED_STRIDE + col])) pivot = row;
            if (Math.abs(w.augmented[pivot * AUGMENTED_STRIDE + col]) <= 1e-14 * scale) return false;
            if (pivot != col) for (int j = col; j <= count; j++) {
                double temporary = w.augmented[col * AUGMENTED_STRIDE + j];
                w.augmented[col * AUGMENTED_STRIDE + j] = w.augmented[pivot * AUGMENTED_STRIDE + j];
                w.augmented[pivot * AUGMENTED_STRIDE + j] = temporary;
            }
            for (int row = col + 1; row < count; row++) {
                double factor = w.augmented[row * AUGMENTED_STRIDE + col] / w.augmented[col * AUGMENTED_STRIDE + col];
                for (int j = col + 1; j <= count; j++)
                    w.augmented[row * AUGMENTED_STRIDE + j] -= factor * w.augmented[col * AUGMENTED_STRIDE + j];
            }
        }
        for (int row = count - 1; row >= 0; row--) {
            double rhs = w.augmented[row * AUGMENTED_STRIDE + count];
            for (int col = row + 1; col < count; col++) rhs -= w.augmented[row * AUGMENTED_STRIDE + col] * w.candidate[w.free[col]];
            w.candidate[w.free[row]] = rhs / w.augmented[row * AUGMENTED_STRIDE + row];
        }
        return true;
    }

    private static boolean valid(int n, Workspace w) {
        for (int i = 0; i < n; i++) {
            double t = w.candidate[i];
            if (!Double.isFinite(t) || Math.abs(t) > w.limit[i] + 1e-9 * (1 + w.limit[i])) return false;
            if (w.limit[i] == 0) continue;
            double residual = -w.rhs[i];
            double scale = 1 + Math.abs(w.rhs[i]);
            for (int j = 0; j < n; j++) {
                double term = w.matrix[i * n + j] * w.candidate[j];
                if (!Double.isFinite(term)) return false;
                residual += term;
                scale += Math.abs(term);
            }
            if (!Double.isFinite(residual) || !Double.isFinite(scale)) return false;
            double tolerance = 1e-10 * scale;
            if (w.active[i] == 0 && Math.abs(residual) > tolerance
                    || w.active[i] == 1 && residual < -tolerance
                    || w.active[i] == 2 && residual > tolerance) return false;
        }
        return true;
    }

    private static boolean finiteNonnegative(double value) { return Double.isFinite(value) && value >= 0; }

    private static void validateResponse(int n, double[] a, Workspace w) {
        double scale = 0;
        for (int i = 0; i < n * n; i++) {
            if (!Double.isFinite(a[i])) throw new IllegalArgumentException("Nonfinite response");
            scale = Math.max(scale, Math.abs(a[i]));
        }
        if (scale == 0) return;
        for (int i = 0; i < n; i++) {
            if (a[i * n + i] < 0) throw new IllegalArgumentException("Negative response inertia");
            for (int j = i + 1; j < n; j++) {
                if (Math.abs(a[i * n + j] - a[j * n + i]) > 1e-12 * scale)
                    throw new IllegalArgumentException("Asymmetric response");
            }
        }
        for (int i = 0; i < n; i++) for (int j = 0; j < n; j++)
            w.responsePsd[i * n + j] = a[i * n + j] / scale;
        // Diagonally pivoted semidefinite Cholesky. A PSD matrix with a zero pivot
        // has a zero residual row; this handles singular response matrices without
        // imposing strict positive definiteness. Scaling keeps the test well-conditioned.
        for (int pivot = 0; pivot < n; pivot++) {
            int best = pivot;
            for (int i = pivot + 1; i < n; i++)
                if (w.responsePsd[i * n + i] > w.responsePsd[best * n + best]) best = i;
            if (best != pivot) {
                for (int j = 0; j < n; j++) {
                    double tmp = w.responsePsd[pivot * n + j];
                    w.responsePsd[pivot * n + j] = w.responsePsd[best * n + j];
                    w.responsePsd[best * n + j] = tmp;
                }
                for (int i = 0; i < n; i++) {
                    double tmp = w.responsePsd[i * n + pivot];
                    w.responsePsd[i * n + pivot] = w.responsePsd[i * n + best];
                    w.responsePsd[i * n + best] = tmp;
                }
            }
            double diagonal = w.responsePsd[pivot * n + pivot];
            if (diagonal < -1e-12) throw new IllegalArgumentException("Indefinite response");
            if (diagonal <= 1e-12) {
                for (int i = pivot; i < n; i++) for (int j = pivot; j < n; j++)
                    if (Math.abs(w.responsePsd[i * n + j]) > 1e-12)
                        throw new IllegalArgumentException("Indefinite response");
                return;
            }
            for (int i = pivot + 1; i < n; i++) for (int j = i; j < n; j++) {
                double updated = w.responsePsd[i * n + j]
                        - w.responsePsd[i * n + pivot] * w.responsePsd[j * n + pivot] / diagonal;
                w.responsePsd[i * n + j] = updated;
                w.responsePsd[j * n + i] = updated;
            }
        }
    }
}

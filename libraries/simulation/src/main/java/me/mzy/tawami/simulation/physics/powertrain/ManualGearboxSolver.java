/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.powertrain;

/** Tawami policy: an explicit pedal-operated manual box, with instantaneous selection. */
public final class ManualGearboxSolver {
    private final double[] ratios;
    private final int neutral;
    private final String[] labels;
    private int gear;
    public ManualGearboxSolver(double[] ratios) {
        this.ratios = ratios.clone();
        int found = -1;
        for (int i = 0; i < ratios.length; i++) {
            if (!Double.isFinite(ratios[i])) throw new IllegalArgumentException("Nonfinite gear ratio");
            if (ratios[i] == 0) {
                if (found >= 0) throw new IllegalArgumentException("Manual box needs exactly one neutral");
                found = i;
            }
        }
        if (found < 0) throw new IllegalArgumentException("Manual box requires neutral");
        neutral = found;
        labels = new String[ratios.length];
        int forward = 0;
        for (int i = 0; i < ratios.length; i++) labels[i] = ratios[i] == 0 ? "N" : ratios[i] < 0 ? "R" : Integer.toString(++forward);
        reset();
    }
    public void shift(long steps) {
        gear = shiftedIndex(gear, steps);
    }

    int shiftedIndex(int from, long steps) {
        // Bound before addition, including very large input event counts.
        if (steps > 0) return from + (int) Math.min(steps, ratios.length - 1L - from);
        if (steps < 0) return from - (int) Math.min(steps == Long.MIN_VALUE ? Long.MAX_VALUE : -steps, from);
        return from;
    }
    public double ratio() { return ratios[gear]; }
    /** Select an authored table index, without controller timing or synchronizer behavior. */
    public void select(int authoredIndex) {
        ratioAt(authoredIndex);
        gear = authoredIndex;
    }
    public int gearCount() { return ratios.length; }
    public double ratioAt(int authoredIndex) {
        if (authoredIndex < 0 || authoredIndex >= ratios.length)
            throw new IllegalArgumentException("Authored gear index outside ratio table");
        return ratios[authoredIndex];
    }
    public int index() { return gear; }
    int forwardGearNumber(int index) {
        return Integer.parseInt(labels[index]);
    }
    public String label() {
        return labelAt(gear);
    }
    String labelAt(int index) { return labels[index]; }
    public void reset() { gear = neutral; }
}

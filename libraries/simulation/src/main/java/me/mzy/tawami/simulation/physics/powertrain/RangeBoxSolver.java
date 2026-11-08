// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Ideal two-range selector. Authored high ratio need not be unity. No automatic controller. */
public final class RangeBoxSolver {
    private final double high, low;
    private int selection;
    public RangeBoxSolver(double high, double low) {
        if (!Double.isFinite(high) || !Double.isFinite(low) || high <= 0 || low <= 0)
            throw new IllegalArgumentException("Positive finite range ratios required");
        this.high = high; this.low = low;
    }
    public void select(int selection) {
        if (selection < 0 || selection > 1) throw new IllegalArgumentException("Range selection must be 0 or 1");
        this.selection = selection;
    }
    public double ratio() { return selection == 0 ? high : low; }
    public int selection() { return selection; }
    public void reset() { selection = 0; }
}

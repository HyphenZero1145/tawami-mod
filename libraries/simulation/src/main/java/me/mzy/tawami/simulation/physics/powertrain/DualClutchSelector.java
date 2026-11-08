// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/**
 * Original explicit-selection policy, independent of an automatic transmission
 * controller. Two clutch channels alternate between selected authored ratios.
 * Channel generations invalidate elastic memory whenever its selected gear changes.
 */
public final class DualClutchSelector {
    private final double[] ratios;
    private final double duration;
    private final int neutral;
    private final int[] gears = {-1, -1};
    private final double[] engagement = {0, 0};
    private final long[] generations = {0, 0};
    private int selected, active = -1, fading = -1;
    private double elapsed, fadingStart;
    private boolean transitioning;
    private boolean externalControl;

    public DualClutchSelector(double[] authoredRatios, double duration) {
        if (authoredRatios == null || !Double.isFinite(duration) || duration < 0)
            throw new IllegalArgumentException("Ratios required; duration must be finite and nonnegative");
        ratios = authoredRatios.clone();
        int found = -1;
        boolean drive = false;
        for (int i = 0; i < ratios.length; i++) {
            if (!Double.isFinite(ratios[i])) throw new IllegalArgumentException("Gear ratios must be finite");
            if (ratios[i] == 0) {
                if (found >= 0) throw new IllegalArgumentException("Exactly one authored neutral required");
                found = i;
            } else drive = true;
        }
        if (found < 0 || !drive) throw new IllegalArgumentException("One neutral and a drive ratio required");
        neutral = found;
        selected = neutral;
        this.duration = duration;
    }

    public void select(int authoredIndex) {
        ratioAt(authoredIndex);
        if (externalControl) return;
        if (authoredIndex == selected) return;
        selected = authoredIndex;
        if (authoredIndex == neutral) { disconnect(); return; }

        // A rapid reselection retires the previous fading branch before reusing it.
        // The currently selected branch continues from its present engagement.
        int previous = active;
        int target = previous < 0 ? 0 : 1 - previous;
        if (fading >= 0) clear(fading);
        fading = -1;
        if (previous >= 0 && Math.signum(ratios[gears[previous]]) != Math.signum(ratios[authoredIndex])) {
            clear(previous); // Never overlap opposite signed transmission ratios.
            previous = -1;
        }
        gears[target] = authoredIndex;
        generations[target]++;
        engagement[target] = 0;
        active = target;
        fading = previous;
        fadingStart = fading >= 0 ? engagement[fading] : 0;
        elapsed = 0;
        transitioning = true;
        if (duration == 0) finish();
    }

    public void step(double dt) {
        if (!Double.isFinite(dt) || dt < 0) throw new IllegalArgumentException("dt must be finite and nonnegative");
        if (externalControl || !transitioning || dt == 0) return;
        // Compare remaining time before addition so a huge finite dt cannot overflow.
        if (dt >= duration - elapsed) { finish(); return; }
        elapsed += dt;
        // Subtraction and addition can round differently at the boundary:
        // dt < duration-elapsed may still produce elapsed+dt == duration.
        if (elapsed >= duration) { finish(); return; }
        double progress = elapsed / duration;
        engagement[active] = progress;
        if (fading >= 0) engagement[fading] = fadingStart * (1 - progress);
    }

    public double ratio(int channel) {
        channel(channel);
        return gears[channel] < 0 ? 0 : ratios[gears[channel]];
    }

    public double engagement(int channel) { channel(channel); return engagement[channel]; }
    public long generation(int channel) { channel(channel); return generations[channel]; }
    public int index() { return selected; }
    public int channelIndex(int channel) { channel(channel); return gears[channel]; }
    public boolean externalControl() { return externalControl; }
    public int gearCount() { return ratios.length; }
    public double ratioAt(int authoredIndex) {
        if (authoredIndex < 0 || authoredIndex >= ratios.length)
            throw new IllegalArgumentException("Authored gear index outside ratio table");
        return ratios[authoredIndex];
    }

    /**
     * Enter external ownership and command one channel directly. The first command
     * retires both policy-owned channels; subsequent commands retain the other channel.
     * Neutral has no coupling. Changing the authored index retires elastic memory,
     * even when two authored entries have identical ratios. Engagement-only changes
     * preserve memory for the runtime's passive stiffness rebasing.
     */
    public void setChannel(int channel, int authoredIndex, double command) {
        channel(channel);
        ratioAt(authoredIndex);
        if (!Double.isFinite(command) || command < 0 || command > 1)
            throw new IllegalArgumentException("Clutch engagement must be finite in [0,1]");
        if (!externalControl) {
            disconnect();
            selected = neutral;
            externalControl = true;
        }
        if (gears[channel] != authoredIndex) {
            generations[channel]++;
            gears[channel] = authoredIndex;
        }
        engagement[channel] = authoredIndex == neutral ? 0 : command;
    }

    /** Release external ownership in disconnected neutral; normal selection may then resume. */
    public void releaseExternalControl() {
        externalControl = false;
        selected = neutral;
        disconnect();
    }

    /** Reset invalidates occupied channel memory without reusing old generation tokens. */
    public void reset() { releaseExternalControl(); }

    private void finish() {
        engagement[active] = 1;
        if (fading >= 0) clear(fading);
        fading = -1;
        transitioning = false;
    }

    private void disconnect() {
        clear(0);
        clear(1);
        active = fading = -1;
        elapsed = fadingStart = 0;
        transitioning = false;
    }

    private void clear(int channel) {
        if (gears[channel] >= 0) generations[channel]++;
        gears[channel] = -1;
        engagement[channel] = 0;
    }

    private static void channel(int channel) {
        if (channel < 0 || channel > 1) throw new IllegalArgumentException("Clutch channel must be 0 or 1");
    }
}

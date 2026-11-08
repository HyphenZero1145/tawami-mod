// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.List;
import java.util.Map;

/** Immutable project interpretation of existing scalar/per-forward-gear thresholds.
 * Positive logical gear g selects min(g,N)-1 (the last entry extends to higher gears).
 * Neutral/reverse use the componentwise minimum envelope. These are explicit project
 * conventions, not a claim about upstream indexing. There is no dynamic state here. */
public final class ProjectTurboGateSchedule {
    private final double[] starts, limits;
    private final double neutralStart, neutralLimit;

    private ProjectTurboGateSchedule(double[] starts,double[] limits) {
        this.starts=starts;this.limits=limits;
        double s=Double.POSITIVE_INFINITY,l=Double.POSITIVE_INFINITY;
        for(int i=0;i<starts.length;i++) {
            if(limits[i]<=starts[i])throw new IllegalArgumentException("Invalid wastegate interval at forward gear "+(i+1));
            s=Math.min(s,starts[i]);l=Math.min(l,limits[i]);
        }
        neutralStart=s;neutralLimit=l;
    }
    public static ProjectTurboGateSchedule from(Map<String,Object> turbo,double maxQ,List<String> diagnostics) {
        if(!Double.isFinite(maxQ)||maxQ<=0)throw new IllegalArgumentException("Need positive authored max Q");
        double[] rawStart=turbo.containsKey("wastegateStart")?values(turbo.get("wastegateStart")):new double[]{maxQ/2};
        double[] rawLimit=turbo.containsKey("wastegateLimit")?values(turbo.get("wastegateLimit")):null;
        if(!turbo.containsKey("wastegateStart"))diagnostics.add("project default wastegateStart=max(Q)/2");
        if(rawLimit==null)diagnostics.add("project default each wastegateLimit=S+max(1,.05*S)");
        int n=Math.max(rawStart.length,rawLimit==null?1:rawLimit.length);
        double[] starts=new double[n],limits=new double[n];
        for(int i=0;i<n;i++) {
            starts[i]=rawStart[Math.min(i,rawStart.length-1)];
            limits[i]=rawLimit==null?starts[i]+Math.max(1,.05*starts[i]):rawLimit[Math.min(i,rawLimit.length-1)];
            if(!Double.isFinite(limits[i]))throw new IllegalArgumentException("Wastegate default overflow");
        }
        diagnostics.add("project gear policy: forward ordinal with last-entry tail; neutral/reverse minimum envelope");
        return new ProjectTurboGateSchedule(starts,limits);
    }
    public double startForGear(int logicalGear) { return logicalGear<=0?neutralStart:starts[Math.min(logicalGear,starts.length)-1]; }
    public double limitForGear(int logicalGear) { return logicalGear<=0?neutralLimit:limits[Math.min(logicalGear,limits.length)-1]; }
    public int authoredForwardEntries() { return starts.length; }
    /** Setup-only all-gear envelope, including higher-to-lower boost shifts. */
    public double maximumLimit() { double value=neutralLimit;for(double limit:limits)value=Math.max(value,limit);return value; }
    private static double[] values(Object raw) {
        if(raw instanceof List<?> list) {
            if(list.isEmpty())throw new IllegalArgumentException("Empty wastegate array");
            double[] out=new double[list.size()];for(int i=0;i<out.length;i++)out[i]=value(list.get(i));return out;
        }
        return new double[]{value(raw)};
    }
    private static double value(Object raw) {
        if(!(raw instanceof Number n)||!Double.isFinite(n.doubleValue())||n.doubleValue()<0)
            throw new IllegalArgumentException("Wastegate values must be finite and nonnegative");
        return n.doubleValue();
    }
}

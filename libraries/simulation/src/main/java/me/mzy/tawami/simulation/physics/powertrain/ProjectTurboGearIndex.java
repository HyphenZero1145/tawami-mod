// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Setup-time conversion of authored gearbox indices to logical forward ordinals.
 * Reverse entries map to -1, neutral to 0; forward entries count in authored order.
 * An externally controlled two-channel DCT has no single authoritative gear here. */
public final class ProjectTurboGearIndex {
    private final int[] logical;
    public ProjectTurboGearIndex(ManualGearboxSolver gearbox) {
        if(gearbox==null)throw new IllegalArgumentException("Need a gearbox");
        logical=new int[gearbox.gearCount()];int forward=0;
        for(int i=0;i<logical.length;i++) {
            double ratio=gearbox.ratioAt(i);
            logical[i]=ratio==0?0:ratio<0?-1:++forward;
        }
    }
    public int logicalGear(int authoredIndex,boolean externalDualClutchControl) {
        if(externalDualClutchControl)throw new IllegalStateException("External two-channel DCT has no single gate gear");
        if(authoredIndex<0||authoredIndex>=logical.length)throw new IllegalArgumentException("Gear index outside authored ratio table");
        return logical[authoredIndex];
    }
}

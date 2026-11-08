// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** Applies an adaptive damping mode to a resolved set of bounded beams. */
final class DamperModeApplicator {
    private DamperModeApplicator() {
    }

    /**
     * Resolves requested names in request/build order, returning each valid beam
     * index at most once. The container's name-index arrays are read only.
     */
    static int[] resolveBeamIndices(BoundedBeamContainer beams, List<String> beamNames) {
        if (beamNames == null || beamNames.isEmpty()) {
            return new int[0];
        }

        Set<Integer> seen = new HashSet<>();
        List<Integer> resolved = new ArrayList<>();
        int beamCount = beams.count;

        for (String beamName : beamNames) {
            for (int beamIndex : beams.indicesForName(beamName)) {
                if (beamIndex >= 0 && beamIndex < beamCount && seen.add(beamIndex)) {
                    resolved.add(beamIndex);
                }
            }
        }

        int[] result = new int[resolved.size()];
        for (int i = 0; i < result.length; i++) {
            result[i] = resolved.get(i);
        }
        return result;
    }

    /** Re-derives runtime channels from authored values on every application. */
    static void applyMode(BoundedBeamContainer beams, int[] beamIndices,
                          AdaptiveDamperMode mode) {
        for (int beamIndex : beamIndices) {
            if (beamIndex < 0 || beamIndex >= beams.count) {
                continue;
            }

            beams.damp[beamIndex] = scaleDamping(
                    beams.authoredDamp[beamIndex], mode.beamDampCoef(),
                    beams.dampStabilityCeiling[beamIndex]);
            beams.dampFast[beamIndex] = scaleDamping(
                    beams.authoredDampFast[beamIndex], mode.beamDampFastCoef(),
                    beams.dampStabilityCeiling[beamIndex]);
            beams.dampRebound[beamIndex] = scaleDamping(
                    beams.authoredDampRebound[beamIndex], mode.beamDampReboundCoef(),
                    beams.dampStabilityCeiling[beamIndex]);
            beams.dampReboundFast[beamIndex] = scaleDamping(
                    beams.authoredDampReboundFast[beamIndex], mode.beamDampReboundFastCoef(),
                    beams.dampStabilityCeiling[beamIndex]);

            float authoredSplit = beams.authoredDampVelocitySplit[beamIndex];
            float scaledSplit = authoredSplit * mode.beamDampVelocitySplitCoef();
            float runtimeSplit = Float.isNaN(scaledSplit)
                    ? authoredSplit : Math.min(scaledSplit, Float.MAX_VALUE);
            beams.dampVelocitySplit[beamIndex] = runtimeSplit;
            beams.dampVelocitySplitRebound[beamIndex] = runtimeSplit;
        }
    }

    private static float scaleDamping(float authored, float coefficient, float ceiling) {
        float scaled = authored * coefficient;
        return Float.isNaN(scaled) ? ceiling : Math.min(scaled, ceiling);
    }
}

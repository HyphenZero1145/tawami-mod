// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.List;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;

/** Setup-only local coordinates shared by dry and hydraulic compiled networks.
 * The same map defines slip and negative-transpose wheel torque; mounts use the
 * compiler's input-side coordinate, excluding downstream gearing. */
record LocalCouplingMap(Device device, LsdLink axle, boolean central, boolean split,
                        double ratedRatio, double[] wheels) {
    static List<LocalCouplingMap> compile(Drive drive) {
        var result = new ArrayList<LocalCouplingMap>();
        var wheels = drive.wheels();
        if (drive.split() != null || drive.center() != null) {
            double[] map = new double[wheels.size()];
            Device device;
            double ratio;
            if (drive.split() != null) {
                var split = drive.split(); device = split.device(); ratio = split.inputRatio();
                for (int i = 0; i < map.length; i++) {
                    var wheel = wheels.get(i);
                    map[i] = LocalDifferentialMap.split(wheel.ratio(), wheel.share(), ratio,
                            i >= split.firstPrimary() && i < split.firstSecondary());
                }
            } else {
                var center = drive.center(); device = center.device(); ratio = center.carrierRatio();
                for (int i = 0; i < map.length; i++) {
                    var wheel = wheels.get(i);
                    boolean first = i >= center.firstLeft() && i < center.firstRight();
                    map[i] = LocalDifferentialMap.branch(wheel.ratio(), wheel.share(), ratio,
                            first ? center.leftShare() : 1 - center.leftShare(), first);
                }
            }
            result.add(new LocalCouplingMap(device, null, drive.center() != null,
                    drive.split() != null, ratio, map));
        }
        for (var axle : drive.axles()) {
            double[] map = new double[wheels.size()];
            map[axle.leftLink()] = LocalDifferentialMap.axle(axle.leftRatio(), true);
            map[axle.rightLink()] = LocalDifferentialMap.axle(axle.rightRatio(), false);
            result.add(new LocalCouplingMap(axle.device(), axle, false, false, axle.carrierRatio(), map));
        }
        return result;
    }

    double reactionFactor(ReactionLink reaction, List<WheelLink> endpoints) {
        if (axle == null) return reaction.couplingInputFactor();
        int left = endpoints.get(axle.leftLink()).wheelIndex(), right = endpoints.get(axle.rightLink()).wheelIndex();
        boolean hasLeft = reaction.wheels().stream().anyMatch(w -> w.wheelIndex() == left);
        boolean hasRight = reaction.wheels().stream().anyMatch(w -> w.wheelIndex() == right);
        return ((hasLeft ? -1 : 0) + (hasRight ? 1 : 0)) * reaction.inputRatio() / axle.carrierRatio();
    }
}

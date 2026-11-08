// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

/** Coefficients for local speed coordinates; torque is always returned by the negative transpose. */
final class LocalDifferentialMap {
    private LocalDifferentialMap() {}

    static double axle(double outputRatio, boolean firstPort) {
        return firstPort ? outputRatio : -outputRatio;
    }

    static double branch(double endpointRatio, double endpointShare, double carrierRatio,
                         double branchShare, boolean firstBranch) {
        double coordinate = endpointRatio * endpointShare / carrierRatio / branchShare;
        return firstBranch ? coordinate : -coordinate;
    }

    static double split(double endpointRatio, double endpointShare, double inputRatio, boolean firstBranch) {
        double coordinate = endpointRatio * endpointShare / inputRatio;
        return firstBranch ? coordinate : -coordinate;
    }
}

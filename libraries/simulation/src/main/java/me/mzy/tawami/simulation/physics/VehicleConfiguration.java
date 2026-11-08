// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics;

import java.util.LinkedHashMap;
import java.util.Map;

/** Selected PC parts and numeric tuning travel together, independently of the part library. */
public record VehicleConfiguration(Map<String, String> parts, Map<String, Double> variables) {
    public VehicleConfiguration {
        parts = Map.copyOf(parts);
        Map<String, Double> normalized = new LinkedHashMap<>();
        variables.forEach((key, value) -> {
            String name = key.startsWith("$") ? key.substring(1) : key;
            if (name.isBlank() || value == null || !Double.isFinite(value))
                throw new IllegalArgumentException("PC variable '" + key + "' must have a finite numeric value");
            if (normalized.putIfAbsent(name, value) != null)
                throw new IllegalArgumentException("Duplicate PC variable '" + name + "'");
        });
        variables = Map.copyOf(normalized);
    }
}

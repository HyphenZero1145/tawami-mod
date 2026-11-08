// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;

/**
 * Build-time NA base projection; selected auxiliaries are separately admitted
 * by the runtime coordinator. Rejected or absent companions retain this base.
 * JBeam inventory observes these as engine auxiliary references, not mechanical
 * devices. This projection never removes devices, graph edges, core engine data,
 * or unknown fields. Unimplemented nitrous is omitted with a notice so that
 * installing an additive does not remove the base engine. This is project policy.
 */
public final class EngineAuxiliaryPolicy {
    private EngineAuxiliaryPolicy() {}

    public record Projection(Device device, Map<String, Object> ignoredParameters,
                             List<String> diagnostics) {
        public Projection {
            ignoredParameters = Collections.unmodifiableMap(new LinkedHashMap<>(ignoredParameters));
            diagnostics = List.copyOf(diagnostics);
        }
    }

    /** Original Device stays intact for attribution; the projected one is runtime input. */
    public static Projection naturallyAspirated(Device original) {
        if (!"combustionEngine".equals(original.type()))
            return new Projection(original, Map.of(), List.of());
        Map<String, Object> parameters = new LinkedHashMap<>(original.parameters());
        Map<String, Object> ignored = new LinkedHashMap<>();
        List<String> diagnostics = new ArrayList<>();
        if(parameters.containsKey("nitrousOxideInjection")) {
            Object value=parameters.remove("nitrousOxideInjection");
            ignored.put("nitrousOxideInjection",value);
            if(requested(value))diagnostics.add("Engine '"+original.name()
                    +"': nitrousOxideInjection unsupported; nitrous disabled, base engine retained (no nitrous torque)");
        }
        for (String key : List.of("turbocharger", "supercharger")) {
            if (!parameters.containsKey(key)) continue;
            Object value = parameters.remove(key);
            ignored.put(key, value);
            if (requested(value)) diagnostics.add("Engine '" + original.name() + "': " + key
                    + " reference delegated to separate project admission;"
                    + " using the authored base torque curve unless a companion is admitted"
                    + " (base alone is not equivalent to the boosted vehicle)");
        }
        if (ignored.isEmpty()) return new Projection(original, ignored, diagnostics);
        List<String> notices = new ArrayList<>(original.inputNotices());
        for (String diagnostic : diagnostics) if (!notices.contains(diagnostic)) notices.add(diagnostic);
        Device projected = new Device(original.type(), original.name(), original.inputName(),
                original.inputIndex(), parameters, notices);
        return new Projection(projected, ignored, diagnostics);
    }

    private static boolean requested(Object value) {
        return value != null && !Boolean.FALSE.equals(value)
                && !(value instanceof String text && text.isBlank());
    }
}

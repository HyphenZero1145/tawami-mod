// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam.powertrain;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig;
import me.mzy.tawami.assets.jbeam.BeamExpressionContext;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Selected-part powertrain configuration, independent of the legacy section merger.
 * Project policy: recursively overlay dictionaries in selection order, replace arrays,
 * and let named device tuning override table defaults. Each source table owns its scope. */
public final class PowertrainInputAssembler {
    private PowertrainInputAssembler() {}

    public static List<BaselinePowertrainConfig.Device> assemble(List<Map<String,Object>> parts,
                                                                 Map<String,Double> variables) {
        Map<String,Object> shared = selectedDictionaries(parts);
        Map<String,Double> plain = new LinkedHashMap<>();
        variables.forEach((key,value) -> plain.put(key.startsWith("$") ? key.substring(1) : key,value));
        var context = BeamExpressionContext.of(plain,withLegacyExpressionAliases(shared));
        var result = new ArrayList<BaselinePowertrainConfig.Device>();
        for (Map<String,Object> sourcePart : parts) {
            Map<String,Object> part = normalizeMap(sourcePart);
            if (!part.containsKey("powertrain")) continue;
            var input = new LinkedHashMap<>(shared);
            input.put("powertrain",part.get("powertrain"));
            result.addAll(BaselinePowertrainParser.parsePart(input,variables,context));
        }
        return List.copyOf(result);
    }

    public static Map<String,Object> selectedDictionaries(List<Map<String,Object>> parts) {
        Map<String,Object> shared = new LinkedHashMap<>();
        for (Map<String,Object> sourcePart : parts) {
            Map<String,Object> part = normalizeMap(sourcePart);
            Map<String,Object> dictionaries = new LinkedHashMap<>();
            part.forEach((key,value) -> { if(value instanceof Map<?,?>) dictionaries.put(key,value); });
            shared = overlay(shared, dictionaries);
        }
        return shared;
    }

    /** New dictionaries are created; source data is never mutated. Arrays are atomic values. */
    public static Map<String,Object> overlay(Map<String,Object> base, Map<String,Object> tuning) {
        var result = new LinkedHashMap<>(base);
        tuning.forEach((key,value) -> {
            if(key.length()>2 && key.charAt(0)=='$' && "+*<>".indexOf(key.charAt(1))>=0
                    && value instanceof Number operand && result.get(key.substring(2)) instanceof Number oldNumber) {
                double a=oldNumber.doubleValue(), b=operand.doubleValue();
                double next=switch(key.charAt(1)) {
                    case '+' -> a+b; case '*' -> a*b; case '<' -> Math.min(a,b); default -> Math.max(a,b);
                };
                if(Double.isFinite(a) && Double.isFinite(b) && Double.isFinite(next)) {
                    result.put(key.substring(2),next); return;
                }
            }
            Object old = result.get(key);
            if(old instanceof Map<?,?> a && value instanceof Map<?,?> b) {
                result.put(key,overlay(strings(a),strings(b)));
            } else result.put(key,value);
        });
        return java.util.Collections.unmodifiableMap(result);
    }
    private static Map<String,Object> strings(Map<?,?> map) {
        var result=new LinkedHashMap<String,Object>();
        map.forEach((key,value)->result.put(String.valueOf(key),value));
        return result;
    }

    /** Converts retired project-specific vehicle-data extensions at the asset boundary.
     * Canonical Tawami fields win when both spellings occur in the same object. */
    private static Map<String,Object> normalizeMap(Map<?,?> source) {
        var result = new LinkedHashMap<String,Object>();
        source.forEach((key,value) -> {
            String name = String.valueOf(key);
            if (canonicalField(name) == null) result.put(name, normalizeValue(value));
        });
        source.forEach((key,value) -> {
            String oldName = String.valueOf(key);
            String canonical = canonicalField(oldName);
            if (canonical != null && !result.containsKey(canonical)) result.put(canonical, normalizeValue(value));
        });
        return result;
    }

    private static String canonicalField(String name) {
        String exact = LEGACY_FIELD_ALIASES.get(name);
        if (exact != null) return exact;
        if (name.length() > 2 && name.charAt(0) == '$' && "+*<>".indexOf(name.charAt(1)) >= 0) {
            String target = LEGACY_FIELD_ALIASES.get(name.substring(2));
            if (target != null) return name.substring(0, 2) + target;
        }
        return null;
    }

    private static Object normalizeValue(Object value) {
        if (value instanceof Map<?,?> map) return normalizeMap(map);
        if (value instanceof List<?> list) return list.stream().map(PowertrainInputAssembler::normalizeValue).toList();
        return value;
    }

    /** Keep old names available only while evaluating expressions that address component paths. */
    private static Map<String,Object> withLegacyExpressionAliases(Map<?,?> source) {
        var result = new LinkedHashMap<String,Object>();
        source.forEach((key,value) -> result.put(String.valueOf(key), expressionValue(value)));
        LEGACY_FIELD_ALIASES.forEach((legacy,canonical) -> {
            if (!result.containsKey(legacy) && result.containsKey(canonical)) result.put(legacy, result.get(canonical));
        });
        return result;
    }

    private static Object expressionValue(Object value) {
        if (value instanceof Map<?,?> map) return withLegacyExpressionAliases(map);
        if (value instanceof List<?> list) return list.stream().map(PowertrainInputAssembler::expressionValue).toList();
        return value;
    }

    private static final Map<String,String> LEGACY_FIELD_ALIASES = Map.ofEntries(
            Map.entry("beamcraftClutchTime", "tawamiClutchTime"),
            Map.entry("beamcraftCvtAutomatic", "tawamiCvtAutomatic"),
            Map.entry("beamcraftCvtHighRPM", "tawamiCvtHighRPM"),
            Map.entry("beamcraftCvtLowRPM", "tawamiCvtLowRPM"),
            Map.entry("beamcraftRatioDecreaseRate", "tawamiRatioDecreaseRate"),
            Map.entry("beamcraftRatioIncreaseRate", "tawamiRatioIncreaseRate"),
            Map.entry("beamcraftLockTorque", "tawamiLockTorque"),
            Map.entry("beamcraftClutchRatioSignal", "tawamiClutchRatioSignal"));
}

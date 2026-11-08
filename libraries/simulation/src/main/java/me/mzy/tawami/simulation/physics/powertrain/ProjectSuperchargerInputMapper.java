// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;

/** Automatic project admission for the existing selected supercharger inputs. */
public final class ProjectSuperchargerInputMapper {
    private ProjectSuperchargerInputMapper() {}
    public enum Status { ADMITTED, NOT_EQUIPPED, INVALID_INPUT, UNSUPPORTED_INPUT }
    public record Admission(Status status, ProjectSuperchargerPreparedDriver.Inputs inputs,
                            List<String> diagnostics) {
        public Admission { diagnostics = List.copyOf(diagnostics); }
    }

    public static Admission admit(Device engine, Map<String,Object> sc, List<String> inputNotices) {
        var notes = new ArrayList<String>();
        try {
            require(engine != null, "engine must resolve exactly once");
            supported(engine.type().equals("combustionEngine"), "engine type is unsupported");
            notes.addAll(inputNotices);
            require(!engine.parameters().containsKey("!parseError") && !engine.parameters().containsKey("!identityConflict"),
                    "engine parse or identity conflict");
            Object reference = engine.parameters().get("supercharger");
            if (!requested(reference)) return new Admission(Status.NOT_EQUIPPED, null, List.of("engine has no supercharger reference"));
            supported(!requested(engine.parameters().get("turbocharger")),
                    "combined turbocharger and supercharger is unsupported");
            supported(reference instanceof String, "supercharger reference must be a dictionary name");
            String name = (String) reference;
            require(!name.isBlank(), "empty supercharger reference");

            require(sc != null, "referenced supercharger dictionary missing or not an object");
            for (String key : sc.keySet()) if (key.length() > 2 && key.charAt(0) == '$'
                    && "+*<>".indexOf(key.charAt(1)) >= 0
                    && List.of("type", "gearRatio", "pressurePSIPer1kRPM", "pressureRatePSI",
                    "crankLossPer1kRPM", "clutchEngageRPM", "clutchDisengageRPM",
                    "clutchDisengageRange", "boostController", "maxRPM").contains(key.substring(2)))
                require(false, "unapplied modifier: " + key);

            Object typeValue = sc.get("type");
            require(typeValue instanceof String, "missing or invalid supercharger type");
            supported("roots".equals(typeValue), "supercharger type is unsupported");

            double maxRPM = number(engine.parameters(), "maxRPM");
            require(maxRPM > 0, "engine maxRPM must be positive");
            double ratio = number(sc, "gearRatio"), pressurePerK = number(sc, "pressurePSIPer1kRPM");
            double rate = number(sc, "pressureRatePSI"), rawLoss = number(sc, "crankLossPer1kRPM");
            require(ratio > 0 && pressurePerK > 0 && rate > 0 && rawLoss >= 0,
                    "gearRatio, pressurePSIPer1kRPM and pressureRatePSI must be positive; crankLossPer1kRPM must be nonnegative");
            double engageRPM = number(sc, "clutchEngageRPM");
            require(engageRPM >= 0, "clutchEngageRPM must be nonnegative");
            supported(engageRPM == 0, "positive clutchEngageRPM is unsupported");
            supported(!sc.containsKey("clutchDisengageRPM") && !sc.containsKey("clutchDisengageRange"),
                    "centrifugal clutch disengagement is unsupported");
            Double authoredMax = sc.containsKey("maxRPM") ? number(sc, "maxRPM") : null;
            if (authoredMax != null) require(authoredMax > 0, "supercharger maxRPM must be positive");
            double referenceRPM = authoredMax != null ? authoredMax : .85 * maxRPM * ratio;
            require(Double.isFinite(referenceRPM) && referenceRPM > 0, "invalid supercharger reference RPM");

            double[][] controller = controller(sc.get("boostController"));
            var inputs = new ProjectSuperchargerPreparedDriver.Inputs(ratio, pressurePerK, rate, authoredMax,
                    rawLoss, controller[0], controller[1]);
            notes.add("supercharger inputs admitted; pressure, torque and vehicle compatibility remain unvalidated");
            return new Admission(Status.ADMITTED, inputs, notes);
        } catch (Rejected failure) {
            notes.add(failure.getMessage());
            return new Admission(failure.status, null, notes);
        } catch (IllegalArgumentException failure) {
            notes.add("supercharger input rejected: " + failure.getMessage());
            return new Admission(Status.INVALID_INPUT, null, notes);
        }
    }

    private static double[][] controller(Object value) {
        require(value instanceof List<?> && ((List<?>) value).size() >= 2, "missing or short boostController table");
        var rows = (List<?>) value;
        int start = 0;
        Object headerCandidate = rows.getFirst();
        if (headerCandidate instanceof List<?> header && header.size() >= 2
                && "throttle".equals(header.get(0)) && "boost".equals(header.get(1))) {
            require(header.size() == 2, "invalid boostController header");
            start = 1;
        } else if (headerCandidate instanceof List<?> invalidHeader && invalidHeader.stream().anyMatch(String.class::isInstance)) {
            require(false, "invalid boostController header");
        }
        require(rows.size() - start >= 2, "short boostController table");
        double[][] result = new double[2][rows.size() - start];
        for (int n = start; n < rows.size(); n++) {
            require(rows.get(n) instanceof List<?> && ((List<?>) rows.get(n)).size() == 2,
                    "invalid boostController row");
            var row = (List<?>) rows.get(n);
            result[0][n - start] = cell(row.get(0));
            result[1][n - start] = cell(row.get(1));
            require(result[1][n - start] >= 0 && result[1][n - start] <= 1,
                    "boostController factors must be in [0,1]");
            require(n == start || result[0][n - start] > result[0][n - start - 1],
                    "boostController throttle axis must be strictly increasing");
        }
        require(result[0][0] <= 0 && result[0][result[0].length - 1] >= 100,
                "boostController must cover 0..100");
        return result;
    }
    private static boolean requested(Object value) {
        return value!=null && !Boolean.FALSE.equals(value) && !(value instanceof String text && text.isBlank());
    }
    private static double cell(Object value) {
        require(value instanceof Number && Double.isFinite(((Number) value).doubleValue()), "invalid boostController cell");
        return ((Number) value).doubleValue();
    }
    private static double number(Map<String,Object> map, String key) {
        Object value = map.get(key);
        require(value instanceof Number && Double.isFinite(((Number) value).doubleValue()), "missing or invalid numeric field: " + key);
        return ((Number) value).doubleValue();
    }
    private static void require(boolean condition, String reason) { if (!condition) throw new Rejected(Status.INVALID_INPUT, reason); }
    private static void supported(boolean condition, String reason) { if (!condition) throw new Rejected(Status.UNSUPPORTED_INPUT, reason); }
    private static final class Rejected extends RuntimeException {
        final Status status;
        Rejected(Status status, String reason) { super(reason); this.status = status; }
    }
}

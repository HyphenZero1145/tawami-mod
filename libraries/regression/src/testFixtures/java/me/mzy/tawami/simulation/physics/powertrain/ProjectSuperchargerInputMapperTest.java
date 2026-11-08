// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

class ProjectSuperchargerInputMapperTest {
    private static final List<String> HEADER = List.of("type", "name", "inputName", "inputIndex");
    private static List<Map<String,Object>> parts(Map<String,Object> engine, Map<String,Object> sc) {
        return List.of(Map.of("powertrain", List.of(HEADER,
                List.of("combustionEngine", "engine", "", -1, engine)), "sc", sc));
    }
    private static Map<String,Object> engine() {
        return Map.of("supercharger", "sc", "maxRPM", 6000);
    }
    private static Map<String,Object> sc() {
        // Synthetic .04 loss keeps the fixture admissible; these projections do not preserve captured source values.
        return Map.of("type", "roots", "gearRatio", 1.5, "pressurePSIPer1kRPM", 3.86,
                "pressureRatePSI", 250, "crankLossPer1kRPM", .04,
                "clutchEngageRPM", 0,
                "boostController", List.of(List.of(0, .2), List.of(100, 1)));
    }

    @Test void admitsExistingFieldsAndNamedControllerHeaderWithImmutableInputs() {
        var base = new java.util.LinkedHashMap<>(sc());
        base.put("boostController", List.of(List.of("throttle", "boost"), List.of(0, .2), List.of(100, 1)));
        var result = me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitSupercharger(parts(engine(), base), Map.of(), "engine");
        assertEquals(ProjectSuperchargerInputMapper.Status.ADMITTED, result.status());
        assertNotNull(result.inputs());
        assertThrows(UnsupportedOperationException.class, () -> result.diagnostics().add("x"));
    }

    @Test void supportsKnownProjectedAssembliesAndAuthoredMaximum() {
        for (var values : List.of(new Object[]{1.5,3.86,15000,6250,.2}, new Object[]{2.0,3.8,16000,6300,.5},
                new Object[]{2.2,5.2,null,6000,.2}, new Object[]{1.35,3.7,null,6500,.2})) {
            var dict = new java.util.LinkedHashMap<>(sc());
            dict.put("gearRatio", values[0]); dict.put("pressurePSIPer1kRPM", values[1]);
            if (values[2] != null) dict.put("maxRPM", values[2]);
            dict.put("boostController",List.of(List.of(0,values[4]),List.of(100,1)));
            var e=new java.util.LinkedHashMap<>(engine());e.put("maxRPM",values[3]);
            assertEquals(ProjectSuperchargerInputMapper.Status.ADMITTED,
                    me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitSupercharger(parts(e, dict), Map.of(), "engine").status());
        }
    }

    @Test void resolvesVariablesAndSelectedOverridesWithoutMutatingSources() {
        var first = new java.util.LinkedHashMap<>(sc());
        first.put("pressurePSIPer1kRPM", "$pressure");
        var second = Map.<String,Object>of("gearRatio", 2.0);
        var inputParts = List.of(Map.<String,Object>of("powertrain", List.of(HEADER,
                List.of("combustionEngine", "engine", "", -1, engine())), "sc", first), Map.<String,Object>of("sc", second));
        var result = me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitSupercharger(inputParts, Map.of("pressure", 4.0), "engine");
        assertEquals(ProjectSuperchargerInputMapper.Status.ADMITTED, result.status());
        assertEquals("$pressure", first.get("pressurePSIPer1kRPM"));
        assertNotNull(result.inputs());
    }

    @Test void rejectsMissingMalformedAndExplicitUnsupportedInputs() {
        var missing = new java.util.LinkedHashMap<>(sc()); missing.remove("crankLossPer1kRPM");
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), missing));
        var badController = new java.util.LinkedHashMap<>(sc());
        badController.put("boostController", List.of(List.of(0, 0), List.of(0, 1)));
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), badController));
        var disengage = new java.util.LinkedHashMap<>(sc()); disengage.put("clutchDisengageRPM", 1000);
        assertStatus(ProjectSuperchargerInputMapper.Status.UNSUPPORTED_INPUT, parts(engine(), disengage));
        var nonzero = new java.util.LinkedHashMap<>(sc()); nonzero.put("clutchEngageRPM", 500);
        assertStatus(ProjectSuperchargerInputMapper.Status.UNSUPPORTED_INPUT, parts(engine(), nonzero));
        var modifier = new java.util.LinkedHashMap<>(sc()); modifier.put("$*gearRatio", 2);
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), modifier));
        var negativeEngage = new java.util.LinkedHashMap<>(sc()); negativeEngage.put("clutchEngageRPM", -1);
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), negativeEngage));
        var wrongType = new java.util.LinkedHashMap<>(sc()); wrongType.put("type", "centrifugal");
        assertStatus(ProjectSuperchargerInputMapper.Status.UNSUPPORTED_INPUT, parts(engine(), wrongType));
        var badType = new java.util.LinkedHashMap<>(sc()); badType.put("type", 1);
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), badType));
        var missingType = new java.util.LinkedHashMap<>(sc()); missingType.remove("type");
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), missingType));
        var badRangeName = new java.util.LinkedHashMap<>(sc()); badRangeName.put("clutchDisengageRange", 100);
        assertStatus(ProjectSuperchargerInputMapper.Status.UNSUPPORTED_INPUT, parts(engine(), badRangeName));
        var extraCell = new java.util.LinkedHashMap<>(sc());
        extraCell.put("boostController", List.of(List.of(0, 0, 1), List.of(100, 1)));
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), extraCell));
        var badHeader = new java.util.LinkedHashMap<>(sc());
        badHeader.put("boostController", List.of(List.of("throttle", "boost", "extra"), List.of(0, .2), List.of(100, 1)));
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, parts(engine(), badHeader));
    }

    @Test void rejectsShadowedNonMapAndDualDevicesAndReportsNoEquipment() {
        var base = parts(engine(), sc());
        var shadow = List.of(base.getFirst(), Map.<String,Object>of("sc", List.of(1,2)));
        assertStatus(ProjectSuperchargerInputMapper.Status.INVALID_INPUT, shadow);
        var dualEngine = Map.<String,Object>of("supercharger", "sc", "turbocharger", "turbo", "maxRPM", 6000);
        assertStatus(ProjectSuperchargerInputMapper.Status.UNSUPPORTED_INPUT, parts(dualEngine, sc()));
        var noSc = List.of(Map.<String,Object>of("powertrain", List.of(HEADER,
                List.of("combustionEngine", "engine", "", -1, Map.of("maxRPM", 6000))), "sc", sc()));
        assertStatus(ProjectSuperchargerInputMapper.Status.NOT_EQUIPPED, noSc);
    }

    private static void assertStatus(ProjectSuperchargerInputMapper.Status expected, List<Map<String,Object>> parts) {
        assertEquals(expected, me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitSupercharger(parts, Map.of(), "engine").status());
    }

    @Test void disabledReferencesDoNotBlockOrdinaryEquipmentAndAppliedModifiersAreConsumed() {
        for(Object ref:new Object[]{false,"","   "}) {
            var e=new java.util.LinkedHashMap<>(engine());e.put("supercharger",ref);
            assertStatus(ProjectSuperchargerInputMapper.Status.NOT_EQUIPPED,parts(e,sc()));
        }
        var root=parts(engine(),sc()).getFirst();
        var tuning=Map.<String,Object>of("sc",Map.of("$*gearRatio",2,"pressurePSIPer1kRPM","$=$pressure*2"));
        var admission=me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitSupercharger(List.of(root,tuning),Map.of("pressure",2.0),"engine");
        assertEquals(ProjectSuperchargerInputMapper.Status.ADMITTED,admission.status(),admission.diagnostics().toString());
        var p=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200});
        var driver=new ProjectSuperchargerPreparedDriver(new NaturallyAspiratedEngineSolver.State(),p,admission.inputs());
        assertEquals(4*9*(1-.35*Math.pow(3000./(.85*6000),2)),driver.targetPressurePSI(3000,1),1e-10);
    }
}

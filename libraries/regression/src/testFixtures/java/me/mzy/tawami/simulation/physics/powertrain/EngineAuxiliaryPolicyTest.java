// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;

import static org.junit.jupiter.api.Assertions.*;

class EngineAuxiliaryPolicyTest {
    @Test void bothAuxiliaryReferencesUseUnchangedBaseCurveAndPreserveOriginalEvidence() {
        Object torque = List.of(List.of("rpm", "torque"), List.of(0, 0), List.of(1500, 125));
        Device original = new Device("combustionEngine", "engine", "dummy", 0,
                Map.of("torque", torque, "inertia", .12, "turbocharger", "boost",
                        "supercharger", Map.of("unmodeled", 99)), List.of("authored input notice"));
        var projection = EngineAuxiliaryPolicy.naturallyAspirated(original);
        assertEquals(Map.of("torque", torque, "inertia", .12), projection.device().parameters());
        assertEquals(2, projection.ignoredParameters().size());
        assertEquals(2, projection.diagnostics().size());
        assertTrue(projection.device().inputNotices().contains("authored input notice"));
        assertTrue(projection.diagnostics().stream().allMatch(s -> s.contains("base torque curve")));
        assertTrue(original.parameters().containsKey("turbocharger"));
        assertEquals(original.inputName(), projection.device().inputName());
        assertEquals(original.inputIndex(), projection.device().inputIndex());
        assertThrows(UnsupportedOperationException.class, () -> projection.ignoredParameters().clear());
        assertSame(projection.device(), EngineAuxiliaryPolicy.naturallyAspirated(projection.device()).device());
    }

    @Test void disabledReferencesDoNotClaimBoostWasRequested() {
        for (Object value : new Object[] {null, false, "", "   "}) {
            Map<String, Object> values = new LinkedHashMap<>();
            values.put("turbocharger", value);
            var projection = EngineAuxiliaryPolicy.naturallyAspirated(
                    new Device("combustionEngine", "e", "", 0, values));
            assertTrue(projection.ignoredParameters().containsKey("turbocharger"));
            assertTrue(projection.diagnostics().isEmpty());
            assertTrue(projection.device().parameters().isEmpty());
        }
    }

    @Test void malformedCoreAndModifierValuesRemainVisibleWhenNitrousIsOmitted() {
        Map<String, Object> values = Map.of("torque", "bad", "nitrousOxideInjection", "nitrous",
                "inertia", -.2, "$*torque", 2, "turbocharger", "$unresolved");
        Device original = new Device("combustionEngine", "e", "", -1, values,
                List.of("expression retained unresolved"));
        var projection = EngineAuxiliaryPolicy.naturallyAspirated(original);
        Map<String, Object> expected = new LinkedHashMap<>(values);
        expected.remove("turbocharger");
        expected.remove("nitrousOxideInjection");
        assertEquals(expected, projection.device().parameters());
        assertEquals(-1, projection.device().inputIndex());
        assertTrue(projection.device().inputNotices().contains("expression retained unresolved"));
        assertEquals("$unresolved", projection.ignoredParameters().get("turbocharger"));
        assertEquals("nitrous",projection.ignoredParameters().get("nitrousOxideInjection"));
        assertTrue(projection.diagnostics().toString().contains("no nitrous torque"));
        assertFalse(projection.diagnostics().isEmpty());
    }

    @Test void unknownMechanicalDevicesAndOtherEngineFieldsAreNotRemoved() {
        for (String type : List.of("turbocharger", "supercharger", "shaft", "unknown")) {
            Device original = new Device(type, "device", "engine", 1, Map.of("turbocharger", "t"));
            var projection = EngineAuxiliaryPolicy.naturallyAspirated(original);
            assertSame(original, projection.device());
            assertTrue(projection.ignoredParameters().isEmpty());
            assertTrue(projection.diagnostics().isEmpty());
        }
        Device original = new Device("combustionEngine", "e", "", 0, Map.of("turbochargerExtra", 20));
        assertSame(original, EngineAuxiliaryPolicy.naturallyAspirated(original).device());
    }
}

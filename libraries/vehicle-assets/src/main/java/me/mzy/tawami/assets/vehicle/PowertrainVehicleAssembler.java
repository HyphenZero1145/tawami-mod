package me.mzy.tawami.assets.vehicle;

import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import me.mzy.tawami.assets.jbeam.powertrain.PowertrainInputAssembler;
import me.mzy.tawami.simulation.physics.powertrain.PowertrainSystem;
import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import me.mzy.tawami.simulation.physics.powertrain.ProjectSuperchargerInputMapper;
import me.mzy.tawami.simulation.physics.powertrain.ProjectTurboInputMapper;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Converts selected vehicle part data into the numeric powertrain setup accepted by simulation. */
public final class PowertrainVehicleAssembler {
    private PowertrainVehicleAssembler() {}

    public static ProjectTurboInputMapper.ScheduledAdmission admitTurbo(List<Map<String,Object>> parts,
                                                                         Map<String,Double> variables,
                                                                         String engineName) {
        return admitTurbo(PowertrainInputAssembler.assemble(parts, variables), parts, variables, engineName);
    }

    public static ProjectSuperchargerInputMapper.Admission admitSupercharger(List<Map<String,Object>> parts,
                                                                                Map<String,Double> variables,
                                                                                String engineName) {
        return admitSupercharger(PowertrainInputAssembler.assemble(parts, variables), parts, variables, engineName);
    }

    private static Device findDevice(List<Device> devices, String name) {
        List<Device> matches = devices.stream().filter(device -> device.name().equals(name)).toList();
        return matches.size() == 1 ? matches.getFirst() : null;
    }

    public static void assembleInto(PowertrainSystem system, List<Map<String,Object>> selectedParts,
                                    Map<String,Double> variables) {
        List<Device> specs = PowertrainInputAssembler.assemble(selectedParts, variables);
        assembleSpecsInto(system, selectedParts, variables, specs);
    }

    /** Uses selected-part identities to apply the asset-boundary same-name replacement policy. */
    public static void assembleInto(PowertrainSystem system, List<Map<String,Object>> selectedParts,
                                    Map<String,Double> variables, List<String> sourceNames) {
        List<Device> specs = PowertrainInputAssembler.assemble(selectedParts, variables, sourceNames);
        assembleSpecsInto(system, selectedParts, variables, specs);
    }

    private static void assembleSpecsInto(PowertrainSystem system, List<Map<String,Object>> selectedParts,
                                          Map<String,Double> variables, List<Device> specs) {
        var superchargers = new LinkedHashMap<String,ProjectSuperchargerInputMapper.Admission>();
        var turbos = new LinkedHashMap<String,ProjectTurboInputMapper.ScheduledAdmission>();
        for (Device device : specs) if ("combustionEngine".equals(device.type())
                && requested(device.parameters().get("supercharger"))) {
            try {
                superchargers.put(device.name(), admitSupercharger(specs, selectedParts, variables, device.name()));
            } catch (RuntimeException failure) {
                superchargers.put(device.name(), new ProjectSuperchargerInputMapper.Admission(
                        ProjectSuperchargerInputMapper.Status.INVALID_INPUT, null,
                        List.of("SC admission failed: " + failure.getClass().getSimpleName())));
            }
        }
        for (Device device : specs) if ("combustionEngine".equals(device.type())
                && requested(device.parameters().get("turbocharger"))) {
            try {
                turbos.put(device.name(), admitTurbo(specs, selectedParts, variables, device.name()));
            } catch (RuntimeException failure) {
                // An auxiliary admission failure cannot remove an otherwise valid NA drive.
                turbos.put(device.name(), new ProjectTurboInputMapper.ScheduledAdmission(
                        ProjectTurboInputMapper.Status.INVALID_INPUT, null,
                        List.of("turbo observer admission failed: " + failure.getClass().getSimpleName())));
            }
        }
        system.addSetup(specs, turbos, superchargers);
        var selected = PowertrainInputAssembler.selectedDictionaries(selectedParts);
        var controller = resolveDictionary(selectedParts, variables, selected,
                "vehicleController", new java.util.ArrayList<>());
        system.setVehicleController(controller == null ? Map.of() : controller);
    }

    private static ProjectTurboInputMapper.ScheduledAdmission admitTurbo(List<Device> specs,
                                                                          List<Map<String,Object>> parts,
                                                                          Map<String,Double> variables,
                                                                          String engineName) {
        Device engine = findDevice(specs, engineName);
        var notices = new java.util.ArrayList<String>();
        if (engine != null) notices.addAll(engine.inputNotices());
        Map<String,Object> selected = PowertrainInputAssembler.selectedDictionaries(parts);
        Object reference = engine == null ? null : engine.parameters().get("turbocharger");
        Map<String,Object> dictionary = resolveDictionary(parts, variables, selected, reference, notices);
        return ProjectTurboInputMapper.admitScheduled(engine, dictionary, notices);
    }

    private static ProjectSuperchargerInputMapper.Admission admitSupercharger(List<Device> specs,
                                                                                List<Map<String,Object>> parts,
                                                                                Map<String,Double> variables,
                                                                                String engineName) {
        Device engine = findDevice(specs, engineName);
        var notices = new java.util.ArrayList<String>();
        if (engine != null) notices.addAll(engine.inputNotices());
        Map<String,Object> selected = PowertrainInputAssembler.selectedDictionaries(parts);
        Object reference = engine == null ? null : engine.parameters().get("supercharger");
        Map<String,Object> dictionary = resolveDictionary(parts, variables, selected, reference, notices);
        return ProjectSuperchargerInputMapper.admit(engine, dictionary, notices);
    }

    private static boolean requested(Object value) {
        return value != null && !Boolean.FALSE.equals(value)
                && !(value instanceof String text && text.isBlank());
    }

    private static Map<String,Object> resolveDictionary(List<Map<String,Object>> parts,
                                                        Map<String,Double> variables,
                                                        Map<String,Object> selected, Object reference,
                                                        List<String> notices) {
        if (!(reference instanceof String name)) return null;
        Object latest = null;
        for (Map<String,Object> part : parts) if (part.containsKey(name)) latest = part.get(name);
        if (!(latest instanceof Map<?,?>) || !(selected.get(name) instanceof Map<?,?> raw)) return null;
        @SuppressWarnings("unchecked") Map<String,Object> dictionary = (Map<String,Object>) raw;
        return BaselinePowertrainParser.resolveDictionary(dictionary, variables, selected, notices);
    }
}

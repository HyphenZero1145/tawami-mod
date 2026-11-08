package me.mzy.tawami.assets.vehicle;

import java.io.File;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Lightweight client-side index used by command completion.
 *
 * <p>Only path names are inspected; JBeam and PC contents are not parsed. The
 * result is immutable and intended to be built once after asset roots have been
 * configured, rather than rescanning folders and archives for every Tab press.
 */
public final class VehicleCatalog {
    private final Map<String, List<String>> pcFilesByVehicle;

    private VehicleCatalog(Map<String, List<String>> pcFilesByVehicle) {
        this.pcFilesByVehicle = pcFilesByVehicle;
    }

    public static VehicleCatalog scan(List<File> roots) {
        Map<String, MutableVehicle> discovered = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        AssetDiscovery.visit(roots, entry -> collect(entry.logicalPath(), entry.entryName(), discovered));

        Map<String, List<String>> result = new LinkedHashMap<>();
        for (Map.Entry<String, MutableVehicle> entry : discovered.entrySet()) {
            MutableVehicle vehicle = entry.getValue();
            if (vehicle.hasJbeam) {
                result.put(entry.getKey(), List.copyOf(vehicle.pcFiles.values()));
            }
        }
        return new VehicleCatalog(Collections.unmodifiableMap(new LinkedHashMap<>(result)));
    }

    public List<String> vehicleNames() {
        return List.copyOf(pcFilesByVehicle.keySet());
    }

    public List<String> pcFiles(String vehicleName) {
        if (vehicleName == null) {
            return List.of();
        }
        for (Map.Entry<String, List<String>> entry : pcFilesByVehicle.entrySet()) {
            if (entry.getKey().equalsIgnoreCase(vehicleName)) {
                return entry.getValue();
            }
        }
        return List.of();
    }

    private static void collect(String rawPath, String entryName, Map<String, MutableVehicle> discovered) {
        String path = rawPath.replace('\\', '/');
        String[] segments = path.split("/");
        for (int i = 0; i + 2 < segments.length; i++) {
            if (!segments[i].equalsIgnoreCase("vehicles")) {
                continue;
            }
            String namespace = segments[i + 1].toLowerCase(Locale.ROOT);
            if (namespace.isBlank() || namespace.equals("common")) {
                return;
            }
            String realPath = entryName.replace('\\', '/');
            String fileName = realPath.substring(realPath.lastIndexOf('/') + 1);
            String lowerFileName = fileName.toLowerCase(Locale.ROOT);
            MutableVehicle vehicle = discovered.computeIfAbsent(namespace, ignored -> new MutableVehicle());
            if (lowerFileName.endsWith(".jbeam")) {
                vehicle.hasJbeam = true;
            } else if (lowerFileName.endsWith(".pc")) {
                vehicle.pcFiles.putIfAbsent(lowerFileName, fileName);
            }
            return;
        }
    }

    private static final class MutableVehicle {
        private boolean hasJbeam;
        private final Map<String, String> pcFiles = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
    }
}

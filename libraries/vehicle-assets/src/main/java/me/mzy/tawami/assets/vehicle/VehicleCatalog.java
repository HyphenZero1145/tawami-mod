package me.mzy.tawami.assets.vehicle;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Lightweight client-side index used by command completion and the menu's
 * vehicle thumbnails.
 *
 * <p>Only path names are inspected; JBeam and PC contents are not parsed. The
 * result is immutable and intended to be built once after asset roots have been
 * configured, rather than rescanning folders and archives for every Tab press
 * or every rendered frame.
 */
public final class VehicleCatalog {
    /** Raw image bytes of one vehicle preview plus the logical asset path it came from. */
    public record Thumbnail(byte[] bytes, String path) {
    }

    private static final List<String> GENERIC_THUMBNAIL_NAMES = List.of(
            "default.jpg", "default.jpeg", "default.png",
            "thumb.jpg", "thumb.jpeg", "thumb.png",
            "thumbnail.jpg", "thumbnail.jpeg", "thumbnail.png",
            "preview.jpg", "preview.jpeg", "preview.png");

    private final Map<String, List<String>> pcFilesByVehicle;
    private final Map<String, Map<String, ResolvedEntry>> imagesByVehicle;

    private VehicleCatalog(Map<String, List<String>> pcFilesByVehicle,
                           Map<String, Map<String, ResolvedEntry>> imagesByVehicle) {
        this.pcFilesByVehicle = pcFilesByVehicle;
        this.imagesByVehicle = imagesByVehicle;
    }

    public static VehicleCatalog scan(List<File> roots) {
        Map<String, MutableVehicle> discovered = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        AssetDiscovery.visit(roots, entry -> collect(entry, discovered));

        Map<String, List<String>> result = new LinkedHashMap<>();
        Map<String, Map<String, ResolvedEntry>> images = new HashMap<>();
        for (Map.Entry<String, MutableVehicle> entry : discovered.entrySet()) {
            MutableVehicle vehicle = entry.getValue();
            if (vehicle.hasJbeam) {
                String name = entry.getKey().toLowerCase(Locale.ROOT);
                result.put(entry.getKey(), List.copyOf(vehicle.pcFiles.values()));
                images.put(name, Collections.unmodifiableMap(new LinkedHashMap<>(vehicle.images)));
            }
        }
        return new VehicleCatalog(Collections.unmodifiableMap(new LinkedHashMap<>(result)),
                Collections.unmodifiableMap(images));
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

    /**
     * Raw JPEG/PNG preview image for a vehicle config, or {@code null} when the
     * asset packs bundle none. The config's own image (same base name as the
     * {@code .pc} file) wins, then {@code default.*}, {@code thumb.*},
     * {@code preview.*} and finally {@code <series>.jpg/png}.
     */
    public Thumbnail thumbnail(String vehicleName, String pcFile) {
        ResolvedEntry entry = thumbnailEntry(vehicleName, pcFile);
        if (entry == null) {
            return null;
        }
        try {
            return new Thumbnail(entry.readBytes(), entry.logicalPath());
        } catch (IOException e) {
            return null;
        }
    }

    /** Logical asset path of the thumbnail {@link #thumbnail} would pick, or {@code null}. */
    public String thumbnailPath(String vehicleName, String pcFile) {
        ResolvedEntry entry = thumbnailEntry(vehicleName, pcFile);
        return entry == null ? null : entry.logicalPath();
    }

    private ResolvedEntry thumbnailEntry(String vehicleName, String pcFile) {
        if (vehicleName == null) {
            return null;
        }
        String vehicleKey = vehicleName.toLowerCase(Locale.ROOT);
        Map<String, ResolvedEntry> images = imagesByVehicle.get(vehicleKey);
        if (images == null || images.isEmpty()) {
            return null;
        }
        String base = pcFile == null ? "" : pcFile.trim().toLowerCase(Locale.ROOT);
        if (base.endsWith(".pc")) {
            base = base.substring(0, base.length() - 3);
        }
        if (!base.isEmpty()) {
            for (String extension : List.of(".jpg", ".jpeg", ".png")) {
                ResolvedEntry exact = images.get(base + extension);
                if (exact != null) {
                    return exact;
                }
            }
        }
        for (String candidate : GENERIC_THUMBNAIL_NAMES) {
            ResolvedEntry generic = images.get(candidate);
            if (generic != null) {
                return generic;
            }
        }
        for (String extension : List.of(".jpg", ".jpeg", ".png")) {
            ResolvedEntry named = images.get(vehicleKey + extension);
            if (named != null) {
                return named;
            }
        }
        return null;
    }

    private static void collect(ResolvedEntry entry, Map<String, MutableVehicle> discovered) {
        String rawPath = entry.logicalPath();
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
            String realPath = entry.entryName().replace('\\', '/');
            String fileName = realPath.substring(realPath.lastIndexOf('/') + 1);
            String lowerFileName = fileName.toLowerCase(Locale.ROOT);
            MutableVehicle vehicle = discovered.computeIfAbsent(namespace, ignored -> new MutableVehicle());
            if (lowerFileName.endsWith(".jbeam")) {
                vehicle.hasJbeam = true;
            } else if (lowerFileName.endsWith(".pc")) {
                vehicle.pcFiles.putIfAbsent(lowerFileName, fileName);
            } else if (isImage(lowerFileName)) {
                vehicle.images.putIfAbsent(lowerFileName, entry);
            }
            return;
        }
    }

    private static boolean isImage(String lowerFileName) {
        return lowerFileName.endsWith(".jpg") || lowerFileName.endsWith(".jpeg")
                || lowerFileName.endsWith(".png");
    }

    private static final class MutableVehicle {
        private boolean hasJbeam;
        private final Map<String, String> pcFiles = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        private final Map<String, ResolvedEntry> images = new LinkedHashMap<>();
    }
}
package me.mzy.tawami.simulation.physics;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/** Parsed BeamNG camera nodes and exterior-camera metadata for one vehicle. */
public final class VehicleCameraData {
    public record InternalCamera(String type, int nodeIndex, float fov) {}
    public record ExternalCamera(float offsetX, float offsetY, float offsetZ, float distance) {}
    public record RefNodes(int ref, int back, int left, int up) {}

    private final List<InternalCamera> internal = new ArrayList<>();
    private InternalCamera driver;
    private SeatCameraAnchor seatDriver;

    public SeatCameraAnchor seatDriver() { return seatDriver; }

    public void setSeatDriver(SeatCameraAnchor anchor) { seatDriver = anchor; }

    /** Shared eye anchor for riding and interaction bounds; old driver nodes remain the fallback. */
    public boolean sampleDriver(float[] x, float[] y, float[] z, int count, float[] out) {
        if (seatDriver != null && seatDriver.sample(x, y, z, out)) return true;
        if (driver == null || driver.nodeIndex() < 0 || driver.nodeIndex() >= count) return false;
        int node = driver.nodeIndex();
        out[0] = x[node]; out[1] = y[node]; out[2] = z[node];
        return Float.isFinite(out[0]) && Float.isFinite(out[1]) && Float.isFinite(out[2]);
    }
    private RefNodes refNodes;
    private ExternalCamera chase;
    private ExternalCamera external;

    public void addInternal(String type, int nodeIndex, float fov) {
        InternalCamera camera = new InternalCamera(type == null ? "" : type, nodeIndex, fov);
        internal.add(camera);
        if (driver == null && camera.type().equalsIgnoreCase("driver")) {
            driver = camera;
        }
    }

    public InternalCamera preferredInternal() {
        return internal.stream()
                .min(Comparator.comparingInt(camera -> priority(camera.type())))
                .orElse(null);
    }

    /**
     * Returns an authored driver camera only.  Other internal cameras (dash,
     * hood, bumper, etc.) are useful viewing fallbacks but are not reliable
     * cabin or rider anchors.
     */
    public InternalCamera driver() {
        return driver;
    }

    private static int priority(String type) {
        return switch (type.toLowerCase(Locale.ROOT)) {
            case "driver" -> 0;
            case "dash" -> 1;
            case "rider" -> 2;
            case "hood" -> 3;
            case "bumper" -> 4;
            default -> 5;
        };
    }

    public RefNodes refNodes() {
        return refNodes;
    }

    public void setRefNodes(RefNodes refNodes) {
        if (this.refNodes == null) {
            this.refNodes = refNodes;
        }
    }

    public ExternalCamera exteriorFallback() {
        return chase != null ? chase : external;
    }

    public void setChase(ExternalCamera chase) {
        this.chase = chase;
    }

    public void setExternal(ExternalCamera external) {
        this.external = external;
    }

    public void clear() {
        internal.clear();
        driver = null;
        seatDriver = null;
        refNodes = null;
        chase = null;
        external = null;
    }
}

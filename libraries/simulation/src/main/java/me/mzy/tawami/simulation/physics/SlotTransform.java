package me.mzy.tawami.simulation.physics;

import java.util.HashMap;
import java.util.Map;

/** Cascaded slot transform data shared by assembly, physics bindings and render-only props. */
public class SlotTransform {
    // Camera-only slot scope, kept separate from legacy numeric vehicle variables.
    public final Map<String, Object> seatVariables = new HashMap<>();
    public double seatRotX, seatRotY, seatRotZ;
    public double posX = 0.0, posY = 0.0, posZ = 0.0;
    public double offsetX = 0.0, offsetY = 0.0, offsetZ = 0.0;
    public double rotX = 0.0, rotY = 0.0, rotZ = 0.0;

    public SlotTransform() {}

    public SlotTransform(SlotTransform parent) {
        seatVariables.putAll(parent.seatVariables);
        seatRotX = parent.seatRotX;
        seatRotY = parent.seatRotY;
        seatRotZ = parent.seatRotZ;
        posX = parent.posX;
        posY = parent.posY;
        posZ = parent.posZ;
        offsetX = parent.offsetX;
        offsetY = parent.offsetY;
        offsetZ = parent.offsetZ;
        rotX = parent.rotX;
        rotY = parent.rotY;
        rotZ = parent.rotZ;
    }

    /** Applies slot offsets, accumulated Z/Y/X Euler rotation and final translation. */
    public double[] transformNode(double x, double y, double z) {
        double appliedOffX = (x < 0.0) ? -offsetX : offsetX;
        double lx = x + appliedOffX;
        double ly = y + offsetY;
        double lz = z + offsetZ;
        double radX = Math.toRadians(rotX);
        double radY = Math.toRadians(rotY);
        double radZ = Math.toRadians(rotZ);
        double x1 = lx * Math.cos(radZ) - ly * Math.sin(radZ);
        double y1 = lx * Math.sin(radZ) + ly * Math.cos(radZ);
        double z1 = lz;
        double x2 = x1 * Math.cos(radY) + z1 * Math.sin(radY);
        double y2 = y1;
        double z2 = -x1 * Math.sin(radY) + z1 * Math.cos(radY);
        double x3 = x2;
        double y3 = y2 * Math.cos(radX) - z2 * Math.sin(radX);
        double z3 = y2 * Math.sin(radX) + z2 * Math.cos(radX);
        return new double[]{x3 + posX, y3 + posY, z3 + posZ};
    }
}

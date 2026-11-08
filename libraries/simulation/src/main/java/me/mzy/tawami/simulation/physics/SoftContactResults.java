package me.mzy.tawami.simulation.physics;

/** One stage-owned slot per candidate; detection never writes shared node deltas. */
final class SoftContactResults {
    final byte[] result = new byte[SoftBodyCollisionManager.MAX_CONTACTS];
    final boolean[] swept = new boolean[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dpX = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dpY = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dpZ = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dvX = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dvY = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] dvZ = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] weightA = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] weightB = new float[SoftBodyCollisionManager.MAX_CONTACTS];
    private final float[] weightC = new float[SoftBodyCollisionManager.MAX_CONTACTS];

    void store(int id, float px, float py, float pz, float vx, float vy, float vz,
               float a, float b, float c, boolean sweptHit) {
        dpX[id] = px; dpY[id] = py; dpZ[id] = pz;
        dvX[id] = vx; dvY[id] = vy; dvZ[id] = vz;
        weightA[id] = a; weightB[id] = b; weightC[id] = c;
        swept[id] = sweptHit;
    }

    void accumulate(int id, SoftBodyCollisionManager contacts) {
        NodeContainer point = contacts.contactNodeVeh[id].nodes;
        NodeContainer triangle = contacts.contactTriVeh[id].nodes;
        int p = contacts.contactNodeId[id];
        int a = contacts.contactTriA[id], b = contacts.contactTriB[id], c = contacts.contactTriC[id];
        float px = dpX[id], py = dpY[id], pz = dpZ[id];
        float vx = dvX[id], vy = dvY[id], vz = dvZ[id];
        float mass = point.mass[p];
        point.accumulateCollisionDelta(p, px / mass, py / mass, pz / mass,
                vx / mass, vy / mass, vz / mass);
        float fa = weightA[id] / triangle.mass[a];
        float fb = weightB[id] / triangle.mass[b];
        float fc = weightC[id] / triangle.mass[c];
        triangle.accumulateCollisionDelta(a, -px * fa, -py * fa, -pz * fa,
                -vx * fa, -vy * fa, -vz * fa);
        triangle.accumulateCollisionDelta(b, -px * fb, -py * fb, -pz * fb,
                -vx * fb, -vy * fb, -vz * fb);
        triangle.accumulateCollisionDelta(c, -px * fc, -py * fc, -pz * fc,
                -vx * fc, -vy * fc, -vz * fc);
    }
}

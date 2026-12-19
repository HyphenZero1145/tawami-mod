const float MIN_DIRECTION_LENGTH_SQUARED = 1e-10;
const float MIN_REST_BASIS_AREA = 1e-6;
const float CROSS_COLLAPSE_FADE_START = 0.05;
const float CROSS_COLLAPSE_FADE_END = 0.25;

void skinSoftBodyVertex(
        vec4 weightsAndCenter,
        vec4 normalWeightsAndVx,
        vec4 staticOffsetAndVy,
        float vzNodeValue,
        out vec3 outPosition,
        out vec3 outNormal) {
    int vzNode = int(vzNodeValue + 0.5);

    vec3 weights = weightsAndCenter.xyz;
    int centerNode = int(weightsAndCenter.w + 0.5);
    vec3 normalWeights = normalWeightsAndVx.xyz;
    int vxNode = int(normalWeightsAndVx.w + 0.5);
    vec3 rigAux = staticOffsetAndVy.xyz;
    int vyNode = int(staticOffsetAndVy.w + 0.5);

    vec3 centerPosition = fetchPhysicsNode(centerNode);
    bool usesDeformBasis = normalWeightsAndVx.w >= 0.0;

    if (usesDeformBasis) {
        vec3 vx = fetchPhysicsNode(vxNode) - centerPosition;
        vec3 vy = fetchPhysicsNode(vyNode) - centerPosition;
        vec3 basisNormal = cross(vx, vy);
        float basisLengthSquared = dot(basisNormal, basisNormal);
        float basisLength = sqrt(basisLengthSquared);

        if (basisLengthSquared > MIN_DIRECTION_LENGTH_SQUARED) {
            basisNormal /= basisLength;
        } else {
            basisNormal = vec3(0.0);
        }

        // A cross-derived thickness direction becomes undefined as its node
        // triangle collapses. Fade the offset relative to the rest-pose area,
        // so an inversion passes continuously through a flat surface instead
        // of launching vertices along an arbitrary world-space normal.
        float restBasisLength = max(rigAux.x, MIN_REST_BASIS_AREA);
        float crossThicknessScale = smoothstep(
                CROSS_COLLAPSE_FADE_START, CROSS_COLLAPSE_FADE_END,
                basisLength / restBasisLength);
        vec3 vz = vzNodeValue >= 0.0
                ? fetchPhysicsNode(vzNode) - centerPosition
                : basisNormal * crossThicknessScale;

        outPosition = centerPosition
                + vx * weights.x
                + vy * weights.y
                + vz * weights.z;

        vec3 reconstructedNormal = vx * normalWeights.x
                + vy * normalWeights.y
                + vz * normalWeights.z;
        float normalLengthSquared = dot(reconstructedNormal, reconstructedNormal);
        vec3 survivingAxis = dot(vx, vx) >= dot(vy, vy) ? vx : vy;
        float survivingAxisLengthSquared = dot(survivingAxis, survivingAxis);
        vec3 finiteFallbackNormal = survivingAxisLengthSquared > MIN_DIRECTION_LENGTH_SQUARED
                ? survivingAxis * inversesqrt(survivingAxisLengthSquared)
                : vec3(0.0, 1.0, 0.0);
        outNormal = normalLengthSquared > MIN_DIRECTION_LENGTH_SQUARED
                ? reconstructedNormal * inversesqrt(normalLengthSquared)
                : finiteFallbackNormal;
    } else {
        outPosition = centerPosition + rigAux;
        float normalLengthSquared = dot(normalWeights, normalWeights);
        outNormal = normalLengthSquared > MIN_DIRECTION_LENGTH_SQUARED
                ? normalWeights * inversesqrt(normalLengthSquared)
                : vec3(0.0, 1.0, 0.0);
    }
}

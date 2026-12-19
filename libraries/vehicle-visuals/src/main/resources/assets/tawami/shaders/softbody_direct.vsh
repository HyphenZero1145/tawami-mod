#version 140

// Single-pass OpenGL 3.1+ GPU soft-body skinning vertex shader.
// Avoids Transform Feedback and GL_TEXTURE_BUFFER so OpenGL 3.1 wrappers
// (such as Krypton Wrapper / GL4ES) still perform 100% GPU skinning using
// the exact same skinSoftBodyVertex() math as the OpenGL 3.2 TF pipeline.
in vec4 aRigWeights;
in vec4 aRigNormals;
in vec4 aRigOffsets;
in float aRigVz;
in vec2 aUv0;

uniform sampler2D uPhysicsNodes2D;
uniform mat4 uModelViewMat;
uniform mat4 uProjMat;

out vec2 vTexCoord;
out float vShade;

vec3 fetchPhysicsNode(int nodeIndex) {
    int row = nodeIndex / 256;
    int col = nodeIndex - row * 256;
    return texelFetch(uPhysicsNodes2D, ivec2(col, row), 0).xyz;
}

// @include softbody_skinning_core.glsl

void main() {
    vec3 skinnedPos;
    vec3 skinnedNormal;
    skinSoftBodyVertex(aRigWeights, aRigNormals, aRigOffsets, aRigVz, skinnedPos, skinnedNormal);

    vec3 light0 = normalize(vec3(0.2, 1.0, -0.7));
    vec3 light1 = normalize(vec3(-0.2, 1.0, 0.7));
    float d0 = max(0.0, dot(skinnedNormal, light0));
    float d1 = max(0.0, dot(skinnedNormal, light1));
    vShade = min(1.0, (d0 + d1) * 0.6 + 0.4);

    vTexCoord = aUv0;
    gl_Position = uProjMat * uModelViewMat * vec4(skinnedPos, 1.0);
}

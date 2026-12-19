#version 150 core

// Per-vertex rig data arrives as vertex attributes from a static VBO so render
// vertex counts are not capped by OpenGL 3.2 / GLES 3.2's 65,536 minimum
// GL_MAX_TEXTURE_BUFFER_SIZE. Only the compact physics node table uses a TBO.
in vec4 aRigWeights;
in vec4 aRigNormals;
in vec4 aRigOffsets;
in float aRigVz;

uniform samplerBuffer uPhysicsNodes;

out vec3 tfPosition;
out vec3 tfNormal;

vec3 fetchPhysicsNode(int nodeIndex) {
    return texelFetch(uPhysicsNodes, nodeIndex).xyz;
}

// @include softbody_skinning_core.glsl

void main() {
    skinSoftBodyVertex(aRigWeights, aRigNormals, aRigOffsets, aRigVz, tfPosition, tfNormal);

    // Rasterizer discard is enabled, but core-profile vertex shaders still
    // define gl_Position to keep validation consistent across drivers.
    gl_Position = vec4(0.0);
}

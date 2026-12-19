#version 140

uniform sampler2D uSampler0;
uniform sampler2D uSampler2;
uniform vec4 uColorModulator;
uniform vec2 uLightUV;
uniform float uAlphaCutoff;

in vec2 vTexCoord;
in float vShade;

out vec4 fragColor;

void main() {
    vec4 texColor = texture(uSampler0, vTexCoord) * uColorModulator;
    if (uAlphaCutoff > 0.0 && texColor.a < uAlphaCutoff) {
        discard;
    }
    vec3 lightColor = texture(uSampler2, uLightUV).rgb;
    fragColor = vec4(texColor.rgb * lightColor * vShade, texColor.a);
}

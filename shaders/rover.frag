#version 450

layout(set = 0, binding = 0) uniform sampler2D colorMap;

layout(push_constant) uniform RoverScene {
    mat4 clipFromPart;
    vec4 eyePosition;
    vec4 sunDirection;
    vec4 worldUp;
    vec4 colorAndRoughness;
} scene;

layout(location = 0) in vec3 surfacePosition;
layout(location = 1) in vec3 surfaceNormal;
layout(location = 2) in vec2 textureCoordinate;
layout(location = 0) out vec4 color;

vec3 compressHighlights(vec3 light) {
    const float shoulder = 0.70;
    float peak = max(light.r, max(light.g, light.b));
    if (peak > shoulder) {
        float excess = peak - shoulder;
        float compressed = shoulder + excess / (1.0 + excess / (1.0 - shoulder));
        light *= compressed / peak;
    }
    return light;
}

void main() {
    vec3 n = normalize(gl_FrontFacing ? surfaceNormal : -surfaceNormal);
    vec3 sun = scene.sunDirection.xyz;
    const vec3 sunlight = vec3(1.05, 0.89, 0.68);
    float diffuse = max(dot(n, sun), 0.0);

    vec3 base = texture(colorMap, textureCoordinate).rgb * scene.colorAndRoughness.rgb;
    float skyWeight = clamp(0.5 + 0.5 * dot(n, scene.worldUp.xyz), 0.0, 1.0);
    vec3 groundLight = vec3(0.10, 0.062, 0.038);
    vec3 skyLight = vec3(0.25, 0.27, 0.30);
    vec3 ambient = mix(groundLight, skyLight, skyWeight);

    vec3 toEye = scene.eyePosition.xyz - surfacePosition;
    vec3 halfDirection = sun + toEye / max(length(toEye), 0.001);
    vec3 halfVector = halfDirection / max(length(halfDirection), 0.001);
    float roughness = clamp(scene.colorAndRoughness.a, 0.0, 1.0);
    float shininess = mix(128.0, 8.0, roughness);
    float highlight = pow(clamp(dot(n, halfVector), 0.0, 1.0), shininess) * mix(0.12, 0.025, roughness);

    vec3 lit = base * ambient + sunlight * diffuse * (base + highlight);
    color = vec4(compressHighlights(lit), 1.0);
}

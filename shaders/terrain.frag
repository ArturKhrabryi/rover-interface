#version 450

layout(set = 0, binding = 0) uniform sampler2D surfaceMap;

layout(push_constant) uniform Scene {
    mat4 viewProjection;
    vec4 eyePosition;
    vec4 sunAndScale;
    vec4 skyColor;
} scene;

layout(location = 0) in vec3 surfaceNormal;
layout(location = 1) in vec3 worldPosition;
layout(location = 2) in vec2 bakedLight;
layout(location = 0) out vec4 color;

void main() {
    vec2 uv = worldPosition.xz * scene.sunAndScale.w;
    vec4 detail = texture(surfaceMap, uv);
    float patches = texture(surfaceMap, mat2(0.24, 0.18, -0.18, 0.24) * uv + vec2(0.37, 0.13)).b;

    vec2 slope = 2.0 * detail.rg - 1.0;
    vec3 normal = normalize(surfaceNormal - vec3(slope.x, 0.0, slope.y) * 0.78);
    float strata = smoothstep(-13.0, 16.0, worldPosition.y);
    vec3 rock = max(vec3(detail.b) + detail.a * vec3(0.48, -0.09, -0.52), vec3(0.0));
    rock *= 0.82 + 0.22 * strata + 0.38 * patches;

    vec3 sun = scene.sunAndScale.xyz;
    float diffuse = max(dot(normal, sun), 0.0) * bakedLight.x;
    vec3 sky = mix(vec3(0.37, 0.25, 0.19), vec3(0.48, 0.46, 0.43), 0.5 + 0.5 * normal.y);
    vec3 ambient = sky * bakedLight.y;
    vec3 direct = vec3(1.05, 0.89, 0.68) * diffuse;

    vec3 toEye = scene.eyePosition.xyz - worldPosition;
    float distanceToEye = length(toEye);
    vec3 halfVector = normalize(sun + toEye / max(distanceToEye, 0.01));
    float sheen = max(dot(normal, halfVector), 0.0);
    sheen *= sheen;
    sheen *= sheen;
    sheen *= sheen;
    vec3 lit = rock * (ambient + direct) + vec3(0.038, 0.032, 0.026) * sheen * diffuse;
    float dust = 0.84 * smoothstep(25.0, 225.0, distanceToEye);
    color = vec4(mix(lit, scene.skyColor.rgb, dust), 1.0);
}

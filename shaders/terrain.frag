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

uint tileHash(ivec2 node) {
    uint hash = uint(node.x) * 0x9E3779B1u ^ uint(node.y) * 0x85EBCA77u;
    hash ^= hash >> 16u;
    hash *= 0x7FEB352Du;
    hash ^= hash >> 15u;
    hash *= 0x846CA68Bu;
    return hash ^ (hash >> 16u);
}

vec2 rotateTile(vec2 value, uint rotation) {
    vec2 rotated = (rotation & 1u) != 0u ? vec2(-value.y, value.x) : value;
    return (rotation & 2u) != 0u ? -rotated : rotated;
}

vec3 sampleTile(ivec2 node, vec2 uv, vec2 dx, vec2 dy) {
    uint hash = tileHash(node);
    // Two bits select the rotation and the remaining bits give two offsets in [0, 1).
    vec2 offset = vec2((hash >> 2u) & 0x7FFFu, hash >> 17u) * (1.0 / 32768.0);
    return textureGrad(surfaceMap, rotateTile(uv, hash) + offset,
                       rotateTile(dx, hash), rotateTile(dy, hash)).rgb;
}

vec3 sampleGround(vec2 uv) {
    vec2 dx = dFdx(uv);
    vec2 dy = dFdy(uv);
    const mat2 worldToLattice = mat2(1.0, 0.0, -0.577350269, 1.154700538);
    vec2 lattice = worldToLattice * uv;
    ivec2 cell = ivec2(floor(lattice));
    vec2 local = fract(lattice);
    ivec2 corner = cell;
    vec3 weights = vec3(1.0 - local.x - local.y, local);
    // Both triangles share the samples at cell + (1, 0) and cell + (0, 1).
    if (weights.x < 0.0) {
        corner += ivec2(1);
        weights = vec3(-weights.x, 1.0 - local.yx);
    }

    // Keep the dominant tile sharp while fading continuously into its neighbors.
    weights *= weights;
    weights *= weights;
    vec3 color0 = sampleTile(corner, uv, dx, dy);
    vec3 color1 = sampleTile(cell + ivec2(1, 0), uv, dx, dy);
    vec3 color2 = sampleTile(cell + ivec2(0, 1), uv, dx, dy);
    return (color0 * weights.x + color1 * weights.y + color2 * weights.z)
           / (weights.x + weights.y + weights.z);
}

void main() {
    vec2 uv = worldPosition.xz * scene.sunAndScale.w;
    vec3 albedo = sampleGround(uv);
    vec3 normal = normalize(surfaceNormal);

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
    vec3 lit = albedo * (ambient + direct) + vec3(0.038, 0.032, 0.026) * sheen * diffuse;
    float dust = 0.84 * smoothstep(25.0, 225.0, distanceToEye);
    color = vec4(mix(lit, scene.skyColor.rgb, dust), 1.0);
}

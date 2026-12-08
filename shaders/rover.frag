#version 450

layout(set = 0, binding = 0) uniform sampler2D colorMap;

layout(push_constant) uniform RoverScene {
    mat4 clipFromPart;
    vec4 eyePosition;
    vec4 sunDirection;
    vec4 chassisUp;
    vec4 colorAndRoughness;
} scene;

layout(location = 0) in vec3 surfacePosition;
layout(location = 1) in vec3 surfaceNormal;
layout(location = 2) in vec2 textureCoordinate;
layout(location = 0) out vec4 color;

void main() {
    vec3 n = normalize(gl_FrontFacing ? surfaceNormal : -surfaceNormal);
    vec3 sun = scene.sunDirection.xyz;
    float diffuse = max(dot(n, sun), 0.0);
    vec3 toEye = scene.eyePosition.xyz - surfacePosition;
    float distanceToEye = length(toEye);
    vec3 halfVector = normalize(sun + toEye / max(distanceToEye, 0.01));
    float shininess = mix(96.0, 6.0, scene.colorAndRoughness.a);
    float highlight = pow(max(dot(n, halfVector), 0.0), shininess) * diffuse;

    vec3 base = texture(colorMap, textureCoordinate).rgb * scene.colorAndRoughness.rgb;
    float towardSky = 0.5 + 0.5 * dot(n, scene.chassisUp.xyz);
    vec3 ambient = mix(vec3(0.29, 0.23, 0.20), vec3(0.48, 0.45, 0.42), towardSky);
    vec3 direct = vec3(1.05, 0.89, 0.68) * diffuse;
    vec3 lit = base * (ambient + direct) + vec3(0.20, 0.17, 0.14) * highlight;
    color = vec4(lit, 1.0);
}

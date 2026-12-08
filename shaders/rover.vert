#version 450

layout(push_constant) uniform RoverScene {
    mat4 clipFromPart;
    vec4 eyePosition;
    vec4 sunDirection;
    vec4 chassisUp;
    vec4 colorAndRoughness;
} scene;

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 uv;
layout(location = 0) out vec3 surfacePosition;
layout(location = 1) out vec3 surfaceNormal;
layout(location = 2) out vec2 textureCoordinate;

void main() {
    gl_Position = scene.clipFromPart * vec4(position, 1.0);
    surfacePosition = position;
    surfaceNormal = normal;
    textureCoordinate = uv;
}

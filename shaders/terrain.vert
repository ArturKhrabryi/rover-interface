#version 450

layout(push_constant) uniform Scene {
    mat4 viewProjection;
    vec4 eyePosition;
    vec4 sunAndScale;
    vec4 skyColor;
} scene;

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 lighting;
layout(location = 0) out vec3 surfaceNormal;
layout(location = 1) out vec3 worldPosition;
layout(location = 2) out vec2 bakedLight;

void main() {
    gl_Position = scene.viewProjection * vec4(position, 1.0);
    surfaceNormal = normal;
    worldPosition = position;
    bakedLight = lighting;
}

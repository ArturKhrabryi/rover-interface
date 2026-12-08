#version 450

layout(location = 0) in vec2 position;
layout(location = 1) in vec2 texcoord;
layout(location = 2) in vec4 tint;
layout(location = 0) out vec2 uv;
layout(location = 1) out vec4 paint;

void main() {
    gl_Position = vec4(position, 0.0, 1.0);
    uv = texcoord;
    paint = tint;
}

#version 450

layout(set = 0, binding = 0) uniform sampler2D atlas;
layout(location = 0) in vec2 uv;
layout(location = 1) in vec4 paint;
layout(location = 0) out vec4 color;

void main() {
    color = texture(atlas, uv) * paint;
}

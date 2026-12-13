#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

namespace hud {
constexpr std::size_t vertexCapacity = 12'288;
constexpr std::uint32_t atlasWidth = 384;
constexpr std::uint32_t atlasHeight = 256;

struct Vertex {
    glm::vec2 position;
    glm::vec2 uv;
    glm::vec4 tint;
};

struct Rect {
    float left;
    float top;
    float width;
    float height;
};

struct Canvas {
    std::vector<Vertex>& vertices;
    glm::vec2 extent;
    glm::vec2 whiteTile{(atlasWidth - 2.5f) / atlasWidth, (atlasHeight - 2.5f) / atlasHeight};

    void point(glm::vec2 position, glm::vec2 uv, glm::vec4 color);
    void quad(Rect rect, glm::vec2 uvMin, glm::vec2 uvMax, glm::vec4 color);
    void fill(Rect rect, glm::vec4 color);
    void outline(Rect rect);
    void outline(Rect rect, glm::vec4 color);
    void tile(Rect rect, glm::vec4 color);
    void triangle(glm::vec2 tip, glm::vec2 left, glm::vec2 right, glm::vec4 color);
    void label(std::string_view value, float left, float top, float scale, glm::vec4 color);
    void center(std::string_view value, float middle, float top, float scale, glm::vec4 color);
    void overlayLabel(std::string_view value, float left, float top, float scale, glm::vec4 color);
    void rounded(Rect rect, float radius, glm::vec4 color);
};
}

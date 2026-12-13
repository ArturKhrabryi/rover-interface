#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string_view>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

namespace hud { struct Canvas; }

class LauncherFont {
public:
    enum class Size { label, value, button, title };

    LauncherFont(const std::filesystem::path& path, glm::vec2 pixelsPerUnit);

    glm::vec2 scale() const { return scale_; }
    int columns(Size size, float width) const;
    void draw(hud::Canvas& canvas, std::string_view text, Size size, float x, float centerY,
              glm::vec4 color, bool centered = false) const;

    glm::uvec2 extent() const { return extent_; }
    const std::vector<std::uint8_t>& pixels() const { return pixels_; }

private:
    struct Glyph {
        glm::ivec2 origin;
        glm::ivec2 size;
        glm::ivec2 bearing;
    };
    struct Strike {
        std::array<Glyph, 95> glyphs; // Printable ASCII, starting with space.
        int advance;
        int capHeight;
    };

    glm::vec2 scale_;
    glm::uvec2 extent_{};
    std::array<Strike, 4> strikes_{};
    std::vector<std::uint8_t> pixels_;
};

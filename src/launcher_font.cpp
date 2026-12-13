#include "launcher_font.hpp"
#include "canvas.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <ft2build.h>
#include FT_FREETYPE_H

namespace {
void check(FT_Error error, const char* operation) {
    if (error) throw std::runtime_error(std::string("FreeType could not ") + operation + " (" + std::to_string(error) + ")");
}
}

LauncherFont::LauncherFont(const std::filesystem::path& path, glm::vec2 pixelsPerUnit) : scale_(pixelsPerUnit) {
    // Read through filesystem::path so Unicode install paths work on Windows too.
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const auto length = file.tellg();
    if (length <= 0 || length > std::numeric_limits<FT_Long>::max())
        throw std::runtime_error("Missing or invalid JetBrainsMono-Regular.ttf");
    std::vector<FT_Byte> bytes(static_cast<std::size_t>(length));
    if (!file.seekg(0).read(reinterpret_cast<char*>(bytes.data()), length))
        throw std::runtime_error("Could not read JetBrainsMono-Regular.ttf");

    FT_Library library = nullptr;
    check(FT_Init_FreeType(&library), "initialize");
    const std::unique_ptr<FT_LibraryRec_, decltype(&FT_Done_FreeType)> owner(library, FT_Done_FreeType);
    FT_Face face = nullptr;
    check(FT_New_Memory_Face(library, bytes.data(), static_cast<FT_Long>(bytes.size()), 0, &face), "load JetBrains Mono");
    const std::unique_ptr<FT_FaceRec_, decltype(&FT_Done_Face)> font(face, FT_Done_Face);

    constexpr std::array sizes{15, 16, 18, 26};
    const auto scale = std::min(scale_.x, scale_.y);
    extent_.x = std::max(256u, static_cast<unsigned>(std::ceil(512 * scale)));
    int x = 2, y = 0, rowHeight = 1;
    for (std::size_t i = 0; i < sizes.size(); ++i) {
        auto& strike = strikes_[i];
        const auto height = std::max(1L, std::lround(sizes[i] * scale));
        check(FT_Set_Pixel_Sizes(face, 0, height), "set font size");
        for (unsigned c = ' '; c <= '~'; ++c) {
            check(FT_Load_Char(face, c, FT_LOAD_RENDER | FT_LOAD_TARGET_NORMAL), "render glyph");
            const auto& slot = *face->glyph;
            const auto& bitmap = slot.bitmap;
            if (bitmap.pixel_mode != FT_PIXEL_MODE_GRAY || bitmap.width >= extent_.x)
                throw std::runtime_error("Unexpected JetBrains Mono glyph format");
            if (c == 'H') {
                strike.advance = static_cast<int>(slot.advance.x / 64);
                strike.capHeight = slot.bitmap_top;
                if (strike.advance <= 0) throw std::runtime_error("Invalid JetBrains Mono character width");
            }
            if (x + bitmap.width >= extent_.x) {
                x = 0;
                y += rowHeight + 1;
                rowHeight = 0;
            }
            rowHeight = std::max(rowHeight, static_cast<int>(bitmap.rows));
            strike.glyphs[c - ' '] = {{x, y}, {bitmap.width, bitmap.rows}, {slot.bitmap_left, slot.bitmap_top}};
            const auto required = static_cast<std::size_t>(y + rowHeight) * extent_.x * 4;
            if (pixels_.size() < required) pixels_.resize(required, 255);
            for (unsigned row = 0; row < bitmap.rows; ++row) {
                const auto* source = bitmap.buffer + static_cast<std::ptrdiff_t>(row) * bitmap.pitch;
                const auto offset = (static_cast<std::size_t>(y + row) * extent_.x + x) * 4;
                for (unsigned col = 0; col < bitmap.width; ++col)
                    pixels_[offset + col * 4 + 3] = source[col];
            }
            x += static_cast<int>(bitmap.width) + 1;
        }
    }
    extent_.y = y + rowHeight;
}

int LauncherFont::columns(Size size, float width) const {
    return static_cast<int>(width * scale_.x / strikes_[static_cast<std::size_t>(size)].advance);
}

void LauncherFont::draw(hud::Canvas& canvas, std::string_view text, Size size, float x, float centerY,
                        glm::vec4 color, bool centered) const {
    const auto& strike = strikes_[static_cast<std::size_t>(size)];
    const float offset = centered ? text.size() * strike.advance * 0.5f : 0.0f;
    float pen = std::round(x * scale_.x - offset);
    const float baseline = std::round(centerY * scale_.y + strike.capHeight * 0.5f);
    const glm::vec2 atlas(extent_);
    for (const unsigned char c : text) {
        const auto& glyph = strike.glyphs[(c >= ' ' && c <= '~' ? c : '?') - ' '];
        if (glyph.size.x && glyph.size.y) {
            // Each texel maps to exactly one physical pixel, even at fractional DPI.
            canvas.quad({(pen + glyph.bearing.x) / scale_.x, (baseline - glyph.bearing.y) / scale_.y,
                         glyph.size.x / scale_.x, glyph.size.y / scale_.y},
                        glm::vec2(glyph.origin) / atlas, glm::vec2(glyph.origin + glyph.size) / atlas, color);
        }
        pen += strike.advance;
    }
}

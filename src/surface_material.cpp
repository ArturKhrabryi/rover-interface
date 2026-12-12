#include "surface_material.hpp"
#include "settings.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <fstream>
#include <stdexcept>
#include <string>

std::vector<std::uint8_t> surfaceMaterial::loadTexture() {
    std::ifstream file(executableDirectory() / "mars-regolith.ppm", std::ios::binary);
    if (!file) {
        throw std::runtime_error("Could not open mars-regolith.ppm beside the executable");
    }

    const auto width = std::to_string(tileWidth);
    const auto height = std::to_string(tileHeight);
    const auto expectedHeader = "P6\n" + width + " " + height + "\n255\n";
    std::string header(expectedHeader.size(), '\0');
    if (!file.read(header.data(), static_cast<std::streamsize>(header.size())) || header != expectedHeader) {
        throw std::runtime_error("Expected a " + width + "x" + height + " 8-bit binary RGB PPM in mars-regolith.ppm");
    }

    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(tileWidth) * tileHeight * 4, 255);
    std::array<std::uint8_t, tileWidth * 3> row{};
    for (std::size_t y = 0; y < tileHeight; ++y) {
        if (!file.read(reinterpret_cast<char*>(row.data()), static_cast<std::streamsize>(row.size()))) {
            throw std::runtime_error("Incomplete pixel data in mars-regolith.ppm");
        }
        for (std::size_t x = 0; x < tileWidth; ++x) {
            std::copy_n(row.data() + x * 3, 3, pixels.data() + (y * tileWidth + x) * 4);
        }
    }
    if (file.peek() != std::char_traits<char>::eof()) {
        throw std::runtime_error("Unexpected extra data in mars-regolith.ppm");
    }
    return pixels;
}

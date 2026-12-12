#pragma once

#include <cstdint>
#include <vector>

namespace surfaceMaterial {
constexpr std::uint32_t tileWidth = 1920;
constexpr std::uint32_t tileHeight = 1080;
constexpr float tileMeters = 5.0f;

std::vector<std::uint8_t> loadTexture();
}

#pragma once

#include <bit>
#include <cstdint>
#include <vector>

namespace surfaceMaterial {
constexpr std::uint32_t tileSize = 512;
constexpr std::uint32_t mipLevels = std::bit_width(tileSize);
constexpr float tileMeters = 5.0f;

std::vector<std::uint8_t> buildTexture();
}

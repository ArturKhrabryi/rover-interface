#pragma once

#include <cstdint>
#include <span>

namespace shaders {
extern const std::span<const std::uint32_t> terrainVertex;
extern const std::span<const std::uint32_t> terrainFragment;
extern const std::span<const std::uint32_t> roverVertex;
extern const std::span<const std::uint32_t> roverFragment;
extern const std::span<const std::uint32_t> hudVertex;
extern const std::span<const std::uint32_t> hudFragment;
}

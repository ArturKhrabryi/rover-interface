#include "shaders.hpp"

#include <stdint.h> // glslang emits unqualified uint32_t.

#include "hud_vert.hpp"
#include "hud_frag.hpp"
#include "rover_vert.hpp"
#include "rover_frag.hpp"
#include "terrain_vert.hpp"
#include "terrain_frag.hpp"

namespace shaders {
const std::span<const std::uint32_t> terrainVertex{terrain_vert_spirv};
const std::span<const std::uint32_t> terrainFragment{terrain_frag_spirv};
const std::span<const std::uint32_t> roverVertex{rover_vert_spirv};
const std::span<const std::uint32_t> roverFragment{rover_frag_spirv};
const std::span<const std::uint32_t> hudVertex{hud_vert_spirv};
const std::span<const std::uint32_t> hudFragment{hud_frag_spirv};
}

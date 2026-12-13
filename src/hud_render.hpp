#pragma once

#include "canvas.hpp"

#include <cstdint>
#include <vector>

#include <glm/vec2.hpp>

class Terrain;
struct RoverTelemetry;

namespace hud {
struct Controls;

std::vector<std::uint8_t> buildAtlas();
std::vector<std::uint8_t> buildAtlas(const Terrain& terrain);
void build(std::vector<Vertex>& vertices, glm::vec2 framebuffer, const RoverTelemetry& telemetry, const Controls& controls);
}

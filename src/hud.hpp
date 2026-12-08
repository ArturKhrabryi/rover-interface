#pragma once

#include "console.hpp"
#include "rover.hpp"

#include <cstdint>
#include <optional>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

class Terrain;

namespace hud {
constexpr std::uint32_t atlasWidth = 384;
constexpr std::uint32_t atlasHeight = 256;

struct Vertex {
    glm::vec2 position;
    glm::vec2 uv;
    glm::vec4 tint;
};

enum class ControlHit { none, blocked, manual, terminal, point, stop };

struct Controls {
    DriveMode mode;
    std::optional<ConsoleView> console;
    bool missedTerrain;
    std::optional<glm::vec2> hoveredMapPoint = std::nullopt;
};

std::vector<std::uint8_t> buildAtlas(const Terrain& terrain);
ControlHit hitTest(glm::vec2 framebuffer, glm::vec2 cursor, DriveMode mode, bool consoleOpen);
std::optional<glm::vec2> mapPoint(glm::vec2 framebuffer, glm::vec2 cursor);
void build(std::vector<Vertex>& vertices, glm::vec2 framebuffer, const RoverTelemetry& telemetry, float framesPerSecond,
           const Controls& controls);
}

#pragma once

#include "console_view.hpp"
#include "hud_render.hpp"
#include "rover_types.hpp"

#include <optional>
#include <span>

#include <glm/vec2.hpp>

namespace hud {
enum class ControlHit { none, blocked, manual, terminal, point, stop, cancel, confirm };

struct PointSelection {
    glm::vec2 point;
    bool append;
    glm::vec2 clickUV; // Click position relative to the framebuffer, measured from the top left.
};

struct Readings {
    float speed;
    float acceleration;
    float relativeAltitude;
};

class TelemetryAverage {
public:
    explicit TelemetryAverage(const RoverTelemetry& initial);
    Readings update(const RoverTelemetry& sample, double seconds);

private:
    Readings displayed_;
    glm::dvec2 previous_; // Speed and relative altitude at the last sample.
    glm::dvec2 integral_{0.0};
    double startSpeed_;
    double elapsed_ = 0.0;
};

struct Controls {
    DriveMode mode;
    std::optional<ConsoleView> console;
    bool missedTerrain;
    std::span<const glm::vec2> route{};
    std::optional<glm::vec2> hoveredMapPoint = std::nullopt;
    std::optional<PointSelection> selection = std::nullopt;
    ControlHit hoveredButton = ControlHit::none;
    std::optional<Readings> readings = std::nullopt;
};

ControlHit hitTest(glm::vec2 framebuffer, glm::vec2 cursor, DriveMode mode, bool consoleOpen,
                   const std::optional<PointSelection>& selection = std::nullopt);
std::optional<glm::vec2> mapPoint(glm::vec2 framebuffer, glm::vec2 cursor);
}

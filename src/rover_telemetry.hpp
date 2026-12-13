#pragma once

#include "rover_types.hpp"

#include <cstddef>
#include <optional>

#include <glm/vec2.hpp>

struct RoverArmStatus {
    RoverArmState state;
    float progress;
    JointAngles angles{};
    bool adjusting = false;
    ArmObstacle obstacle = ArmObstacle::none;
};

struct RoverTelemetry {
    glm::vec2 position;
    float yaw;
    float cameraYaw;
    RoverCamera camera;
    float speed;
    float acceleration;
    float relativeAltitude;
    RoverMotion motion;
    std::optional<glm::vec2> destination;
    bool driveLocked = false;
    EmergencyState emergency = EmergencyState::off;
    bool stopSwitchActive = false;
    ArmObstacle armObstacle = ArmObstacle::none;
    ManualArm manualArm = ManualArm::off;
    RoverArmStatus arm{};
    bool armModifier = false;
    bool armSwitchNeedsOff = false;
    unsigned jointLimits = 0;
    float cameraPitch = 0.0f;
    glm::vec2 mastAngles{0.0f};
    float zoom = 1.0f;
    bool tracking = false;
    bool paused = false;
    bool routeFailed = false;
    std::size_t routeIndex = 0;
    std::size_t routeSize = 0;
};

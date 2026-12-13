#pragma once

#include "rover_rig.hpp"
#include "rover_telemetry.hpp"

#include <array>

#include <glm/mat4x4.hpp>

struct RoverFrame {
    glm::mat4 view;
    glm::mat4 projection;
    glm::mat4 chassis;
    std::array<glm::mat4, roverWheelCount> wheelTransforms;
    std::array<glm::mat4, roverSuspensionPartCount> suspensionTransforms;
    std::array<glm::mat4, roverArmJointCount> armTransforms;
    MastTransforms mastTransforms;
    RoverTelemetry telemetry;
};

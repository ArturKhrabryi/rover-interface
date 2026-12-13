#pragma once

#include "rover_types.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

struct RoverChassis {
    glm::vec3 cameraMount;
    // Axles ordered front to rear, with half the track width and local Z. Wheel contacts lie at local Y = 0.
    std::array<glm::vec2, 3> axles;
};

struct RoverMastRig {
    glm::vec3 yawPivot;
    glm::vec3 pitchPivot;
};

inline constexpr std::size_t roverMastPartCount = 2;
using MastTransforms = std::array<glm::mat4, roverMastPartCount>;

struct RoverCameraRig {
    // Measured positions and bounding sphere for resources exported before camera metadata.
    glm::vec3 frontMount{0.077f, 0.724f, -1.137f};
    glm::vec3 rearMount{-0.472f, 0.779f, 1.294f};
    glm::vec3 modelCenter{0.0f, 1.116f, 0.182f};
    float modelRadius = 2.344f;
    std::optional<RoverMastRig> mast = std::nullopt;
};

struct RoverWheel {
    glm::vec3 center;
    float radius;
};

inline constexpr std::size_t roverWheelCount = 6;
using RoverWheels = std::array<RoverWheel, roverWheelCount>;

inline constexpr std::size_t roverSideCount = 2;
inline constexpr std::size_t roverSteeringKnuckleCount = 4;
inline constexpr std::size_t roverSuspensionPartCount = 2 * roverSideCount + roverSteeringKnuckleCount;

struct RoverSuspensionRig {
    std::array<glm::vec3, roverSideCount> rockerPivots;
    std::array<glm::vec3, roverSideCount> bogiePivots;
    std::array<glm::vec3, roverSteeringKnuckleCount> steeringPivots;
};

using RoverArmPose = std::array<glm::quat, roverArmJointCount>;

struct RoverArmCamera {
    glm::vec3 eye;
    glm::vec3 forward;
    glm::vec3 up;
};

struct RoverArmRig {
    // The joints form a chain in order from the base to the turret.
    std::array<glm::vec3, roverArmJointCount> pivots;
    float duration;
    std::vector<RoverArmPose> poses;
    std::optional<RoverArmCamera> watson = std::nullopt;
    std::array<std::vector<glm::vec3>, roverArmJointCount> contactPoints{};
};

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

#include <glm/vec2.hpp>

enum class DriveMode { manual, terminal, point };
enum class RoverCamera { mast, front, rear, debug, watson };
enum class EmergencyState { off, active, releasing };
enum class RoverMotion { idle, braking, turning, moving };
enum class OrderKind { stop, move, turn, heading, point, tilt };
enum class ArmOrder { deploy, stow, stop, status, home, joint };
enum class RoverOrderResult {
    accepted, armNotStowed, armUnavailable, roverMoving, deployFirst, invalidJoint, noTarget, mastOnly, emptyRoute,
    watsonFixed, hazcamFixed, cameraLimited, emergencyLocked, radioZoomActive, manualArmLocked
};
enum class CameraOrder { pan, tilt, reset, stop, heading, target, track, zoom };
enum class RoverArmState { unavailable, stowed, deploying, deployed, stowing, stopped };
enum class ManualArm { off, braking, deploying, centering, active, stowing, held };
enum class ArmObstacle { none, body, terrain };

inline constexpr std::array<std::string_view, 5> roverCameraNames{"mast", "front", "rear", "debug", "watson"};
inline constexpr float cameraMinZoom = 0.5f;
inline constexpr float cameraMaxZoom = 16.0f;

constexpr bool canRotateCamera(RoverCamera camera) {
    return camera == RoverCamera::mast || camera == RoverCamera::debug;
}

constexpr std::string_view cameraName(RoverCamera camera) {
    return roverCameraNames[static_cast<std::size_t>(camera)];
}

struct RoverOrder {
    OrderKind kind = OrderKind::stop;
    float amount = 0.0f;
    glm::vec2 point{0.0f};
};

struct ArmJointLimit {
    std::string_view name;
    float minimum;
    float maximum;
};

// Approximate operating ranges from M2020 RA encoder CKs, sols 0–1979.
// In the model's positive hinge directions, relative to deployed home:
// -J1, J2, J3 + 90, 90 - J4, and one turn of J5 centered on home.
// These are observed ranges, not certified mechanical stops.
inline constexpr std::array armJointLimits{
    ArmJointLimit{"Shoulder azimuth", -90, 177},
    ArmJointLimit{"Shoulder elevation", -178, 0},
    ArmJointLimit{"Elbow", -72, 250},
    ArmJointLimit{"Wrist", -117, 98},
    ArmJointLimit{"Turret", -180, 180},
};
inline constexpr std::size_t roverArmJointCount = armJointLimits.size();
using JointAngles = std::array<float, roverArmJointCount>;

struct RadioSticks {
    float forward = 0.0f;
    float turn = 0.0f;
    float lookUp = 0.0f;
    float lookRight = 0.0f;
    bool armControls = false;
    std::optional<bool> armSwitch;
    bool armModifier = false;
    bool focused = true;
};

#pragma once

#include "settings.hpp"

#include <array>
#include <optional>
#include <string_view>

#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

class Terrain;

enum class DriveMode { manual, terminal, point };
enum class RoverCamera { mast, front, rear, debug };
enum class RoverMotion { idle, braking, turning, moving };
enum class OrderKind { stop, move, turn, point, tilt };

inline constexpr std::array<std::string_view, 4> roverCameraNames{"mast", "front", "rear", "debug"};

constexpr std::string_view cameraName(RoverCamera camera) {
    return roverCameraNames[static_cast<std::size_t>(camera)];
}

struct RoverOrder {
    OrderKind kind = OrderKind::stop;
    float amount = 0.0f;
    glm::vec2 point{0.0f};
};

struct RadioSticks {
    float forward = 0.0f;
    float turn = 0.0f;
    float lookUp = 0.0f;
    float lookRight = 0.0f;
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
};

struct RoverChassis {
    glm::vec3 cameraMount;
    // Axles ordered front to rear, with half the track width and local Z.
    std::array<glm::vec2, 3> axles;
};

struct RoverCameraRig {
    // Measured positions and bounding sphere for resources exported before camera metadata.
    glm::vec3 frontMount{0.077f, 0.724f, -1.137f};
    glm::vec3 rearMount{-0.472f, 0.779f, 1.294f};
    glm::vec3 modelCenter{0.0f, 1.116f, 0.182f};
    float modelRadius = 2.344f;
};

struct RoverWheel {
    glm::vec3 center;
    float radius;
};

inline constexpr std::size_t roverWheelCount = 6;
using RoverWheels = std::array<RoverWheel, roverWheelCount>;

struct RoverFrame {
    glm::mat4 view;
    glm::mat4 chassis;
    std::array<glm::mat4, roverWheelCount> wheelTransforms;
    RoverTelemetry telemetry;
};

glm::mat4 roverProjection(glm::vec2 extent);
std::optional<glm::vec2> pickTerrain(const Terrain& terrain, const glm::mat4& view, glm::vec2 extent, glm::vec2 cursor);

class Rover {
public:
    Rover(const Terrain& terrain, RoverChassis chassis, std::optional<RoverWheels> wheels = std::nullopt,
          RoverCameraRig cameras = {});

    void start(RoverOrder order, RoverCamera camera = RoverCamera::mast);
    void look(RoverCamera camera, glm::vec2 mouseDelta);
    glm::mat4 view(RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f) const;
    RoverFrame update(DriveMode mode, RadioSticks radio, float seconds,
                      RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f);

private:
    struct GroundLoad {
        float grade;
        float resistance;
    };

    struct CameraLook {
        glm::vec2 angles;
        glm::vec2 target = angles;
        glm::vec2 rate{0.0f};
    };

    glm::mat4 chassisTransform() const;
    glm::mat4 cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const;
    glm::mat4 debugView(const glm::mat4& chassis, glm::vec2 angles, float aspect) const;
    void updateWheelSpin(glm::vec2 previousPosition, float previousYaw);
    std::array<glm::mat4, roverWheelCount> wheelTransforms(const glm::mat4& chassis) const;
    void updateManual(RadioSticks radio, float seconds);
    void updateAutomatic(float seconds, bool mastActive);
    void updateLook(RoverCamera camera, RadioSticks radio, float previousYaw, float seconds);
    GroundLoad groundLoad() const;
    float accelerate(GroundLoad load, float throttle, float brake, float seconds);
    float steer(float targetRate, float seconds);
    void advance(float travel, float heading, float seconds);
    void begin(RoverOrder order);
    void beginDrive(float distance);

    const Terrain& terrain_;
    const RoverChassis chassis_;
    const std::optional<RoverWheels> wheels_;
    const RoverCameraRig cameras_;
    std::array<float, roverWheelCount> wheelSpin_{};
    std::array<CameraLook, roverCameraNames.size()> cameraLooks_;
    glm::vec2 position_;
    float spawnHeight_;
    float yaw_ = 0.0f;
    bool alignViewWithRoute_ = false;
    float speed_ = 0.0f;
    float turnRate_ = 0.0f;
    RoverMotion motion_ = RoverMotion::idle;
    std::optional<RoverOrder> pending_;
    std::optional<glm::vec2> destination_;
    float remainingTurn_ = 0.0f;
    float remainingDistance_ = 0.0f;
    float driveSign_ = 1.0f;
};

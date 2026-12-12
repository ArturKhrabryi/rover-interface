#pragma once

#include "settings.hpp"

#include <array>
#include <optional>
#include <string_view>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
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
    // Axles ordered front to rear, with half the track width and local Z. Wheel contacts lie at local Y = 0.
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

inline constexpr std::size_t roverSideCount = 2;
inline constexpr std::size_t roverSteeringKnuckleCount = 4;
inline constexpr std::size_t roverSuspensionPartCount = 2 * roverSideCount + roverSteeringKnuckleCount;

struct RoverSuspensionRig {
    std::array<glm::vec3, roverSideCount> rockerPivots;
    std::array<glm::vec3, roverSideCount> bogiePivots;
    std::array<glm::vec3, roverSteeringKnuckleCount> steeringPivots;
};

struct RoverFrame {
    glm::mat4 view;
    glm::mat4 projection;
    glm::mat4 chassis;
    std::array<glm::mat4, roverWheelCount> wheelTransforms;
    std::array<glm::mat4, roverSuspensionPartCount> suspensionTransforms;
    RoverTelemetry telemetry;
};

std::optional<glm::vec2> pickTerrain(const Terrain& terrain, const glm::mat4& viewProjection,
                                    glm::vec2 extent, glm::vec2 cursor);

class Rover {
public:
    Rover(const Terrain& terrain, const RoverSettings& settings, RoverChassis chassis,
          std::optional<RoverWheels> wheels = std::nullopt,
          RoverCameraRig cameras = {}, std::optional<RoverSuspensionRig> suspension = std::nullopt);

    void start(RoverOrder order, RoverCamera camera = RoverCamera::mast);
    void look(RoverCamera camera, glm::vec2 mouseDelta);
    glm::mat4 projection(float aspect) const;
    glm::mat4 view(RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f) const;
    RoverFrame update(DriveMode mode, RadioSticks radio, float seconds,
                      RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f);

private:
    struct DriveInput {
        float speed = 0.0f;
        float curvature = 0.0f;
        std::optional<float> pivotRate = std::nullopt;
        float power = 1.0f;
    };

    struct WheelState {
        float steering = 0.0f;
        float rimSpeed = 0.0f;
        float spin = 0.0f;
    };

    struct WheelDrive {
        glm::vec2 tangent;
        float steering;
    };

    struct PointLeg {
        glm::vec2 origin{0.0f};
        float heading = 0.0f;
        float length = 0.0f;
        float curvature = 0.0f;
        bool brakeForTurn = false;

        float headingAt(float distance) const { return heading + curvature * distance; }
        float distanceToHeading(float target) const;
        glm::vec2 positionAt(float distance) const;
        float project(glm::vec2 position, float previousDistance) const;
        float furthestAlong(glm::vec2 start, float direction) const;
        bool fitsMap(float limit) const;
    };

    enum class PointManeuver { straight, leftArc, rightArc, pivot, count };

    struct PointRoute {
        struct SpeedSample {
            float distance;
            float speed;
            float acceleration;
            float deceleration;
        };

        std::array<PointLeg, 3> legs{};
        std::size_t legCount = 0;
        std::vector<SpeedSample> speeds;
        float seconds = 0.0f;
        PointManeuver maneuver = PointManeuver::straight;
    };

    struct PointBraking {
        float distance = 0.0f;
        float seconds = 0.0f;
    };

    enum class PointAction { plan, drive, pivot, brakeForPlan };

    struct WheelContact {
        glm::vec3 normal;
        glm::vec3 arm;
        float travel;
    };

    struct RunningGearPose {
        std::array<glm::mat4, roverWheelCount> hubs;
        std::array<glm::mat4, roverSuspensionPartCount> links;
    };

    struct CameraLook {
        glm::vec2 angles;
        glm::vec2 target = angles;
        glm::vec2 rate{0.0f};
    };

    void initializePhysics();
    float mapLimit() const;
    void updatePhysics(DriveInput input, float seconds);
    WheelDrive wheelDrive(std::size_t index, float curvature, bool pivot) const;
    WheelContact wheelContact(std::size_t index, const glm::mat3& orientation, const glm::mat4& hub) const;
    RunningGearPose runningGearPose(const glm::mat3& orientation) const;
    glm::vec2 groundPosition() const;
    float groundSpeed() const;
    float yaw() const;
    float yawRate() const;
    glm::mat4 chassisTransform() const;
    glm::mat4 cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const;
    glm::mat4 debugView(const glm::mat4& chassis, glm::vec2 angles, float aspect) const;
    void setRunningGearTransforms(RoverFrame& frame) const;
    DriveInput manualInput(RadioSticks radio) const;
    DriveInput automaticInput(float seconds);
    DriveInput pointInput(float seconds, bool stopped, float turnSpeed);
    std::optional<PointRoute> planPointRoute() const;
    std::optional<PointRoute> planPointPivot() const;
    bool profilePointRoute(PointRoute& route, float speed) const;
    std::optional<PointBraking> estimatePointBraking(const PointLeg& approach, float speed, std::optional<float> curvature) const;
    bool advancePointRoute(float seconds);
    DriveInput followPointRoute() const;
    void usePointRoute(PointRoute route);
    float wheelSpeedLimit(float curvature, bool pivot = false) const;
    float steeringTime(float curvature, bool pivot = false) const;
    float pointDeceleration() const;
    float pointMaxCurvature() const;
    float terrainSpeedLimit(float slopeSquared) const;
    PointRoute::SpeedSample pointSpeedSample(const PointLeg& leg, float along, float routeDistance, float wheelLimit) const;
    float pointPivotTolerance(float distance) const;
    void finishDrive();
    void updateLook(RoverCamera camera, RadioSticks radio, float previousYaw, float seconds);
    void begin(RoverOrder order);
    void beginDrive(float distance);

    const Terrain& terrain_;
    const RoverSettings settings_;
    const RoverChassis chassis_;
    const RoverWheels wheels_;
    const RoverCameraRig cameras_;
    const std::optional<RoverSuspensionRig> suspension_;
    std::array<WheelState, roverWheelCount> wheelStates_{};
    std::array<CameraLook, roverCameraNames.size()> cameraLooks_;
    glm::vec3 centerOfMass_;
    glm::vec3 position_{0.0f};
    glm::vec3 velocity_{0.0f};
    glm::vec3 angularMomentum_{0.0f};
    glm::quat orientation_{1.0f, 0.0f, 0.0f, 0.0f};
    float spawnHeight_ = 0.0f;
    bool alignViewWithRoute_ = false;
    RoverMotion motion_ = RoverMotion::idle;
    std::optional<RoverOrder> pending_;
    std::optional<glm::vec2> destination_;
    std::optional<glm::vec2> moveAxis_;
    float remainingTurn_ = 0.0f;
    PointRoute pointRoute_;
    PointAction pointAction_ = PointAction::plan;
    std::size_t pointLeg_ = 0;
    float pointLegStart_ = 0.0f;
    float pointProgress_ = 0.0f;
    float pointProgressCheckpoint_ = 0.0f;
    float pointStallSeconds_ = 0.0f;
    float pointSecondsLeft_ = 0.0f;
    int pointReplans_ = 0;
    glm::vec2 pointFailurePosition_{0.0f};
    std::array<bool, static_cast<std::size_t>(PointManeuver::count)> pointFailures_{};
};

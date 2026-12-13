#pragma once

#include "rover_frame.hpp"
#include "rover_rig.hpp"
#include "rover_settings.hpp"
#include "rover_telemetry.hpp"
#include "rover_types.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

class Terrain;

std::optional<glm::vec2> pickTerrain(const Terrain& terrain, const glm::mat4& viewProjection,
                                    glm::vec2 extent, glm::vec2 cursor);

class Rover {
public:
    Rover(const Terrain& terrain, const RoverSettings& settings, RoverChassis chassis,
          std::optional<RoverWheels> wheels = std::nullopt,
          RoverCameraRig cameras = {}, std::optional<RoverSuspensionRig> suspension = std::nullopt,
          std::optional<RoverArmRig> arm = std::nullopt);

    RoverOrderResult start(RoverOrder order, RoverCamera camera = RoverCamera::mast);
    RoverOrderResult commandArm(ArmOrder order, std::size_t joint = 0, float degrees = 0.0f);
    RoverOrderResult commandCamera(RoverCamera camera, CameraOrder order, float amount = 0.0f);
    RoverTelemetry telemetry(RoverCamera camera, float aspect = 16.0f / 9.0f) const;
    void selectPoint(glm::vec2 point, bool append, RoverCamera camera);
    RoverOrderResult appendPoint(glm::vec2 point);
    void clearRoute();
    RoverOrderResult startRoute(RoverCamera camera);
    std::span<const glm::vec2> route() const { return route_; }
    void emergencyStop();
    bool resetEmergencyStop();
    void updateStopSwitch(std::optional<bool> active);
    bool emergencyLocked() const { return emergency_ != EmergencyState::off; }
    bool pause(bool paused);
    float speedLimit() const { return speedLimit_; }
    float maxSpeed() const { return settings_.drive.targetSpeedLimit; }
    bool setSpeedLimit(float speed);
    RoverArmStatus armStatus() const;
    bool driveLocked() const;
    bool manualArmActive() const { return manualArm_ != ManualArm::off; }
    bool usingWatson() const { return manualArmActive() && manualArm_ != ManualArm::braking; }
    bool hasWatson() const { return arm_ && arm_->watson; }
    void look(RoverCamera camera, glm::vec2 mouseDelta);
    void zoomByScroll(RoverCamera camera, double delta);
    void setRadioZoom(std::optional<float> axis);
    glm::mat4 projection(float aspect, RoverCamera camera = RoverCamera::mast) const;
    glm::mat4 view(RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f) const;
    RoverFrame update(DriveMode mode, RadioSticks radio, float seconds,
                      RoverCamera camera = RoverCamera::mast, float aspect = 16.0f / 9.0f);

private:
    enum class ManualDrive { normal, pivot, waitForNeutral };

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
            float finishDeceleration;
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

    enum class PointAction { plan, drive, pivot, brakeForPlan, brakeForCorrection, reverseCorrection };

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
        float zoom = 1.0f;
        float zoomTarget = 1.0f;
        float zoomRate = 0.0f; // Doublings per second.
        float zoomRemaining = 0.0f;

        void setZoom(float value);
        void updateZoom(float seconds);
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
    RoverTelemetry readTelemetry(RoverCamera camera, const glm::mat4& activeView, float height) const;
    glm::mat4 cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const;
    MastTransforms mastTransforms(const glm::mat4& chassis, glm::vec2 angles) const;
    glm::mat4 mastView(const glm::mat4& head) const;
    glm::mat4 debugView(const glm::mat4& chassis, glm::vec2 angles, float aspect) const;
    void setRunningGearTransforms(RoverFrame& frame) const;
    glm::mat4 watsonView(const glm::mat4& turret) const;
    std::array<glm::mat4, roverArmJointCount> armTransforms(const glm::mat4& chassis) const;
    bool atRest() const;
    bool canMoveArm() const;
    void sampleArmMode(DriveMode mode, const RadioSticks& radio, float seconds);
    void suspendManualArm();
    void updateArm(float seconds, const RadioSticks& radio);
    ArmObstacle armObstacle() const;
    void sampleManualDrive(const RadioSticks& radio);
    DriveInput manualInput(RadioSticks radio) const;
    DriveInput automaticInput(float seconds);
    DriveInput pointInput(float seconds, bool stopped, float turnSpeed);
    DriveInput correctPointOvershoot(float seconds);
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
    void finishDrive(bool failed = false);
    void resetPointPlan();
    void aimAtDestination();
    void holdArm();
    void updateLook(RoverCamera camera, RadioSticks radio, float seconds);
    void begin(RoverOrder order);
    void beginDrive(float distance);

    const Terrain& terrain_;
    const RoverSettings settings_;
    double pendingPhysicsSteps_ = 0.0;
    float lastAcceleration_ = 0.0f;
    const RoverChassis chassis_;
    const RoverWheels wheels_;
    const RoverCameraRig cameras_;
    const std::optional<RoverSuspensionRig> suspension_;
    const std::optional<RoverArmRig> arm_;
    JointAngles jointAngles_{};
    JointAngles jointTargets_{};
    float armTime_ = 0.0f;
    float armTargetTime_ = 0.0f;
    ArmObstacle armObstacle_ = ArmObstacle::none;
    ManualArm manualArm_ = ManualArm::off;
    std::optional<bool> armSwitchCandidate_;
    std::optional<bool> armSwitchStable_;
    float armSwitchSeconds_ = 0.0f;
    bool armModifier_ = false;
    unsigned jointLimits_ = 0;
    std::array<WheelState, roverWheelCount> wheelStates_{};
    std::array<CameraLook, roverCameraNames.size()> cameraLooks_;
    std::optional<float> radioZoomAxis_;
    glm::vec3 centerOfMass_;
    glm::vec3 position_{0.0f};
    glm::vec3 velocity_{0.0f};
    glm::vec3 angularMomentum_{0.0f};
    glm::quat orientation_{1.0f, 0.0f, 0.0f, 0.0f};
    float spawnHeight_ = 0.0f;
    float speedLimit_ = settings_.drive.targetSpeedLimit;
    std::vector<glm::vec2> route_;
    std::size_t routeIndex_ = 0;
    bool routeFailed_ = false;
    EmergencyState emergency_ = EmergencyState::off;
    bool stopSwitchActive_ = false;
    bool paused_ = false;
    bool trackTarget_ = false;
    std::optional<glm::vec3> mastAim_;
    bool alignViewWithRoute_ = false;
    RoverMotion motion_ = RoverMotion::idle;
    ManualDrive manualDrive_ = ManualDrive::normal;
    std::optional<RoverOrder> pending_;
    std::optional<glm::vec2> destination_;
    std::optional<glm::vec2> moveAxis_;
    float remainingTurn_ = 0.0f;
    PointRoute pointRoute_;
    PointAction pointAction_ = PointAction::plan;
    bool pointCorrectionUsed_ = false;
    float correctionDistance_ = 0.0f;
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

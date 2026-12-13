#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <glm/common.hpp>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace {
constexpr float fullCircle = 2.0f * std::numbers::pi_v<float>;
constexpr float quarterTurn = fullCircle * 0.25f;
constexpr float brakingTurnShare = 0.45f;
constexpr float finishBrakeShare = 0.6f;
constexpr float maxCorrectionDistance = 1.0f;
constexpr float maxCorrectionSpeed = 0.3f;
constexpr glm::vec3 worldUp{0.0f, 1.0f, 0.0f};

glm::vec2 forwardAt(float yaw) { return {std::sin(yaw), -std::cos(yaw)}; }
glm::vec2 rightOf(glm::vec2 forward) { return {-forward.y, forward.x}; }
float bearingTo(glm::vec2 delta) { return std::atan2(delta.x, -delta.y); }

RoverWheels wheelsFromAxles(const RoverChassis& chassis) {
    constexpr float radius = 0.263f;
    RoverWheels wheels;
    for (std::size_t axle = 0; axle < chassis.axles.size(); ++axle) {
        wheels[2 * axle] = {{-chassis.axles[axle].x, radius, chassis.axles[axle].y}, radius};
        wheels[2 * axle + 1] = {{chassis.axles[axle].x, radius, chassis.axles[axle].y}, radius};
    }
    return wheels;
}

float corneringSpeed(float curvature, const DriveSettings& drive) {
    const float minimumCurvature = drive.corneringAcceleration / (drive.targetSpeedLimit * drive.targetSpeedLimit);
    return std::sqrt(drive.corneringAcceleration / std::max(std::abs(curvature), minimumCurvature));
}

float pivotRate(float angle, const AutopilotSettings& autopilot) {
    return std::clamp(autopilot.pivotGain * angle, -autopilot.maxPivotRate, autopilot.maxPivotRate);
}

float verticalFov(const CameraSettings& settings) {
    return fullCircle * (settings.verticalFovDegrees / 360.0f);
}

glm::vec2 cameraPitchLimits(RoverCamera camera, const CameraSettings& settings) {
    if (camera == RoverCamera::debug) return {settings.debugMinPitch, settings.debugMaxPitch};
    return {CameraSettings::mastMinPitch, CameraSettings::mastMaxPitch};
}

float clampMastYaw(float angle) {
    return std::clamp(angle, -CameraSettings::mastYawLimit, CameraSettings::mastYawLimit);
}

float mastAzimuth(float bearing, float current) {
    // Only the two degrees directly aft can be reached from either stop.
    const float nearest = current + std::remainder(bearing - current, fullCircle);
    return std::abs(nearest) <= CameraSettings::mastYawLimit ? nearest : std::remainder(bearing, fullCircle);
}

float approach(float current, float target, float step) {
    return current + std::clamp(target - current, -step, step);
}

float moveCameraAxis(float angle, float target, float& rate, float maxRate, float lookAcceleration, float seconds) {
    const float error = target - angle;
    const float requestedRate = std::min(maxRate, std::sqrt(2.0f * lookAcceleration * std::abs(error)));
    const float previousRate = rate;
    rate = approach(rate, std::copysign(requestedRate, error), lookAcceleration * seconds);
    const float travel = (previousRate + rate) * (0.5f * seconds);
    if (error == 0.0f || (error * travel > 0.0f && std::abs(travel) >= std::abs(error))) {
        rate = 0.0f;
        return target;
    }
    return angle + travel;
}

float availableDistance(glm::vec2 origin, glm::vec2 direction, float distance, float limit) {
    for (int axis = 0; axis < 2; ++axis) {
        if (std::abs(direction[axis]) > 0.00001f) {
            const float edge = std::copysign(limit, direction[axis]);
            distance = std::min(distance, (edge - origin[axis]) / direction[axis]);
        }
    }
    return std::max(distance, 0.0f);
}
}

glm::mat4 Rover::projection(float aspect, RoverCamera active) const {
    const auto& camera = settings_.camera;
    const float nearClip = active == RoverCamera::watson ? std::min(camera.nearClip, 0.01f) : camera.nearClip;
    auto projection = glm::perspectiveRH_ZO(verticalFov(camera), aspect, nearClip, camera.farClip);
    const float zoom = cameraLooks_[static_cast<std::size_t>(active)].zoom;
    projection[0][0] *= zoom;
    projection[1][1] *= -zoom;
    return projection;
}

std::optional<glm::vec2> pickTerrain(const Terrain& terrain, const glm::mat4& viewProjection,
                                    glm::vec2 extent, glm::vec2 cursor) {
    const glm::vec2 screen = 2.0f * cursor / extent - 1.0f;
    const auto inverse = glm::inverse(viewProjection);
    const auto nearPoint = inverse * glm::vec4(screen, 0.0f, 1.0f);
    const auto farPoint = inverse * glm::vec4(screen, 1.0f, 1.0f);
    const glm::vec3 origin = glm::vec3(nearPoint) / nearPoint.w;
    const glm::vec3 direction = glm::normalize(glm::vec3(farPoint) / farPoint.w - origin);
    const auto& vertices = terrain.vertices();
    const auto& indices = terrain.indices();
    float nearest = glm::length(glm::vec3(farPoint) / farPoint.w - origin);
    std::optional<glm::vec2> hit;
    for (std::size_t index = 0; index < indices.size(); index += 3) {
        const auto first = vertices[indices[index]].position;
        const auto edgeOne = vertices[indices[index + 1]].position - first;
        const auto edgeTwo = vertices[indices[index + 2]].position - first;
        const auto perpendicular = glm::cross(direction, edgeTwo);
        const float determinant = glm::dot(edgeOne, perpendicular);
        if (determinant <= 0.00001f) {
            continue;
        }
        const auto delta = origin - first;
        const float across = glm::dot(delta, perpendicular) / determinant;
        const auto normal = glm::cross(delta, edgeOne);
        const float down = glm::dot(direction, normal) / determinant;
        if (across < 0.0f || down < 0.0f || across + down > 1.0f) {
            continue;
        }
        const float distance = glm::dot(edgeTwo, normal) / determinant;
        if (distance > 0.0f && distance < nearest) {
            nearest = distance;
            const auto intersection = origin + direction * distance;
            hit = glm::vec2(intersection.x, intersection.z);
        }
    }
    return hit;
}

Rover::Rover(const Terrain& terrain, const RoverSettings& settings, RoverChassis chassis,
             std::optional<RoverWheels> wheels, RoverCameraRig cameras, std::optional<RoverSuspensionRig> suspension,
             std::optional<RoverArmRig> arm)
    : terrain_(terrain), settings_(settings), chassis_(chassis), wheels_(wheels ? *wheels : wheelsFromAxles(chassis)),
      cameras_(cameras), suspension_(suspension), arm_(std::move(arm)),
      cameraLooks_{CameraLook{.angles = {0.0f, settings.camera.mastInitialPitch}},
                   CameraLook{.angles = {glm::radians(10.0f), glm::radians(-28.0f)}}, // Right front Hazcam
                   CameraLook{.angles = {0.0f, glm::radians(-45.0f)}},
                   CameraLook{.angles = {0.0f, settings.camera.debugInitialPitch}},
                   CameraLook{.angles = {0.0f, 0.0f}}},
      centerOfMass_(0.0f, settings.physics.centerOfMassHeight,
                    (chassis.axles[0].y + chassis.axles[1].y + chassis.axles[2].y) / 3.0f) {
    initializePhysics();
}

float Rover::mapLimit() const { return Terrain::halfSize - settings_.physics.mapEdgeMargin; }

void Rover::resetPointPlan() {
    pointRoute_ = {};
    pointAction_ = PointAction::plan;
    pointReplans_ = 0;
    pointFailures_.fill(false);
}

bool Rover::setSpeedLimit(float speed) {
    if (!(speed > 0.0f && speed <= maxSpeed())) return false;
    speedLimit_ = speed;
    // A correction reads the live limit every tick and has no speed profile to rebuild.
    if (destination_ && !moveAxis_ && pointAction_ != PointAction::reverseCorrection &&
        pointAction_ != PointAction::brakeForCorrection) resetPointPlan();
    return true;
}

void Rover::emergencyStop() {
    // Cancel automatic orders and hold the joints once, then let tire forces brake the chassis.
    if (!emergencyLocked()) {
        start({.kind = OrderKind::stop});
        pending_.reset();
        motion_ = atRest() ? RoverMotion::idle : RoverMotion::braking;
    }
    armSwitchStable_.reset();
    armSwitchCandidate_.reset();
    emergency_ = EmergencyState::active;
}

bool Rover::resetEmergencyStop() {
    if (stopSwitchActive_) return false;
    if (emergencyLocked()) emergency_ = atRest() ? EmergencyState::off : EmergencyState::releasing;
    return true;
}

void Rover::updateStopSwitch(std::optional<bool> active) {
    const bool wasActive = stopSwitchActive_;
    stopSwitchActive_ = active.value_or(false);
    if (stopSwitchActive_) emergencyStop();
    // Only a measured falling edge releases the latch. A lost radio is not a release.
    else if (active.has_value() && wasActive) resetEmergencyStop();
}

bool Rover::pause(bool paused) {
    if (paused == paused_ || (!destination_ && motion_ != RoverMotion::turning &&
        (!pending_ || pending_->kind == OrderKind::stop))) return false;
    paused_ = paused;
    if (!paused && destination_ && !moveAxis_) resetPointPlan();
    return true;
}

void Rover::selectPoint(glm::vec2 point, bool append, RoverCamera camera) {
    if (driveLocked()) return;
    if (!append) {
        start({.kind = OrderKind::point, .point = point}, camera);
        return;
    }
    appendPoint(point);
    if (!destination_ || moveAxis_) startRoute(camera);
}

RoverOrderResult Rover::appendPoint(glm::vec2 point) {
    if (emergencyLocked()) return RoverOrderResult::emergencyLocked;
    route_.push_back(glm::clamp(point, -mapLimit(), mapLimit()));
    return RoverOrderResult::accepted;
}

void Rover::clearRoute() {
    if (destination_ && !moveAxis_) {
        finishDrive();
        paused_ = false;
        pending_ = RoverOrder{};
        motion_ = RoverMotion::braking;
    }
    route_.clear();
    routeIndex_ = 0;
    routeFailed_ = false;
}

RoverOrderResult Rover::startRoute(RoverCamera camera) {
    if (emergencyLocked()) return RoverOrderResult::emergencyLocked;
    if (route_.empty()) return RoverOrderResult::emptyRoute;
    if (driveLocked()) return RoverOrderResult::armNotStowed;
    routeIndex_ = 0;
    paused_ = routeFailed_ = false;
    destination_ = route_.front();
    pointCorrectionUsed_ = false;
    moveAxis_.reset();
    pending_.reset();
    remainingTurn_ = 0.0f;
    resetPointPlan();
    motion_ = RoverMotion::moving;
    alignViewWithRoute_ = camera == RoverCamera::mast && !trackTarget_ && !mastAim_;
    return RoverOrderResult::accepted;
}

RoverOrderResult Rover::start(RoverOrder order, RoverCamera camera) {
    if (emergencyLocked()) {
        return order.kind == OrderKind::stop ? RoverOrderResult::accepted : RoverOrderResult::emergencyLocked;
    }
    if (manualArmActive() && order.kind != OrderKind::stop) return RoverOrderResult::manualArmLocked;
    if (order.kind == OrderKind::tilt) return commandCamera(RoverCamera::mast, CameraOrder::tilt, order.amount);
    if (order.kind != OrderKind::stop && driveLocked()) return RoverOrderResult::armNotStowed;

    route_.clear();
    routeIndex_ = 0;
    paused_ = routeFailed_ = false;
    if (order.kind == OrderKind::point) {
        appendPoint(order.point);
        return startRoute(camera);
    }
    if (order.kind == OrderKind::stop) {
        suspendManualArm();
        holdArm();
        commandCamera(camera, CameraOrder::stop);
        if (camera != RoverCamera::mast) commandCamera(RoverCamera::mast, CameraOrder::stop);
    }
    finishDrive();
    remainingTurn_ = 0.0f;
    pending_ = order;
    motion_ = RoverMotion::braking;
    return RoverOrderResult::accepted;
}

bool Rover::atRest() const {
    const auto& autopilot = settings_.autopilot;
    return groundSpeed() < autopilot.stopSpeed && std::abs(yawRate()) < autopilot.stopYawRate;
}

bool Rover::canMoveArm() const {
    return motion_ == RoverMotion::idle && !pending_ && atRest();
}

bool Rover::driveLocked() const {
    return emergencyLocked() || manualArmActive() || armTime_ > 0.0f || armTargetTime_ > 0.0f;
}

void Rover::holdArm() {
    armTargetTime_ = armTime_;
    jointTargets_ = jointAngles_;
}

RoverOrderResult Rover::commandArm(ArmOrder order, std::size_t joint, float degrees) {
    if (!arm_) return RoverOrderResult::armUnavailable;
    if (order == ArmOrder::status) return RoverOrderResult::accepted;
    if (order == ArmOrder::stop) {
        suspendManualArm();
        holdArm();
        return RoverOrderResult::accepted;
    }
    if (emergencyLocked()) return RoverOrderResult::emergencyLocked;
    if (manualArmActive()) return RoverOrderResult::manualArmLocked;
    if (!canMoveArm()) return RoverOrderResult::roverMoving;
    if (order == ArmOrder::joint) {
        if (armTime_ != arm_->duration || armTargetTime_ != armTime_) return RoverOrderResult::deployFirst;
        if (joint == 0 || joint > roverArmJointCount) return RoverOrderResult::invalidJoint;
        const auto& limit = armJointLimits[joint - 1];
        if (!(degrees >= limit.minimum && degrees <= limit.maximum)) return RoverOrderResult::invalidJoint;
        jointTargets_[joint - 1] = degrees;
    } else {
        jointTargets_.fill(0.0f);
        armTargetTime_ = order == ArmOrder::stow ? 0.0f : arm_->duration;
    }
    armObstacle_ = ArmObstacle::none;
    return RoverOrderResult::accepted;
}

RoverArmStatus Rover::armStatus() const {
    if (!arm_) return {RoverArmState::unavailable, 0.0f};
    RoverArmStatus result{RoverArmState::stopped, armTime_ / arm_->duration, jointAngles_,
                          jointAngles_ != jointTargets_, armObstacle_};
    if (armTime_ < armTargetTime_) result.state = RoverArmState::deploying;
    else if (armTime_ > armTargetTime_) result.state = RoverArmState::stowing;
    else if (armTime_ == 0.0f) result.state = RoverArmState::stowed;
    else if (armTime_ == arm_->duration) result.state = RoverArmState::deployed;
    return result;
}

void Rover::aimAtDestination() {
    const auto goal = *destination_;
    const glm::vec3 world(goal.x, terrain_.heightAt(goal.x, goal.y), goal.y);
    const glm::vec3 local(glm::inverse(chassisTransform()) * glm::vec4(world, 1.0f));
    const auto eye = chassis_.cameraMount;
    const auto [yawPivot, pitchPivot] = cameras_.mast.value_or(RoverMastRig{eye, eye});
    // At the requested angles the target must lie on the optical ray.
    // Its lateral and vertical offsets from the axes equal the lens offsets.
    const auto offsetAngle = [](float offset, float distance) {
        return std::asin(std::clamp(offset / std::max(distance, 0.00001f), -1.0f, 1.0f));
    };
    const glm::vec2 horizontal(local.x - yawPivot.x, local.z - yawPivot.z);
    const float range = glm::length(horizontal);
    const float pan = range > 0.00001f ? bearingTo(horizontal) - offsetAngle(eye.x - yawPivot.x, range)
                                        : cameraLooks_.front().angles.x;
    const auto forward = forwardAt(pan);
    const float depth = glm::dot(horizontal, forward) + pitchPivot.z - yawPivot.z;
    const float height = local.y - pitchPivot.y;
    const float tilt = std::atan2(height, depth) - offsetAngle(eye.y - pitchPivot.y, std::hypot(depth, height));
    mastAim_ = orientation_ * glm::vec3(forward.x * std::cos(tilt), std::sin(tilt), forward.y * std::cos(tilt));
}

void Rover::CameraLook::setZoom(float value) {
    if (value == zoomTarget) return;
    zoomTarget = value;
    const float distance = std::log2(zoomTarget / zoom);
    // Keep individual wheel steps responsive and allow more time for large jumps.
    zoomRemaining = std::max(0.2f, 0.15f * std::abs(distance));
    // Retain momentum only towards the new target. Limit the starting slope
    // so the cubic cannot overshoot when the target moves closer.
    const float maxRate = 3.0f * distance / zoomRemaining;
    zoomRate = std::clamp(zoomRate, std::min(0.0f, maxRate), std::max(0.0f, maxRate));
}

void Rover::CameraLook::updateZoom(float seconds) {
    if (zoom == zoomTarget) return;
    if (seconds >= zoomRemaining - 0.000001f) {
        zoom = zoomTarget;
        zoomRate = zoomRemaining = 0.0f;
        return;
    }

    // Advance the remaining cubic Hermite segment in log space. Equal zoom
    // ratios feel alike, and the final velocity is zero at any frame rate.
    const float t = seconds / zoomRemaining;
    const float u = 1.0f - t;
    const float distance = std::log2(zoomTarget / zoom);
    const float travel = t * t * (3.0f - 2.0f * t) * distance + t * u * u * zoomRemaining * zoomRate;
    zoom *= std::exp2(travel);
    zoomRate = 6.0f * t * u * distance / zoomRemaining + u * (1.0f - 3.0f * t) * zoomRate;
    zoomRemaining -= seconds;
}

void Rover::setRadioZoom(std::optional<float> axis) {
    if (!axis || !std::isfinite(*axis)) {
        radioZoomAxis_.reset();
        return;
    }

    // Ignore small changes since the last accepted sample, but always reach the three reference positions.
    constexpr float tolerance = 0.005f;
    float position = std::clamp(*axis, -1.0f, 1.0f);
    if (std::abs(position) <= tolerance) position = 0.0f;
    if (std::abs(position) >= 1.0f - tolerance) position = std::copysign(1.0f, position);
    if (radioZoomAxis_ && std::abs(position - *radioZoomAxis_) < tolerance) return;
    radioZoomAxis_ = position;

    const float limit = position < 0 ? cameraMinZoom : cameraMaxZoom;
    const float zoom = std::exp2(std::abs(position) * std::log2(limit));
    for (auto& look : cameraLooks_) look.setZoom(zoom);
}

RoverOrderResult Rover::commandCamera(RoverCamera camera, CameraOrder order, float amount) {
    if (manualArmActive() && order != CameraOrder::stop && order != CameraOrder::zoom)
        return RoverOrderResult::manualArmLocked;
    if (emergencyLocked() && camera == RoverCamera::mast && order != CameraOrder::stop && order != CameraOrder::zoom)
        return RoverOrderResult::emergencyLocked;
    const auto& settings = settings_.camera;
    auto& look = cameraLooks_[static_cast<std::size_t>(camera)];
    if (order == CameraOrder::zoom) {
        if (radioZoomAxis_) return RoverOrderResult::radioZoomActive;
        if (!(amount >= cameraMinZoom && amount <= cameraMaxZoom)) return RoverOrderResult::cameraLimited;
        look.setZoom(amount);
        return RoverOrderResult::accepted;
    }
    if (!radioZoomAxis_) {
        if (order == CameraOrder::reset) look.setZoom(1.0f);
        if (order == CameraOrder::stop) look.setZoom(look.zoom);
    }
    if (!canRotateCamera(camera)) {
        if (order != CameraOrder::reset && order != CameraOrder::stop) {
            return camera == RoverCamera::watson ? RoverOrderResult::watsonFixed : RoverOrderResult::hazcamFixed;
        }
        return RoverOrderResult::accepted;
    }
    if (order == CameraOrder::heading || order == CameraOrder::target || order == CameraOrder::track) {
        if (camera != RoverCamera::mast) return RoverOrderResult::mastOnly;
        if (order == CameraOrder::target && !destination_) return RoverOrderResult::noTarget;
    }
    if (camera == RoverCamera::mast) {
        alignViewWithRoute_ = false;
        trackTarget_ = false;
        mastAim_.reset();
    }
    const auto limits = cameraPitchLimits(camera, settings);
    switch (order) {
    case CameraOrder::pan: {
        const float requested = look.angles.x + amount;
        look.target.x = camera == RoverCamera::mast ? clampMastYaw(requested) : requested;
        if (look.target.x != requested) return RoverOrderResult::cameraLimited;
        break;
    }
    case CameraOrder::tilt: {
        const float requested = look.angles.y + amount;
        look.target.y = std::clamp(requested, limits.x, limits.y);
        if (camera == RoverCamera::mast && look.target.y != requested) return RoverOrderResult::cameraLimited;
        break;
    }
    case CameraOrder::reset:
        look.target.x = camera == RoverCamera::mast ? 0.0f : look.angles.x - std::remainder(look.angles.x, fullCircle);
        look.target.y = camera == RoverCamera::debug ? settings.debugInitialPitch : settings.mastInitialPitch;
        break;
    case CameraOrder::stop:
    case CameraOrder::track:
        look.target = look.angles;
        look.rate = glm::vec2(0.0f);
        if (order == CameraOrder::track) trackTarget_ = amount != 0.0f;
        break;
    case CameraOrder::heading: {
        const float pitch = telemetry(camera).cameraPitch;
        const auto horizontal = forwardAt(amount) * std::cos(pitch);
        mastAim_ = glm::vec3(horizontal.x, std::sin(pitch), horizontal.y);
        break;
    }
    case CameraOrder::target: aimAtDestination(); break;
    case CameraOrder::zoom: break;
    }
    return RoverOrderResult::accepted;
}

void Rover::zoomByScroll(RoverCamera camera, double delta) {
    if (!std::isfinite(delta) || delta == 0.0) return;
    constexpr double factorPerStep = 1.2;
    const auto target = cameraLooks_[static_cast<std::size_t>(camera)].zoomTarget;
    const auto zoom = std::clamp<double>(target * std::pow(factorPerStep, delta), cameraMinZoom, cameraMaxZoom);
    commandCamera(camera, CameraOrder::zoom, static_cast<float>(zoom));
}

void Rover::look(RoverCamera camera, glm::vec2 mouseDelta) {
    if (manualArmActive() || !canRotateCamera(camera) || (emergencyLocked() && camera == RoverCamera::mast)) return;
    const auto& settings = settings_.camera;
    const float maxLead = settings.mouseMaxLead;
    auto& look = cameraLooks_[static_cast<std::size_t>(camera)];
    auto& angles = look.angles;
    auto& target = look.target;
    auto& rate = look.rate;
    if (camera == RoverCamera::mast && mouseDelta != glm::vec2(0.0f)) {
        trackTarget_ = false;
        mastAim_.reset();
    }
    if (mouseDelta.x != 0.0f) {
        if (camera == RoverCamera::mast && alignViewWithRoute_) {
            alignViewWithRoute_ = false;
            rate.x = 0.0f;
        }
        const float pendingYaw = camera == RoverCamera::mast ? target.x - angles.x
                                                           : std::remainder(target.x - angles.x, fullCircle);
        target.x = angles.x + std::clamp(pendingYaw + mouseDelta.x * settings.mouseSensitivity, -maxLead, maxLead);
        if (camera == RoverCamera::mast) target.x = clampMastYaw(target.x);
    }
    const auto limits = cameraPitchLimits(camera, settings);
    target.y = std::clamp(target.y - mouseDelta.y * settings.mouseSensitivity, std::max(limits.x, angles.y - maxLead),
                          std::min(limits.y, angles.y + maxLead));
}

void Rover::updateLook(RoverCamera camera, RadioSticks radio, float seconds) {
    if (!canRotateCamera(camera)) return;
    const auto& settings = settings_.camera;
    auto& look = cameraLooks_[static_cast<std::size_t>(camera)];
    auto& angles = look.angles;
    auto& target = look.target;
    auto& rate = look.rate;
    const bool mast = camera == RoverCamera::mast;
    if (mast && (radio.lookRight != 0.0f || radio.lookUp != 0.0f)) {
        mastAim_.reset();
        trackTarget_ = false;
    }
    if (mast && trackTarget_ && destination_) aimAtDestination();
    const auto limits = cameraPitchLimits(camera, settings);
    if (mast && mastAim_) {
        // The motors move in the body frame even when aiming at a world-space target.
        const auto local = glm::conjugate(orientation_) * *mastAim_;
        const glm::vec2 horizontal{local.x, local.z};
        const auto distance = glm::length(horizontal);
        if (distance > 0.00001f) target.x = mastAzimuth(bearingTo(horizontal), angles.x);
        target.y = std::clamp(std::atan2(local.y, distance), limits.x, limits.y);
    } else if (mast && alignViewWithRoute_ && destination_) {
        const auto delta = *destination_ - groundPosition();
        if (glm::dot(delta, delta) > 0.000001f) target.x = mastAzimuth(bearingTo(delta) - yaw(), angles.x);
    }
    if (radio.lookRight != 0.0f) {
        const float next = angles.x + radio.lookRight * settings.radioLookSpeed * seconds;
        angles.x = mast ? clampMastYaw(next) : std::remainder(next, fullCircle);
        target.x = angles.x;
        rate.x = 0.0f;
    } else {
        const float next = moveCameraAxis(angles.x, target.x, rate.x, settings.maxYawRate, settings.lookAcceleration, seconds);
        if (mast) {
            angles.x = clampMastYaw(next);
            if (angles.x != next) rate.x = 0.0f;
        } else {
            angles.x = std::remainder(next, fullCircle);
            target.x = angles.x + (target.x - next);
        }
    }

    if (radio.lookUp != 0.0f) {
        angles.y = std::clamp(angles.y + radio.lookUp * settings.radioLookSpeed * seconds, limits.x, limits.y);
        target.y = angles.y;
        rate.y = 0.0f;
    } else {
        const float pitch = moveCameraAxis(angles.y, target.y, rate.y, settings.maxPitchRate, settings.lookAcceleration, seconds);
        angles.y = std::clamp(pitch, limits.x, limits.y);
        if (pitch != angles.y) rate.y = 0.0f;
    }
    if (mast && mastAim_ && !trackTarget_ && angles == target) mastAim_.reset();
}

glm::mat4 Rover::debugView(const glm::mat4& chassis, glm::vec2 angles, float aspect) const {
    const auto& camera = settings_.camera;
    const glm::vec3 target(chassis * glm::vec4(cameras_.modelCenter, 1.0f));
    const float halfVertical = 0.5f * verticalFov(camera);
    const float halfHorizontal = std::atan(std::tan(halfVertical) * aspect);
    const float fitAngle = camera.debugFitFraction * std::min(halfVertical, halfHorizontal);
    const float distance = (cameras_.modelRadius + camera.debugFitPadding) / std::sin(fitAngle);
    const auto forward = forwardAt(yaw() + angles.x);
    const glm::vec2 right{-forward.y, forward.x};
    const auto behind = glm::normalize(right * camera.debugSideOffset - forward);
    const float horizontal = std::cos(angles.y);
    const glm::vec3 direction{behind.x * horizontal, -std::sin(angles.y), behind.y * horizontal};
    auto eye = target + direction * distance;

    // Raise the camera enough for the line to the rover to clear the terrain.
    for (int index = 1; index <= camera.debugTerrainSamples; ++index) {
        const float fraction = static_cast<float>(index) / camera.debugTerrainSamples;
        const auto groundPoint = glm::mix(target, eye, fraction);
        const float ground = terrain_.heightAt(groundPoint.x, groundPoint.z);
        const float neededHeight = target.y + (ground + camera.debugTerrainClearance - target.y) / fraction;
        eye.y = std::max(eye.y, neededHeight);
    }
    return glm::lookAtRH(eye, target, worldUp);
}

MastTransforms Rover::mastTransforms(const glm::mat4& chassis, glm::vec2 angles) const {
    // Older assets have a fixed eye. Rotating about it preserves their view.
    const auto eye = chassis_.cameraMount;
    const auto [yawPivot, pitchPivot] = cameras_.mast.value_or(RoverMastRig{eye, eye});
    const auto yaw = glm::translate(glm::rotate(glm::translate(chassis, yawPivot), -angles.x, worldUp), -yawPivot);
    const auto head = glm::rotate(glm::translate(yaw, pitchPivot), angles.y, glm::vec3(1, 0, 0));
    return {yaw, glm::translate(head, -pitchPivot)};
}

glm::mat4 Rover::mastView(const glm::mat4& head) const {
    const glm::vec3 eye(head * glm::vec4(chassis_.cameraMount, 1.0f));
    return glm::lookAtRH(eye, eye - glm::vec3(head[2]), glm::vec3(head[1]));
}

glm::mat4 Rover::cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const {
    if (camera == RoverCamera::watson) return watsonView(armTransforms(chassis).back());
    const auto angles = cameraLooks_[static_cast<std::size_t>(camera)].angles;
    if (camera == RoverCamera::mast) return mastView(mastTransforms(chassis, angles).back());
    if (camera == RoverCamera::debug) return debugView(chassis, angles, aspect);
    const bool rear = camera == RoverCamera::rear;
    const auto& mount = rear ? cameras_.rearMount : cameras_.frontMount;
    const glm::vec3 eye(chassis * glm::vec4(mount, 1.0f));
    const glm::mat3 body(chassis);
    const auto heading = forwardAt(angles.x) * (rear ? -1.0f : 1.0f);
    const auto horizontal = body * glm::vec3(heading.x, 0.0f, heading.y);
    const auto direction = horizontal * std::cos(angles.y) + body[1] * std::sin(angles.y);
    const auto up = body[1] * std::cos(angles.y) - horizontal * std::sin(angles.y);
    return glm::lookAtRH(eye, eye + direction, up);
}

glm::mat4 Rover::view(RoverCamera camera, float aspect) const {
    return cameraView(chassisTransform(), camera, aspect);
}

glm::mat4 Rover::watsonView(const glm::mat4& turret) const {
    if (!hasWatson()) throw std::invalid_argument("No WATSON camera on this rover model");
    const auto& camera = *arm_->watson;
    const glm::vec3 eye(turret * glm::vec4(camera.eye, 1.0f));
    const glm::mat3 rotation(turret);
    return glm::lookAtRH(eye, eye + rotation * camera.forward, rotation * camera.up);
}

std::array<glm::mat4, roverArmJointCount> Rover::armTransforms(const glm::mat4& chassis) const {
    std::array<glm::mat4, roverArmJointCount> transforms;
    if (!arm_ || armTime_ == 0.0f) {
        transforms.fill(chassis);
        return transforms;
    }

    const std::size_t last = arm_->poses.size() - 1;
    const double sample = static_cast<double>(armTime_) / arm_->duration * last;
    const std::size_t first = std::min(static_cast<std::size_t>(sample), last - 1);
    const float fraction = static_cast<float>(sample - first);
    auto parent = chassis;
    for (std::size_t joint = 0; joint < roverArmJointCount; ++joint) {
        const auto rotation = glm::normalize(glm::slerp(arm_->poses[first][joint], arm_->poses[first + 1][joint], fraction));
        auto delta = glm::mat4_cast(rotation);
        if (jointAngles_[joint] != 0.0f) {
            // The final clip rotations encode the five hinge axes in the stowed frame.
            const auto axis = glm::axis(arm_->poses.back()[joint]);
            delta = glm::rotate(delta, glm::radians(jointAngles_[joint]), axis);
        }
        const auto pivot = arm_->pivots[joint];
        delta[3] = {pivot - glm::mat3(delta) * pivot, 1.0f};
        parent *= delta;
        transforms[joint] = parent;
    }
    return transforms;
}

ArmObstacle Rover::armObstacle() const {
    const auto links = armTransforms(glm::mat4(1.0f));
    const auto chassis = chassisTransform();
    const auto& physics = settings_.physics;
    constexpr float clearance = 0.035f;
    // The stow clip nests the arm inside the simplified body envelopes.
    // Always check terrain and wheels. All joint offsets, including
    // the return to home before stowing, must also clear the body.
    const bool checkBody = armTime_ == arm_->duration;
    const auto gear = runningGearPose(glm::mat3(chassis));
    const auto touchesWheel = [&](glm::vec3 local) {
        constexpr float halfWidth = 0.18f; // Includes the protruding hubs.
        for (std::size_t i = 0; i < wheels_.size(); ++i) {
            const auto& hub = gear.hubs[i];
            const float radius = wheels_[i].radius + clearance;
            const auto delta = local - glm::vec3(hub[3]);
            if (std::abs(delta.y) > radius) continue;
            const auto axial = glm::dot(delta, glm::vec3(hub[0]));
            if (std::abs(axial) <= halfWidth + clearance &&
                glm::dot(delta, delta) - axial * axial <= radius * radius) return true;
        }
        return false;
    };
    for (std::size_t link = 0; link < links.size(); ++link) {
        for (const auto& point : arm_->contactPoints[link]) {
            const glm::vec3 local(links[link] * glm::vec4(point, 1.0f));
            const glm::vec3 world(chassis * glm::vec4(local, 1.0f));
            if (world.y <= terrain_.heightAt(world.x, world.z) + clearance) return ArmObstacle::terrain;
            if (touchesWheel(local)) return ArmObstacle::body;
            if (!checkBody) continue;

            // Model-space bounds of the body, front instruments and mast.
            // The body ends behind the front axle to leave room for the shoulder.
            const auto inside = [&](glm::vec3 low, glm::vec3 high) {
                return glm::all(glm::greaterThanEqual(local, low - clearance)) &&
                       glm::all(glm::lessThanEqual(local, high + clearance));
            };
            if (inside({-physics.hullHalfWidth, physics.hullBottom, -0.90f},
                       {physics.hullHalfWidth, physics.hullTop, chassis_.axles.back().y}) ||
                inside({-0.25f, 0.62f, -1.07f}, {0.31f, 1.40f, -0.56f}) ||
                inside({0.40f, 0.68f, -1.23f}, {0.57f, 0.93f, -0.85f}) ||
                inside({0.42f, 1.17f, -0.94f}, {0.79f, 1.70f, -0.53f}) ||
                inside({0.22f, 1.69f, -1.06f}, {0.90f, 2.24f, -0.37f})) {
                return ArmObstacle::body;
            }
        }
    }
    return ArmObstacle::none;
}

void Rover::suspendManualArm() {
    if (!manualArmActive()) return;
    holdArm();
    manualArm_ = ManualArm::held;
    jointLimits_ = 0;
}

void Rover::sampleArmMode(DriveMode mode, const RadioSticks& radio, float seconds) {
    armModifier_ = radio.armModifier;
    if (mode != DriveMode::manual || !radio.armControls || emergencyLocked() || !hasWatson()) {
        suspendManualArm();
        armSwitchStable_.reset();
        armSwitchCandidate_.reset();
        return;
    }
    if (!radio.focused && manualArm_ == ManualArm::active) {
        holdArm();
        manualArm_ = ManualArm::centering;
        jointLimits_ = 0;
    }

    // Only a stable edge can move the arm. Startup, reconnect and reset establish a baseline.
    if (armSwitchCandidate_ != radio.armSwitch) {
        armSwitchCandidate_ = radio.armSwitch;
        armSwitchSeconds_ = 0;
        return;
    }
    if (!radio.armSwitch || armSwitchStable_ == radio.armSwitch) return;
    armSwitchSeconds_ += seconds;
    if (armSwitchSeconds_ < 0.030f) return;
    const bool first = !armSwitchStable_.has_value();
    armSwitchStable_ = radio.armSwitch;
    if (first || (!*radio.armSwitch && !manualArmActive())) return;
    if (!radio.focused) {
        suspendManualArm();
        return;
    }

    jointLimits_ = 0;
    armObstacle_ = ArmObstacle::none;
    if (*radio.armSwitch) {
        if (!manualArmActive()) start({.kind = OrderKind::stop});
        holdArm();
        manualArm_ = ManualArm::braking;
    } else {
        jointTargets_.fill(0.0f);
        armTargetTime_ = 0.0f;
        manualArm_ = ManualArm::stowing;
    }
}

void Rover::updateArm(float seconds, const RadioSticks& radio) {
    if (!canMoveArm()) return;
    if (manualArm_ == ManualArm::braking) {
        armTargetTime_ = arm_->duration;
        manualArm_ = ManualArm::deploying;
    }
    if (manualArm_ == ManualArm::deploying && armTime_ == arm_->duration)
        manualArm_ = ManualArm::centering;
    if (manualArm_ == ManualArm::centering && radio.focused && radio.forward == 0 && radio.turn == 0 &&
        radio.lookUp == 0 && radio.lookRight == 0) manualArm_ = ManualArm::active;
    if (manualArm_ == ManualArm::stowing && armTime_ == 0) manualArm_ = ManualArm::off;
    const bool jogging = manualArm_ == ManualArm::active;
    if (!jogging && armTime_ == armTargetTime_ && jointAngles_ == jointTargets_) return;
    // Bound the sweep even with a low configured physics frequency.
    constexpr float jointDegreesPerSecond = 30.0f;
    const int steps = static_cast<int>(std::ceil(seconds * 120.0f));
    const float step = seconds / steps;
    for (int i = 0; i < steps; ++i) {
        const auto previousAngles = jointAngles_;
        const auto previousTime = armTime_;
        if (jogging) {
            // Targets cover one substep only. Releasing a stick or switching SE leaves no queued motion.
            const JointAngles rates{-radio.turn, -radio.forward, radio.lookUp,
                                    armModifier_ ? 0.0f : radio.lookRight, armModifier_ ? radio.lookRight : 0.0f};
            jointLimits_ = 0;
            for (std::size_t j = 0; j < rates.size(); ++j) {
                const auto& limit = armJointLimits[j];
                const float target = jointAngles_[j] + rates[j] * step * jointDegreesPerSecond;
                jointTargets_[j] = std::clamp(target, limit.minimum, limit.maximum);
                if (jointTargets_[j] != target) jointLimits_ |= 1u << j;
            }
            if (jointTargets_ == jointAngles_) return;
        }
        if (jointAngles_ != jointTargets_) {
            for (std::size_t j = 0; j < jointAngles_.size(); ++j) {
                jointAngles_[j] = approach(jointAngles_[j], jointTargets_[j], step * jointDegreesPerSecond);
            }
        } else {
            armTime_ = approach(armTime_, armTargetTime_, step);
        }
        armObstacle_ = armObstacle();
        if (armObstacle_ != ArmObstacle::none) {
            jointAngles_ = previousAngles;
            armTime_ = previousTime;
            holdArm();
            if (manualArmActive() && !jogging) suspendManualArm();
            return;
        }
    }
}

RoverFrame Rover::update(DriveMode mode, RadioSticks radio, float seconds, RoverCamera camera, float aspect) {
    sampleArmMode(mode, radio, seconds);
    const bool armFrame = manualArmActive();
    const float previousSpeed = groundSpeed();
    const bool manual = mode == DriveMode::manual && !armFrame;
    if (!manual || motion_ != RoverMotion::idle || driveLocked()) {
        manualDrive_ = ManualDrive::normal;
    } else if (seconds > 0.0f) {
        // A brief return to centre can fall between two physics ticks.
        sampleManualDrive(radio);
    }
    const bool mast = camera == RoverCamera::mast;
    if (alignViewWithRoute_ && (mode != DriveMode::point || !mast || radio.lookRight != 0.0f)) {
        alignViewWithRoute_ = false;
        cameraLooks_.front().rate.x = 0.0f;
        cameraLooks_.front().target.x = cameraLooks_.front().angles.x;
    }
    if (seconds > 0.0f) {
        for (auto& look : cameraLooks_) look.updateZoom(seconds);
        // Carry fractional ticks across rendered frames, including frames faster than physics.
        pendingPhysicsSteps_ += static_cast<double>(seconds) * settings_.physics.stepHz;
        const auto steps = static_cast<int>(pendingPhysicsSteps_);
        pendingPhysicsSteps_ -= steps;
        const float step = 1.0f / settings_.physics.stepHz;
        for (int index = 0; index < steps; ++index) {
            if (emergencyLocked()) {
                updatePhysics(DriveInput{}, step);
                motion_ = atRest() ? RoverMotion::idle : RoverMotion::braking;
                if (emergency_ == EmergencyState::releasing && motion_ == RoverMotion::idle)
                    emergency_ = EmergencyState::off;
                if (!mast && !armFrame) updateLook(camera, radio, step);
                continue;
            }
            const float previousYaw = yaw();
            const bool holdMast = mast && pending_ && pending_->kind == OrderKind::stop;
            const auto input = manual && motion_ == RoverMotion::idle && !driveLocked()
                ? manualInput(radio) : automaticInput(step);
            updatePhysics(input, step);
            updateArm(step, radio);
            if (armFrame) continue;
            const float rotation = std::remainder(yaw() - previousYaw, fullCircle);
            if (motion_ == RoverMotion::turning && !destination_) remainingTurn_ -= rotation;
            if (holdMast) {
                auto& look = cameraLooks_.front();
                const float remaining = look.target.x - look.angles.x;
                look.angles.x = clampMastYaw(look.angles.x - rotation);
                look.target.x = clampMastYaw(look.angles.x + remaining);
            }
            if (!mast) updateLook(RoverCamera::mast, {}, step);
            updateLook(camera, radio, step);
        }
        if (steps > 0) lastAcceleration_ = (groundSpeed() - previousSpeed) / (steps * step);
    }
    if (usingWatson()) camera = RoverCamera::watson;
    const auto chassis = chassisTransform();
    const auto arm = armTransforms(chassis);
    const auto mastParts = mastTransforms(chassis, cameraLooks_.front().angles);
    const auto activeView = camera == RoverCamera::mast ? mastView(mastParts.back()) :
        camera == RoverCamera::watson ? watsonView(arm.back()) : cameraView(chassis, camera, aspect);
    RoverFrame frame{activeView, projection(aspect, camera), chassis, {}, {}, arm, mastParts,
                     readTelemetry(camera, activeView, chassis[3].y)};
    frame.telemetry.acceleration = lastAcceleration_;
    setRunningGearTransforms(frame);
    return frame;
}

RoverTelemetry Rover::telemetry(RoverCamera camera, float aspect) const {
    if (usingWatson()) camera = RoverCamera::watson;
    const auto chassis = chassisTransform();
    return readTelemetry(camera, cameraView(chassis, camera, aspect), chassis[3].y);
}

RoverTelemetry Rover::readTelemetry(RoverCamera camera, const glm::mat4& activeView, float height) const {
    return {
        .position = groundPosition(),
        .yaw = yaw(),
        .cameraYaw = std::atan2(-activeView[0][2], activeView[2][2]),
        .camera = camera,
        .speed = groundSpeed(),
        .acceleration = 0.0f,
        .relativeAltitude = height - spawnHeight_,
        .motion = motion_,
        .destination = destination_,
        .driveLocked = driveLocked(),
        .emergency = emergency_,
        .stopSwitchActive = stopSwitchActive_,
        .armObstacle = armObstacle_,
        .manualArm = manualArm_,
        .arm = armStatus(),
        .armModifier = armModifier_,
        .armSwitchNeedsOff = !manualArmActive() && armSwitchStable_.value_or(false),
        .jointLimits = jointLimits_,
        .cameraPitch = std::asin(std::clamp(-activeView[1][2], -1.0f, 1.0f)),
        .mastAngles = cameraLooks_.front().angles,
        .zoom = cameraLooks_[static_cast<std::size_t>(camera)].zoom,
        .tracking = trackTarget_,
        .paused = paused_,
        .routeFailed = routeFailed_,
        .routeIndex = routeIndex_,
        .routeSize = route_.size(),
    };
}

void Rover::sampleManualDrive(const RadioSticks& radio) {
    if (!radio.focused) {
        // Loss of focus supplies synthetic zeros, not a throttle release.
        if (manualDrive_ == ManualDrive::pivot) manualDrive_ = ManualDrive::waitForNeutral;
        return;
    }
    if (manualDrive_ == ManualDrive::waitForNeutral) {
        if (radio.forward != 0.0f) return;
        manualDrive_ = ManualDrive::normal;
    }
    if (manualDrive_ == ManualDrive::pivot) {
        if (radio.turn == 0.0f) {
            manualDrive_ = radio.forward == 0.0f ? ManualDrive::normal : ManualDrive::waitForNeutral;
        }
    } else if (radio.turn != 0.0f && radio.forward == 0.0f && atRest()) {
        manualDrive_ = ManualDrive::pivot;
    }
}

Rover::DriveInput Rover::manualInput(RadioSticks radio) const {
    if (manualDrive_ == ManualDrive::waitForNeutral) return {};
    if (manualDrive_ == ManualDrive::pivot) {
        const float rate = settings_.autopilot.maxPivotRate * std::max(0.0f, radio.forward);
        // A zero pivot rate holds the wheels in the same stance as a terminal turn.
        return {.pivotRate = std::copysign(rate, radio.turn)};
    }
    const auto& drive = settings_.drive;
    const float curvature = drive.maxCurvature * radio.turn;
    if (radio.forward == 0.0f) return {.curvature = curvature};

    const float forwardSpeed = glm::dot(glm::vec2{velocity_.x, velocity_.z}, forwardAt(yaw()));
    const bool reversing = forwardSpeed * radio.forward < 0.0f && std::abs(forwardSpeed) > drive.reverseBrakeThreshold;
    const float speed = reversing ? 0.0f : std::copysign(corneringSpeed(curvature, drive), radio.forward);
    return {.speed = speed, .curvature = curvature, .power = std::abs(radio.forward)};
}

void Rover::beginDrive(float distance) {
    const auto origin = groundPosition();
    const auto heading = forwardAt(yaw());
    const auto direction = heading * std::copysign(1.0f, distance);
    const float limit = mapLimit();
    const float reachableDistance = availableDistance(origin, direction, std::abs(distance), limit);
    if (reachableDistance < settings_.autopilot.arrivalTolerance) {
        destination_.reset();
        motion_ = RoverMotion::idle;
    } else {
        moveAxis_ = heading;
        destination_ = glm::clamp(origin + direction * reachableDistance, -limit, limit);
        motion_ = RoverMotion::moving;
    }
}

void Rover::begin(RoverOrder order) {
    switch (order.kind) {
    case OrderKind::stop:
        motion_ = RoverMotion::idle;
        break;
    case OrderKind::move:
        beginDrive(order.amount);
        break;
    case OrderKind::heading:
    case OrderKind::turn:
        remainingTurn_ = order.kind == OrderKind::turn ? order.amount : std::remainder(order.amount - yaw(), fullCircle);
        motion_ = RoverMotion::turning;
        break;
    case OrderKind::tilt:
    case OrderKind::point:
        break;
    }
}

glm::vec2 Rover::PointLeg::positionAt(float distance) const {
    const auto headingVector = forwardAt(heading);
    if (curvature == 0.0f) return origin + headingVector * distance;
    const float sweep = curvature * distance;
    const float halfSine = std::sin(sweep * 0.5f);
    return origin + headingVector * (std::sin(sweep) / curvature)
                  + rightOf(headingVector) * (2.0f * halfSine * halfSine / curvature);
}

float Rover::PointLeg::project(glm::vec2 position, float previousDistance) const {
    const auto headingVector = forwardAt(heading);
    const auto delta = position - origin;
    const float forward = glm::dot(delta, headingVector);
    if (curvature == 0.0f) return forward;
    const float right = glm::dot(delta, rightOf(headingVector));
    const float sweep = std::atan2(curvature * forward, 1.0f - curvature * right);
    // Unwrap around the last projection so a long arc has continuous progress.
    return previousDistance + std::remainder(sweep - curvature * previousDistance, fullCircle) / curvature;
}

float Rover::PointLeg::distanceToHeading(float target) const {
    const float sign = std::copysign(1.0f, curvature);
    float sweep = std::fmod(sign * (target - heading), fullCircle);
    if (sweep < 0.0f) sweep += fullCircle;
    return sweep / std::abs(curvature);
}

float Rover::PointLeg::furthestAlong(glm::vec2 start, float direction) const {
    const auto axis = forwardAt(direction);
    float extent = std::max(glm::dot(origin - start, axis), glm::dot(positionAt(length) - start, axis));
    if (curvature != 0.0f) {
        const float interior = distanceToHeading(direction + std::copysign(quarterTurn, curvature));
        if (interior < length) extent = std::max(extent, glm::dot(positionAt(interior) - start, axis));
    }
    return extent;
}

bool Rover::PointLeg::fitsMap(float limit) const {
    const auto inside = [limit](glm::vec2 position) {
        return std::abs(position.x) <= limit + 0.0001f && std::abs(position.y) <= limit + 0.0001f;
    };
    if (!std::isfinite(length) || !inside(origin) || !inside(positionAt(length))) return false;
    if (curvature == 0.0f) return true;
    // The boundary check includes the coordinate extrema between the endpoints.
    for (int axis = 0; axis < 4; ++axis) {
        const float distance = distanceToHeading(axis * quarterTurn);
        if (distance < length && !inside(positionAt(distance))) return false;
    }
    return true;
}

float Rover::pointDeceleration() const {
    return std::min(settings_.drive.brakeAcceleration, settings_.autopilot.plannedDeceleration);
}

float Rover::pointMaxCurvature() const {
    return 1.25f * settings_.drive.maxCurvature;
}

float Rover::terrainSpeedLimit(float slopeSquared) const {
    return std::min(speedLimit_, maxSpeed() / (1.0f + settings_.autopilot.slopeSpeedReduction * slopeSquared));
}

float Rover::wheelSpeedLimit(float curvature, bool pivot) const {
    float longestTangent = 0.0f;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        longestTangent = std::max(longestTangent, glm::length(wheelDrive(index, curvature, pivot).tangent));
    }
    return settings_.drive.wheelRimTargetLimit / longestTangent;
}

float Rover::steeringTime(float curvature, bool pivot) const {
    float error = 0.0f;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const float wanted = wheelDrive(index, curvature, pivot).steering;
        error = std::max(error, std::abs(wanted - wheelStates_[index].steering));
    }
    const auto& drive = settings_.drive;
    if (error <= drive.steeringAlignmentTolerance) return 0.0f;
    return drive.steeringRate > 0.0f ? error / drive.steeringRate : std::numeric_limits<float>::infinity();
}

float Rover::pointPivotTolerance(float distance) const {
    const auto& autopilot = settings_.autopilot;
    const float curvature = pointMaxCurvature();
    if (curvature > 0.0f && settings_.drive.steeringRate > 0.0f) {
        return std::min(autopilot.routeResumeAngle, std::asin(std::min(1.0f, curvature * distance * 0.5f)));
    }
    return std::min(autopilot.routeResumeAngle, std::atan2(autopilot.arrivalTolerance * 0.5f, distance));
}

Rover::PointRoute::SpeedSample Rover::pointSpeedSample(const PointLeg& leg, float along, float routeDistance,
                                                      float wheelLimit) const {
    const auto& drive = settings_.drive;
    const auto& physics = settings_.physics;
    const auto point = leg.positionAt(along);
    const auto heading = forwardAt(leg.headingAt(along));
    const auto gradient = terrain_.sample(point.x, point.y).gradient;
    const float slopeSquared = glm::dot(gradient, gradient);
    const float gravityNormal = physics.gravity / std::sqrt(1.0f + slopeSquared);
    const float uphill = gravityNormal * glm::dot(gradient, heading);
    const float sidehill = gravityNormal * glm::dot(gradient, rightOf(heading));
    const float grip = physics.wheelFriction * gravityNormal;
    // Keep a reserve for uneven wheel loads as the suspension follows the terrain.
    const float longitudinalCapacity = 0.9f * grip;
    const float longitudinalGrip = std::sqrt(std::max(0.0f, longitudinalCapacity * longitudinalCapacity - sidehill * sidehill));
    const float lateralGrip = 0.8f * std::sqrt(std::max(0.0f, grip * grip - uphill * uphill));
    const float turnAccel = std::clamp(lateralGrip - std::copysign(1.0f, leg.curvature) * sidehill,
                                       0.1f * drive.corneringAcceleration, drive.corneringAcceleration);
    const float curveSpeed = leg.curvature != 0.0f
        ? std::sqrt(turnAccel / (std::abs(leg.curvature) * (1.0f + 2.0f * slopeSquared)))
        : drive.targetSpeedLimit;
    float brakingGrip = longitudinalGrip;
    float brakingLimit = pointDeceleration();
    if (leg.brakeForTurn) {
        // Reserve grip for steering corrections and uneven wheel loads on the slope.
        const float turnLoad = std::copysign(std::min(turnAccel, brakingTurnShare * drive.corneringAcceleration), leg.curvature);
        const float sideLoad = sidehill + turnLoad;
        const float slopeReserve = 1.0f / (1.0f + settings_.autopilot.slopeSpeedReduction * slopeSquared);
        brakingGrip = slopeReserve * std::sqrt(std::max(0.0f, longitudinalCapacity * longitudinalCapacity - sideLoad * sideLoad));
        brakingLimit *= 2.0f;
    }
    const float capacity = std::min(brakingGrip, drive.brakeAcceleration);
    const float deceleration = std::min(capacity + uphill, brakingLimit);
    // On descents gravity uses part of the tire/brake capacity even at constant speed.
    // Apply the same fraction to the planned limit before reserving grip for the final stop.
    float reserve = 1.0f;
    if (uphill < 0.0f) reserve = capacity > 0.0f ? std::max(0.0f, 1.0f + uphill / capacity) : 0.0f;
    return {
        .distance = routeDistance + along,
        .speed = std::min({curveSpeed, wheelLimit, terrainSpeedLimit(slopeSquared)}),
        .acceleration = std::min(longitudinalGrip, drive.motorAcceleration) - uphill,
        .deceleration = deceleration,
        .finishDeceleration = finishBrakeShare * std::clamp(deceleration, 0.0f, pointDeceleration() * reserve),
    };
}

std::optional<Rover::PointBraking> Rover::estimatePointBraking(const PointLeg& approach, float speed,
                                                              std::optional<float> curvature) const {
    const float wheelLimit = wheelSpeedLimit(approach.curvature);
    const float curveWheelLimit = curvature ? wheelSpeedLimit(*curvature) : 0.0f;
    PointBraking braking;
    for (;;) {
        const auto start = approach.positionAt(braking.distance);
        const float heading = approach.headingAt(braking.distance);
        const float targetSpeed = curvature
            ? pointSpeedSample({start, heading, 0.0f, *curvature}, 0.0f, 0.0f, curveWheelLimit).speed
            : settings_.autopilot.stopSpeed;
        if (speed <= targetSpeed) return braking;
        if (braking.distance >= approach.length) return std::nullopt;

        const float step = std::min(0.5f, approach.length - braking.distance);
        const auto sample = pointSpeedSample(approach, braking.distance, 0.0f, wheelLimit);
        const auto next = pointSpeedSample(approach, braking.distance + step, 0.0f, wheelLimit);
        const float deceleration = std::min(sample.deceleration, next.deceleration);
        if (deceleration > 0.0f) {
            const float distanceToSpeed = (speed * speed - targetSpeed * targetSpeed) / (2.0f * deceleration);
            if (distanceToSpeed <= step) {
                braking.distance += distanceToSpeed;
                braking.seconds += 2.0f * distanceToSpeed / (speed + targetSpeed);
                return braking;
            }
        }
        const float newSpeed = std::sqrt(std::max(0.0f, speed * speed - 2.0f * deceleration * step));
        braking.distance += step;
        braking.seconds += 2.0f * step / (speed + newSpeed);
        speed = newSpeed;
    }
}

bool Rover::profilePointRoute(PointRoute& route, float speed) const {
    const float limit = mapLimit();
    if (route.legCount == 0 || !std::isfinite(route.seconds)) return false;

    auto& samples = route.speeds;
    float distance = 0.0f;
    for (std::size_t index = 0; index < route.legCount; ++index) {
        const auto& leg = route.legs[index];
        if (!leg.fitsMap(limit)) return false;
        const float wheelLimit = wheelSpeedLimit(leg.curvature);
        const auto steps = static_cast<int>(std::clamp(std::ceil(leg.length / 0.75f), 2.0f, 256.0f));
        for (int step = 0; step <= steps; ++step) {
            const float along = leg.length * (static_cast<float>(step) / steps);
            const auto sample = pointSpeedSample(leg, along, distance, wheelLimit);
            if (!samples.empty() && sample.distance <= samples.back().distance) {
                auto& join = samples.back();
                join.speed = std::min(join.speed, sample.speed);
                join.acceleration = std::min(join.acceleration, sample.acceleration);
                join.deceleration = std::min(join.deceleration, sample.deceleration);
                join.finishDeceleration = std::min(join.finishDeceleration, sample.finishDeceleration);
            } else {
                samples.push_back(sample);
            }
        }
        distance += leg.length;
    }

    // Work back from the stop and turns, then integrate the time using the actual entry speed.
    const auto& finish = route.legs[route.legCount - 1];
    const auto end = finish.positionAt(finish.length);
    const auto slope = terrain_.sample(end.x, end.y).gradient;
    const float uphill = std::clamp(glm::dot(slope, forwardAt(finish.headingAt(finish.length))), 0.0f, 1.0f);
    const float finishGain = settings_.autopilot.approachSpeedGain * std::lerp(0.65f, 1.0f, uphill);
    for (auto& sample : samples) {
        sample.speed = std::min(sample.speed, finishGain * (samples.back().distance - sample.distance));
    }
    samples.back().speed = 0.0f;
    for (std::size_t index = samples.size() - 1; index > 0; --index) {
        const auto next = samples[index];
        auto& current = samples[index - 1];
        float deceleration = std::min(current.deceleration, next.deceleration);
        if (routeIndex_ + 1 == route_.size()) {
            deceleration = std::min({deceleration, current.finishDeceleration, next.finishDeceleration});
        }
        const float brakeSpeedSquared = next.speed * next.speed + 2.0f * deceleration * (next.distance - current.distance);
        if (brakeSpeedSquared < 0.0f) return false;
        const float brakeSpeed = std::sqrt(brakeSpeedSquared);
        current.speed = std::min(current.speed, brakeSpeed);
    }
    for (std::size_t index = 1; index < samples.size(); ++index) {
        const auto previous = samples[index - 1];
        const auto current = samples[index];
        const float step = current.distance - previous.distance;
        const float deceleration = std::min(current.deceleration, previous.deceleration);
        const float acceleration = std::min(current.acceleration, previous.acceleration);
        const float acceleratedSquared = speed * speed + 2.0f * acceleration * step;
        if (acceleratedSquared < 0.0f) return false;
        const float accelerated = std::sqrt(acceleratedSquared);
        const float braked = std::sqrt(std::max(0.0f, speed * speed - 2.0f * deceleration * step));
        const float next = std::max(braked, std::min(accelerated, current.speed));
        if (speed + next <= 0.0f) return false;
        route.seconds += 2.0f * step / (speed + next);
        speed = next;
    }
    return speed <= settings_.autopilot.stopSpeed && std::isfinite(route.seconds);
}

std::optional<Rover::PointRoute> Rover::planPointRoute() const {
    constexpr float timeTie = 0.5f;
    constexpr float minLegLength = 0.0001f;
    const auto& drive = settings_.drive;
    const auto& autopilot = settings_.autopilot;
    const auto position = groundPosition();
    const auto goal = *destination_;
    const float heading = yaw();
    const auto forward = forwardAt(heading);
    const auto right = rightOf(forward);
    const auto delta = goal - position;
    const float distance = glm::length(delta);
    const float speed = groundSpeed();
    const float maxCurvature = pointMaxCurvature();
    if (pointDeceleration() <= 0.0f) return std::nullopt;

    auto pivot = planPointPivot();
    const float headingError = std::abs(std::remainder(bearingTo(delta) - heading, fullCircle));
    if (pivot && speed < autopilot.stopSpeed && headingError > pointPivotTolerance(distance)) return pivot;

    const auto addLeg = [](PointRoute& route, PointLeg leg) {
        if (leg.length > minLegLength) route.legs[route.legCount++] = leg;
    };
    std::vector<PointRoute> rolling;
    const auto considerRolling = [&](PointRoute route, float curvature) {
        if (curvature != 0.0f) route.maneuver = curvature > 0.0f ? PointManeuver::rightArc : PointManeuver::leftArc;
        if (pointFailures_[static_cast<std::size_t>(route.maneuver)]) return;
        if (route.legCount > 0) {
            route.seconds = steeringTime(route.legs.front().curvature);
            if (profilePointRoute(route, speed)) rolling.push_back(std::move(route));
        }
    };

    const glm::vec2 velocity{velocity_.x, velocity_.z};
    if (glm::dot(velocity, forward) >= -autopilot.stopSpeed) {
        // A direct approach can use a very shallow curve instead of an abrupt steer into a tight arc.
        const float ahead = glm::dot(delta, forward);
        const float across = glm::dot(delta, right);
        if (ahead > 0.0f) {
            const float curvature = 2.0f * across / (distance * distance);
            const float arcSpeed = pointSpeedSample({position, heading, 0.0f, curvature}, 0.0f, 0.0f,
                                                    wheelSpeedLimit(curvature)).speed;
            PointRoute direct;
            if (std::abs(across) <= autopilot.arrivalTolerance * 0.25f) {
                addLeg(direct, {position, bearingTo(delta), distance});
                considerRolling(std::move(direct), 0.0f);
            } else if (std::abs(curvature) <= maxCurvature && speed <= arcSpeed) {
                addLeg(direct, {position, heading, 2.0f * std::atan2(across, ahead) / curvature, curvature});
                considerRolling(std::move(direct), curvature);
            }
        }

        const float comfortable = speed > 0.0f ? drive.corneringAcceleration / (speed * speed) : maxCurvature;
        const float limit = mapLimit();
        const PointLeg straight{position, heading, availableDistance(position, forward, 3.0f * limit, limit)};
        for (const float side : {1.0f, -1.0f}) {
            const float rollingCurvature = std::min(maxCurvature, comfortable);
            const auto considerArc = [&](PointLeg approach, float magnitude) {
                const float curvature = side * magnitude;
                const auto braking = estimatePointBraking(approach, speed, curvature);
                if (!braking || (approach.brakeForTurn && braking->distance <= minLegLength)) return;
                approach.length = braking->distance;
                const auto arcStart = approach.positionAt(approach.length);
                const float arcHeading = approach.headingAt(approach.length);
                const auto arcForward = forwardAt(arcHeading);
                const auto target = goal - arcStart;

                // In units of the radius, the turn centre is one unit to the inside of the heading.
                const double along = static_cast<double>(glm::dot(target, arcForward)) * magnitude;
                const double across = static_cast<double>(glm::dot(target, rightOf(arcForward))) * curvature;
                const double tangentSquared = along * along + across * (across - 2.0);
                if (tangentSquared < 0.0) return;
                double sweep = std::atan2(across - 1.0, along) + std::atan2(1.0, std::sqrt(tangentSquared));
                if (sweep < 0.0) sweep += 2.0 * std::numbers::pi_v<double>;
                const PointLeg arc{arcStart, arcHeading, static_cast<float>(sweep / magnitude), curvature};
                if (!arc.fitsMap(limit) || (approach.brakeForTurn && arc.length <= minLegLength)) return;
                const auto end = arc.positionAt(arc.length);
                PointRoute route;
                addLeg(route, approach);
                addLeg(route, arc);
                addLeg(route, {end, arc.headingAt(arc.length), glm::length(goal - end)});
                considerRolling(std::move(route), curvature);
            };
            if (maxCurvature <= 0.0f) break;
            considerArc(straight, maxCurvature);
            if (rollingCurvature < maxCurvature) {
                considerArc(straight, std::sqrt(rollingCurvature * maxCurvature));
                considerArc(straight, rollingCurvature);

                // Start steering while braking, with a gentler curve into the tight turn.
                PointLeg entrance{position, heading, 0.0f, side * (0.75f * brakingTurnShare) * rollingCurvature, true};
                const float entrySpeed = pointSpeedSample(entrance, 0.0f, 0.0f, wheelSpeedLimit(entrance.curvature)).speed;
                const float speedRatio = std::min(1.0f, entrySpeed / speed);
                entrance.curvature *= speedRatio * speedRatio;
                if (entrance.curvature != 0.0f) {
                    entrance.length = std::min(3.0f * limit, quarterTurn / std::abs(entrance.curvature));
                    considerArc(entrance, maxCurvature);
                }
            }
        }
    }

    float bestTime = pivot ? pivot->seconds : std::numeric_limits<float>::infinity();
    for (const auto& route : rolling) bestTime = std::min(bestTime, route.seconds);
    const auto excursion = [&](const PointRoute& route, float direction) {
        const float goalProjection = std::max(0.0f, glm::dot(delta, forwardAt(direction)));
        float distance = 0.0f;
        for (std::size_t index = 0; index < route.legCount; ++index) {
            distance = std::max(distance, route.legs[index].furthestAlong(position, direction) - goalProjection);
        }
        return distance;
    };
    auto best = rolling.end();
    float bestExcursion = std::numeric_limits<float>::infinity();
    for (auto route = rolling.begin(); route != rolling.end(); ++route) {
        if (route->seconds > bestTime + timeTie) continue;
        const float footprint = excursion(*route, heading) + excursion(*route, heading + quarterTurn)
                              + excursion(*route, heading - quarterTurn);
        if (best == rolling.end() || footprint < bestExcursion ||
            (footprint == bestExcursion && route->seconds < best->seconds)) {
            best = route;
            bestExcursion = footprint;
        }
    }
    if (best != rolling.end()) return std::move(*best);
    return pivot;
}

std::optional<Rover::PointRoute> Rover::planPointPivot() const {
    const auto& autopilot = settings_.autopilot;
    const float maxRate = std::min(autopilot.maxPivotRate, wheelSpeedLimit(0.0f, true));
    if (maxRate <= 0.0f || pointFailures_[static_cast<std::size_t>(PointManeuver::pivot)]) return std::nullopt;
    const auto position = groundPosition();
    const glm::vec2 velocity{velocity_.x, velocity_.z};
    const float velocityHeading = bearingTo(velocity);
    const float limit = mapLimit();
    const PointLeg approach{position, velocityHeading, availableDistance(position, forwardAt(velocityHeading), 3.0f * limit, limit)};
    const auto braking = estimatePointBraking(approach, glm::length(velocity), std::nullopt);
    if (!braking) return std::nullopt;
    const auto stop = approach.positionAt(braking->distance);
    const auto fromStop = *destination_ - stop;
    const float driveDistance = glm::length(fromStop);
    const float bearing = bearingTo(fromStop);
    const float error = std::abs(std::remainder(bearing - yaw(), fullCircle));
    const float tolerance = pointPivotTolerance(driveDistance);
    const float saturatedAngle = maxRate / autopilot.pivotGain;
    const float saturatedTime = std::max(0.0f, error - std::max(tolerance, saturatedAngle)) / maxRate;
    const float proportionalTime = std::log(std::max(tolerance, std::min(error, saturatedAngle)) / tolerance) / autopilot.pivotGain;
    const auto slope = terrain_.sample(stop.x, stop.y).gradient;
    const float turnTime = (saturatedTime + proportionalTime) * (1.0f + autopilot.slopeSpeedReduction * glm::dot(slope, slope));
    float straighten = 0.0f;
    const float steeringRate = settings_.drive.steeringRate;
    if (steeringRate > 0.0f) {
        for (std::size_t wheel = 0; wheel < wheels_.size(); ++wheel) {
            straighten = std::max(straighten, std::abs(wheelDrive(wheel, 0.0f, true).steering) / steeringRate);
        }
    }
    PointRoute pivot;
    pivot.maneuver = PointManeuver::pivot;
    pivot.seconds = braking->seconds + steeringTime(0.0f, true) + turnTime + straighten;
    if (driveDistance <= 0.0001f) return std::nullopt;
    pivot.legs[0] = {stop, bearing, driveDistance};
    pivot.legCount = 1;
    if (!profilePointRoute(pivot, 0.0f)) return std::nullopt;
    return pivot;
}

void Rover::usePointRoute(PointRoute route) {
    pointAction_ = route.maneuver == PointManeuver::pivot ? PointAction::pivot : PointAction::drive;
    pointSecondsLeft_ = std::max(10.0f, 3.0f * route.seconds + 4.0f);
    pointRoute_ = std::move(route);
    pointLeg_ = 0;
    pointLegStart_ = 0.0f;
    pointProgress_ = 0.0f;
    pointProgressCheckpoint_ = 0.0f;
    pointStallSeconds_ = 0.0f;
}

bool Rover::advancePointRoute(float seconds) {
    const auto position = groundPosition();
    const auto& route = pointRoute_;
    float along = route.legs[pointLeg_].project(position, pointProgress_ - pointLegStart_);
    while (pointLeg_ + 1 < route.legCount && along >= route.legs[pointLeg_].length) {
        pointLegStart_ += route.legs[pointLeg_].length;
        ++pointLeg_;
        along = route.legs[pointLeg_].project(position, 0.0f);
    }
    const auto& leg = route.legs[pointLeg_];
    const float projected = std::clamp(along, 0.0f, leg.length);
    const float deviation = glm::length(position - leg.positionAt(projected));
    if (deviation > std::max(0.75f, settings_.autopilot.minLookahead)) return false;
    if (pointLeg_ + 1 == route.legCount && along >= leg.length &&
        glm::dot(*destination_ - position, forwardAt(yaw())) <= 0.0f) {
        return false;
    }

    pointProgress_ = std::max(pointProgress_, pointLegStart_ + projected);
    const float remaining = pointRoute_.speeds.back().distance - pointProgress_;
    const float progressInterval = std::clamp(0.1f * remaining, 0.01f, 0.25f);
    if (pointProgress_ - pointProgressCheckpoint_ >= progressInterval) {
        pointProgressCheckpoint_ = pointProgress_;
        pointStallSeconds_ = 0.0f;
    } else {
        pointStallSeconds_ += seconds;
    }
    return pointStallSeconds_ < 3.0f || groundSpeed() > settings_.autopilot.stopSpeed;
}

Rover::DriveInput Rover::followPointRoute() const {
    const auto& route = pointRoute_;
    const auto& autopilot = settings_.autopilot;
    const float speed = groundSpeed();
    const auto position = groundPosition();
    const float distanceToGoal = glm::length(*destination_ - position);
    const float lookAhead = std::clamp(speed * 0.75f, autopilot.minLookahead, autopilot.maxLookahead);
    const auto& currentLeg = route.legs[pointLeg_];
    const float legCurvature = std::abs(currentLeg.curvature);
    const float arcLookAhead = legCurvature > 0.0f ? std::min(lookAhead, 1.2f / legCurvature) : lookAhead;
    float along = pointProgress_ - pointLegStart_ + arcLookAhead;
    std::size_t legIndex = pointLeg_;
    while (legIndex + 1 < route.legCount && along > route.legs[legIndex].length) {
        along -= route.legs[legIndex++].length;
    }
    const auto& leg = route.legs[legIndex];
    const auto aim = along < leg.length ? leg.positionAt(along) : *destination_;
    const auto delta = aim - position;
    const float heading = yaw();
    const float desiredCurvature = 2.0f * glm::dot(delta, rightOf(forwardAt(heading))) / std::max(0.000001f, glm::dot(delta, delta));
    const float maxCurvature = pointMaxCurvature();
    const float curvature = std::clamp(desiredCurvature, -maxCurvature, maxCurvature);

    const auto& samples = route.speeds;
    // Request the turn's entry speed as soon as the approach to a tighter leg starts.
    const bool approachingTighterTurn = pointLeg_ + 1 < route.legCount
        && legCurvature < std::abs(route.legs[pointLeg_ + 1].curvature);
    const float sampleDistance = approachingTighterTurn ? pointLegStart_ + currentLeg.length
        : std::clamp(samples.back().distance - distanceToGoal, 0.0f, pointProgress_);
    const auto next = std::lower_bound(samples.begin() + 1, samples.end(), sampleDistance,
        [](PointRoute::SpeedSample sample, float value) { return sample.distance < value; });
    if (next == samples.end()) return {};
    const auto previous = next - 1;
    const float fraction = (sampleDistance - previous->distance) / (next->distance - previous->distance);
    const float profileSpeed = std::lerp(previous->speed, next->speed, fraction);
    const float distanceLeft = std::max(distanceToGoal, samples.back().distance - pointProgress_);
    const auto limits = pointSpeedSample({position, heading, 0.0f, curvature}, 0.0f, 0.0f, wheelSpeedLimit(curvature));
    float targetSpeed = std::min({profileSpeed, limits.speed, autopilot.approachSpeedGain * distanceLeft});
    if (routeIndex_ + 1 == route_.size()) {
        targetSpeed = std::min(targetSpeed, std::sqrt(2.0f * limits.finishDeceleration * distanceLeft));
    }
    return {.speed = targetSpeed, .curvature = curvature};
}

Rover::DriveInput Rover::correctPointOvershoot(float seconds) {
    const auto& autopilot = settings_.autopilot;
    const auto position = groundPosition();
    const auto delta = *destination_ - position;
    const float distance = glm::length(delta);
    const auto forward = forwardAt(yaw());
    const auto brake = [&] {
        pointAction_ = PointAction::brakeForPlan;
        motion_ = RoverMotion::braking;
        return DriveInput{};
    };
    if (distance > maxCorrectionDistance || glm::dot(delta, forward) >= 0.0f) return brake();

    // Trace the arc in the direction of travel. Steering curvature changes sign in reverse.
    const float limit = pointMaxCurvature();
    const float curvature = std::clamp(2.0f * glm::dot(delta, rightOf(forward)) / (distance * distance),
                                       -limit, limit);
    PointLeg reverse{position, bearingTo(-forward), 0.0f, -curvature};
    reverse.length = reverse.project(*destination_, 0.0f);
    if (reverse.length <= 0.0f || reverse.length > maxCorrectionDistance || !reverse.fitsMap(mapLimit()) ||
        glm::distance(reverse.positionAt(reverse.length), *destination_) >= autopilot.arrivalTolerance) return brake();

    if (pointAction_ == PointAction::brakeForCorrection) {
        pointAction_ = PointAction::reverseCorrection;
        pointCorrectionUsed_ = true;
        correctionDistance_ = 0.0f;
        pointProgressCheckpoint_ = distance;
        pointStallSeconds_ = 0.0f;
    } else {
        correctionDistance_ += groundSpeed() * seconds;
    }
    if (pointProgressCheckpoint_ - distance >= 0.01f) {
        pointProgressCheckpoint_ = distance;
        pointStallSeconds_ = 0.0f;
    } else {
        pointStallSeconds_ += seconds;
    }
    if (pointStallSeconds_ >= 3.0f || correctionDistance_ >= maxCorrectionDistance) return brake();
    const float remaining = std::min(distance, maxCorrectionDistance - correctionDistance_);
    const auto limits = pointSpeedSample(reverse, 0.0f, 0.0f, wheelSpeedLimit(curvature));
    // Leave room for sideways slip and steering transients on uneven ground.
    const float speed = std::min({0.9f * maxCorrectionSpeed, limits.speed, autopilot.approachSpeedGain * remaining,
                                  std::sqrt(2.0f * limits.finishDeceleration * remaining)});
    motion_ = RoverMotion::moving;
    return {.speed = groundSpeed() < maxCorrectionSpeed ? -speed : 0.0f, .curvature = curvature};
}

Rover::DriveInput Rover::pointInput(float seconds, bool stopped, float turnSpeed) {
    constexpr int maxReplans = 6;
    if (pointAction_ == PointAction::brakeForCorrection || pointAction_ == PointAction::reverseCorrection) {
        if (pointAction_ == PointAction::brakeForCorrection && !stopped) return {};
        return correctPointOvershoot(seconds);
    }
    if (pointAction_ == PointAction::brakeForPlan) {
        if (!stopped) return {};
        pointAction_ = PointAction::plan;
    }

    pointSecondsLeft_ -= seconds;
    if (pointAction_ != PointAction::plan &&
        ((pointAction_ == PointAction::drive && !advancePointRoute(seconds)) || pointSecondsLeft_ <= 0.0f)) {
        const auto position = groundPosition();
        if (glm::length(position - pointFailurePosition_) >= settings_.autopilot.minLookahead) {
            pointFailurePosition_ = position;
            pointFailures_.fill(false);
        }
        pointFailures_[static_cast<std::size_t>(pointRoute_.maneuver)] = true;
        pointAction_ = PointAction::plan;
    }
    if (pointAction_ == PointAction::plan) {
        if (pointReplans_++ >= maxReplans) {
            finishDrive(true);
            if (!stopped) {
                pending_ = RoverOrder{};
                motion_ = RoverMotion::braking;
            }
            return {};
        }
        auto route = planPointRoute();
        if (!route) {
            if (stopped) {
                finishDrive(true);
            } else {
                pointAction_ = PointAction::brakeForPlan;
                motion_ = RoverMotion::braking;
            }
            return {};
        }
        usePointRoute(std::move(*route));
        if (pointAction_ == PointAction::pivot) motion_ = RoverMotion::braking;
    }

    if (pointAction_ == PointAction::pivot) {
        if (motion_ != RoverMotion::turning && !stopped) return {};
        const auto position = groundPosition();
        const auto delta = *destination_ - position;
        const float distance = glm::length(delta);
        const float heading = bearingTo(delta);
        const float angle = std::remainder(heading - yaw(), fullCircle);
        const auto& autopilot = settings_.autopilot;
        const float tolerance = pointPivotTolerance(distance);
        const float resumeRate = std::min(autopilot.routeResumeYawRate, autopilot.pivotGain * tolerance);
        if (std::abs(angle) > tolerance || turnSpeed > resumeRate) {
            motion_ = RoverMotion::turning;
            const float limit = wheelSpeedLimit(0.0f, true);
            return {.pivotRate = std::clamp(pivotRate(angle, autopilot), -limit, limit)};
        }

        // Braking can finish at a different point than predicted, so fit the final leg from here.
        PointRoute straight;
        straight.legs[0] = {position, heading, distance};
        straight.legCount = 1;
        if (!profilePointRoute(straight, groundSpeed())) {
            pointAction_ = PointAction::plan;
            return {};
        }
        usePointRoute(std::move(straight));
    }

    motion_ = RoverMotion::moving;
    return followPointRoute();
}

void Rover::finishDrive(bool failed) {
    if (destination_ && !moveAxis_) {
        routeFailed_ = failed;
        if (!failed) {
            route_.clear();
            routeIndex_ = 0;
        }
    }
    if (trackTarget_) mastAim_.reset();
    destination_.reset();
    moveAxis_.reset();
    resetPointPlan();
    motion_ = RoverMotion::idle;
    if (alignViewWithRoute_) {
        auto& mast = cameraLooks_.front();
        mast.target.x = mast.angles.x;
        mast.rate.x = 0.0f;
        alignViewWithRoute_ = false;
    }
}

Rover::DriveInput Rover::automaticInput(float seconds) {
    if (paused_) return {};
    const auto& autopilot = settings_.autopilot;
    const float turnSpeed = std::abs(yawRate());
    const float currentSpeed = groundSpeed();
    const bool stopped = currentSpeed < autopilot.stopSpeed && turnSpeed < autopilot.stopYawRate;
    if (pending_) {
        if (stopped) {
            const auto order = *pending_;
            pending_.reset();
            begin(order);
        }
        return {};
    }

    if (!destination_) {
        if (motion_ != RoverMotion::turning) return {};
        if (std::abs(remainingTurn_) < autopilot.turnTolerance) {
            if (stopped) motion_ = RoverMotion::idle;
            return {.pivotRate = 0.0f};
        }
        return {.pivotRate = pivotRate(remainingTurn_, autopilot)};
    }

    const auto position = groundPosition();
    // Hand off to the next goal before the final stop. Replan from the actual entry speed.
    constexpr float waypointRadius = 1.0f;
    while (!moveAxis_ && routeIndex_ + 1 < route_.size() &&
           glm::length(*destination_ - position) <= std::max(waypointRadius, autopilot.arrivalTolerance)) {
        destination_ = route_[++routeIndex_];
        pointCorrectionUsed_ = false;
        resetPointPlan();
        motion_ = RoverMotion::moving;
    }
    const auto delta = *destination_ - position;
    const float progress = moveAxis_ ? glm::dot(delta, *moveAxis_) : glm::length(delta);
    const float distance = std::abs(progress);
    // Only a forward approach to the last waypoint can arm a correction. A new
    // destination behind the rover still uses the normal route planner.
    if (!moveAxis_ && pointAction_ == PointAction::drive && !pointCorrectionUsed_ &&
        routeIndex_ + 1 == route_.size() && pointLeg_ + 1 == pointRoute_.legCount &&
        distance <= maxCorrectionDistance &&
        (distance < autopilot.arrivalTolerance || glm::dot(delta, forwardAt(yaw())) <= 0.0f)) {
        pointAction_ = PointAction::brakeForCorrection;
        motion_ = RoverMotion::braking;
    }
    if (distance < autopilot.arrivalTolerance) {
        if (stopped) {
            finishDrive();
        } else if (!moveAxis_ && pointAction_ != PointAction::brakeForCorrection) {
            pointAction_ = PointAction::brakeForPlan;
            motion_ = RoverMotion::braking;
        }
        return {};
    }
    if (!moveAxis_) return pointInput(seconds, stopped, turnSpeed);

    const float direction = std::copysign(1.0f, progress);
    // Keep a useful steering lookahead for a distance order as it approaches its finish line.
    const auto aim = delta + *moveAxis_ * (direction * std::max(0.0f, autopilot.moveFinishLookahead - distance));
    const float bearing = std::atan2(direction * aim.x, -direction * aim.y);
    const float angle = std::remainder(bearing - yaw(), fullCircle);
    const bool turning = motion_ == RoverMotion::turning;
    const float headingTolerance = turning ? autopilot.routeResumeAngle : autopilot.routeReorientAngle;
    if (std::abs(angle) > headingTolerance || (turning && turnSpeed > autopilot.routeResumeYawRate)) {
        if (!turning && !stopped) return {};
        motion_ = RoverMotion::turning;
        return {.pivotRate = pivotRate(angle, autopilot)};
    }

    motion_ = RoverMotion::moving;
    const auto& drive = settings_.drive;
    const float lookAhead = std::clamp(distance, autopilot.minLookahead, autopilot.maxLookahead);
    const float curvature = std::clamp(direction * 2.0f * std::sin(angle) / lookAhead, -drive.maxCurvature, drive.maxCurvature);
    const float plannedDeceleration = autopilot.plannedDeceleration;
    const auto travel = direction * forwardAt(yaw());
    const float preview = std::min(distance, autopilot.slopePreviewDistance + currentSpeed * currentSpeed / (2.0f * plannedDeceleration));
    float slopeSquared = 0.0f;
    for (int index = 0; index < autopilot.slopeSamples; ++index) {
        const float fraction = static_cast<float>(index) / (autopilot.slopeSamples - 1);
        const auto ahead = position + travel * (preview * fraction);
        const auto slope = terrain_.sample(ahead.x, ahead.y).gradient;
        slopeSquared = std::max(slopeSquared, glm::dot(slope, slope));
    }
    const float terrainSpeed = terrainSpeedLimit(slopeSquared);
    const float speed = std::min({corneringSpeed(curvature, drive), terrainSpeed,
                                  std::sqrt(2.0f * plannedDeceleration * distance), autopilot.approachSpeedGain * distance});
    return {.speed = direction * speed, .curvature = curvature};
}

#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <glm/common.hpp>
#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace {
constexpr float fullCircle = 2.0f * std::numbers::pi_v<float>;
constexpr glm::vec3 worldUp{0.0f, 1.0f, 0.0f};

glm::vec2 forwardAt(float yaw) { return {std::sin(yaw), -std::cos(yaw)}; }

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
    return {-settings.pitchLimit, settings.pitchLimit};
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

glm::mat4 Rover::projection(float aspect) const {
    const auto& camera = settings_.camera;
    auto projection = glm::perspectiveRH_ZO(verticalFov(camera), aspect, camera.nearClip, camera.farClip);
    projection[1][1] *= -1.0f;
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
             std::optional<RoverWheels> wheels, RoverCameraRig cameras, std::optional<RoverSuspensionRig> suspension)
    : terrain_(terrain), settings_(settings), chassis_(chassis), wheels_(wheels ? *wheels : wheelsFromAxles(chassis)),
      cameras_(cameras), suspension_(suspension), cameraLooks_{CameraLook{.angles = {0.0f, settings.camera.mastInitialPitch}},
                                     CameraLook{.angles = {0.0f, settings.camera.hazardInitialPitch}},
                                     CameraLook{.angles = {0.0f, settings.camera.hazardInitialPitch}},
                                     CameraLook{.angles = {0.0f, settings.camera.debugInitialPitch}}},
      centerOfMass_(0.0f, settings.physics.centerOfMassHeight,
                    (chassis.axles[0].y + chassis.axles[1].y + chassis.axles[2].y) / 3.0f) {
    initializePhysics();
}

float Rover::mapLimit() const { return Terrain::halfSize - settings_.physics.mapEdgeMargin; }

void Rover::start(RoverOrder order, RoverCamera camera) {
    if (order.kind == OrderKind::tilt) {
        begin(order);
        return;
    }
    const bool isPoint = order.kind == OrderKind::point;
    const bool alignMast = isPoint && camera == RoverCamera::mast;
    if (order.kind == OrderKind::stop) {
        auto& look = cameraLooks_[static_cast<std::size_t>(camera)];
        look.target = look.angles;
        look.rate = glm::vec2(0.0f);
    }
    if (alignViewWithRoute_ || alignMast) {
        auto& mast = cameraLooks_.front();
        mast.target.x = mast.angles.x;
        mast.rate.x = 0.0f;
    }
    pending_ = order;
    alignViewWithRoute_ = alignMast;
    const float limit = mapLimit();
    destination_ = isPoint ? std::optional(glm::clamp(order.point, -limit, limit)) : std::nullopt;
    moveAxis_.reset();
    remainingTurn_ = 0.0f;
    motion_ = RoverMotion::braking;
}

void Rover::look(RoverCamera camera, glm::vec2 mouseDelta) {
    const auto& settings = settings_.camera;
    const float maxLead = settings.mouseMaxLead;
    auto& [angles, target, rate] = cameraLooks_[static_cast<std::size_t>(camera)];
    if (mouseDelta.x != 0.0f) {
        if (camera == RoverCamera::mast && alignViewWithRoute_) {
            alignViewWithRoute_ = false;
            rate.x -= yawRate();
        }
        const float pendingYaw = std::remainder(target.x - angles.x, fullCircle);
        target.x = angles.x + std::clamp(pendingYaw + mouseDelta.x * settings.mouseSensitivity, -maxLead, maxLead);
    }
    const auto limits = cameraPitchLimits(camera, settings);
    target.y = std::clamp(target.y - mouseDelta.y * settings.mouseSensitivity, std::max(limits.x, angles.y - maxLead),
                          std::min(limits.y, angles.y + maxLead));
}

void Rover::updateLook(RoverCamera camera, RadioSticks radio, float previousYaw, float seconds) {
    const auto& settings = settings_.camera;
    auto& [angles, target, rate] = cameraLooks_[static_cast<std::size_t>(camera)];
    if (alignViewWithRoute_ && destination_) {
        // World-space yaw keeps camera aiming independent of chassis rotation.
        float cameraYaw = previousYaw + angles.x;
        const auto delta = *destination_ - groundPosition();
        if (glm::dot(delta, delta) > 0.000001f) {
            const float bearing = std::atan2(delta.x, -delta.y);
            const float targetYaw = cameraYaw + std::remainder(bearing - cameraYaw, fullCircle);
            cameraYaw = moveCameraAxis(cameraYaw, targetYaw, rate.x, settings.maxYawRate, settings.lookAcceleration, seconds);
        }
        angles.x = std::remainder(cameraYaw - yaw(), fullCircle);
        target.x = angles.x;
    } else if (radio.lookRight != 0.0f) {
        angles.x = std::remainder(angles.x + radio.lookRight * settings.radioLookSpeed * seconds, fullCircle);
        target.x = angles.x;
        rate.x = 0.0f;
    } else {
        const float targetYaw = angles.x + std::remainder(target.x - angles.x, fullCircle);
        angles.x = std::remainder(moveCameraAxis(angles.x, targetYaw, rate.x, settings.maxYawRate,
                                                settings.lookAcceleration, seconds), fullCircle);
    }

    const auto limits = cameraPitchLimits(camera, settings);
    if (radio.lookUp != 0.0f) {
        angles.y = std::clamp(angles.y + radio.lookUp * settings.radioLookSpeed * seconds, limits.x, limits.y);
        target.y = angles.y;
        rate.y = 0.0f;
    } else {
        const float pitch = moveCameraAxis(angles.y, target.y, rate.y, settings.maxPitchRate, settings.lookAcceleration, seconds);
        angles.y = std::clamp(pitch, limits.x, limits.y);
        if (pitch != angles.y) rate.y = 0.0f;
    }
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

glm::mat4 Rover::cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const {
    const auto angles = cameraLooks_[static_cast<std::size_t>(camera)].angles;
    if (camera == RoverCamera::debug) return debugView(chassis, angles, aspect);
    if (camera == RoverCamera::mast) {
        const glm::vec3 eye(chassis * glm::vec4(chassis_.cameraMount, 1.0f));
        const auto heading = forwardAt(yaw() + angles.x) * std::cos(angles.y);
        return glm::lookAtRH(eye, eye + glm::vec3(heading.x, std::sin(angles.y), heading.y), worldUp);
    }
    const bool rear = camera == RoverCamera::rear;
    const auto& mount = rear ? cameras_.rearMount : cameras_.frontMount;
    const glm::vec3 eye(chassis * glm::vec4(mount, 1.0f));
    const auto heading = forwardAt(angles.x) * ((rear ? -1.0f : 1.0f) * std::cos(angles.y));
    const glm::vec3 direction(chassis * glm::vec4(heading.x, std::sin(angles.y), heading.y, 0.0f));
    return glm::lookAtRH(eye, eye + direction, glm::vec3(chassis[1]));
}

glm::mat4 Rover::view(RoverCamera camera, float aspect) const {
    return cameraView(chassisTransform(), camera, aspect);
}

RoverFrame Rover::update(DriveMode mode, RadioSticks radio, float seconds, RoverCamera camera, float aspect) {
    const float previousSpeed = groundSpeed();
    const bool manual = mode == DriveMode::manual;
    const bool mast = camera == RoverCamera::mast;
    if (alignViewWithRoute_ && (mode != DriveMode::point || !mast || radio.lookRight != 0.0f)) {
        alignViewWithRoute_ = false;
        cameraLooks_.front().rate.x = 0.0f;
    }
    if (seconds > 0.0f) {
        const float maxPhysicsStep = 1.0f / settings_.physics.stepHz;
        const auto steps = static_cast<int>(std::ceil(seconds / maxPhysicsStep));
        const float step = seconds / static_cast<float>(steps);
        for (int index = 0; index < steps; ++index) {
            const float previousYaw = yaw();
            const bool holdMast = mast && pending_ && pending_->kind == OrderKind::stop;
            const auto input = manual && motion_ == RoverMotion::idle ? manualInput(radio) : automaticInput();
            updatePhysics(input, step);
            const float rotation = std::remainder(yaw() - previousYaw, fullCircle);
            if (motion_ == RoverMotion::turning && !destination_) remainingTurn_ -= rotation;
            if (holdMast) {
                auto& look = cameraLooks_.front();
                look.angles.x = std::remainder(look.angles.x - rotation, fullCircle);
                look.target.x = std::remainder(look.target.x - rotation, fullCircle);
            }
            updateLook(camera, radio, previousYaw, step);
        }
    }
    const float speed = groundSpeed();
    const float acceleration = seconds > 0.0f ? (speed - previousSpeed) / seconds : 0.0f;
    const auto chassis = chassisTransform();
    const auto activeView = cameraView(chassis, camera, aspect);
    RoverFrame frame{activeView, projection(aspect), chassis, {}, {}, {
        .position = groundPosition(),
        .yaw = yaw(),
        .cameraYaw = std::atan2(-activeView[0][2], activeView[2][2]),
        .camera = camera,
        .speed = speed,
        .acceleration = acceleration,
        .relativeAltitude = chassis[3].y - spawnHeight_,
        .motion = motion_,
        .destination = destination_,
    }};
    setRunningGearTransforms(frame);
    return frame;
}

Rover::DriveInput Rover::manualInput(RadioSticks radio) const {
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
    case OrderKind::turn:
        remainingTurn_ = order.amount;
        motion_ = RoverMotion::turning;
        break;
    case OrderKind::tilt: {
        auto& mast = cameraLooks_.front();
        const float pitchLimit = settings_.camera.pitchLimit;
        mast.target.y = std::clamp(mast.angles.y + order.amount, -pitchLimit, pitchLimit);
        break;
    }
    case OrderKind::point:
        motion_ = RoverMotion::turning;
        break;
    }
}

Rover::DriveInput Rover::automaticInput() {
    const auto& autopilot = settings_.autopilot;
    const float turnSpeed = std::abs(yawRate());
    const bool stopped = groundSpeed() < autopilot.stopSpeed && turnSpeed < autopilot.stopYawRate;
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
    const auto delta = *destination_ - position;
    const float progress = moveAxis_ ? glm::dot(delta, *moveAxis_) : glm::length(delta);
    const float distance = std::abs(progress);
    if (distance < autopilot.arrivalTolerance) {
        if (stopped) {
            destination_.reset();
            moveAxis_.reset();
            motion_ = RoverMotion::idle;
            if (alignViewWithRoute_) {
                auto& mast = cameraLooks_.front();
                mast.target.x = mast.angles.x;
                mast.rate.x = 0.0f;
                alignViewWithRoute_ = false;
            }
        }
        return {};
    }

    const float direction = std::copysign(1.0f, progress);
    // Keep a useful steering lookahead for a distance order as it approaches its finish line.
    auto aim = delta;
    if (moveAxis_) aim += *moveAxis_ * (direction * std::max(0.0f, autopilot.moveFinishLookahead - distance));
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
    const float currentSpeed = groundSpeed();
    const float preview = std::min(distance, autopilot.slopePreviewDistance + currentSpeed * currentSpeed / (2.0f * plannedDeceleration));
    float slopeSquared = 0.0f;
    for (int index = 0; index < autopilot.slopeSamples; ++index) {
        const float fraction = static_cast<float>(index) / (autopilot.slopeSamples - 1);
        const auto ahead = position + travel * (preview * fraction);
        const auto slope = terrain_.sample(ahead.x, ahead.y).gradient;
        slopeSquared = std::max(slopeSquared, glm::dot(slope, slope));
    }
    const float terrainSpeed = drive.targetSpeedLimit / (1.0f + autopilot.slopeSpeedReduction * slopeSquared);
    const float speed = std::min({corneringSpeed(curvature, drive), terrainSpeed,
                                  std::sqrt(2.0f * plannedDeceleration * distance), autopilot.approachSpeedGain * distance});
    return {.speed = direction * speed, .curvature = curvature};
}

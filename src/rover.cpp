#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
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
    alignViewWithRoute_ = alignMast;
    const float limit = mapLimit();
    destination_ = isPoint ? std::optional(glm::clamp(order.point, -limit, limit)) : std::nullopt;
    moveAxis_.reset();
    remainingTurn_ = 0.0f;
    pointRoute_ = {};
    pointAction_ = PointAction::plan;
    pointReplans_ = 0;
    pointFailures_.fill(false);
    if (isPoint) {
        pending_.reset();
        motion_ = RoverMotion::moving;
    } else {
        pending_ = order;
        motion_ = RoverMotion::braking;
    }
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
            const auto input = manual && motion_ == RoverMotion::idle ? manualInput(radio) : automaticInput(step);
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
    return settings_.drive.targetSpeedLimit / (1.0f + settings_.autopilot.slopeSpeedReduction * slopeSquared);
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
    return {
        .distance = routeDistance + along,
        .speed = std::min({curveSpeed, wheelLimit, terrainSpeedLimit(slopeSquared)}),
        .acceleration = std::min(longitudinalGrip, drive.motorAcceleration) - uphill,
        .deceleration = std::min(std::min(brakingGrip, drive.brakeAcceleration) + uphill, brakingLimit),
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
        const float deceleration = std::min(current.deceleration, next.deceleration);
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
    const float targetSpeed = std::min({profileSpeed, limits.speed, autopilot.approachSpeedGain * distanceLeft});
    return {.speed = targetSpeed, .curvature = curvature};
}

Rover::DriveInput Rover::pointInput(float seconds, bool stopped, float turnSpeed) {
    constexpr int maxReplans = 6;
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
            finishDrive();
            if (!stopped) {
                pending_ = RoverOrder{};
                motion_ = RoverMotion::braking;
            }
            return {};
        }
        auto route = planPointRoute();
        if (!route) {
            if (stopped) {
                finishDrive();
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

void Rover::finishDrive() {
    destination_.reset();
    moveAxis_.reset();
    pointRoute_ = {};
    pointAction_ = PointAction::plan;
    motion_ = RoverMotion::idle;
    if (alignViewWithRoute_) {
        auto& mast = cameraLooks_.front();
        mast.target.x = mast.angles.x;
        mast.rate.x = 0.0f;
        alignViewWithRoute_ = false;
    }
}

Rover::DriveInput Rover::automaticInput(float seconds) {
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
    const auto delta = *destination_ - position;
    const float progress = moveAxis_ ? glm::dot(delta, *moveAxis_) : glm::length(delta);
    const float distance = std::abs(progress);
    if (distance < autopilot.arrivalTolerance) {
        if (stopped) {
            finishDrive();
        } else if (!moveAxis_) {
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

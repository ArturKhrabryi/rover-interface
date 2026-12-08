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
constexpr float limit = Terrain::halfSize - 1.0f;
constexpr float viewRange = 500.0f;
constexpr float fullCircle = 2.0f * std::numbers::pi_v<float>;
constexpr float cameraFov = fullCircle * (65.0f / 360.0f);
constexpr glm::vec3 worldUp{0.0f, 1.0f, 0.0f};
constexpr float topSpeed = 8.0f;
constexpr float driveAcceleration = 2.6f;
constexpr float brakeAcceleration = 3.0f;
constexpr float marsGravity = 3.71f;
constexpr float rollingResistance = 0.34f;
constexpr float dragFactor = 0.014f;
constexpr float neutralBrake = 0.95f;
constexpr float maxPhysicsStep = 1.0f / 120.0f;
constexpr float arrivalTolerance = 0.015f;
constexpr float angularSpeed = 1.8f;
constexpr float angularAcceleration = 5.0f;
constexpr float lookAcceleration = 3.0f;
constexpr float radioLookSpeed = 1.8f;
constexpr float pitchLimit = 1.55f;
constexpr float hazardCameraPitch = -0.22f;
constexpr float debugCameraRise = 0.85f;

glm::vec2 forwardAt(float yaw) { return {std::sin(yaw), -std::cos(yaw)}; }

glm::vec2 cameraPitchLimits(RoverCamera camera) {
    if (camera == RoverCamera::debug) return {-1.40f, -0.10f};
    return {-pitchLimit, pitchLimit};
}

float approach(float current, float target, float step) {
    return current + std::clamp(target - current, -step, step);
}

float moveCameraAxis(float angle, float target, float& rate, float maxRate, float seconds) {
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

float availableDistance(glm::vec2 origin, glm::vec2 direction, float distance) {
    for (int axis = 0; axis < 2; ++axis) {
        if (std::abs(direction[axis]) > 0.00001f) {
            const float edge = std::copysign(limit, direction[axis]);
            distance = std::min(distance, (edge - origin[axis]) / direction[axis]);
        }
    }
    return std::max(distance, 0.0f);
}
}

glm::mat4 roverProjection(glm::vec2 extent) {
    auto projection = glm::perspectiveRH_ZO(cameraFov, extent.x / extent.y, 0.05f, viewRange);
    projection[1][1] *= -1.0f;
    return projection;
}

std::optional<glm::vec2> pickTerrain(const Terrain& terrain, const glm::mat4& view, glm::vec2 extent, glm::vec2 cursor) {
    const glm::vec2 screen = 2.0f * cursor / extent - 1.0f;
    const auto inverse = glm::inverse(roverProjection(extent) * view);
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
            hit = glm::clamp(glm::vec2(intersection.x, intersection.z), -limit, limit);
        }
    }
    return hit;
}

Rover::Rover(const Terrain& terrain, RoverChassis chassis, std::optional<RoverWheels> wheels, RoverCameraRig cameras)
    : terrain_(terrain), chassis_(chassis), wheels_(wheels), cameras_(cameras),
      cameraLooks_{CameraLook{.angles = {0.0f, -0.18f}}, CameraLook{.angles = {0.0f, hazardCameraPitch}},
                   CameraLook{.angles = {0.0f, hazardCameraPitch}}, CameraLook{.angles = {0.0f, -std::atan(debugCameraRise)}}},
      position_(Terrain::spawnPosition),
      spawnHeight_(terrain.heightAt(position_.x, position_.y)) {}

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
    destination_ = isPoint ? std::optional(glm::clamp(order.point, -limit, limit)) : std::nullopt;
    remainingTurn_ = 0.0f;
    remainingDistance_ = 0.0f;
    motion_ = RoverMotion::braking;
}

void Rover::look(RoverCamera camera, glm::vec2 mouseDelta) {
    constexpr float sensitivity = 0.0016f;
    constexpr float maxLead = 0.45f;
    auto& [angles, target, rate] = cameraLooks_[static_cast<std::size_t>(camera)];
    if (mouseDelta.x != 0.0f) {
        if (camera == RoverCamera::mast && alignViewWithRoute_) {
            alignViewWithRoute_ = false;
            rate.x -= turnRate_;
        }
        const float pendingYaw = std::remainder(target.x - angles.x, fullCircle);
        target.x = angles.x + std::clamp(pendingYaw + mouseDelta.x * sensitivity, -maxLead, maxLead);
    }
    const auto limits = cameraPitchLimits(camera);
    target.y = std::clamp(target.y - mouseDelta.y * sensitivity, std::max(limits.x, angles.y - maxLead),
                          std::min(limits.y, angles.y + maxLead));
}

void Rover::updateLook(RoverCamera camera, RadioSticks radio, float previousYaw, float seconds) {
    constexpr float maxYawRate = 0.95f;
    constexpr float maxPitchRate = 0.75f;
    auto& [angles, target, rate] = cameraLooks_[static_cast<std::size_t>(camera)];
    if (alignViewWithRoute_ && destination_) {
        // World-space yaw keeps camera aiming independent of chassis rotation.
        float cameraYaw = previousYaw + angles.x;
        const auto delta = *destination_ - position_;
        if (glm::dot(delta, delta) > 0.000001f) {
            const float bearing = std::atan2(delta.x, -delta.y);
            const float targetYaw = cameraYaw + std::remainder(bearing - cameraYaw, fullCircle);
            cameraYaw = moveCameraAxis(cameraYaw, targetYaw, rate.x, maxYawRate, seconds);
        }
        angles.x = std::remainder(cameraYaw - yaw_, fullCircle);
        target.x = angles.x;
    } else if (radio.lookRight != 0.0f) {
        angles.x = std::remainder(angles.x + radio.lookRight * radioLookSpeed * seconds, fullCircle);
        target.x = angles.x;
        rate.x = 0.0f;
    } else {
        const float targetYaw = angles.x + std::remainder(target.x - angles.x, fullCircle);
        angles.x = std::remainder(moveCameraAxis(angles.x, targetYaw, rate.x, maxYawRate, seconds), fullCircle);
    }

    const auto limits = cameraPitchLimits(camera);
    if (radio.lookUp != 0.0f) {
        angles.y = std::clamp(angles.y + radio.lookUp * radioLookSpeed * seconds, limits.x, limits.y);
        target.y = angles.y;
        rate.y = 0.0f;
    } else {
        const float pitch = moveCameraAxis(angles.y, target.y, rate.y, maxPitchRate, seconds);
        angles.y = std::clamp(pitch, limits.x, limits.y);
        if (pitch != angles.y) rate.y = 0.0f;
    }
}

glm::mat4 Rover::chassisTransform() const {
    const auto forward = forwardAt(yaw_);
    const glm::vec2 right{-forward.y, forward.x};
    std::array<float, 3> axleHeights;
    float crossSlope = 0.0f;
    for (std::size_t index = 0; index < chassis_.axles.size(); ++index) {
        const auto& axle = chassis_.axles[index];
        const auto center = position_ - forward * axle.y;
        const auto left = center - right * axle.x;
        const auto rightWheel = center + right * axle.x;
        const float leftHeight = terrain_.heightAt(left.x, left.y);
        const float rightHeight = terrain_.heightAt(rightWheel.x, rightWheel.y);
        axleHeights[index] = 0.5f * (leftHeight + rightHeight);
        crossSlope += (rightHeight - leftHeight) / (2.0f * axle.x);
    }
    crossSlope /= static_cast<float>(chassis_.axles.size());
    const float wheelbase = chassis_.axles.back().y - chassis_.axles.front().y;
    const float forwardSlope = (axleHeights.front() - axleHeights.back()) / wheelbase;
    const auto front = glm::normalize(glm::vec3(forward.x, forwardSlope, forward.y));
    const auto up = glm::normalize(glm::cross(glm::vec3(right.x, crossSlope, right.y), front));
    const auto side = glm::cross(front, up);

    // Seat the rigid chassis on the highest contact after applying pitch and roll.
    float height = terrain_.heightAt(position_.x, position_.y);
    for (const auto& axle : chassis_.axles) {
        for (const float localX : {-axle.x, axle.x}) {
            const auto offset = side * localX - front * axle.y;
            const float ground = terrain_.heightAt(position_.x + offset.x, position_.y + offset.z);
            height = std::max(height, ground - offset.y);
        }
    }
    return {glm::vec4(side, 0.0f), glm::vec4(up, 0.0f), glm::vec4(-front, 0.0f),
            glm::vec4(position_.x, height, position_.y, 1.0f)};
}

glm::mat4 Rover::debugView(const glm::mat4& chassis, glm::vec2 angles, float aspect) const {
    const glm::vec3 target(chassis * glm::vec4(cameras_.modelCenter, 1.0f));
    const float halfVertical = 0.5f * cameraFov;
    const float halfHorizontal = std::atan(std::tan(halfVertical) * aspect);
    const float fitAngle = 0.82f * std::min(halfVertical, halfHorizontal);
    const float distance = (cameras_.modelRadius + 0.06f) / std::sin(fitAngle);
    const auto forward = forwardAt(yaw_ + angles.x);
    const glm::vec2 right{-forward.y, forward.x};
    const auto behind = glm::normalize(right * 0.80f - forward);
    const float horizontal = std::cos(angles.y);
    const glm::vec3 direction{behind.x * horizontal, -std::sin(angles.y), behind.y * horizontal};
    auto eye = target + direction * distance;

    // Raise the camera enough for the line to the rover to clear the terrain.
    constexpr int samples = 16;
    constexpr float terrainClearance = 0.55f;
    for (int index = 1; index <= samples; ++index) {
        const float fraction = static_cast<float>(index) / samples;
        const auto groundPoint = glm::mix(target, eye, fraction);
        const float ground = terrain_.heightAt(groundPoint.x, groundPoint.z);
        const float neededHeight = target.y + (ground + terrainClearance - target.y) / fraction;
        eye.y = std::max(eye.y, neededHeight);
    }
    return glm::lookAtRH(eye, target, worldUp);
}

glm::mat4 Rover::cameraView(const glm::mat4& chassis, RoverCamera camera, float aspect) const {
    const auto angles = cameraLooks_[static_cast<std::size_t>(camera)].angles;
    if (camera == RoverCamera::debug) return debugView(chassis, angles, aspect);
    if (camera == RoverCamera::mast) {
        const glm::vec3 eye(chassis * glm::vec4(chassis_.cameraMount, 1.0f));
        const auto heading = forwardAt(yaw_ + angles.x) * std::cos(angles.y);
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

void Rover::updateWheelSpin(glm::vec2 previousPosition, float previousYaw) {
    if (!wheels_) return;
    const float turn = std::remainder(yaw_ - previousYaw, fullCircle);
    const float travel = glm::dot(position_ - previousPosition, forwardAt(previousYaw + 0.5f * turn));
    for (std::size_t index = 0; index < wheels_->size(); ++index) {
        const auto& wheel = (*wheels_)[index];
        // Positive yaw shortens the forward path of wheels on the right.
        const float wheelTravel = travel - wheel.center.x * turn;
        wheelSpin_[index] = std::remainder(wheelSpin_[index] - wheelTravel / wheel.radius, fullCircle);
    }
}

std::array<glm::mat4, roverWheelCount> Rover::wheelTransforms(const glm::mat4& chassis) const {
    std::array<glm::mat4, roverWheelCount> transforms;
    transforms.fill(chassis);
    if (wheels_) {
        for (std::size_t index = 0; index < wheels_->size(); ++index) {
            const auto hub = glm::translate(chassis, (*wheels_)[index].center);
            transforms[index] = glm::rotate(hub, wheelSpin_[index], {1.0f, 0.0f, 0.0f});
        }
    }
    return transforms;
}

RoverFrame Rover::update(DriveMode mode, RadioSticks radio, float seconds, RoverCamera camera, float aspect) {
    const float previousSpeed = std::abs(speed_);
    const bool manual = mode == DriveMode::manual;
    const bool mast = camera == RoverCamera::mast;
    if (alignViewWithRoute_ && (mode != DriveMode::point || !mast || radio.lookRight != 0.0f)) {
        alignViewWithRoute_ = false;
        cameraLooks_.front().rate.x = 0.0f;
    }
    if (seconds > 0.0f) {
        const auto steps = static_cast<int>(std::ceil(seconds / maxPhysicsStep));
        const float step = seconds / static_cast<float>(steps);
        for (int index = 0; index < steps; ++index) {
            const auto previousPosition = position_;
            const float previousYaw = yaw_;
            if (manual && motion_ == RoverMotion::idle) {
                updateManual(radio, step);
            } else {
                updateAutomatic(step, mast);
            }
            updateWheelSpin(previousPosition, previousYaw);
            updateLook(camera, radio, previousYaw, step);
        }
    }
    const float speed = std::abs(speed_);
    const float acceleration = seconds > 0.0f ? (speed - previousSpeed) / seconds : 0.0f;
    const auto chassis = chassisTransform();
    const auto activeView = cameraView(chassis, camera, aspect);
    return {activeView, chassis, wheelTransforms(chassis), {
        .position = position_,
        .yaw = yaw_,
        .cameraYaw = std::atan2(-activeView[0][2], activeView[2][2]),
        .camera = camera,
        .speed = speed,
        .acceleration = acceleration,
        .relativeAltitude = terrain_.heightAt(position_.x, position_.y) - spawnHeight_,
        .motion = motion_,
        .destination = destination_,
    }};
}

Rover::GroundLoad Rover::groundLoad() const {
    constexpr float sampleDistance = 0.75f;
    const auto offset = forwardAt(yaw_) * sampleDistance;
    const auto ahead = position_ + offset;
    const auto behind = position_ - offset;
    const float grade = (terrain_.heightAt(ahead.x, ahead.y) - terrain_.heightAt(behind.x, behind.y))
                      / (2.0f * sampleDistance);
    return {-marsGravity * grade / (1.0f + grade * grade), rollingResistance + dragFactor * speed_ * speed_};
}

float Rover::accelerate(GroundLoad load, float throttle, float brake, float seconds) {
    const float previous = speed_;
    if (throttle == 0.0f) {
        const float uphill = std::max(0.0f, -load.grade * std::copysign(1.0f, speed_));
        const float resistance = load.resistance + neutralBrake + brake * brakeAcceleration + uphill;
        speed_ = approach(speed_, 0.0f, resistance * seconds);
    } else {
        const float applied = throttle * driveAcceleration + load.grade;
        const float velocity = approach(speed_ + applied * seconds, 0.0f, load.resistance * seconds);
        speed_ = throttle * velocity < 0.0f ? 0.0f : std::clamp(velocity, -topSpeed, topSpeed);
    }
    return (previous + speed_) * (0.5f * seconds);
}

float Rover::steer(float targetRate, float seconds) {
    const float previous = turnRate_;
    turnRate_ = approach(turnRate_, targetRate, angularAcceleration * seconds);
    return (previous + turnRate_) * (0.5f * seconds);
}

void Rover::advance(float travel, float heading, float seconds) {
    const auto previous = position_;
    const auto next = position_ + forwardAt(heading) * travel;
    position_ = glm::clamp(next, -limit, limit);
    if (position_ != next && seconds > 0.0f) {
        speed_ = std::copysign(glm::length(position_ - previous) / seconds, speed_);
    }
}

void Rover::updateManual(RadioSticks radio, float seconds) {
    const float rotation = steer(radio.turn * angularSpeed, seconds);
    const bool braking = speed_ * radio.forward < 0.0f;
    const float travel = accelerate(groundLoad(), braking ? 0.0f : radio.forward,
                                    braking ? std::abs(radio.forward) : 0.0f, seconds);
    advance(travel, yaw_ + 0.5f * rotation, seconds);
    yaw_ = std::remainder(yaw_ + rotation, fullCircle);
}

void Rover::beginDrive(float distance) {
    driveSign_ = std::copysign(1.0f, distance);
    const auto direction = forwardAt(yaw_) * driveSign_;
    remainingDistance_ = availableDistance(position_, direction, std::abs(distance));
    if (remainingDistance_ < 0.001f) {
        destination_.reset();
        motion_ = RoverMotion::idle;
    } else {
        destination_ = glm::clamp(position_ + direction * remainingDistance_, -limit, limit);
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
        mast.target.y = std::clamp(mast.angles.y + order.amount, -pitchLimit, pitchLimit);
        break;
    }
    case OrderKind::point: {
        const glm::vec2 delta = *destination_ - position_;
        if (glm::length(delta) < 0.001f) {
            alignViewWithRoute_ = false;
            destination_.reset();
            motion_ = RoverMotion::idle;
        } else {
            remainingTurn_ = std::remainder(std::atan2(delta.x, -delta.y) - yaw_, fullCircle);
            motion_ = RoverMotion::turning;
        }
        break;
    }
    }
}

void Rover::updateAutomatic(float seconds, bool mastActive) {
    if (pending_) {
        const float rotation = steer(0.0f, seconds);
        const float travel = accelerate(groundLoad(), 0.0f, 1.0f, seconds);
        advance(travel, yaw_ + 0.5f * rotation, seconds);
        yaw_ = std::remainder(yaw_ + rotation, fullCircle);
        if (mastActive && pending_->kind == OrderKind::stop && rotation != 0.0f) {
            // Hold the viewing direction as the chassis slows its turn.
            auto& mast = cameraLooks_.front();
            mast.angles.x = std::remainder(mast.angles.x - rotation, fullCircle);
            mast.target.x = std::remainder(mast.target.x - rotation, fullCircle);
        }
        if (speed_ == 0.0f && turnRate_ == 0.0f) {
            const auto order = *pending_;
            pending_.reset();
            begin(order);
        }
        return;
    }

    if (motion_ == RoverMotion::turning) {
        const float aimRate = std::min(angularSpeed, std::sqrt(2.0f * angularAcceleration * std::abs(remainingTurn_)));
        const float step = steer(std::copysign(aimRate, remainingTurn_), seconds);
        const float rotation = std::copysign(std::min(std::abs(step), std::abs(remainingTurn_)), remainingTurn_);
        remainingTurn_ -= rotation;
        yaw_ = std::remainder(yaw_ + rotation, fullCircle);
        if (remainingTurn_ == 0.0f) {
            turnRate_ = 0.0f;
            if (destination_) {
                if (alignViewWithRoute_) {
                    auto& mast = cameraLooks_.front();
                    if (std::abs(mast.angles.x) > 0.002f || mast.rate.x != 0.0f) {
                        return;
                    }
                    mast.angles.x = 0.0f;
                    mast.target.x = 0.0f;
                    alignViewWithRoute_ = false;
                }
                const auto goal = *destination_;
                yaw_ = std::atan2(goal.x - position_.x, position_.y - goal.y);
                beginDrive(glm::length(goal - position_));
                if (destination_) {
                    destination_ = goal;
                }
            } else {
                motion_ = RoverMotion::idle;
            }
        }
    } else if (motion_ == RoverMotion::moving) {
        constexpr float plannedDeceleration = 2.2f;
        const float aimSpeed = std::min(topSpeed, std::sqrt(2.0f * plannedDeceleration * remainingDistance_));
        const float requestedAcceleration = (aimSpeed - std::abs(speed_)) / 0.20f;
        const auto load = groundLoad();
        const float motor = requestedAcceleration + load.resistance - driveSign_ * load.grade;
        const float throttle = motor > 0.0f ? driveSign_ * std::min(motor / driveAcceleration, 1.0f) : 0.0f;
        const float uphill = std::max(0.0f, -driveSign_ * load.grade);
        const float passiveBrake = load.resistance + neutralBrake + uphill;
        const float brake = motor > 0.0f ? 0.0f : std::clamp((-requestedAcceleration - passiveBrake) / brakeAcceleration, 0.0f, 1.0f);
        const float travel = accelerate(load, throttle, brake, seconds);
        remainingDistance_ = std::max(0.0f, remainingDistance_ - std::abs(travel));
        if (remainingDistance_ == 0.0f || (remainingDistance_ < arrivalTolerance && std::abs(speed_) < 0.20f)) {
            position_ = *destination_;
            destination_.reset();
            speed_ = 0.0f;
            motion_ = RoverMotion::idle;
        } else {
            advance(travel, yaw_, seconds);
        }
    }
}

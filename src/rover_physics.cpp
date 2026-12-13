#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <glm/common.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace {
constexpr glm::vec3 up{0.0f, 1.0f, 0.0f};
constexpr glm::vec3 forward{0.0f, 0.0f, -1.0f};
constexpr glm::vec3 across{1.0f, 0.0f, 0.0f};
constexpr float fullCircle = 2.0f * std::numbers::pi_v<float>;
constexpr float rockerAngleLimit = 0.35f;
constexpr float bogieAngleLimit = 0.45f;
// Stiffness is normalized by chassis mass. With six loaded wheels on Mars, the static deflection is about 9 mm.
constexpr float contactStiffness = 70.0f;
constexpr float contactDampingRatio = 0.85f;
constexpr float softContactLimit = 0.02f;
constexpr float hardContactDepth = 0.04f;

glm::vec3 surfaceNormal(TerrainSample sample) {
    return glm::normalize(glm::vec3{-sample.gradient.x, 1.0f, -sample.gradient.y});
}

float suspensionTravel(float travel, const PhysicsSettings& physics) {
    return std::clamp(travel, -physics.suspensionDroop, physics.suspensionBump);
}

glm::mat3 inverseInertia(const glm::mat3& orientation, const PhysicsSettings& physics) {
    // The configured moments of inertia are divided by chassis mass.
    const glm::mat3 localInverseInertia{1.0f / physics.inertiaX, 0.0f, 0.0f,
                                       0.0f, 1.0f / physics.inertiaY, 0.0f,
                                       0.0f, 0.0f, 1.0f / physics.inertiaZ};
    return orientation * localInverseInertia * glm::transpose(orientation);
}

float separationSpeed(float penetration, float seconds, const PhysicsSettings& physics) {
    return std::min(penetration * physics.contactCorrectionFraction / seconds, physics.maxSeparationSpeed);
}

glm::mat4 turnAbout(glm::vec3 pivot, float angle, glm::vec3 axis) {
    auto turn = glm::rotate(glm::mat4{1.0f}, angle, axis);
    turn[3] = {pivot - glm::mat3(turn) * pivot, 1.0f};
    return turn;
}

float linkageAngle(glm::vec3 span, float heightChange, float angleLimit) {
    const float lever = -span.z;
    const float length = std::hypot(span.y, lever);
    if (length < 0.00001f) return 0.0f;
    const float neutral = std::atan2(span.y, lever);
    const float target = std::asin(std::clamp((span.y + heightChange) / length, -1.0f, 1.0f));
    return std::clamp(target - neutral, -angleLimit, angleLimit);
}

float heightChange(glm::vec3 lever, float angle) {
    return lever.y * (std::cos(angle) - 1.0f) - lever.z * std::sin(angle);
}

struct NormalConstraint {
    glm::vec3 arm;
    glm::vec3 normal;
    float inverseMass = 0.0f;
    float targetSpeed;
    float softness;
    float impulse = 0.0f;
};

struct TireConstraint {
    NormalConstraint support;
    glm::vec3 forward;
    glm::vec3 lateral;
    glm::vec2 inverseMass;
    glm::vec2 impulse{0.0f};
    float targetSpeed;
    float initialRimSpeed;
    float motorLimit;
};

struct ChassisContact {
    NormalConstraint support;
    glm::vec3 friction{0.0f};
};
}

void Rover::initializePhysics() {
    position_ = {Terrain::spawnPosition.x, 0.0f, Terrain::spawnPosition.y};
    glm::vec3 normalSum{0.0f};
    for (const auto& wheel : wheels_) {
        const auto hub = position_ + wheel.center - centerOfMass_;
        normalSum += surfaceNormal(terrain_.sample(hub.x, hub.z));
    }
    const auto normal = glm::normalize(normalSum);
    const auto nose = glm::normalize(glm::vec3{0.0f, normal.z, -normal.y});
    const glm::mat3 basis{glm::cross(nose, normal), normal, -nose};
    orientation_ = glm::normalize(glm::quat_cast(basis));

    // Estimate ride height before fitting the links so travel isn't clamped by the terrain's world elevation.
    position_.y = terrain_.heightAt(position_.x, position_.z) + centerOfMass_.y / normal.y;
    const auto pose = runningGearPose(basis);
    float supportHeight = 0.0f;
    float highestContact = std::numeric_limits<float>::lowest();
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto contact = wheelContact(index, basis, pose.hubs[index]);
        const float height = contact.travel * glm::dot(contact.normal, basis[1]) / contact.normal.y;
        supportHeight += height;
        highestContact = std::max(highestContact, height);
    }
    position_.y += suspension_ ? highestContact : supportHeight / static_cast<float>(wheels_.size())
                     + settings_.physics.suspensionDroop * (1.0f - normal.y) / normal.y;

    // Settle height, pitch and roll under load. Keep home and the north heading fixed
    // between solver steps, without advancing the simulation clock or processing input.
    const auto& physics = settings_.physics;
    const float step = 1.0f / physics.stepHz;
    constexpr float maxSettleSeconds = 8.0f;
    constexpr float speedTolerance = 0.0002f; // m/s and rad/s
    float quietSeconds = 0.0f;
    for (int i = 0; i < maxSettleSeconds * physics.stepHz; ++i) {
        updatePhysics({}, step);
        position_.x = Terrain::spawnPosition.x;
        position_.z = Terrain::spawnPosition.y;
        orientation_ = glm::normalize(glm::angleAxis(yaw(), up) * orientation_);

        const auto angularVelocity = inverseInertia(glm::mat3_cast(orientation_), physics) * angularMomentum_;
        if (glm::length(velocity_) < speedTolerance && glm::length(angularVelocity) < speedTolerance) {
            quietSeconds += step;
            if (quietSeconds >= 0.2f) break;
        } else {
            quietSeconds = 0.0f;
        }
    }
    velocity_ = glm::vec3(0.0f);
    angularMomentum_ = glm::vec3(0.0f);
    wheelStates_ = {};
    spawnHeight_ = chassisTransform()[3].y;
}

glm::vec2 Rover::groundPosition() const { return {position_.x, position_.z}; }

float Rover::groundSpeed() const { return glm::length(glm::vec2{velocity_.x, velocity_.z}); }

float Rover::yaw() const {
    const auto nose = orientation_ * forward;
    return std::atan2(nose.x, -nose.z);
}

float Rover::yawRate() const {
    return -(inverseInertia(glm::mat3_cast(orientation_), settings_.physics) * angularMomentum_).y;
}

Rover::WheelDrive Rover::wheelDrive(std::size_t index, float curvature, bool pivot) const {
    const auto& hub = wheels_[index].center;
    const float axleOffset = hub.z - 0.5f * (wheels_[2].center.z + wheels_[3].center.z);
    // Each wheel follows its own tangent around the common instantaneous turning centre.
    const glm::vec2 tangent = pivot ? glm::vec2{-axleOffset, -hub.x}
                                    : glm::vec2{-curvature * axleOffset, 1.0f - curvature * hub.x};
    const bool middleWheel = index == 2 || index == 3;
    const float steering = middleWheel ? 0.0f
        : std::atan2(tangent.x * std::copysign(1.0f, tangent.y), std::abs(tangent.y));
    return {tangent, steering};
}

Rover::WheelContact Rover::wheelContact(std::size_t index, const glm::mat3& orientation, const glm::mat4& hub) const {
    const auto& physics = settings_.physics;
    const auto& wheel = wheels_[index];
    const auto mount = orientation * (glm::vec3(hub[3]) - centerOfMass_);
    const auto center = position_ + mount;
    const auto surface = terrain_.sample(center.x, center.z);
    const auto normal = surfaceNormal(surface);
    const auto suspensionAxis = orientation[1];
    const float alignment = glm::dot(normal, suspensionAxis);
    if (alignment <= physics.minimumContactAlignment) return {normal, mount, -physics.suspensionDroop};

    const auto axle = orientation * glm::vec3(hub[0]);
    const auto radial = normal - axle * glm::dot(normal, axle);
    const float radialLength = glm::length(radial);
    if (radialLength < 0.0001f) return {normal, mount, -physics.suspensionDroop};
    const float distance = (center.y - surface.height) * normal.y;
    const float travel = (wheel.radius * radialLength - distance) / alignment;
    const float offset = suspension_ ? 0.0f : suspensionTravel(travel, physics);
    const auto arm = mount + suspensionAxis * offset - radial * (wheel.radius / radialLength);
    return {normal, arm, travel};
}

Rover::RunningGearPose Rover::runningGearPose(const glm::mat3& orientation) const {
    RunningGearPose pose;
    const glm::mat4 identity{1.0f};
    pose.links.fill(identity);
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto center = wheels_[index].center;
        const float angle = -wheelStates_[index].steering;
        const bool middle = index / roverSideCount == 1;
        if (suspension_ && !middle) {
            const auto knuckle = index < roverSideCount ? index : index - roverSideCount;
            auto& turn = pose.links[2 * roverSideCount + knuckle];
            turn = turnAbout(suspension_->steeringPivots[knuckle], angle, up);
            pose.hubs[index] = glm::translate(turn, center);
        } else {
            pose.hubs[index] = glm::rotate(glm::translate(identity, center), angle, up);
        }
    }
    if (!suspension_) return pose;

    const auto& physics = settings_.physics;
    std::array<float, roverWheelCount> travel;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        travel[index] = suspensionTravel(wheelContact(index, orientation, pose.hubs[index]).travel, physics);
    }

    // Fit the middle-to-rear height difference first. The rocker then aims the front hub
    // relative to the pair, leaving common vertical motion to the chassis contact solve.
    for (std::size_t side = 0; side < roverSideCount; ++side) {
        const auto middle = roverSideCount + side;
        const auto rear = 2 * roverSideCount + side;
        const glm::vec3 frontCenter(pose.hubs[side][3]);
        const glm::vec3 middleCenter(pose.hubs[middle][3]);
        const glm::vec3 rearCenter(pose.hubs[rear][3]);
        const auto rockerPivot = suspension_->rockerPivots[side];
        const auto bogiePivot = suspension_->bogiePivots[side];
        const auto pairCenter = (middleCenter + rearCenter) * 0.5f - bogiePivot;
        float bogieAngle = linkageAngle(middleCenter - rearCenter, travel[middle] - travel[rear], bogieAngleLimit);
        const float difference = travel[side] - 0.5f * (travel[middle] + travel[rear]) + heightChange(pairCenter, bogieAngle);
        float rockerAngle = linkageAngle(frontCenter - bogiePivot, difference, rockerAngleLimit);

        const auto withinTravel = [&](float scale) {
            const float rocker = scale * rockerAngle;
            const float bogie = scale * bogieAngle;
            const float hingeTravel = heightChange(bogiePivot - rockerPivot, rocker);
            const auto allowed = [&](float displacement) {
                return displacement >= -physics.suspensionDroop && displacement <= physics.suspensionBump;
            };
            return allowed(heightChange(frontCenter - rockerPivot, rocker)) &&
                   allowed(hingeTravel + heightChange(middleCenter - bogiePivot, bogie)) &&
                   allowed(hingeTravel + heightChange(rearCenter - bogiePivot, bogie));
        };
        if (!withinTravel(1.0f)) {
            // Pull both joints toward their neutral pose until every hub clears its stop.
            float low = 0.0f;
            float high = 1.0f;
            for (int iteration = 0; iteration < 10; ++iteration) {
                const float scale = 0.5f * (low + high);
                if (withinTravel(scale)) low = scale;
                else high = scale;
            }
            rockerAngle *= low;
            bogieAngle *= low;
        }

        const auto rocker = turnAbout(rockerPivot, rockerAngle, across);
        const auto bogie = rocker * turnAbout(bogiePivot, bogieAngle - rockerAngle, across);
        pose.links[side] = rocker;
        pose.links[roverSideCount + side] = bogie;
        pose.links[2 * roverSideCount + side] = rocker * pose.links[2 * roverSideCount + side];
        pose.links[3 * roverSideCount + side] = bogie * pose.links[3 * roverSideCount + side];
        pose.hubs[side] = rocker * pose.hubs[side];
        pose.hubs[middle] = bogie * pose.hubs[middle];
        pose.hubs[rear] = bogie * pose.hubs[rear];
    }
    return pose;
}

void Rover::updatePhysics(DriveInput input, float seconds) {
    const auto& physics = settings_.physics;
    const auto& drive = settings_.drive;
    const float springRate = physics.gravity / (roverWheelCount * physics.suspensionDroop);
    const float springResponse = physics.suspensionDamping + springRate * seconds;
    // Equivalent wheel mass for rim speed, expressed as a fraction of chassis mass.
    const float wheelRotationalMass = physics.wheelInertiaRatio;
    const auto orientation = glm::mat3_cast(orientation_);
    const auto angularInverseMass = inverseInertia(orientation, physics);
    const auto previousVelocity = velocity_;
    velocity_ -= (physics.gravity * seconds) * up;
    const auto velocityAt = [&](glm::vec3 arm) {
        return velocity_ + glm::cross(angularInverseMass * angularMomentum_, arm);
    };
    const auto inverseMassAt = [&](glm::vec3 arm, glm::vec3 direction) {
        const auto lever = glm::cross(arm, direction);
        return 1.0f + glm::dot(lever, angularInverseMass * lever);
    };
    const auto applyImpulse = [&](glm::vec3 arm, glm::vec3 impulse) {
        velocity_ += impulse;
        angularMomentum_ += glm::cross(arm, impulse);
    };
    const auto solveNormal = [&](NormalConstraint& contact) {
        const float speed = glm::dot(velocityAt(contact.arm), contact.normal);
        const float change = (contact.targetSpeed - speed - contact.softness * contact.impulse)
                           / (contact.inverseMass + contact.softness);
        const float next = std::max(0.0f, contact.impulse + change);
        applyImpulse(contact.arm, contact.normal * (next - contact.impulse));
        contact.impulse = next;
    };

    std::array<glm::vec2, roverWheelCount> tangents;
    bool steeringAligned = true;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto [tangent, desired] = wheelDrive(index, input.curvature, input.pivotRate.has_value());
        tangents[index] = tangent;
        auto& steering = wheelStates_[index].steering;
        const float turnStep = drive.steeringRate * seconds;
        steering += std::clamp(desired - steering, -turnStep, turnStep);
        steeringAligned &= std::abs(desired - steering) < drive.steeringAlignmentTolerance;
    }

    const float speed = input.pivotRate && !steeringAligned ? 0.0f : input.pivotRate.value_or(input.speed);
    const auto pose = runningGearPose(orientation);
    std::array<TireConstraint, roverWheelCount> tires{};
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        auto& state = wheelStates_[index];
        auto& tire = tires[index];
        const glm::vec2 wheelHeading{std::sin(state.steering), std::cos(state.steering)};
        tire.targetSpeed = std::clamp(speed * glm::dot(tangents[index], wheelHeading),
                                      -drive.wheelRimTargetLimit, drive.wheelRimTargetLimit);
        tire.initialRimSpeed = state.rimSpeed;
        const bool braking = tire.targetSpeed == 0.0f || tire.targetSpeed * (tire.targetSpeed - state.rimSpeed) < 0.0f;
        const float motorAcceleration = braking ? drive.brakeAcceleration : drive.motorAcceleration;
        tire.motorLimit = input.power * motorAcceleration * seconds / static_cast<float>(wheels_.size());
        const float rimStep = tire.motorLimit / wheelRotationalMass;
        state.rimSpeed += std::clamp(tire.targetSpeed - state.rimSpeed, -rimStep, rimStep);

        const auto& hub = pose.hubs[index];
        const auto contact = wheelContact(index, orientation, hub);
        const float alignment = glm::dot(contact.normal, orientation[1]);
        if (alignment <= physics.minimumContactAlignment) continue;
        const auto tangent = glm::cross(contact.normal, orientation * glm::vec3(hub[0]));
        if (glm::dot(tangent, tangent) < 0.00000001f) continue;
        const float supportInverseMass = inverseMassAt(contact.arm, contact.normal);
        float targetSpeed;
        float softness = 0.0f;
        if (suspension_) {
            // The wheel follows its links. Only solve contacts that touch or can touch during this step.
            const float penetration = contact.travel * alignment;
            if (penetration < 0.0f && glm::dot(velocityAt(contact.arm), contact.normal) * seconds >= penetration) continue;

            const float damping = 2.0f * contactDampingRatio * std::sqrt(contactStiffness / supportInverseMass);
            const float response = damping + contactStiffness * seconds;
            const float springTarget = penetration < 0.0f ? penetration / seconds
                : std::min(contactStiffness * penetration / response, physics.maxSeparationSpeed);
            // Blend into firm separation when the wheel exceeds the contact's compliant range.
            const float hardBlend = glm::smoothstep(softContactLimit, hardContactDepth, penetration);
            const float hardTarget = separationSpeed(std::max(0.0f, penetration - softContactLimit), seconds, physics);
            targetSpeed = glm::mix(springTarget, std::max(springTarget, hardTarget), hardBlend);
            softness = (1.0f - hardBlend) / (seconds * response);
        } else {
            if (contact.travel <= -physics.suspensionDroop) continue;
            const bool bottomedOut = contact.travel > physics.suspensionBump;
            // Implicit spring-damper support for models exported with linear wheel travel.
            targetSpeed = bottomedOut ? separationSpeed((contact.travel - physics.suspensionBump) * alignment, seconds, physics)
                                      : springRate * (contact.travel + physics.suspensionDroop) * alignment / springResponse;
            if (!bottomedOut) softness = 1.0f / (seconds * springResponse);
        }
        tire.support = {
            .arm = contact.arm,
            .normal = contact.normal,
            .inverseMass = supportInverseMass,
            .targetSpeed = targetSpeed,
            .softness = softness,
        };

        tire.forward = glm::normalize(tangent);
        tire.lateral = glm::cross(tire.forward, contact.normal);
        tire.inverseMass = {inverseMassAt(contact.arm, tire.forward), inverseMassAt(contact.arm, tire.lateral)};
    }

    // The chassis can touch down after the suspension bottoms out or the rover tips over.
    std::array<ChassisContact, 8> hullContacts{};
    std::size_t hullContactsCount = 0;
    for (const float x : {-physics.hullHalfWidth, physics.hullHalfWidth}) {
        for (const float y : {physics.hullBottom, physics.hullTop}) {
            for (const float z : {chassis_.axles.front().y, chassis_.axles.back().y}) {
                const auto arm = orientation * (glm::vec3{x, y, z} - centerOfMass_);
                const auto point = position_ + arm;
                const auto surface = terrain_.sample(point.x, point.z);
                if (point.y >= surface.height) continue;
                const auto normal = surfaceNormal(surface);
                const float penetration = (surface.height - point.y) * normal.y;
                hullContacts[hullContactsCount++].support = {arm, normal, inverseMassAt(arm, normal),
                                                            separationSpeed(penetration, seconds, physics), 0.0f};
            }
        }
    }

    // Solve the tire impulses against the same rigid body. Their combined magnitude cannot exceed the wheel's grip.
    for (int pass = 0; pass < physics.solverIterations; ++pass) {
        for (std::size_t index = 0; index < hullContactsCount; ++index) {
            auto& hull = hullContacts[index];
            solveNormal(hull.support);
            const auto speed = velocityAt(hull.support.arm);
            const auto slip = speed - hull.support.normal * glm::dot(speed, hull.support.normal);
            auto friction = hull.friction;
            const float slipSpeed = glm::length(slip);
            if (slipSpeed > 0.00001f) friction -= slip / inverseMassAt(hull.support.arm, slip / slipSpeed);
            const float grip = physics.chassisFriction * hull.support.impulse;
            const float magnitude = glm::length(friction);
            if (magnitude > grip) friction *= grip / magnitude;
            applyImpulse(hull.support.arm, friction - hull.friction);
            hull.friction = friction;
        }
        for (std::size_t index = 0; index < tires.size(); ++index) {
            auto& tire = tires[index];
            if (tire.support.inverseMass == 0.0f) continue;
            solveNormal(tire.support);
            const auto contactSpeed = velocityAt(tire.support.arm);
            const float freeForwardSpeed = glm::dot(contactSpeed, tire.forward) - tire.inverseMass.x * tire.impulse.x;
            const float desiredGrip = (tire.targetSpeed - freeForwardSpeed) / tire.inverseMass.x;
            const float targetMotor = (tire.targetSpeed - tire.initialRimSpeed) * wheelRotationalMass;
            const float motor = std::clamp(targetMotor + desiredGrip, -tire.motorLimit, tire.motorLimit);
            glm::vec2 impulse{
                ((tire.initialRimSpeed - freeForwardSpeed) * wheelRotationalMass + motor)
                    / (1.0f + tire.inverseMass.x * wheelRotationalMass),
                tire.impulse.y - glm::dot(contactSpeed, tire.lateral) / tire.inverseMass.y,
            };
            const float magnitude = glm::length(impulse);
            const float grip = physics.wheelFriction * tire.support.impulse;
            if (magnitude > grip) impulse *= grip / magnitude;
            const auto change = impulse - tire.impulse;
            tire.impulse = impulse;
            applyImpulse(tire.support.arm, tire.forward * change.x + tire.lateral * change.y);

            const float appliedMotor = std::clamp(targetMotor + impulse.x, -tire.motorLimit, tire.motorLimit);
            wheelStates_[index].rimSpeed = tire.initialRimSpeed + (appliedMotor - impulse.x) / wheelRotationalMass;
        }
    }

    position_ += (previousVelocity + velocity_) * (0.5f * seconds);
    const float limit = mapLimit();
    for (const int axis : {0, 2}) {
        if (std::abs(position_[axis]) > limit) {
            position_[axis] = std::clamp(position_[axis], -limit, limit);
            if (position_[axis] * velocity_[axis] > 0.0f) velocity_[axis] = 0.0f;
        }
    }

    const auto halfRotation = (angularInverseMass * angularMomentum_) * (0.5f * seconds);
    orientation_ = glm::normalize(glm::quat(1.0f, halfRotation) * orientation_);
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        auto& wheel = wheelStates_[index];
        wheel.spin = std::remainder(wheel.spin - wheel.rimSpeed * seconds / wheels_[index].radius, fullCircle);
    }
}

glm::mat4 Rover::chassisTransform() const {
    auto transform = glm::mat4_cast(orientation_);
    transform[3] = {position_ - orientation_ * centerOfMass_, 1.0f};
    return transform;
}

void Rover::setRunningGearTransforms(RoverFrame& frame) const {
    const glm::mat3 orientation(frame.chassis);
    const auto pose = runningGearPose(orientation);
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        auto hub = pose.hubs[index];
        if (!suspension_) {
            const auto contact = wheelContact(index, orientation, hub);
            hub[3].y += suspensionTravel(contact.travel, settings_.physics);
        }
        frame.wheelTransforms[index] = glm::rotate(frame.chassis * hub, wheelStates_[index].spin, across);
    }
    for (std::size_t index = 0; index < pose.links.size(); ++index) {
        frame.suspensionTransforms[index] = frame.chassis * pose.links[index];
    }
}

#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <glm/ext/matrix_transform.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace {
constexpr glm::vec3 up{0.0f, 1.0f, 0.0f};
constexpr glm::vec3 forward{0.0f, 0.0f, -1.0f};
constexpr float fullCircle = 2.0f * std::numbers::pi_v<float>;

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

    // Start near the spring equilibrium at the normal ride height.
    float supportHeight = 0.0f;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto contact = wheelContact(index, basis);
        supportHeight += contact.travel * glm::dot(contact.normal, basis[1]) / contact.normal.y;
    }
    position_.y = supportHeight / static_cast<float>(wheels_.size())
                + settings_.physics.suspensionDroop * (1.0f - normal.y) / normal.y;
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

Rover::WheelContact Rover::wheelContact(std::size_t index, const glm::mat3& orientation) const {
    const auto& physics = settings_.physics;
    const auto& wheel = wheels_[index];
    const auto mount = orientation * (wheel.center - centerOfMass_);
    const auto hub = position_ + mount;
    const auto surface = terrain_.sample(hub.x, hub.z);
    const auto normal = surfaceNormal(surface);
    const auto suspensionAxis = orientation[1];
    const float alignment = glm::dot(normal, suspensionAxis);
    if (alignment <= physics.minimumContactAlignment) return {normal, mount, -physics.suspensionDroop};

    const float steering = wheelStates_[index].steering;
    const auto axle = orientation * glm::vec3(std::cos(steering), 0.0f, std::sin(steering));
    const auto radial = normal - axle * glm::dot(normal, axle);
    const float radialLength = glm::length(radial);
    const float distance = (hub.y - surface.height) * normal.y;
    const float travel = (wheel.radius * radialLength - distance) / alignment;
    const auto arm = mount + suspensionAxis * suspensionTravel(travel, physics) - radial * (wheel.radius / radialLength);
    return {normal, arm, travel};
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

    // Each wheel follows its own tangent around the common instantaneous turning centre.
    const float middleZ = 0.5f * (wheels_[2].center.z + wheels_[3].center.z);
    std::array<glm::vec2, roverWheelCount> tangents;
    bool steeringAligned = true;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto& hub = wheels_[index].center;
        const float axleOffset = hub.z - middleZ;
        auto& tangent = tangents[index];
        tangent = input.pivotRate ? glm::vec2{-axleOffset, -hub.x}
                                  : glm::vec2{-input.curvature * axleOffset, 1.0f - input.curvature * hub.x};
        const bool middleWheel = index == 2 || index == 3;
        const float desired = middleWheel ? 0.0f : std::atan2(tangent.x * std::copysign(1.0f, tangent.y), std::abs(tangent.y));
        auto& steering = wheelStates_[index].steering;
        const float turnStep = drive.steeringRate * seconds;
        steering += std::clamp(desired - steering, -turnStep, turnStep);
        steeringAligned &= std::abs(desired - steering) < drive.steeringAlignmentTolerance;
    }

    const float speed = input.pivotRate && !steeringAligned ? 0.0f : input.pivotRate.value_or(input.speed);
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

        const auto contact = wheelContact(index, orientation);
        if (contact.travel <= -physics.suspensionDroop) continue;

        const float alignment = glm::dot(contact.normal, orientation[1]);
        const bool bottomedOut = contact.travel > physics.suspensionBump;
        // An implicit spring-damper uses the contact velocity after applying the impulse.
        // Once the strut reaches its stop, use an inelastic contact with bounded separation speed.
        tire.support = {
            .arm = contact.arm,
            .normal = contact.normal,
            .inverseMass = inverseMassAt(contact.arm, contact.normal),
            .targetSpeed = bottomedOut ? separationSpeed((contact.travel - physics.suspensionBump) * alignment, seconds, physics)
                                       : springRate * (contact.travel + physics.suspensionDroop) * alignment / springResponse,
            .softness = bottomedOut ? 0.0f : 1.0f / (seconds * springResponse),
        };

        const auto axle = orientation * glm::vec3(wheelHeading.y, 0.0f, wheelHeading.x);
        tire.forward = glm::normalize(glm::cross(contact.normal, axle));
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

std::array<glm::mat4, roverWheelCount> Rover::wheelTransforms(const glm::mat4& chassis) const {
    const glm::mat3 orientation(chassis);
    std::array<glm::mat4, roverWheelCount> transforms;
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
        const auto contact = wheelContact(index, orientation);
        auto center = wheels_[index].center;
        center.y += suspensionTravel(contact.travel, settings_.physics);
        const auto hub = glm::translate(chassis, center);
        const auto steered = glm::rotate(hub, -wheelStates_[index].steering, up);
        transforms[index] = glm::rotate(steered, wheelStates_[index].spin, {1.0f, 0.0f, 0.0f});
    }
    return transforms;
}

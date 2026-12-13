#pragma once

#include "rover_rig.hpp"

#include <cstdint>
#include <optional>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

struct RoverVertex {
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec2 uv;
};

struct RoverPart {
    std::uint32_t firstIndex;
    std::uint32_t indexCount;
    std::uint32_t texture;
    // Chassis, wheels, suspension, arm joints, then mast yaw and pitch.
    std::uint32_t transform;
    glm::vec4 colorAndRoughness;
};

struct RoverTexture {
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t mipLevels;
    std::vector<std::uint8_t> pixels;
};

struct RoverModel {
    RoverChassis chassis;
    std::optional<RoverWheels> wheels;
    RoverCameraRig cameras;
    std::optional<RoverSuspensionRig> suspension;
    std::optional<RoverArmRig> arm;
    std::vector<RoverVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<RoverPart> parts;
    std::vector<RoverTexture> textures;
};

RoverModel loadRoverModel();

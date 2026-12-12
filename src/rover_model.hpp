#pragma once

#include "rover.hpp"

#include <cstdint>
#include <vector>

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
    // Chassis, six wheels, then rockers, bogies and steering knuckles.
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
    std::vector<RoverVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<RoverPart> parts;
    std::vector<RoverTexture> textures;
};

RoverModel loadRoverModel();

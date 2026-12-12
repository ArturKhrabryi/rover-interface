#pragma once

#include <cstdint>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

struct TerrainVertex {
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec2 lighting;
};

struct TerrainSample {
    float height;
    glm::vec2 gradient;
};

struct MarsCoordinates {
    double latitude;
    double longitude;
};

class Terrain {
public:
    static constexpr float halfSize = 160.0f;
    static constexpr int gridSize = 801;
    static constexpr glm::vec2 spawnPosition{6.0f, 0.0f};
    static constexpr glm::vec3 sunDirection{-0.76f, 0.39f, -0.52f};

    Terrain();
    float heightAt(float worldX, float worldZ) const;
    TerrainSample sample(float worldX, float worldZ) const;
    static MarsCoordinates toMarsCoordinates(glm::vec2 position);
    static glm::dvec2 fromMarsCoordinates(MarsCoordinates coordinates);

    const std::vector<TerrainVertex>& vertices() const { return vertices_; }
    const std::vector<std::uint32_t>& indices() const { return indices_; }

private:
    std::vector<TerrainVertex> vertices_;
    std::vector<std::uint32_t> indices_;
};

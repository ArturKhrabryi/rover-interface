#pragma once

#include "terrain.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

#include <glm/mat4x4.hpp>

class TerrainLod {
public:
    struct Draw {
        std::uint32_t firstIndex;
        std::uint32_t indexCount;
        std::int32_t vertexOffset;
    };

    explicit TerrainLod(const Terrain& terrain);

    std::span<const std::uint16_t> indices() const { return indices_; }
    std::span<const Draw> select(const glm::mat4& viewProjection, glm::vec2 viewport,
                                 glm::vec3 eye, glm::vec3 rover);

private:
    static constexpr int tileCells = 80;
    static constexpr int tilesPerSide = (Terrain::gridSize - 1) / tileCells;
    static constexpr int tileCount = tilesPerSide * tilesPerSide;
    static constexpr int levels = 4;
    static constexpr int edgeMasks = 16;

    struct IndexRange {
        std::uint32_t first;
        std::uint32_t count;
    };

    struct Tile {
        glm::vec3 center;
        glm::vec3 halfExtent;
        std::int32_t vertexOffset;
        std::array<int, 4> neighbors;
        std::array<float, levels> maxErrors;
        std::array<float, edgeMasks> fineSeamErrors;
    };

    std::vector<std::uint16_t> indices_;
    std::array<std::array<IndexRange, edgeMasks>, levels> ranges_{};
    std::array<Tile, tileCount> tiles_{};
    std::array<int, tileCount> requestedLevels_;
    std::array<std::uint16_t, tileCount> fineSeams_{};
    std::array<Draw, tileCount> draws_;
};

#include "terrain.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <thread>

#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>
#include <glm/vec2.hpp>

namespace {
constexpr int gridSize = Terrain::gridSize;
constexpr float step = 2.0f * Terrain::halfSize / (gridSize - 1);
static_assert(static_cast<std::uint64_t>(gridSize) * gridSize - 1 <= std::numeric_limits<int>::max());

template <typename BuildRow>
void buildRows(int workerCount, const BuildRow& buildRow) {
    const auto buildBand = [&](int worker) {
        const int begin = worker * gridSize / workerCount;
        const int end = (worker + 1) * gridSize / workerCount;
        for (int row = begin; row < end; ++row) buildRow(row);
    };
    std::vector<std::jthread> workers;
    workers.reserve(workerCount - 1);
    for (int worker = 1; worker < workerCount; ++worker) {
        workers.emplace_back(buildBand, worker);
    }
    buildBand(0);
}

constexpr MarsCoordinates spawnCoordinates{18.44463, 77.45088};
constexpr double marsRadius = 3'389'500.0;
const double longitudeRadius = marsRadius * std::cos(glm::radians(spawnCoordinates.latitude));

int vertexIndex(int column, int row) {
    return row * gridSize + column;
}

float latticeNoise(int column, int row) {
    auto hash = static_cast<std::uint32_t>(column) * 0x9E3779B1u
              ^ static_cast<std::uint32_t>(row) * 0x85EBCA77u;
    hash ^= hash >> 16;
    hash *= 0x7FEB352Du;
    hash ^= hash >> 15;
    return static_cast<float>(hash >> 8) * (2.0f / 16777216.0f) - 1.0f;
}

float smooth(float value) {
    return value * value * (3.0f - 2.0f * value);
}

float noise(glm::vec2 point) {
    const auto column = static_cast<int>(std::floor(point.x));
    const auto row = static_cast<int>(std::floor(point.y));
    const float across = smooth(point.x - static_cast<float>(column));
    const float down = smooth(point.y - static_cast<float>(row));
    return std::lerp(std::lerp(latticeNoise(column, row), latticeNoise(column + 1, row), across),
                     std::lerp(latticeNoise(column, row + 1), latticeNoise(column + 1, row + 1), across), down);
}

struct Crater {
    glm::vec2 center;
    float radius;
    float depth;
};

float relief(glm::vec2 point) {
    constexpr std::array craters{
        Crater{{6.0f, -38.0f}, 38.0f, 13.0f},
        Crater{{-73.0f, 43.0f}, 26.0f, 8.0f},
        Crater{{83.0f, -83.0f}, 30.0f, 9.0f},
        Crater{{48.0f, 76.0f}, 17.0f, 5.0f},
    };
    float height = 13.0f * noise(point / 83.0f + glm::vec2(4.3f, 2.8f))
                 + 4.0f * noise(point / 29.0f)
                 + 1.2f * noise(point / 9.0f)
                 + 0.25f * noise(point / 3.0f);
    for (const auto& crater : craters) {
        const float distance = glm::length(point - crater.center) / crater.radius;
        const float bowl = 1.0f - smooth(std::clamp((distance - 0.24f) / 0.76f, 0.0f, 1.0f));
        const float rim = 1.0f - smooth(std::min(std::abs(distance - 1.0f) / 0.25f, 1.0f));
        height += crater.depth * (0.25f * rim - bowl);
    }
    return height;
}

float sunVisibility(const Terrain& terrain, glm::vec3 position, glm::vec2 towardSun, float sunSlope) {
    constexpr float sunSampleStep = 1.6f;
    float occlusion = 0.0f;
    for (float distance = sunSampleStep; distance <= 72.0f; distance += sunSampleStep) {
        const glm::vec2 sample = glm::vec2(position.x, position.z) + towardSun * distance;
        if (std::abs(sample.x) > Terrain::halfSize || std::abs(sample.y) > Terrain::halfSize) {
            break;
        }
        const float rayHeight = position.y + 0.24f + distance * sunSlope;
        const float shade = (terrain.heightAt(sample.x, sample.y) - rayHeight) / (0.5f + 0.018f * distance);
        occlusion = std::max(occlusion, shade);
        if (occlusion >= 1.0f) {
            return 0.0f;
        }
    }
    return 1.0f - smooth(occlusion);
}
}

Terrain::Terrain() {
    constexpr glm::vec2 sampleX{2.0f, 0.0f};
    constexpr glm::vec2 sampleZ{0.0f, 2.0f};
    const int workerCount = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 8u));
    vertices_.resize(gridSize * gridSize);
    buildRows(workerCount, [&](int row) {
        for (int column = 0; column < gridSize; ++column) {
            const glm::vec2 point{static_cast<float>(column) * step - halfSize,
                                  static_cast<float>(row) * step - halfSize};
            const float neighbors = relief(point - sampleX) + relief(point + sampleX)
                                  + relief(point - sampleZ) + relief(point + sampleZ);
            const float height = 0.5f * relief(point) + 0.125f * neighbors;
            vertices_[vertexIndex(column, row)].position = {point.x, height, point.y};
        }
    });

    const glm::vec2 sunHorizontal{sunDirection.x, sunDirection.z};
    const float sunRun = glm::length(sunHorizontal);
    const auto towardSun = sunHorizontal / sunRun;
    const float sunSlope = sunDirection.y / sunRun;
    // Lighting samples neighboring heights, so it starts after every height band has finished.
    constexpr int cellCount = gridSize - 1;
    indices_.resize(cellCount * cellCount * 6);
    buildRows(workerCount, [&](int row) {
        for (int column = 0; column < gridSize; ++column) {
            const auto across = vertices_[vertexIndex(std::min(column + 1, gridSize - 1), row)].position
                              - vertices_[vertexIndex(std::max(column - 1, 0), row)].position;
            const auto down = vertices_[vertexIndex(column, std::min(row + 1, gridSize - 1))].position
                            - vertices_[vertexIndex(column, std::max(row - 1, 0))].position;
            auto& vertex = vertices_[vertexIndex(column, row)];
            vertex.normal = glm::normalize(glm::cross(down, across));
            const auto position = vertex.position;
            constexpr float radius = 4.0f;
            const float rim = (heightAt(position.x - radius, position.z) + heightAt(position.x + radius, position.z)
                            + heightAt(position.x, position.z - radius) + heightAt(position.x, position.z + radius)) * 0.25f;
            const float cavity = smooth(std::clamp((rim - position.y) / 2.0f, 0.0f, 1.0f));
            vertex.lighting = {sunVisibility(*this, position, towardSun, sunSlope), 1.0f - 0.3f * cavity};

            if (column + 1 < gridSize && row + 1 < gridSize) {
                const auto topLeft = static_cast<std::uint32_t>(vertexIndex(column, row));
                const auto topRight = static_cast<std::uint32_t>(vertexIndex(column + 1, row));
                const auto bottomLeft = static_cast<std::uint32_t>(vertexIndex(column, row + 1));
                const auto bottomRight = static_cast<std::uint32_t>(vertexIndex(column + 1, row + 1));
                const std::array quad{topLeft, bottomLeft, topRight, topRight, bottomLeft, bottomRight};
                std::copy(quad.begin(), quad.end(), indices_.begin() + 6 * (row * cellCount + column));
            }
        }
    });
}

float Terrain::heightAt(float worldX, float worldZ) const {
    return sample(worldX, worldZ).height;
}

TerrainSample Terrain::sample(float worldX, float worldZ) const {
    const float gridX = std::clamp((worldX + halfSize) / step, 0.0f, static_cast<float>(gridSize - 1));
    const float gridZ = std::clamp((worldZ + halfSize) / step, 0.0f, static_cast<float>(gridSize - 1));
    const int column = std::min(static_cast<int>(gridX), gridSize - 2);
    const int row = std::min(static_cast<int>(gridZ), gridSize - 2);
    const float across = gridX - static_cast<float>(column);
    const float down = gridZ - static_cast<float>(row);
    const float topRight = vertices_[vertexIndex(column + 1, row)].position.y;
    const float bottomLeft = vertices_[vertexIndex(column, row + 1)].position.y;
    TerrainSample result;
    if (across + down <= 1.0f) {
        const float topLeft = vertices_[vertexIndex(column, row)].position.y;
        result = {(1.0f - across - down) * topLeft + across * topRight + down * bottomLeft,
                  {(topRight - topLeft) / step, (bottomLeft - topLeft) / step}};
    } else {
        const float bottomRight = vertices_[vertexIndex(column + 1, row + 1)].position.y;
        result = {(across + down - 1.0f) * bottomRight + (1.0f - down) * topRight + (1.0f - across) * bottomLeft,
                  {(bottomRight - bottomLeft) / step, (bottomRight - topRight) / step}};
    }
    if (std::abs(worldX) > halfSize) result.gradient.x = 0.0f;
    if (std::abs(worldZ) > halfSize) result.gradient.y = 0.0f;
    return result;
}

MarsCoordinates Terrain::toMarsCoordinates(glm::vec2 position) {
    const auto offset = glm::dvec2(position) - glm::dvec2(spawnPosition);
    return {spawnCoordinates.latitude - glm::degrees(offset.y / marsRadius),
            spawnCoordinates.longitude + glm::degrees(offset.x / longitudeRadius)};
}

glm::dvec2 Terrain::fromMarsCoordinates(MarsCoordinates coordinates) {
    const double east = longitudeRadius * glm::radians(coordinates.longitude - spawnCoordinates.longitude);
    const double south = marsRadius * glm::radians(spawnCoordinates.latitude - coordinates.latitude);
    return glm::dvec2(spawnPosition) + glm::dvec2(east, south);
}

#include "terrain_lod.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <glm/common.hpp>
#include <glm/geometric.hpp>

namespace {
constexpr unsigned north = 1u << 0;
constexpr unsigned east = 1u << 1;
constexpr unsigned south = 1u << 2;
constexpr unsigned west = 1u << 3;
constexpr int hidden = -1;
constexpr float detailRadius = 20.0f;
constexpr float refinePixels = 1.5f;
constexpr float coarsenPixels = 1.2f;
constexpr float heightErrorPadding = 0.0001f;

using Triangle = std::array<glm::ivec2, 3>;

constexpr int vertexIndex(glm::ivec2 point) {
    return point.y * Terrain::gridSize + point.x;
}

int doubledArea(const Triangle& triangle) {
    const auto a = triangle[1] - triangle[0];
    const auto b = triangle[2] - triangle[0];
    return a.x * b.y - a.y * b.x;
}

glm::ivec2 stitch(glm::ivec2 point, int cells, int stride, unsigned mask) {
    if ((point.y == 0 && (mask & north)) || (point.y == cells && (mask & south))) {
        point.x -= point.x % (2 * stride);
    }
    if ((point.x == 0 && (mask & west)) || (point.x == cells && (mask & east))) {
        point.y -= point.y % (2 * stride);
    }
    return point;
}

template <typename Height>
float regularError(const Height& height, int cells, int stride) {
    float error = 0.0f;
    const float inverseStride = 1.0f / stride;
    for (int row = 0; row <= cells; ++row) {
        const int row0 = std::min(row / stride * stride, cells - stride);
        const float v = (row - row0) * inverseStride;
        for (int column = 0; column <= cells; ++column) {
            const int column0 = std::min(column / stride * stride, cells - stride);
            const float u = (column - column0) * inverseStride;
            const float right = height({column0 + stride, row0});
            const float bottom = height({column0, row0 + stride});
            const float interpolated = u + v <= 1.0f
                ? (1.0f - u - v) * height({column0, row0}) + u * right + v * bottom
                : (u + v - 1.0f) * height({column0 + stride, row0 + stride}) + (1.0f - u) * bottom + (1.0f - v) * right;
            error = std::max(error, std::abs(height({column, row}) - interpolated));
        }
    }
    return error;
}

template <typename Height>
float stitchedError(const Height& height, const Triangle& triangle) {
    const auto origin = triangle[0];
    const auto a = triangle[1] - origin;
    const auto b = triangle[2] - origin;
    const float base = height(origin);
    const float da = height(triangle[1]) - base;
    const float db = height(triangle[2]) - base;
    const glm::vec2 gradient = glm::vec2{da * b.y - db * a.y, db * a.x - da * b.x}
                              / static_cast<float>(doubledArea(triangle));
    const auto lo = glm::min(origin, glm::min(triangle[1], triangle[2]));
    const auto hi = glm::max(origin, glm::max(triangle[1], triangle[2]));
    float error = 0.0f;
    // Residuals within a fine triangle are interpolated from its vertices. The box
    // also includes vertices of fine triangles crossed by a stitched edge.
    for (int row = lo.y; row <= hi.y; ++row) {
        for (int column = lo.x; column <= hi.x; ++column) {
            const glm::ivec2 point{column, row};
            const float plane = base + glm::dot(gradient, glm::vec2(point - origin));
            error = std::max(error, std::abs(height(point) - plane));
        }
    }
    return error;
}

glm::vec4 matrixRow(const glm::mat4& matrix, int row) {
    return {matrix[0][row], matrix[1][row], matrix[2][row], matrix[3][row]};
}

float boundsRadius(glm::vec4 plane, glm::vec3 halfExtent) {
    return glm::dot(glm::abs(glm::vec3(plane)), halfExtent);
}

bool nearby(glm::vec3 point, glm::vec3 center, glm::vec3 halfExtent) {
    const auto delta = glm::max(glm::abs(glm::vec2{point.x - center.x, point.z - center.z})
                                - glm::vec2{halfExtent.x, halfExtent.z}, glm::vec2(0.0f));
    return glm::dot(delta, delta) <= detailRadius * detailRadius;
}
}

TerrainLod::TerrainLod(const Terrain& terrain) {
    static_assert((Terrain::gridSize - 1) % tileCells == 0);
    static_assert(tileCells % (1 << (levels - 1)) == 0);
    static_assert(tileCells * (Terrain::gridSize + 1) <= std::numeric_limits<std::uint16_t>::max());
    requestedLevels_.fill(hidden);

    std::array<std::array<std::vector<Triangle>, edgeMasks>, levels> stitchedTriangles;
    std::size_t capacity = 0;
    for (int level = 0; level < levels; ++level) {
        const int cells = tileCells >> level;
        capacity += 6 * cells * cells * (level == levels - 1 ? 1 : edgeMasks);
    }
    indices_.reserve(capacity);
    for (int level = 0; level < levels; ++level) {
        const int stride = 1 << level;
        const unsigned masks = level == levels - 1 ? 1 : edgeMasks;
        for (unsigned mask = 0; mask < masks; ++mask) {
            auto& range = ranges_[level][mask];
            range.first = static_cast<std::uint32_t>(indices_.size());
            for (int row = 0; row < tileCells; row += stride) {
                for (int column = 0; column < tileCells; column += stride) {
                    const glm::ivec2 topLeft{column, row};
                    const glm::ivec2 bottomLeft{column, row + stride};
                    const glm::ivec2 topRight{column + stride, row};
                    const glm::ivec2 bottomRight{column + stride, row + stride};
                    // When both edges collapse at this corner, the other diagonal
                    // keeps the interior vertex connected to both triangles.
                    const bool flip = column + stride == tileCells && row + stride == tileCells &&
                                      (mask & east) && (mask & south);
                    const auto regularTriangles = flip
                        ? std::array{Triangle{topLeft, bottomLeft, bottomRight}, Triangle{topLeft, bottomRight, topRight}}
                        : std::array{Triangle{topLeft, bottomLeft, topRight}, Triangle{topRight, bottomLeft, bottomRight}};
                    for (const auto& regular : regularTriangles) {
                        auto triangle = regular;
                        for (auto& vertex : triangle) vertex = stitch(vertex, tileCells, stride, mask);
                        if (doubledArea(triangle) == 0) continue;
                        for (const auto vertex : triangle) indices_.push_back(static_cast<std::uint16_t>(vertexIndex(vertex)));
                        if (flip || triangle != regular) stitchedTriangles[level][mask].push_back(triangle);
                    }
                }
            }
            range.count = static_cast<std::uint32_t>(indices_.size()) - range.first;
        }
    }

    const auto& vertices = terrain.vertices();
    for (int row = 0; row < tilesPerSide; ++row) {
        for (int column = 0; column < tilesPerSide; ++column) {
            const int index = row * tilesPerSide + column;
            auto& tile = tiles_[index];
            tile.vertexOffset = vertexIndex({column * tileCells, row * tileCells});
            tile.neighbors = {
                row > 0 ? index - tilesPerSide : hidden,
                column + 1 < tilesPerSide ? index + 1 : hidden,
                row + 1 < tilesPerSide ? index + tilesPerSide : hidden,
                column > 0 ? index - 1 : hidden,
            };
            const auto height = [&](glm::ivec2 point) {
                return vertices[tile.vertexOffset + vertexIndex(point)].position.y;
            };

            auto lo = vertices[tile.vertexOffset].position;
            auto hi = vertices[tile.vertexOffset + vertexIndex({tileCells, tileCells})].position;
            for (int z = 0; z <= tileCells; ++z) {
                for (int x = 0; x <= tileCells; ++x) {
                    const auto y = height({x, z});
                    lo.y = std::min(lo.y, y);
                    hi.y = std::max(hi.y, y);
                }
            }
            tile.center = (lo + hi) * 0.5f;
            tile.halfExtent = (hi - lo) * 0.5f;

            float maxError = 0.0f;
            for (int level = 0; level < levels; ++level) {
                const auto baseError = level == 0 ? 0.0f : regularError(height, tileCells, 1 << level) + heightErrorPadding;
                const unsigned masks = level == levels - 1 ? 1 : edgeMasks;
                for (unsigned mask = 0; mask < masks; ++mask) {
                    float error = baseError;
                    for (const auto& triangle : stitchedTriangles[level][mask]) {
                        error = std::max(error, stitchedError(height, triangle) + heightErrorPadding);
                    }
                    if (level == 0) tile.fineSeamErrors[mask] = error;
                    maxError = std::max(maxError, error);
                }
                // Refinement imposed by a neighbor must also fit the same budget.
                tile.maxErrors[level] = maxError;
            }
        }
    }
}

std::span<const TerrainLod::Draw> TerrainLod::select(const glm::mat4& viewProjection, glm::vec2 viewport,
                                                    glm::vec3 eye, glm::vec3 rover) {
    const auto x = matrixRow(viewProjection, 0);
    const auto y = matrixRow(viewProjection, 1);
    const auto z = matrixRow(viewProjection, 2);
    const auto w = matrixRow(viewProjection, 3);
    const std::array planes{w + x, w - x, w + y, w - y, z, w - z};

    // Bound the change in normalized screen coordinates from a height displacement.
    // The W term accounts for the change in perspective depth when height changes.
    const auto up = viewProjection[1];
    const float pixelScale = glm::length(0.5f * viewport * (glm::abs(glm::vec2(up)) + std::abs(up.w)));
    std::array<int, tileCount> selected;
    selected.fill(hidden);
    for (int index = 0; index < tileCount; ++index) {
        const auto& tile = tiles_[index];
        if (std::ranges::any_of(planes, [&](glm::vec4 plane) {
                return glm::dot(plane, glm::vec4(tile.center, 1.0f)) + boundsRadius(plane, tile.halfExtent) < -0.0001f;
            })) {
            continue;
        }

        const float minW = glm::dot(w, glm::vec4(tile.center, 1.0f)) - boundsRadius(w, tile.halfExtent);
        const float metersPerPixel = pixelScale > 0.0f ? std::max(0.0f, minW) / pixelScale
                                                      : std::numeric_limits<float>::infinity();
        const float refineLimit = refinePixels * metersPerPixel;
        const float coarsenLimit = coarsenPixels * metersPerPixel;
        const int previous = requestedLevels_[index];

        // A forced fine tile can still need to promote a neighbor to protect its edge.
        // Track the permitted seams independently of the final neighbor adjustments.
        if (tile.maxErrors[0] < coarsenLimit) {
            fineSeams_[index] = std::numeric_limits<std::uint16_t>::max();
        } else {
            std::uint16_t allowed = 1u;
            for (unsigned mask = 1; mask < edgeMasks; ++mask) {
                const auto bit = static_cast<std::uint16_t>(1u << mask);
                const float error = tile.fineSeamErrors[mask];
                const bool wasAllowed = previous == hidden || (fineSeams_[index] & bit);
                if (wasAllowed ? error <= refineLimit : error < coarsenLimit) allowed |= bit;
            }
            fineSeams_[index] = allowed;
        }

        selected[index] = 0;
        if (minW <= 0.0f || nearby(eye, tile.center, tile.halfExtent) || nearby(rover, tile.center, tile.halfExtent)) {
            continue;
        }
        for (int level = levels - 1; level > 0; --level) {
            const float error = tile.maxErrors[level];
            const bool coarsening = previous != hidden && level > previous;
            if (coarsening ? error < coarsenLimit : error <= refineLimit) {
                selected[index] = level;
                break;
            }
        }
    }
    // Keep hysteresis on the requested levels. Neighbor constraints only refine
    // the current frame and must not feed back into the next selection.
    requestedLevels_ = selected;

    const auto stitchMask = [&](int index) {
        unsigned mask = 0;
        for (unsigned side = 0; side < tiles_[index].neighbors.size(); ++side) {
            const int neighbor = tiles_[index].neighbors[side];
            if (neighbor != hidden && selected[neighbor] > selected[index]) mask |= 1u << side;
        }
        return mask;
    };
    for (;;) {
        bool balanced = true;
        for (int index = 0; index < tileCount; ++index) {
            if (selected[index] == hidden) continue;
            for (const int neighbor : tiles_[index].neighbors) {
                if (neighbor == hidden || selected[neighbor] == hidden) continue;
                if (selected[index] > selected[neighbor] + 1) {
                    selected[index] = selected[neighbor] + 1;
                    balanced = false;
                }
            }
        }
        if (!balanced) continue;

        // A seam that exceeds the screen error budget promotes its coarse neighbor.
        auto refined = selected;
        for (int index = 0; index < tileCount; ++index) {
            if (selected[index] != 0) continue;
            const unsigned mask = stitchMask(index);
            if (fineSeams_[index] & (1u << mask)) continue;
            for (unsigned side = 0; side < tiles_[index].neighbors.size(); ++side) {
                if (!(mask & (1u << side))) continue;
                const int neighbor = tiles_[index].neighbors[side];
                refined[neighbor] = 0;
            }
        }
        if (selected == refined) break;
        selected = refined;
    }

    std::size_t count = 0;
    for (int index = 0; index < tileCount; ++index) {
        if (selected[index] == hidden) continue;
        const auto range = ranges_[selected[index]][stitchMask(index)];
        draws_[count++] = {range.first, range.count, tiles_[index].vertexOffset};
    }
    return {draws_.data(), count};
}

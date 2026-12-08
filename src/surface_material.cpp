#include "surface_material.hpp"
#include "regolith_rgb.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

namespace {
using surfaceMaterial::tileSize;

constexpr std::uint32_t overlap = 32;
constexpr std::uint32_t sourceSide = tileSize + overlap;
static_assert(sizeof(regolithRgb) == sourceSide * sourceSide * 3);

std::array<float, 256> srgbToLinearTable() {
    std::array<float, 256> table{};
    for (std::size_t sample = 0; sample < table.size(); ++sample) {
        const float value = static_cast<float>(sample) / 255.0f;
        table[sample] = value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f);
    }
    return table;
}

glm::vec3 sourceColor(std::uint32_t column, std::uint32_t row, const std::array<float, 256>& linear) {
    const auto offset = (static_cast<std::size_t>(row) * sourceSide + column) * 3;
    return {linear[regolithRgb[offset]], linear[regolithRgb[offset + 1]], linear[regolithRgb[offset + 2]]};
}

float edgeWeight(std::uint32_t coordinate) {
    return glm::smoothstep(0.0f, static_cast<float>(overlap), static_cast<float>(coordinate));
}

glm::vec3 tileColor(std::uint32_t column, std::uint32_t row, const std::array<float, 256>& linear) {
    const auto blendRow = [&](std::uint32_t sourceRow) {
        const auto color = sourceColor(column, sourceRow, linear);
        return column < overlap ? glm::mix(sourceColor(column + tileSize, sourceRow, linear), color, edgeWeight(column))
                                : color;
    };
    const auto color = blendRow(row);
    return row < overlap ? glm::mix(blendRow(row + tileSize), color, edgeWeight(row)) : color;
}

std::uint8_t toByte(float value) {
    return static_cast<std::uint8_t>(std::clamp(value, 0.0f, 1.0f) * 255.0f + 0.5f);
}

std::size_t sampleIndex(std::uint32_t column, std::uint32_t row) {
    return static_cast<std::size_t>(row % tileSize) * tileSize + column % tileSize;
}

void appendMipmaps(std::vector<std::uint8_t>& pixels) {
    std::size_t previousOffset = 0;
    for (std::uint32_t side = tileSize / 2; side > 0; side /= 2) {
        const auto nextOffset = pixels.size();
        const auto previousSide = 2 * side;
        for (std::uint32_t row = 0; row < side; ++row) {
            for (std::uint32_t column = 0; column < side; ++column) {
                const auto topLeft = previousOffset + (2 * row * previousSide + 2 * column) * 4;
                const auto bottomLeft = topLeft + previousSide * 4;
                for (std::size_t channel = 0; channel < 4; ++channel) {
                    const int sum = pixels[topLeft + channel] + pixels[topLeft + 4 + channel]
                                  + pixels[bottomLeft + channel] + pixels[bottomLeft + 4 + channel];
                    pixels.push_back(static_cast<std::uint8_t>((sum + 2) / 4));
                }
            }
        }
        previousOffset = nextOffset;
    }
}
}

std::vector<std::uint8_t> surfaceMaterial::buildTexture() {
    constexpr std::size_t sampleCount = tileSize * tileSize;
    std::vector<float> heights(sampleCount);
    std::vector<std::uint8_t> pixels(sampleCount * 4);
    pixels.reserve(4 * (sampleCount * 4 - 1) / 3);
    const auto linear = srgbToLinearTable();
    constexpr glm::vec3 luminanceWeights{0.2126f, 0.7152f, 0.0722f};

    for (std::uint32_t row = 0; row < tileSize; ++row) {
        for (std::uint32_t column = 0; column < tileSize; ++column) {
            const auto color = tileColor(column, row, linear);
            const float luminance = glm::dot(color, luminanceWeights);
            const float warmth = std::max(color.r - color.b, 0.0f);
            const float basalt = 1.0f - glm::smoothstep(0.025f, 0.21f, warmth);
            const auto index = sampleIndex(column, row);
            heights[index] = 0.030f * luminance + 0.019f * basalt;
            pixels[index * 4 + 2] = toByte(luminance);
            pixels[index * 4 + 3] = toByte(warmth);
        }
    }

    constexpr float slopeScale = static_cast<float>(tileSize) / (2.0f * tileMeters);
    for (std::uint32_t row = 0; row < tileSize; ++row) {
        for (std::uint32_t column = 0; column < tileSize; ++column) {
            const float slopeX = (heights[sampleIndex(column + 1, row)] - heights[sampleIndex(column + tileSize - 1, row)]) * slopeScale;
            const float slopeZ = (heights[sampleIndex(column, row + 1)] - heights[sampleIndex(column, row + tileSize - 1)]) * slopeScale;
            const auto offset = sampleIndex(column, row) * 4;
            pixels[offset] = toByte(0.5f + 0.5f * slopeX);
            pixels[offset + 1] = toByte(0.5f + 0.5f * slopeZ);
        }
    }

    appendMipmaps(pixels);
    return pixels;
}

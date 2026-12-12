#include "rover_model.hpp"
#include "settings.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {
constexpr char modelName[] = "rover-mesh.bin";
constexpr std::array staticModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '1'};
constexpr std::array wheelModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '2'};
constexpr std::array cameraModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '3'};
constexpr std::array modelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '4'};

struct ModelHeader {
    std::array<char, 8> signature;
    std::uint32_t vertexCount;
    std::uint32_t indexCount;
    std::uint32_t partCount;
    std::uint32_t textureCount;
    RoverChassis chassis;
};

struct StaticModelPart {
    std::uint32_t firstIndex;
    std::uint32_t indexCount;
    std::uint32_t texture;
    glm::vec4 colorAndRoughness;
};

static_assert(sizeof(float) == 4 && std::endian::native == std::endian::little);
static_assert(sizeof(ModelHeader) == 60);
static_assert(sizeof(RoverVertex) == 32);
static_assert(sizeof(StaticModelPart) == 28);
static_assert(sizeof(RoverPart) == 32);
static_assert(sizeof(RoverWheels) == roverWheelCount * 16);
static_assert(sizeof(RoverCameraRig) == 40);
static_assert(sizeof(RoverSuspensionRig) == roverSuspensionPartCount * 12);

[[noreturn]] void invalidModel(std::string_view reason) {
    throw std::runtime_error("Invalid rover-mesh.bin (" + std::string(reason) + ")");
}

bool finitePoint(const glm::vec3& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

class ModelReader {
public:
    explicit ModelReader(const std::filesystem::path& path) : file_(path, std::ios::binary | std::ios::ate) {
        if (!file_) {
            throw std::runtime_error("Could not open rover-mesh.bin beside the executable");
        }
        const auto size = file_.tellg();
        if (size < 0 || !file_.seekg(0)) invalidModel("file size");
        remaining_ = static_cast<std::uint64_t>(size);
    }

    template <class T>
    T read() {
        T value;
        readBytes(std::as_writable_bytes(std::span(&value, 1)));
        return value;
    }

    template <class T>
    std::vector<T> readArray(std::uint64_t count) {
        if (count > remaining_ / sizeof(T)) invalidModel("incomplete data");
        std::vector<T> values(static_cast<std::size_t>(count));
        readBytes(std::as_writable_bytes(std::span(values)));
        return values;
    }

    std::uint64_t remaining() const { return remaining_; }

private:
    void readBytes(std::span<std::byte> bytes) {
        if (bytes.size() > remaining_ ||
            !file_.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
            invalidModel("incomplete data");
        }
        remaining_ -= bytes.size();
    }

    std::ifstream file_;
    std::uint64_t remaining_;
};

RoverTexture readTexture(ModelReader& reader) {
    const auto width = reader.read<std::uint32_t>();
    const auto height = reader.read<std::uint32_t>();
    if (!std::has_single_bit(width) || !std::has_single_bit(height)) invalidModel("texture dimensions");
    const auto levelCount = static_cast<std::uint32_t>(std::bit_width(std::max(width, height)));
    std::uint64_t bytes = 0;
    for (std::uint32_t level = 0; level < levelCount; ++level) {
        const auto pixels = static_cast<std::uint64_t>(std::max(1u, width >> level)) * std::max(1u, height >> level);
        if (pixels > (reader.remaining() - bytes) / 4u) invalidModel("incomplete texture");
        bytes += 4u * pixels;
    }
    return {width, height, levelCount, reader.readArray<std::uint8_t>(bytes)};
}

std::vector<RoverPart> readParts(ModelReader& reader, std::uint32_t count, bool articulated) {
    if (articulated) return reader.readArray<RoverPart>(count);

    const auto staticParts = reader.readArray<StaticModelPart>(count);
    std::vector<RoverPart> parts;
    parts.reserve(staticParts.size());
    for (const auto& part : staticParts) {
        parts.push_back({part.firstIndex, part.indexCount, part.texture, 0, part.colorAndRoughness});
    }
    return parts;
}
}

RoverModel loadRoverModel() {
    ModelReader reader(executableDirectory() / modelName);
    const auto header = reader.read<ModelHeader>();
    const bool hasSuspension = header.signature == modelSignature;
    const bool hasCameras = hasSuspension || header.signature == cameraModelSignature;
    const bool articulated = hasCameras || header.signature == wheelModelSignature;
    if (!articulated && header.signature != staticModelSignature) invalidModel("resource version");
    if (header.vertexCount == 0 || header.indexCount == 0 || header.partCount == 0 ||
        header.textureCount == 0 || header.textureCount > header.partCount ||
        header.partCount > header.indexCount / 3) {
        invalidModel("mesh counts");
    }
    const auto& chassis = header.chassis;
    if (!finitePoint(chassis.cameraMount) ||
        !std::ranges::all_of(chassis.axles, [](const auto& axle) {
            return std::isfinite(axle.x) && axle.x > 0.0f && std::isfinite(axle.y);
        }) || !(chassis.axles[0].y < chassis.axles[1].y && chassis.axles[1].y < chassis.axles[2].y)) {
        invalidModel("camera mount or wheel layout");
    }

    std::optional<RoverWheels> wheels;
    if (articulated) {
        wheels = reader.read<RoverWheels>();
        if (!std::ranges::all_of(*wheels, [](const auto& wheel) {
                return finitePoint(wheel.center) && std::isfinite(wheel.radius) && wheel.radius > 0.0f;
            })) {
            invalidModel("wheel geometry");
        }
    }

    const auto cameras = hasCameras ? reader.read<RoverCameraRig>() : RoverCameraRig{};
    if (!finitePoint(cameras.frontMount) || !finitePoint(cameras.rearMount) || !finitePoint(cameras.modelCenter) ||
        !std::isfinite(cameras.modelRadius) || cameras.modelRadius <= 0.0f) {
        invalidModel("camera geometry");
    }

    std::optional<RoverSuspensionRig> suspension;
    if (hasSuspension) {
        suspension = reader.read<RoverSuspensionRig>();
        if (!std::ranges::all_of(suspension->rockerPivots, finitePoint) ||
            !std::ranges::all_of(suspension->bogiePivots, finitePoint) ||
            !std::ranges::all_of(suspension->steeringPivots, finitePoint)) {
            invalidModel("suspension geometry");
        }
        for (std::size_t side = 0; side < roverSideCount; ++side) {
            const auto& front = (*wheels)[side].center;
            const auto& middle = (*wheels)[roverSideCount + side].center;
            const auto& rear = (*wheels)[2 * roverSideCount + side].center;
            const auto& rocker = suspension->rockerPivots[side];
            const auto& bogie = suspension->bogiePivots[side];
            if (!(front.z < rocker.z && rocker.z < bogie.z &&
                  middle.z < bogie.z && bogie.z < rear.z)) {
                invalidModel("suspension pivot order");
            }
        }
    }

    RoverModel model{
        .chassis = chassis,
        .wheels = wheels,
        .cameras = cameras,
        .suspension = suspension,
        .vertices = reader.readArray<RoverVertex>(header.vertexCount),
        .indices = reader.readArray<std::uint32_t>(header.indexCount),
        .parts = readParts(reader, header.partCount, articulated),
        .textures = {},
    };
    if (!std::ranges::all_of(model.indices, [&](auto index) { return index < model.vertices.size(); })) {
        invalidModel("vertex index");
    }
    std::uint32_t nextIndex = 0;
    std::array<bool, roverWheelCount + roverSuspensionPartCount> movingParts{};
    const auto movingPartCount = hasSuspension ? movingParts.size() : articulated ? roverWheelCount : 0;
    for (const auto& part : model.parts) {
        if (part.firstIndex != nextIndex || part.indexCount == 0 || part.indexCount % 3 != 0 ||
            part.indexCount > header.indexCount - nextIndex || part.texture >= header.textureCount) {
            invalidModel("material index range");
        }
        if (part.transform > movingPartCount) invalidModel("mesh transform index");
        if (part.transform != 0) movingParts[part.transform - 1] = true;
        nextIndex += part.indexCount;
    }
    if (nextIndex != header.indexCount) invalidModel("mesh parts");
    if (!std::ranges::all_of(std::span(movingParts).first(movingPartCount), [](bool present) { return present; })) {
        invalidModel("missing moving part geometry");
    }
    if (header.textureCount > reader.remaining() / 12) invalidModel("texture count");
    model.textures.reserve(header.textureCount);
    for (std::uint32_t index = 0; index < header.textureCount; ++index) {
        model.textures.push_back(readTexture(reader));
    }
    if (reader.remaining() != 0) invalidModel("unexpected data at end");
    return model;
}

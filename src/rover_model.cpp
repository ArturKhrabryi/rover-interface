#include "rover_model.hpp"
#include "paths.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <glm/common.hpp>
#include <glm/geometric.hpp>

namespace {
constexpr char modelName[] = "rover-mesh.bin";
constexpr std::array staticModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '1'};
constexpr std::array wheelModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '2'};
constexpr std::array cameraModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '3'};
constexpr std::array suspensionModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '4'};
constexpr std::array armModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '5'};
constexpr std::array watsonModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '6'};
constexpr std::array mastModelSignature{'R', 'O', 'V', 'E', 'R', '0', '0', '7'};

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
static_assert(sizeof(RoverMastRig) == 24);
static_assert(sizeof(RoverArmCamera) == 36);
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

RoverArmRig readArm(ModelReader& reader, bool hasWatson) {
    const auto pivots = reader.read<std::array<glm::vec3, roverArmJointCount>>();
    const auto duration = reader.read<float>();
    const auto count = reader.read<std::uint32_t>();
    if (!std::ranges::all_of(pivots, finitePoint) || !std::isfinite(duration) || duration <= 0.0f || count < 2) {
        invalidModel("arm geometry or animation length");
    }

    // The resource stores quaternions in W, X, Y, Z order.
    using PackedPose = std::array<std::array<float, 4>, roverArmJointCount>;
    const auto packed = reader.readArray<PackedPose>(count);
    RoverArmRig arm{pivots, duration, {}};
    arm.poses.reserve(count);
    for (const auto& rotations : packed) {
        RoverArmPose pose;
        for (std::size_t joint = 0; joint < pose.size(); ++joint) {
            const auto& q = rotations[joint];
            const glm::quat rotation(q[0], q[1], q[2], q[3]);
            if (!(std::abs(glm::dot(rotation, rotation) - 1.0f) <= 0.001f)) {
                invalidModel("arm rotation");
            }
            pose[joint] = glm::normalize(rotation);
        }
        arm.poses.push_back(pose);
    }
    if (!std::ranges::all_of(arm.poses.front(), [](const auto& rotation) {
            return std::abs(rotation.x) <= 0.0001f && std::abs(rotation.y) <= 0.0001f && std::abs(rotation.z) <= 0.0001f;
        })) {
        invalidModel("arm stowed pose");
    }
    if (hasWatson) {
        const auto camera = reader.read<RoverArmCamera>();
        if (!finitePoint(camera.eye) || !finitePoint(camera.forward) || !finitePoint(camera.up) ||
            std::abs(glm::dot(camera.forward, camera.forward) - 1.0f) > 0.0001f ||
            std::abs(glm::dot(camera.up, camera.up) - 1.0f) > 0.0001f ||
            std::abs(glm::dot(camera.forward, camera.up)) > 0.0001f) {
            invalidModel("WATSON optical frame");
        }
        arm.watson = camera;
    }
    return arm;
}

// Sample the surface once on load, including the interiors of long, thin
// triangles on the arm tubes. Weld nearby samples across material seams.
void sampleArmContacts(RoverModel& model) {
    constexpr auto firstLink = 1 + roverWheelCount + roverSuspensionPartCount;
    constexpr float spacing = 0.025f;
    for (std::size_t link = 0; link < roverArmJointCount; ++link) {
        std::set<std::array<float, 3>> cells;
        const auto vertex = [&](std::size_t i) { return model.vertices[model.indices[i]].position; };
        for (const auto& part : model.parts) {
            if (part.transform != firstLink + link) continue;
            for (std::size_t i = part.firstIndex; i < part.firstIndex + part.indexCount; i += 3) {
                const auto a = vertex(i), b = vertex(i + 1), c = vertex(i + 2);
                if (!finitePoint(a) || !finitePoint(b) || !finitePoint(c)) invalidModel("arm mesh position");
                const float length = std::max({glm::length(a - b), glm::length(b - c), glm::length(c - a)});
                // Bound subdivision even if an asset declares an excessive model radius.
                constexpr float maxLinkSpan = 2.0f;
                if (!(length <= std::min(maxLinkSpan, 2 * model.cameras.modelRadius))) invalidModel("arm triangle size");
                const auto steps = std::max(1, static_cast<int>(std::ceil(length / spacing)));
                const auto du = (b - a) / static_cast<float>(steps);
                const auto dv = (c - a) / static_cast<float>(steps);
                for (int u = 0; u <= steps; ++u) {
                    for (int v = 0; v <= steps - u; ++v) {
                        const auto p = a + du * static_cast<float>(u) + dv * static_cast<float>(v);
                        const auto cell = glm::round(p / spacing);
                        if (cells.insert({cell.x, cell.y, cell.z}).second) {
                            model.arm->contactPoints[link].push_back(p);
                        }
                    }
                }
            }
        }
    }
}
}

RoverModel loadRoverModel() {
    ModelReader reader(executableDirectory() / modelName);
    const auto header = reader.read<ModelHeader>();
    const bool hasMast = header.signature == mastModelSignature;
    const bool hasWatson = hasMast || header.signature == watsonModelSignature;
    const bool hasArm = hasWatson || header.signature == armModelSignature;
    const bool hasSuspension = hasArm || header.signature == suspensionModelSignature;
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

    RoverCameraRig cameras;
    if (hasCameras) {
        cameras.frontMount = reader.read<glm::vec3>();
        cameras.rearMount = reader.read<glm::vec3>();
        cameras.modelCenter = reader.read<glm::vec3>();
        cameras.modelRadius = reader.read<float>();
    }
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

    auto arm = hasArm ? std::optional(readArm(reader, hasWatson)) : std::nullopt;
    if (hasMast) {
        cameras.mast = reader.read<RoverMastRig>();
        if (!finitePoint(cameras.mast->yawPivot) || !finitePoint(cameras.mast->pitchPivot) ||
            cameras.mast->pitchPivot.y <= cameras.mast->yawPivot.y) {
            invalidModel("mast geometry");
        }
    }
    RoverModel model{
        .chassis = chassis,
        .wheels = wheels,
        .cameras = cameras,
        .suspension = suspension,
        .arm = std::move(arm),
        .vertices = reader.readArray<RoverVertex>(header.vertexCount),
        .indices = reader.readArray<std::uint32_t>(header.indexCount),
        .parts = readParts(reader, header.partCount, articulated),
        .textures = {},
    };
    if (!std::ranges::all_of(model.indices, [&](auto index) { return index < model.vertices.size(); })) {
        invalidModel("vertex index");
    }
    std::uint32_t nextIndex = 0;
    constexpr auto runningGearPartCount = roverWheelCount + roverSuspensionPartCount;
    constexpr auto armEnd = runningGearPartCount + roverArmJointCount;
    std::array<bool, armEnd + roverMastPartCount> movingParts{};
    const auto movingPartCount = hasMast ? movingParts.size() : hasArm ? armEnd : hasSuspension ? runningGearPartCount
                               : articulated ? roverWheelCount : 0;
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
    if (model.arm) sampleArmContacts(model);
    if (header.textureCount > reader.remaining() / 12) invalidModel("texture count");
    model.textures.reserve(header.textureCount);
    for (std::uint32_t index = 0; index < header.textureCount; ++index) {
        model.textures.push_back(readTexture(reader));
    }
    if (reader.remaining() != 0) invalidModel("unexpected data at end");
    return model;
}

#include "renderer.hpp"
#include "hud_render.hpp"
#include "launch_settings.hpp"
#include "launcher_font.hpp"
#include "rover_frame.hpp"
#include "rover_model.hpp"
#include "shaders.hpp"
#include "surface_material.hpp"
#include "terrain.hpp"
#include "terrain_lod.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#define VULKAN_HPP_NO_STRUCT_CONSTRUCTORS
#define GLFW_INCLUDE_NONE
#include <vulkan/vulkan_raii.hpp>
#include <GLFW/glfw3.h>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>

namespace {
constexpr std::uint64_t frameWaitTimeoutNs = 50'000'000;
constexpr const char* swapchainExtension = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
constexpr glm::vec4 skyColor{0.40f, 0.262f, 0.202f, 1.0f};
constexpr glm::vec4 worldUp{0.0f, 1.0f, 0.0f, 0.0f};
constexpr auto hostMemory = vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent;
constexpr auto sceneStages = vk::ShaderStageFlagBits::eVertex | vk::ShaderStageFlagBits::eFragment;

float srgbToLinear(float value) {
    return value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f);
}

float linearToSrgb(float value) {
    return value <= 0.0031308f ? value * 12.92f : 1.055f * std::pow(value, 1.0f / 2.4f) - 0.055f;
}

void appendMipmaps(std::vector<std::uint8_t>& pixels, vk::Extent3D extent, std::uint32_t levels, bool srgb) {
    auto width = extent.width;
    auto height = extent.height;
    std::size_t offset = 0;
    for (std::uint32_t level = 1; level < levels; ++level) {
        const auto nextWidth = std::max(1u, width / 2);
        const auto nextHeight = std::max(1u, height / 2);
        const auto nextOffset = pixels.size();
        pixels.resize(nextOffset + static_cast<std::size_t>(nextWidth) * nextHeight * 4);
        const float area = static_cast<float>(width) * static_cast<float>(height);

        // Integrate the whole source footprint, including the last texel of an odd-sized level.
        for (std::uint32_t row = 0; row < nextHeight; ++row) {
            const auto top = static_cast<std::uint64_t>(row) * height;
            const auto bottom = top + height;
            for (std::uint32_t column = 0; column < nextWidth; ++column) {
                const auto left = static_cast<std::uint64_t>(column) * width;
                const auto right = left + width;
                glm::vec4 sum(0.0f);
                for (auto sy = top / nextHeight; sy <= (bottom - 1) / nextHeight; ++sy) {
                    const auto overlapY = std::min(bottom, (sy + 1) * nextHeight) - std::max(top, sy * nextHeight);
                    for (auto sx = left / nextWidth; sx <= (right - 1) / nextWidth; ++sx) {
                        const auto overlapX = std::min(right, (sx + 1) * nextWidth) - std::max(left, sx * nextWidth);
                        const auto index = offset + (static_cast<std::size_t>(sy) * width + sx) * 4;
                        glm::vec4 sample(pixels[index], pixels[index + 1], pixels[index + 2], pixels[index + 3]);
                        sample /= 255.0f;
                        if (srgb) {
                            sample.r = srgbToLinear(sample.r) * sample.a;
                            sample.g = srgbToLinear(sample.g) * sample.a;
                            sample.b = srgbToLinear(sample.b) * sample.a;
                        }
                        sum += sample * static_cast<float>(overlapX * overlapY);
                    }
                }

                auto result = sum / area;
                if (srgb && result.a > 0.0f) {
                    result.r = linearToSrgb(result.r / result.a);
                    result.g = linearToSrgb(result.g / result.a);
                    result.b = linearToSrgb(result.b / result.a);
                } else if (srgb) {
                    result = {1.0f, 1.0f, 1.0f, 0.0f};
                }
                const auto index = nextOffset + (static_cast<std::size_t>(row) * nextWidth + column) * 4;
                for (int channel = 0; channel < 4; ++channel) {
                    pixels[index + channel] = static_cast<std::uint8_t>(std::clamp(result[channel], 0.0f, 1.0f) * 255.0f + 0.5f);
                }
            }
        }
        offset = nextOffset;
        width = nextWidth;
        height = nextHeight;
    }
}

struct Buffer {
    vk::raii::DeviceMemory memory{nullptr};
    vk::raii::Buffer handle{nullptr};
};

class MappedMemory {
public:
    MappedMemory(const vk::raii::DeviceMemory& memory, vk::DeviceSize size)
        : memory_(memory), data_(static_cast<std::byte*>(memory.mapMemory(0, size))) {}

    ~MappedMemory() { memory_.unmapMemory(); }

    MappedMemory(const MappedMemory&) = delete;
    MappedMemory& operator=(const MappedMemory&) = delete;

    std::byte* data() const { return data_; }

private:
    const vk::raii::DeviceMemory& memory_;
    std::byte* data_;
};

struct Texture {
    vk::raii::DeviceMemory memory{nullptr};
    vk::raii::Image image{nullptr};
    vk::raii::ImageView view{nullptr};
    vk::raii::Sampler sampler{nullptr};
};

struct SceneParams {
    glm::mat4 viewProjection;
    glm::vec4 eyePosition;
    glm::vec4 sunAndScale;
    glm::vec4 sky;
};

struct RoverSceneParams {
    glm::mat4 clipFromPart;
    glm::vec4 eyePosition;
    glm::vec4 sunDirection;
    glm::vec4 worldUp;
};

static_assert(sizeof(SceneParams) == 112);
constexpr std::uint32_t roverPushSize = sizeof(RoverSceneParams) + sizeof(glm::vec4);
static_assert(roverPushSize == 128);

struct PresentImage {
    vk::raii::ImageView view;
    vk::raii::Framebuffer framebuffer;
    vk::raii::Semaphore rendered;
};

struct Attachment {
    vk::raii::DeviceMemory memory{nullptr};
    vk::raii::Image image{nullptr};
    vk::raii::ImageView view{nullptr};
};

struct Swapchain {
    vk::raii::SwapchainKHR handle{nullptr};
    vk::Extent2D extent;
    Attachment color;
    Attachment depth;
    std::vector<PresentImage> images;
};
}

struct Renderer::Impl {
    vk::raii::Context context;
    vk::raii::Instance instance{nullptr};
    vk::raii::SurfaceKHR surface{nullptr};
    vk::raii::PhysicalDevice physical{nullptr};
    vk::raii::Device device{nullptr};
    vk::raii::Queue graphics{nullptr};
    vk::raii::Queue present{nullptr};
    std::uint32_t graphicsFamily = 0;
    std::uint32_t presentFamily = 0;
    float textureAnisotropy = 1.0f;

    std::vector<GraphicsDevice> devices;
    vk::PresentModeKHR presentMode = vk::PresentModeKHR::eFifo;
    std::unique_ptr<TerrainLod> terrainLod;
    Buffer geometry;
    vk::DeviceSize indexOffset = 0;
    Buffer roverGeometry;
    vk::DeviceSize roverIndexOffset = 0;
    std::vector<RoverPart> roverParts;
    vk::raii::CommandPool commandPool{nullptr};
    vk::raii::CommandBuffer command{nullptr};
    vk::raii::Fence frameDone{nullptr};
    vk::raii::Semaphore acquired{nullptr};

    Buffer hudGeometry;
    std::optional<MappedMemory> hudMapped;
    std::vector<hud::Vertex> hudVertices;
    Texture surfaceMap;
    Texture hudAtlas;
    std::vector<Texture> roverTextures;
    vk::raii::DescriptorSetLayout textureLayout{nullptr};
    vk::raii::DescriptorPool texturePool{nullptr};
    vk::raii::DescriptorSet surfaceDescriptor{nullptr};
    vk::raii::DescriptorSet hudDescriptor{nullptr};
    std::vector<vk::raii::DescriptorSet> roverDescriptors;
    vk::raii::PipelineLayout hudLayout{nullptr};

    vk::Format colorFormat = vk::Format::eUndefined;
    vk::Format depthFormat = vk::Format::eUndefined;
    vk::SampleCountFlagBits samples = vk::SampleCountFlagBits::e1;
    vk::raii::PipelineLayout layout{nullptr};
    vk::raii::PipelineLayout roverLayout{nullptr};
    vk::raii::RenderPass renderPass{nullptr};
    vk::raii::Pipeline pipeline{nullptr};
    vk::raii::Pipeline hudPipeline{nullptr};
    vk::raii::Pipeline roverPipeline{nullptr};
    std::optional<Swapchain> swapchain;
    vk::Extent2D framebufferSize{};

    Impl(GLFWwindow* window, const LaunchSettings* settings) {
        std::uint32_t extensionCount = 0;
        const char** extensions = glfwGetRequiredInstanceExtensions(&extensionCount);
        if (!extensions) {
            throw std::runtime_error("GLFW could not find a Vulkan loader with window surface support");
        }
        const vk::ApplicationInfo application{.pApplicationName = "Mars Surface", .apiVersion = VK_API_VERSION_1_0};
        // Keep ownership while Vulkan-Hpp allocates the RAII dispatcher.
        auto nativeInstance = vk::createInstanceUnique({
            .pApplicationInfo = &application,
            .enabledExtensionCount = extensionCount,
            .ppEnabledExtensionNames = extensions,
        });
        instance = vk::raii::Instance(context, static_cast<VkInstance>(*nativeInstance));
        static_cast<void>(nativeInstance.release());
        VkSurfaceKHR nativeSurface = VK_NULL_HANDLE;
        if (glfwCreateWindowSurface(static_cast<VkInstance>(*instance), window, nullptr, &nativeSurface) != VK_SUCCESS) {
            throw std::runtime_error("Could not create the Vulkan window surface");
        }
        surface = vk::raii::SurfaceKHR(instance, nativeSurface);
        selectDevice(settings ? settings->device : "auto");
        if (settings) {
            samples = static_cast<vk::SampleCountFlagBits>(settings->samples);
            textureAnisotropy = static_cast<float>(settings->anisotropy);
            if (settings->presentation == Presentation::immediate) presentMode = vk::PresentModeKHR::eImmediate;
            if (settings->presentation == Presentation::mailbox) presentMode = vk::PresentModeKHR::eMailbox;
            const auto modes = physical.getSurfacePresentModesKHR(*surface);
            if (std::ranges::find(modes, presentMode) == modes.end())
                throw std::runtime_error("Presentation mode unavailable on this display");
            if (textureAnisotropy > 1 && (!physical.getFeatures().samplerAnisotropy ||
                textureAnisotropy > physical.getProperties().limits.maxSamplerAnisotropy))
                throw std::runtime_error("Anisotropic filter unavailable on this device");
        }

        constexpr float priority = 1.0f;
        const std::array queues{
            vk::DeviceQueueCreateInfo{.queueFamilyIndex = graphicsFamily, .queueCount = 1, .pQueuePriorities = &priority},
            vk::DeviceQueueCreateInfo{.queueFamilyIndex = presentFamily, .queueCount = 1, .pQueuePriorities = &priority},
        };
        const vk::PhysicalDeviceFeatures features{.samplerAnisotropy = textureAnisotropy > 1.0f};
        auto nativeDevice = (*physical).createDeviceUnique({
            .queueCreateInfoCount = graphicsFamily == presentFamily ? 1u : 2u,
            .pQueueCreateInfos = queues.data(),
            .enabledExtensionCount = 1,
            .ppEnabledExtensionNames = &swapchainExtension,
            .pEnabledFeatures = &features,
        });
        device = vk::raii::Device(physical, static_cast<VkDevice>(*nativeDevice));
        static_cast<void>(nativeDevice.release());
        graphics = device.getQueue(graphicsFamily, 0);
        present = device.getQueue(presentFamily, 0);

        commandPool = device.createCommandPool({.flags = vk::CommandPoolCreateFlagBits::eResetCommandBuffer,
                                                  .queueFamilyIndex = graphicsFamily});
        auto commands = device.allocateCommandBuffers({.commandPool = *commandPool, .commandBufferCount = 1});
        command = std::move(commands.front());
        frameDone = device.createFence({.flags = vk::FenceCreateFlagBits::eSignaled});
        acquired = device.createSemaphore({});
        if (!settings) {
            createTextures(nullptr, {});
            createHud();
        }
    }

    void loadScene(const Terrain& terrain, const RoverModel& model) {
        terrainLod = std::make_unique<TerrainLod>(terrain);
        roverParts = model.parts;
        const auto terrainVertices = std::as_bytes(std::span(terrain.vertices()));
        geometry = uploadGeometry(terrainVertices, std::as_bytes(terrainLod->indices()));
        indexOffset = terrainVertices.size();
        const auto roverVertices = std::as_bytes(std::span(model.vertices));
        roverGeometry = uploadGeometry(roverVertices, std::as_bytes(std::span(model.indices)));
        roverIndexOffset = roverVertices.size();
        createTextures(&terrain, model.textures);
        createHud();
        const vk::PushConstantRange scene{.stageFlags = sceneStages, .size = sizeof(SceneParams)};
        layout = device.createPipelineLayout({.setLayoutCount = 1, .pSetLayouts = &*textureLayout,
            .pushConstantRangeCount = 1, .pPushConstantRanges = &scene});
        const vk::PushConstantRange roverScene{.stageFlags = sceneStages, .size = roverPushSize};
        roverLayout = device.createPipelineLayout({.setLayoutCount = 1, .pSetLayouts = &*textureLayout,
            .pushConstantRangeCount = 1, .pPushConstantRanges = &roverScene});
    }

    void createHud() {
        hudLayout = device.createPipelineLayout({.setLayoutCount = 1, .pSetLayouts = &*textureLayout});
        hudVertices.reserve(hud::vertexCapacity);
        constexpr auto bufferSize = hud::vertexCapacity * sizeof(hud::Vertex);
        hudGeometry = createBuffer(bufferSize, vk::BufferUsageFlagBits::eVertexBuffer, hostMemory);
        hudMapped.emplace(hudGeometry.memory, bufferSize);
    }

    ~Impl() {
        device.getDispatcher()->vkDeviceWaitIdle(static_cast<VkDevice>(*device));
    }

    static vk::SurfaceFormatKHR surfaceFormat(std::span<const vk::SurfaceFormatKHR> formats) {
        auto format = formats.front();
        for (const auto& candidate : formats) {
            if (candidate.colorSpace == vk::ColorSpaceKHR::eSrgbNonlinear &&
                (candidate.format == vk::Format::eB8G8R8A8Srgb || candidate.format == vk::Format::eR8G8B8A8Srgb)) {
                format = candidate;
                break;
            }
        }
        if (format.format == vk::Format::eUndefined) {
            format.format = vk::Format::eB8G8R8A8Srgb;
        }
        return format;
    }

    void selectDevice(const std::string& requested) {
        for (const auto& candidate : instance.enumeratePhysicalDevices()) {
            const auto extensions = candidate.enumerateDeviceExtensionProperties();
            if (!std::ranges::any_of(extensions, [](const auto& extension) {
                    return std::strcmp(extension.extensionName, swapchainExtension) == 0;
                })) {
                continue;
            }
            const auto families = candidate.getQueueFamilyProperties();
            std::optional<std::uint32_t> graphicsIndex;
            std::optional<std::uint32_t> presentIndex;
            for (std::uint32_t index = 0; index < families.size(); ++index) {
                const bool canDraw = static_cast<bool>(families[index].queueFlags & vk::QueueFlagBits::eGraphics);
                const bool canPresent = candidate.getSurfaceSupportKHR(index, *surface);
                if (canDraw) {
                    graphicsIndex = index;
                }
                if (canPresent) {
                    presentIndex = index;
                }
                if (canDraw && canPresent) {
                    break;
                }
            }
            const auto formats = candidate.getSurfaceFormatsKHR(*surface);
            if (!graphicsIndex || !presentIndex || formats.empty()) {
                continue;
            }
            auto depth = vk::Format::eUndefined;
            for (const auto format : {vk::Format::eD32Sfloat, vk::Format::eD16Unorm}) {
                if (candidate.getFormatProperties(format).optimalTilingFeatures
                    & vk::FormatFeatureFlagBits::eDepthStencilAttachment) {
                    depth = format;
                    break;
                }
            }
            if (depth == vk::Format::eUndefined) continue;
            const auto props = candidate.getProperties();
            const auto modes = candidate.getSurfacePresentModesKHR(*surface);
            if (std::ranges::find(modes, vk::PresentModeKHR::eFifo) == modes.end()) continue;
            const auto prefix = std::to_string(props.vendorID) + "-" + std::to_string(props.deviceID) + "-";
            const auto ordinal = std::ranges::count_if(devices, [&](const auto& d) { return d.id.starts_with(prefix); });
            const auto id = prefix + std::to_string(ordinal);
            std::string name = props.deviceName.data();
            if (ordinal) name += " (" + std::to_string(ordinal + 1) + ")";
            devices.push_back({id, name, static_cast<int>(static_cast<VkSampleCountFlags>(
                supportedSamples(candidate, surfaceFormat(formats).format, depth))),
                candidate.getFeatures().samplerAnisotropy ? props.limits.maxSamplerAnisotropy : 1.0f,
                std::ranges::find(modes, vk::PresentModeKHR::eImmediate) != modes.end(),
                std::ranges::find(modes, vk::PresentModeKHR::eMailbox) != modes.end()});
            if (requested == id || (requested == "auto" && devices.size() == 1)) {
                physical = candidate;
                depthFormat = depth;
                graphicsFamily = *graphicsIndex;
                presentFamily = *presentIndex;
            }
        }
        if (devices.empty()) throw std::runtime_error("No Vulkan device supports graphics, presentation and a depth buffer");
        if (!*physical) throw std::runtime_error("Selected graphics device is no longer available");
    }

    vk::raii::DeviceMemory allocate(vk::MemoryRequirements requirements, vk::MemoryPropertyFlags flags) const {
        const auto properties = physical.getMemoryProperties();
        for (std::uint32_t index = 0; index < properties.memoryTypeCount; ++index) {
            if ((requirements.memoryTypeBits & (1u << index)) &&
                (properties.memoryTypes[index].propertyFlags & flags) == flags) {
                return device.allocateMemory({.allocationSize = requirements.size, .memoryTypeIndex = index});
            }
        }
        throw std::runtime_error("No compatible Vulkan memory type");
    }

    Buffer createBuffer(vk::DeviceSize size, vk::BufferUsageFlags usage, vk::MemoryPropertyFlags memory) const {
        Buffer buffer;
        buffer.handle = device.createBuffer({.size = size, .usage = usage});
        buffer.memory = allocate(buffer.handle.getMemoryRequirements(), memory);
        buffer.handle.bindMemory(*buffer.memory, 0);
        return buffer;
    }

    Buffer uploadGeometry(std::span<const std::byte> vertices, std::span<const std::byte> indices) {
        const vk::DeviceSize size = vertices.size() + indices.size();
        const auto staging = createBuffer(size, vk::BufferUsageFlagBits::eTransferSrc, hostMemory);
        auto buffer = createBuffer(size, vk::BufferUsageFlagBits::eTransferDst | vk::BufferUsageFlagBits::eVertexBuffer
                                          | vk::BufferUsageFlagBits::eIndexBuffer, vk::MemoryPropertyFlagBits::eDeviceLocal);
        {
            const MappedMemory mapped(staging.memory, size);
            std::memcpy(mapped.data(), vertices.data(), vertices.size());
            std::memcpy(mapped.data() + vertices.size(), indices.data(), indices.size());
        }

        command.reset();
        command.begin({.flags = vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        command.copyBuffer(*staging.handle, *buffer.handle, vk::BufferCopy{.size = size});
        const vk::MemoryBarrier barrier{
            .srcAccessMask = vk::AccessFlagBits::eTransferWrite,
            .dstAccessMask = vk::AccessFlagBits::eVertexAttributeRead | vk::AccessFlagBits::eIndexRead,
        };
        command.pipelineBarrier(vk::PipelineStageFlagBits::eTransfer, vk::PipelineStageFlagBits::eVertexInput,
                                {}, barrier, {}, {});
        command.end();
        graphics.submit(vk::SubmitInfo{.commandBufferCount = 1, .pCommandBuffers = &*command});
        graphics.waitIdle();
        return buffer;
    }

    Texture uploadTexture(std::span<const std::uint8_t> pixels, vk::Extent3D extent, vk::Format format,
                          std::uint32_t mipLevels, vk::SamplerAddressMode addressMode,
                          float anisotropy = 1.0f, float lodLimit = VK_LOD_CLAMP_NONE,
                          vk::Filter filter = vk::Filter::eLinear) {
        std::vector<std::uint8_t> generated;
        if (lodLimit > 0 && pixels.size() == static_cast<std::size_t>(extent.width) * extent.height * 4) {
            mipLevels = std::bit_width(std::max(extent.width, extent.height));
            if (mipLevels > 1) {
                generated.assign(pixels.begin(), pixels.end());
                appendMipmaps(generated, extent, mipLevels, format == vk::Format::eR8G8B8A8Srgb);
                pixels = generated;
            }
        }

        std::vector<vk::BufferImageCopy> regions;
        regions.reserve(mipLevels);
        vk::DeviceSize offset = 0;
        for (std::uint32_t level = 0; level < mipLevels; ++level) {
            const auto width = std::max(1u, extent.width >> level);
            const auto height = std::max(1u, extent.height >> level);
            regions.push_back({.bufferOffset = offset,
                .imageSubresource = {.aspectMask = vk::ImageAspectFlagBits::eColor, .mipLevel = level, .layerCount = 1},
                .imageExtent = {.width = width, .height = height, .depth = 1}});
            offset += static_cast<vk::DeviceSize>(width) * height * 4;
        }
        if (offset != pixels.size()) {
            throw std::runtime_error("Texture data size does not match its mip levels");
        }

        const auto staging = createBuffer(pixels.size(), vk::BufferUsageFlagBits::eTransferSrc, hostMemory);
        {
            const MappedMemory mapped(staging.memory, pixels.size());
            std::memcpy(mapped.data(), pixels.data(), pixels.size());
        }

        Texture texture;
        texture.image = device.createImage({.imageType = vk::ImageType::e2D, .format = format, .extent = extent,
            .mipLevels = mipLevels, .arrayLayers = 1, .samples = vk::SampleCountFlagBits::e1, .tiling = vk::ImageTiling::eOptimal,
            .usage = vk::ImageUsageFlagBits::eTransferDst | vk::ImageUsageFlagBits::eSampled});
        texture.memory = allocate(texture.image.getMemoryRequirements(), vk::MemoryPropertyFlagBits::eDeviceLocal);
        texture.image.bindMemory(*texture.memory, 0);

        command.reset();
        command.begin({.flags = vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        vk::ImageMemoryBarrier transition{
            .dstAccessMask = vk::AccessFlagBits::eTransferWrite,
            .oldLayout = vk::ImageLayout::eUndefined, .newLayout = vk::ImageLayout::eTransferDstOptimal,
            .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED, .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
            .image = *texture.image,
            .subresourceRange = {.aspectMask = vk::ImageAspectFlagBits::eColor, .levelCount = mipLevels, .layerCount = 1},
        };
        command.pipelineBarrier(vk::PipelineStageFlagBits::eTopOfPipe, vk::PipelineStageFlagBits::eTransfer,
                                {}, {}, {}, transition);
        command.copyBufferToImage(*staging.handle, *texture.image, vk::ImageLayout::eTransferDstOptimal, regions);
        transition.srcAccessMask = vk::AccessFlagBits::eTransferWrite;
        transition.dstAccessMask = vk::AccessFlagBits::eShaderRead;
        transition.oldLayout = vk::ImageLayout::eTransferDstOptimal;
        transition.newLayout = vk::ImageLayout::eShaderReadOnlyOptimal;
        command.pipelineBarrier(vk::PipelineStageFlagBits::eTransfer, vk::PipelineStageFlagBits::eFragmentShader,
                                {}, {}, {}, transition);
        command.end();
        graphics.submit(vk::SubmitInfo{.commandBufferCount = 1, .pCommandBuffers = &*command});
        graphics.waitIdle();

        texture.view = device.createImageView({.image = *texture.image, .viewType = vk::ImageViewType::e2D,
            .format = format, .subresourceRange = transition.subresourceRange});
        texture.sampler = device.createSampler({.magFilter = filter, .minFilter = filter,
            .mipmapMode = vk::SamplerMipmapMode::eLinear, .addressModeU = addressMode, .addressModeV = addressMode,
            .addressModeW = addressMode, .anisotropyEnable = anisotropy > 1.0f, .maxAnisotropy = anisotropy,
            .maxLod = std::min(lodLimit, static_cast<float>(mipLevels - 1))});
        return texture;
    }

    void bindTexture(const Texture& texture, vk::DescriptorSet set) {
        const vk::DescriptorImageInfo image{.sampler = *texture.sampler, .imageView = *texture.view,
            .imageLayout = vk::ImageLayout::eShaderReadOnlyOptimal};
        device.updateDescriptorSets(vk::WriteDescriptorSet{.dstSet = set, .descriptorCount = 1,
            .descriptorType = vk::DescriptorType::eCombinedImageSampler, .pImageInfo = &image}, {});
    }

    bool waitForFrame() const {
        return device.waitForFences(*frameDone, true, frameWaitTimeoutNs) == vk::Result::eSuccess;
    }

    bool trySetLauncherFont(const LauncherFont& font) {
        // uploadTexture resets the same command buffer used by the previous frame.
        if (!waitForFrame()) return false;
        const auto size = font.extent();
        auto next = uploadTexture(font.pixels(), {size.x, size.y, 1}, vk::Format::eR8G8B8A8Srgb, 1,
                                  vk::SamplerAddressMode::eClampToEdge, 1.0f, 0.0f, vk::Filter::eNearest);
        bindTexture(next, *hudDescriptor);
        std::swap(hudAtlas, next);
        return true;
    }

    void createTextures(const Terrain* terrain, std::span<const RoverTexture> modelTextures) {
        if (terrain) {
            surfaceMap = uploadTexture(surfaceMaterial::loadTexture(), {surfaceMaterial::tileWidth, surfaceMaterial::tileHeight, 1},
                vk::Format::eR8G8B8A8Srgb, 1, vk::SamplerAddressMode::eRepeat, textureAnisotropy);
            // The HUD atlas gutters keep neighboring glyphs apart through mip level two.
            hudAtlas = uploadTexture(hud::buildAtlas(*terrain), {hud::atlasWidth, hud::atlasHeight, 1},
                vk::Format::eR8G8B8A8Srgb, 1, vk::SamplerAddressMode::eClampToEdge, 1.0f, 2.0f);
        }
        roverTextures.reserve(modelTextures.size());
        for (const auto& texture : modelTextures) {
            roverTextures.push_back(uploadTexture(texture.pixels, {texture.width, texture.height, 1},
                vk::Format::eR8G8B8A8Srgb, texture.mipLevels, vk::SamplerAddressMode::eRepeat, textureAnisotropy));
        }
        constexpr auto samplerType = vk::DescriptorType::eCombinedImageSampler;
        const vk::DescriptorSetLayoutBinding binding{.binding = 0, .descriptorType = samplerType, .descriptorCount = 1,
            .stageFlags = vk::ShaderStageFlagBits::eFragment};
        textureLayout = device.createDescriptorSetLayout({.bindingCount = 1, .pBindings = &binding});
        const auto setCount = static_cast<std::uint32_t>(roverTextures.size() + (terrain ? 2 : 1));
        const vk::DescriptorPoolSize samplerPool{.type = samplerType, .descriptorCount = setCount};
        texturePool = device.createDescriptorPool({.flags = vk::DescriptorPoolCreateFlagBits::eFreeDescriptorSet,
            .maxSets = setCount, .poolSizeCount = 1, .pPoolSizes = &samplerPool});
        const std::vector layouts(setCount, *textureLayout);
        auto sets = device.allocateDescriptorSets({.descriptorPool = *texturePool,
            .descriptorSetCount = setCount, .pSetLayouts = layouts.data()});
        hudDescriptor = std::move(sets[0]);
        if (terrain) {
            surfaceDescriptor = std::move(sets[1]);
            bindTexture(surfaceMap, *surfaceDescriptor);
            bindTexture(hudAtlas, *hudDescriptor);
        }
        roverDescriptors.reserve(roverTextures.size());
        for (std::size_t index = 0; index < roverTextures.size(); ++index) {
            roverDescriptors.push_back(std::move(sets[index + 2]));
            bindTexture(roverTextures[index], *roverDescriptors.back());
        }
    }

    static vk::SampleCountFlags supportedSamples(const vk::raii::PhysicalDevice& physical, vk::Format format,
                                                 vk::Format depthFormat) {
        try {
            const auto limits = physical.getProperties().limits;
            const auto color = physical.getImageFormatProperties(format, vk::ImageType::e2D, vk::ImageTiling::eOptimal,
                                                                vk::ImageUsageFlagBits::eColorAttachment, {});
            const auto depth = physical.getImageFormatProperties(depthFormat, vk::ImageType::e2D, vk::ImageTiling::eOptimal,
                                                                vk::ImageUsageFlagBits::eDepthStencilAttachment, {});
            return limits.framebufferColorSampleCounts & limits.framebufferDepthSampleCounts
                 & color.sampleCounts & depth.sampleCounts;
        } catch (const vk::FormatNotSupportedError&) {
            // A presentable format can still lack a matching offscreen attachment.
        }
        return vk::SampleCountFlagBits::e1;
    }

    std::uint32_t attachmentCount() const {
        if (!terrainLod) return 1;
        return samples == vk::SampleCountFlagBits::e1 ? 2 : 3;
    }

    void createPipeline(vk::Format format) {
        pipeline.clear();
        hudPipeline.clear();
        roverPipeline.clear();
        if (!(supportedSamples(physical, format, depthFormat) & samples))
            throw std::runtime_error("MSAA level unavailable for the selected display format");
        const bool multisampled = samples != vk::SampleCountFlagBits::e1;
        const std::array attachments{
            vk::AttachmentDescription{.format = format, .samples = samples,
                .loadOp = vk::AttachmentLoadOp::eClear,
                .storeOp = multisampled ? vk::AttachmentStoreOp::eDontCare : vk::AttachmentStoreOp::eStore,
                .stencilLoadOp = vk::AttachmentLoadOp::eDontCare, .stencilStoreOp = vk::AttachmentStoreOp::eDontCare,
                .finalLayout = multisampled ? vk::ImageLayout::eColorAttachmentOptimal : vk::ImageLayout::ePresentSrcKHR},
            vk::AttachmentDescription{.format = depthFormat, .samples = samples,
                .loadOp = vk::AttachmentLoadOp::eClear, .storeOp = vk::AttachmentStoreOp::eDontCare,
                .stencilLoadOp = vk::AttachmentLoadOp::eDontCare, .stencilStoreOp = vk::AttachmentStoreOp::eDontCare,
                .finalLayout = vk::ImageLayout::eDepthStencilAttachmentOptimal},
            vk::AttachmentDescription{.format = format, .samples = vk::SampleCountFlagBits::e1,
                .loadOp = vk::AttachmentLoadOp::eDontCare, .storeOp = vk::AttachmentStoreOp::eStore,
                .stencilLoadOp = vk::AttachmentLoadOp::eDontCare, .stencilStoreOp = vk::AttachmentStoreOp::eDontCare,
                .finalLayout = vk::ImageLayout::ePresentSrcKHR},
        };
        const vk::AttachmentReference color{.attachment = 0, .layout = vk::ImageLayout::eColorAttachmentOptimal};
        const vk::AttachmentReference depth{.attachment = 1, .layout = vk::ImageLayout::eDepthStencilAttachmentOptimal};
        const vk::AttachmentReference resolve{.attachment = 2, .layout = vk::ImageLayout::eColorAttachmentOptimal};
        const vk::SubpassDescription subpass{.pipelineBindPoint = vk::PipelineBindPoint::eGraphics,
            .colorAttachmentCount = 1, .pColorAttachments = &color,
            .pResolveAttachments = multisampled ? &resolve : nullptr, .pDepthStencilAttachment = terrainLod ? &depth : nullptr};
        constexpr auto attachmentStages = vk::PipelineStageFlagBits::eColorAttachmentOutput
                                        | vk::PipelineStageFlagBits::eEarlyFragmentTests
                                        | vk::PipelineStageFlagBits::eLateFragmentTests;
        const vk::SubpassDependency dependency{.srcSubpass = VK_SUBPASS_EXTERNAL, .dstSubpass = 0,
            .srcStageMask = attachmentStages, .dstStageMask = attachmentStages,
            .dstAccessMask = vk::AccessFlagBits::eColorAttachmentWrite | vk::AccessFlagBits::eDepthStencilAttachmentWrite};
        renderPass = device.createRenderPass({.attachmentCount = attachmentCount(),
            .pAttachments = attachments.data(), .subpassCount = 1, .pSubpasses = &subpass,
            .dependencyCount = 1, .pDependencies = &dependency});

        const vk::PipelineInputAssemblyStateCreateInfo assembly{.topology = vk::PrimitiveTopology::eTriangleList};
        const vk::PipelineViewportStateCreateInfo viewport{.viewportCount = 1, .scissorCount = 1};
        const vk::PipelineRasterizationStateCreateInfo raster{.polygonMode = vk::PolygonMode::eFill,
            .cullMode = vk::CullModeFlagBits::eBack, .frontFace = vk::FrontFace::eCounterClockwise, .lineWidth = 1.0f};
        const vk::PipelineMultisampleStateCreateInfo multisampleState{.rasterizationSamples = samples};
        const vk::PipelineDepthStencilStateCreateInfo depthTest{.depthTestEnable = true, .depthWriteEnable = true,
            .depthCompareOp = vk::CompareOp::eLess};
        const vk::PipelineColorBlendAttachmentState colorWrite{.colorWriteMask = vk::ColorComponentFlagBits::eR
            | vk::ColorComponentFlagBits::eG | vk::ColorComponentFlagBits::eB | vk::ColorComponentFlagBits::eA};
        const vk::PipelineColorBlendStateCreateInfo blend{.attachmentCount = 1, .pAttachments = &colorWrite};
        const std::array states{vk::DynamicState::eViewport, vk::DynamicState::eScissor};
        const vk::PipelineDynamicStateCreateInfo dynamic{.dynamicStateCount = static_cast<std::uint32_t>(states.size()),
            .pDynamicStates = states.data()};
        const vk::GraphicsPipelineCreateInfo pipelineInfo{
            .stageCount = 2, .pInputAssemblyState = &assembly, .pViewportState = &viewport,
            .pRasterizationState = &raster, .pMultisampleState = &multisampleState, .pDepthStencilState = &depthTest,
            .pColorBlendState = &blend, .pDynamicState = &dynamic, .layout = *layout, .renderPass = *renderPass,
        };
        if (terrainLod) {
            createTerrainPipeline(pipelineInfo);
            createRoverPipeline(pipelineInfo);
        }
        createHudPipeline(pipelineInfo, colorWrite.colorWriteMask);
        colorFormat = format;
    }

    vk::raii::ShaderModule createShaderModule(std::span<const std::uint32_t> code) const {
        return device.createShaderModule({.codeSize = code.size_bytes(), .pCode = code.data()});
    }

    void createTerrainPipeline(vk::GraphicsPipelineCreateInfo info) {
        const auto vertexShader = createShaderModule(shaders::terrainVertex);
        const auto fragmentShader = createShaderModule(shaders::terrainFragment);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eVertex, .module = *vertexShader, .pName = "main"},
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eFragment, .module = *fragmentShader, .pName = "main"},
        };
        const vk::VertexInputBindingDescription binding{.binding = 0, .stride = sizeof(TerrainVertex)};
        const std::array attributes{
            vk::VertexInputAttributeDescription{.location = 0, .format = vk::Format::eR32G32B32Sfloat,
                .offset = offsetof(TerrainVertex, position)},
            vk::VertexInputAttributeDescription{.location = 1, .format = vk::Format::eR32G32B32Sfloat,
                .offset = offsetof(TerrainVertex, normal)},
            vk::VertexInputAttributeDescription{.location = 2, .format = vk::Format::eR32G32Sfloat,
                .offset = offsetof(TerrainVertex, lighting)},
        };
        const vk::PipelineVertexInputStateCreateInfo vertexInput{.vertexBindingDescriptionCount = 1,
            .pVertexBindingDescriptions = &binding, .vertexAttributeDescriptionCount = static_cast<std::uint32_t>(attributes.size()),
            .pVertexAttributeDescriptions = attributes.data()};
        info.pStages = stages.data();
        info.pVertexInputState = &vertexInput;
        pipeline = device.createGraphicsPipeline(nullptr, info);
    }

    void createRoverPipeline(vk::GraphicsPipelineCreateInfo info) {
        const auto vertexShader = createShaderModule(shaders::roverVertex);
        const auto fragmentShader = createShaderModule(shaders::roverFragment);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eVertex, .module = *vertexShader, .pName = "main"},
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eFragment, .module = *fragmentShader, .pName = "main"},
        };
        const vk::VertexInputBindingDescription binding{.binding = 0, .stride = sizeof(RoverVertex)};
        const std::array attributes{
            vk::VertexInputAttributeDescription{.location = 0, .format = vk::Format::eR32G32B32Sfloat,
                .offset = offsetof(RoverVertex, position)},
            vk::VertexInputAttributeDescription{.location = 1, .format = vk::Format::eR32G32B32Sfloat,
                .offset = offsetof(RoverVertex, normal)},
            vk::VertexInputAttributeDescription{.location = 2, .format = vk::Format::eR32G32Sfloat,
                .offset = offsetof(RoverVertex, uv)},
        };
        const vk::PipelineVertexInputStateCreateInfo vertexInput{.vertexBindingDescriptionCount = 1,
            .pVertexBindingDescriptions = &binding, .vertexAttributeDescriptionCount = static_cast<std::uint32_t>(attributes.size()),
            .pVertexAttributeDescriptions = attributes.data()};
        auto raster = *info.pRasterizationState;
        raster.cullMode = vk::CullModeFlagBits::eNone;
        info.pStages = stages.data();
        info.pVertexInputState = &vertexInput;
        info.pRasterizationState = &raster;
        info.layout = *roverLayout;
        roverPipeline = device.createGraphicsPipeline(nullptr, info);
    }

    void createHudPipeline(vk::GraphicsPipelineCreateInfo info, vk::ColorComponentFlags writeMask) {
        const auto vertexShader = createShaderModule(shaders::hudVertex);
        const auto fragmentShader = createShaderModule(shaders::hudFragment);
        const std::array stages{
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eVertex, .module = *vertexShader, .pName = "main"},
            vk::PipelineShaderStageCreateInfo{.stage = vk::ShaderStageFlagBits::eFragment, .module = *fragmentShader, .pName = "main"},
        };
        const vk::VertexInputBindingDescription binding{.binding = 0, .stride = sizeof(hud::Vertex)};
        const std::array attributes{
            vk::VertexInputAttributeDescription{.location = 0, .format = vk::Format::eR32G32Sfloat,
                .offset = offsetof(hud::Vertex, position)},
            vk::VertexInputAttributeDescription{.location = 1, .format = vk::Format::eR32G32Sfloat,
                .offset = offsetof(hud::Vertex, uv)},
            vk::VertexInputAttributeDescription{.location = 2, .format = vk::Format::eR32G32B32A32Sfloat,
                .offset = offsetof(hud::Vertex, tint)},
        };
        const vk::PipelineVertexInputStateCreateInfo vertexInput{.vertexBindingDescriptionCount = 1,
            .pVertexBindingDescriptions = &binding, .vertexAttributeDescriptionCount = static_cast<std::uint32_t>(attributes.size()),
            .pVertexAttributeDescriptions = attributes.data()};
        const vk::PipelineRasterizationStateCreateInfo raster{.polygonMode = vk::PolygonMode::eFill,
            .cullMode = vk::CullModeFlagBits::eNone, .lineWidth = 1.0f};
        const vk::PipelineDepthStencilStateCreateInfo noDepth{};
        const vk::PipelineColorBlendAttachmentState colorWrite{.blendEnable = true,
            .srcColorBlendFactor = vk::BlendFactor::eSrcAlpha, .dstColorBlendFactor = vk::BlendFactor::eOneMinusSrcAlpha,
            .colorBlendOp = vk::BlendOp::eAdd, .srcAlphaBlendFactor = vk::BlendFactor::eOne,
            .dstAlphaBlendFactor = vk::BlendFactor::eOneMinusSrcAlpha, .alphaBlendOp = vk::BlendOp::eAdd, .colorWriteMask = writeMask};
        const vk::PipelineColorBlendStateCreateInfo blend{.attachmentCount = 1, .pAttachments = &colorWrite};
        info.pStages = stages.data();
        info.pVertexInputState = &vertexInput;
        info.pRasterizationState = &raster;
        info.pDepthStencilState = &noDepth;
        info.pColorBlendState = &blend;
        info.layout = *hudLayout;
        hudPipeline = device.createGraphicsPipeline(nullptr, info);
    }

    vk::raii::ImageView imageView(vk::Image image, vk::Format format, vk::ImageAspectFlagBits aspect) const {
        return device.createImageView({.image = image, .viewType = vk::ImageViewType::e2D, .format = format,
            .subresourceRange = {.aspectMask = aspect, .levelCount = 1, .layerCount = 1}});
    }

    Attachment createAttachment(vk::Extent2D extent, vk::Format format, vk::ImageUsageFlagBits usage,
                                vk::ImageAspectFlagBits aspect) const {
        Attachment attachment;
        attachment.image = device.createImage({.imageType = vk::ImageType::e2D, .format = format,
            .extent = {.width = extent.width, .height = extent.height, .depth = 1},
            .mipLevels = 1, .arrayLayers = 1, .samples = samples,
            .tiling = vk::ImageTiling::eOptimal, .usage = usage});
        attachment.memory = allocate(attachment.image.getMemoryRequirements(), vk::MemoryPropertyFlagBits::eDeviceLocal);
        attachment.image.bindMemory(*attachment.memory, 0);
        attachment.view = imageView(*attachment.image, format, aspect);
        return attachment;
    }

    void recreateSwapchain(vk::Extent2D requested) {
        const auto caps = physical.getSurfaceCapabilitiesKHR(*surface);
        const auto extent = caps.currentExtent.width != std::numeric_limits<std::uint32_t>::max()
            ? caps.currentExtent
            : vk::Extent2D{.width = std::clamp(requested.width, caps.minImageExtent.width, caps.maxImageExtent.width),
                           .height = std::clamp(requested.height, caps.minImageExtent.height, caps.maxImageExtent.height)};
        if (extent.width == 0 || extent.height == 0) {
            return;
        }
        const auto formats = physical.getSurfaceFormatsKHR(*surface);
        if (formats.empty()) {
            throw std::runtime_error("Vulkan surface has no image formats");
        }
        const auto format = surfaceFormat(formats);
        const std::array alphaModes{vk::CompositeAlphaFlagBitsKHR::eOpaque, vk::CompositeAlphaFlagBitsKHR::ePreMultiplied,
            vk::CompositeAlphaFlagBitsKHR::ePostMultiplied, vk::CompositeAlphaFlagBitsKHR::eInherit};
        const auto alpha = *std::ranges::find_if(alphaModes, [&](auto mode) {
            return static_cast<bool>(caps.supportedCompositeAlpha & mode);
        });
        const std::uint32_t imageCount = caps.maxImageCount == 0
            ? caps.minImageCount + 1 : std::min(caps.minImageCount + 1, caps.maxImageCount);
        const std::array families{graphicsFamily, presentFamily};
        const bool shared = graphicsFamily != presentFamily;

        if (swapchain) {
            device.waitIdle();
        }
        auto newHandle = device.createSwapchainKHR({
            .surface = *surface, .minImageCount = imageCount, .imageFormat = format.format,
            .imageColorSpace = format.colorSpace, .imageExtent = extent, .imageArrayLayers = 1,
            .imageUsage = vk::ImageUsageFlagBits::eColorAttachment,
            .imageSharingMode = shared ? vk::SharingMode::eConcurrent : vk::SharingMode::eExclusive,
            .queueFamilyIndexCount = shared ? 2u : 0u, .pQueueFamilyIndices = shared ? families.data() : nullptr,
            .preTransform = caps.currentTransform, .compositeAlpha = alpha, .presentMode = presentMode,
            .clipped = true, .oldSwapchain = swapchain ? *swapchain->handle : vk::SwapchainKHR{},
        });
        auto& next = swapchain.emplace();
        next.handle = std::move(newHandle);
        next.extent = extent;
        if (colorFormat != format.format) {
            createPipeline(format.format);
        }

        const bool multisampled = samples != vk::SampleCountFlagBits::e1;
        if (multisampled) {
            next.color = createAttachment(extent, format.format, vk::ImageUsageFlagBits::eColorAttachment,
                                          vk::ImageAspectFlagBits::eColor);
        }
        if (terrainLod) {
            next.depth = createAttachment(extent, depthFormat, vk::ImageUsageFlagBits::eDepthStencilAttachment,
                                          vk::ImageAspectFlagBits::eDepth);
        }
        const auto images = next.handle.getImages();
        next.images.reserve(images.size());
        for (const auto image : images) {
            auto view = imageView(image, format.format, vk::ImageAspectFlagBits::eColor);
            const std::array views{multisampled ? *next.color.view : *view, *next.depth.view, *view};
            auto framebuffer = device.createFramebuffer({.renderPass = *renderPass,
                .attachmentCount = attachmentCount(), .pAttachments = views.data(),
                .width = extent.width, .height = extent.height, .layers = 1});
            next.images.push_back({std::move(view), std::move(framebuffer), device.createSemaphore({})});
        }
        framebufferSize = requested;
    }

    void recordScene(const RoverFrame& frame, float width, float height) {
        const SceneParams scene{frame.projection * frame.view, glm::inverse(frame.view)[3],
            glm::vec4(glm::normalize(Terrain::sunDirection), 1.0f / surfaceMaterial::tileMeters), skyColor};
        const auto terrainDraws = terrainLod->select(scene.viewProjection, {width, height},
                                                    glm::vec3(scene.eyePosition), glm::vec3(frame.chassis[3]));

        if (!terrainDraws.empty()) {
            command.bindPipeline(vk::PipelineBindPoint::eGraphics, *pipeline);
            command.pushConstants<SceneParams>(*layout, sceneStages, 0, scene);
            command.bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *layout, 0, *surfaceDescriptor, {});
            command.bindVertexBuffers(0, *geometry.handle, vk::DeviceSize{0});
            command.bindIndexBuffer(*geometry.handle, indexOffset, vk::IndexType::eUint16);
            for (const auto& tile : terrainDraws) {
                command.drawIndexed(tile.indexCount, 1, tile.firstIndex, tile.vertexOffset, 0);
            }
        }

        command.bindPipeline(vk::PipelineBindPoint::eGraphics, *roverPipeline);
        command.bindVertexBuffers(0, *roverGeometry.handle, vk::DeviceSize{0});
        command.bindIndexBuffer(*roverGeometry.handle, roverIndexOffset, vk::IndexType::eUint32);
        std::optional<std::uint32_t> activeTransform;
        constexpr auto runningGearPartCount = roverWheelCount + roverSuspensionPartCount;
        constexpr auto armEnd = runningGearPartCount + roverArmJointCount;
        for (const auto& part : roverParts) {
            if (part.transform != activeTransform) {
                const auto& partToWorld = part.transform == 0 ? frame.chassis
                    : part.transform <= roverWheelCount ? frame.wheelTransforms[part.transform - 1]
                    : part.transform <= runningGearPartCount ? frame.suspensionTransforms[part.transform - 1 - roverWheelCount]
                    : part.transform <= armEnd ? frame.armTransforms[part.transform - 1 - runningGearPartCount]
                                               : frame.mastTransforms[part.transform - 1 - armEnd];
                const auto worldToPart = glm::inverse(partToWorld);
                const RoverSceneParams roverScene{scene.viewProjection * partToWorld, worldToPart * scene.eyePosition,
                    worldToPart * glm::vec4(glm::vec3(scene.sunAndScale), 0.0f), worldToPart * worldUp};
                command.pushConstants<RoverSceneParams>(*roverLayout, sceneStages, 0, roverScene);
                activeTransform = part.transform;
            }
            command.bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *roverLayout, 0, *roverDescriptors[part.texture], {});
            command.pushConstants<glm::vec4>(*roverLayout, sceneStages, sizeof(RoverSceneParams), part.colorAndRoughness);
            command.drawIndexed(part.indexCount, 1, part.firstIndex, 0, 0);
        }
    }

    void record(const PresentImage& image, const RoverFrame* frame, std::size_t vertexCount) {
        const auto extent = swapchain->extent;
        const std::array clear{
            vk::ClearValue{vk::ClearColorValue(std::array{skyColor.r, skyColor.g, skyColor.b, skyColor.a})},
            vk::ClearValue{vk::ClearDepthStencilValue{.depth = 1.0f}},
        };
        const vk::Rect2D area{.extent = extent};
        const float width = static_cast<float>(extent.width);
        const float height = static_cast<float>(extent.height);
        command.reset();
        command.begin({.flags = vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        command.beginRenderPass({.renderPass = *renderPass, .framebuffer = *image.framebuffer, .renderArea = area,
            .clearValueCount = frame ? 2u : 1u, .pClearValues = clear.data()}, vk::SubpassContents::eInline);
        command.setViewport(0, vk::Viewport{.width = width, .height = height, .maxDepth = 1.0f});
        command.setScissor(0, area);
        if (frame) recordScene(*frame, width, height);
        command.bindPipeline(vk::PipelineBindPoint::eGraphics, *hudPipeline);
        command.bindDescriptorSets(vk::PipelineBindPoint::eGraphics, *hudLayout, 0, *hudDescriptor, {});
        command.bindVertexBuffers(0, *hudGeometry.handle, vk::DeviceSize{0});
        command.draw(static_cast<std::uint32_t>(vertexCount), 1, 0, 0);
        command.endRenderPass();
        command.end();
    }

    bool draw(const RoverFrame* frame, const hud::Controls* controls, std::span<const hud::Vertex> vertices,
              vk::Extent2D size) {
        if (!size.width || !size.height) return false;
        if (!waitForFrame()) return false;
        if (size != framebufferSize) {
            recreateSwapchain(size);
            if (size != framebufferSize) return false;
        }
        try {
            if (frame) {
                const auto extent = swapchain->extent;
                hud::build(hudVertices, {static_cast<float>(extent.width), static_cast<float>(extent.height)},
                           frame->telemetry, *controls);
                vertices = hudVertices;
            }
            if (vertices.size() > hud::vertexCapacity) throw std::runtime_error("HUD vertex buffer capacity exceeded");
            std::memcpy(hudMapped->data(), vertices.data(), vertices.size_bytes());
            // A timeout leaves the image index untouched. Keep the fence signaled for retry.
            std::uint32_t imageIndex = 0;
            const auto acquire = (*device).acquireNextImageKHR(*swapchain->handle, frameWaitTimeoutNs,
                                                              *acquired, {}, &imageIndex);
            if (acquire == vk::Result::eTimeout || acquire == vk::Result::eNotReady) return false;
            if (acquire == vk::Result::eErrorOutOfDateKHR) {
                framebufferSize = vk::Extent2D{};
                return false;
            }
            if (acquire != vk::Result::eSuccess && acquire != vk::Result::eSuboptimalKHR) {
                throw vk::SystemError(vk::make_error_code(acquire), "Could not acquire a Vulkan swapchain image");
            }
            const auto& image = swapchain->images[imageIndex];
            record(image, frame, vertices.size());
            const vk::PipelineStageFlags waitStage = vk::PipelineStageFlagBits::eColorAttachmentOutput;
            device.resetFences(*frameDone);
            graphics.submit(vk::SubmitInfo{.waitSemaphoreCount = 1, .pWaitSemaphores = &*acquired,
                .pWaitDstStageMask = &waitStage, .commandBufferCount = 1, .pCommandBuffers = &*command,
                .signalSemaphoreCount = 1, .pSignalSemaphores = &*image.rendered}, *frameDone);
            const auto result = present.presentKHR({.waitSemaphoreCount = 1, .pWaitSemaphores = &*image.rendered,
                .swapchainCount = 1, .pSwapchains = &*swapchain->handle, .pImageIndices = &imageIndex});
            if (result == vk::Result::eSuboptimalKHR || acquire == vk::Result::eSuboptimalKHR) {
                framebufferSize = vk::Extent2D{};
            }
            return result == vk::Result::eSuccess || result == vk::Result::eSuboptimalKHR;
        } catch (const vk::OutOfDateKHRError&) {
            framebufferSize = vk::Extent2D{};
            return false;
        }
    }
};

Renderer::Renderer(GLFWwindow* window) : impl_(std::make_unique<Impl>(window, nullptr)) {}

Renderer::Renderer(GLFWwindow* window, const LaunchSettings& settings)
    : impl_(std::make_unique<Impl>(window, &settings)) {}

Renderer::~Renderer() = default;

std::span<const GraphicsDevice> Renderer::devices() const { return impl_->devices; }

void Renderer::loadScene(const Terrain& terrain, RoverModel model) { impl_->loadScene(terrain, model); }

bool Renderer::trySetLauncherFont(const LauncherFont& font) { return impl_->trySetLauncherFont(font); }

bool Renderer::drawLauncher(std::span<const hud::Vertex> vertices, std::uint32_t width, std::uint32_t height) {
    return impl_->draw(nullptr, nullptr, vertices, {.width = width, .height = height});
}

bool Renderer::draw(const RoverFrame& frame, const hud::Controls& controls, std::uint32_t width, std::uint32_t height) {
    return impl_->draw(&frame, &controls, {}, {.width = width, .height = height});
}

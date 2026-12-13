#pragma once

#include <cstdint>
#include <memory>
#include <span>

struct GLFWwindow;
struct GraphicsDevice;
struct LaunchSettings;
class Terrain;
class LauncherFont;
struct RoverFrame;
struct RoverModel;
namespace hud { struct Controls; struct Vertex; }

class Renderer {
public:
    explicit Renderer(GLFWwindow* window);
    Renderer(GLFWwindow* window, const LaunchSettings& settings);
    ~Renderer();

    std::span<const GraphicsDevice> devices() const;
    void loadScene(const Terrain& terrain, RoverModel model);
    [[nodiscard]] bool trySetLauncherFont(const LauncherFont& font);
    bool drawLauncher(std::span<const hud::Vertex> vertices, std::uint32_t width, std::uint32_t height);
    bool draw(const RoverFrame& frame, const hud::Controls& controls, std::uint32_t width, std::uint32_t height);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#pragma once

#include <cstdint>
#include <memory>

struct GLFWwindow;
class Terrain;
struct RoverFrame;
struct RoverModel;
namespace hud { struct Controls; }

class Renderer {
public:
    Renderer(GLFWwindow* window, const Terrain& terrain, RoverModel model);
    ~Renderer();

    void draw(const RoverFrame& frame, const hud::Controls& controls, double frameTime,
              std::uint32_t width, std::uint32_t height);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

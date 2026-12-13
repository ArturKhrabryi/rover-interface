#pragma once

#include "launch_settings.hpp"

#include <memory>
#include <optional>

struct GLFWwindow;

class Launcher {
public:
    using Window = std::unique_ptr<GLFWwindow, void (*)(GLFWwindow*)>;

    static std::optional<LaunchSettings> show(std::optional<LaunchSettings> previous, std::string error);
    static Window openSimulation(const LaunchSettings& settings);
};

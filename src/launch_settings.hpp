#pragma once

#include "display_mode.hpp"

#include <filesystem>
#include <span>
#include <string>
#include <vector>

struct GraphicsDevice {
    std::string id;
    std::string name;
    int sampleMask;
    float maxAnisotropy;
    bool immediate;
    bool mailbox;
};

struct Display {
    std::string id;
    std::string name;
    DisplayMode desktop;
    Resolution workArea;
    std::vector<DisplayMode> modes;
};

enum class WindowMode { windowed, borderless, fullscreen };
enum class Presentation { fifo, immediate, mailbox };

struct LaunchSettings {
    std::string device = "auto";
    std::string monitor;
    WindowMode mode = WindowMode::fullscreen;
    Resolution size{};
    int hz = 0;
    int fps = 30; // Zero disables the software limiter.
    int samples = 1;
    int anisotropy = 1;
    Presentation presentation = Presentation::fifo;
    bool operator==(const LaunchSettings&) const = default;
};

namespace launch {
constexpr int frameLimits[]{30, 45, 60, 75, 90, 120, 144, 165, 240, 360, 0};

std::vector<int> sampleCounts(const GraphicsDevice& device);
std::vector<int> filters(const GraphicsDevice& device);
std::vector<Presentation> presentations(const GraphicsDevice& device);
std::vector<Resolution> resolutions(const Display& display, WindowMode mode);
std::vector<int> refreshRates(const Display& display, WindowMode mode, Resolution size);
int glfwRefreshRate(const Display& display, Resolution size, int hz);

void resetGraphics(LaunchSettings& settings, const GraphicsDevice& device);
void resetDisplay(LaunchSettings& settings, const Display& display);
LaunchSettings defaults(const GraphicsDevice& device, const Display& display);
std::string validate(LaunchSettings& settings, std::span<const GraphicsDevice> devices, std::span<const Display> displays);
std::filesystem::path configPath();
LaunchSettings load(const std::filesystem::path& path, const LaunchSettings& initial);
void save(const std::filesystem::path& path, const LaunchSettings& settings);
}

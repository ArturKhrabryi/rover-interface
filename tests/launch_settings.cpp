#include "launch_settings.hpp"
#include "settings.hpp"

#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

const std::array devices{
    GraphicsDevice{"A", "Fast", 1 | 2 | 4 | 8, 16, true, true},
    GraphicsDevice{"B", "Basic", 1, 1, false, false},
    GraphicsDevice{"C", "Other", 1 | 4, 5, false, true},
};
const std::array displays{
    Display{"main", "Primary", {{1920, 1080}, 144}, {1900, 1020},
            {{{1920, 1080}, 60}, {{1920, 1080}, 144}, {{1280, 720}, 60}, {{1280, 720}, 60}}},
    Display{"ext", "Secondary", {{800, 600}, 60}, {790, 560}, {}},
};

void testHardware() {
    const auto initial = launch::defaults(devices.front(), displays.front());
    check(initial.device == "auto" && initial.monitor == "main" && initial.mode == WindowMode::fullscreen &&
          initial.size == Resolution{1920, 1080} && initial.hz == 144 && initial.fps == 30 &&
          initial.samples == 4 && initial.anisotropy == 8 && initial.presentation == Presentation::fifo, "defaults");
    check(launch::sampleCounts(devices[0]) == std::vector{1, 2, 4}, "MSAA cap");
    check(launch::sampleCounts(devices[2]) == std::vector{1, 4}, "MSAA gap");
    check(launch::filters(devices[0]) == std::vector{1, 2, 4, 8, 16}, "full anisotropy");
    check(launch::filters(devices[1]) == std::vector{1}, "no anisotropy");
    check(launch::filters(devices[2]) == std::vector{1, 2, 4}, "fractional filter limit");
    check(launch::presentations(devices[0]) == std::vector{Presentation::fifo, Presentation::immediate}, "immediate");
    check(launch::presentations(devices[1]) == std::vector{Presentation::fifo}, "FIFO only");
    check(launch::presentations(devices[2]) == std::vector{Presentation::fifo, Presentation::mailbox}, "mailbox");
    auto s = initial;
    s.device = "B";
    s.presentation = Presentation::immediate;
    s.fps = 0;
    check(!launch::validate(s, devices, displays).empty(), "device change warning");
    check(s.samples == 1 && s.anisotropy == 1 && s.presentation == Presentation::fifo && !s.fps, "GPU limits");
    s.device = "missing";
    s.monitor = "removed";
    s.fps = -1;
    s.size = {-1, 2};
    s.hz = 999;
    const auto message = launch::validate(s, devices, displays);
    check(message.find("GPU") != message.npos && message.find("monitor") != message.npos, "missing hardware");
    check(s.monitor == initial.monitor && s.device == "auto" && s.size == initial.size &&
          s.fps == 30 && s.hz == 144, "hardware change recovery");
    check(launch::validate(s, devices, displays).empty(), "revalidation");
}

void testModes() {
    const auto& d = displays.front();
    check(launch::resolutions(d, WindowMode::fullscreen) ==
          std::vector<Resolution>{{1280, 720}, {1920, 1080}}, "resolution deduplication");
    check(launch::refreshRates(d, WindowMode::fullscreen, {1280, 720}) == std::vector{60}, "per-resolution Hz");
    check(launch::refreshRates(d, WindowMode::fullscreen, d.desktop.size) == std::vector{60, 144}, "multiple rates");
    check(launch::resolutions(d, WindowMode::borderless) == std::vector{d.desktop.size}, "desktop size");
    for (auto size : launch::resolutions(d, WindowMode::windowed))
        check(size.width <= d.workArea.width && size.height <= d.workArea.height, "work area");
    auto s = launch::defaults(devices.front(), d);
    s.monitor = "ext";
    s.mode = WindowMode::borderless;
    check(!launch::validate(s, devices, displays).empty() && s.size == Resolution{800, 600} && s.hz == 60, "desktop change");
    s.mode = WindowMode::windowed;
    launch::resetDisplay(s, displays[1]);
    check(s.size == displays[1].workArea && s.hz == 60, "window size reset");
}

void testRefreshRates(const std::filesystem::path& directory) {
    const Display panel{"panel", "Panel", {{1920, 1080}, 120}, {1920, 1040},
        {{{1920, 1080}, 48}, {{1920, 1080}, 120}, {{640, 512}, 120, 240}, {{640, 480}, 120}}};
    constexpr auto fullscreen = WindowMode::fullscreen;
    check(launch::refreshRates(panel, fullscreen, {1920, 1080}) == std::vector{48, 120}, "native refresh rates");
    check(launch::refreshRates(panel, fullscreen, {640, 512}) == std::vector{120}, "DoubleScan refresh rate");
    check(launch::glfwRefreshRate(panel, {640, 512}, 120) == 240, "DoubleScan GLFW mode selection");
    check(launch::glfwRefreshRate(panel, {640, 480}, 120) == 120, "normal mode selection");
    check(launch::glfwRefreshRate(panel, {1920, 1080}, 48) == 48, "low refresh rate selection");

    auto settings = launch::defaults(devices.front(), panel);
    settings.size = {640, 512};
    settings.hz = 240; // A launch.ini saved before DoubleScan correction.
    const std::array panels{panel};
    check(!launch::validate(settings, devices, panels).empty() && settings.hz == 120, "old DoubleScan setting");
    const auto path = directory / "refresh.ini";
    launch::save(path, settings);
    check(launch::load(path, {}).hz == 120, "save effective refresh rate");

    const Display fast{"fast", "Fast", {{1920, 1080}, 240}, {1920, 1040}, {{{640, 512}, 240}}};
    check(launch::refreshRates(fast, fullscreen, {640, 512}) == std::vector{240} &&
          launch::glfwRefreshRate(fast, {640, 512}, 240) == 240, "real 240 Hz on another monitor");
}

void testConfiguration(const std::filesystem::path& directory, const std::filesystem::path& mars) {
    const auto path = directory / "launch.ini";
    const auto initial = launch::defaults(devices.front(), displays.front());
    auto s = initial;
    s.device = "C";
    s.mode = WindowMode::windowed;
    s.size = {1280, 720};
    s.anisotropy = 4;
    s.presentation = Presentation::mailbox;
    for (int limit : launch::frameLimits) {
        s.fps = limit;
        launch::save(path, s);
        auto loaded = launch::load(path, initial);
        check(loaded == s && launch::validate(loaded, devices, displays).empty(), "launch.ini round trip");
    }
    std::ofstream(path) << "[launch]\nfps_limit = 30garbage\n";
    bool rejected = false;
    try {
        launch::load(path, initial);
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    check(rejected, "malformed value accepted");
    const auto legacy = directory / "legacy.ini";
    std::ofstream(legacy) << std::ifstream(mars).rdbuf() << "\n[simulation]\nframe_rate_hz = obsolete\n";
    check(loadSettings(legacy).rover.physics.stepHz == loadSettings(mars).rover.physics.stepHz, "legacy FPS key");
}
}

int main(int argc, char** argv) try {
    check(argc == 3, "expected test directory and mars.ini");
    testHardware();
    testModes();
    testRefreshRates(argv[1]);
    testConfiguration(argv[1], argv[2]);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}

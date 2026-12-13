#include "launch_settings.hpp"

#include <algorithm>
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string_view>

namespace {
bool fits(Resolution size, Resolution area) {
    return size.width <= area.width && size.height <= area.height;
}

template<class T>
void sortUnique(std::vector<T>& values) {
    std::ranges::sort(values);
    values.erase(std::unique(values.begin(), values.end()), values.end());
}

bool contains(const auto& values, const auto& value) {
    return std::ranges::find(values, value) != std::ranges::end(values);
}

std::string_view trim(std::string_view text) {
    const auto first = text.find_first_not_of(" \t\r");
    if (first == text.npos) return {};
    return text.substr(first, text.find_last_not_of(" \t\r") - first + 1);
}

int number(std::string_view value) {
    int result = 0;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, result);
    if (parsed.ec != std::errc{} || parsed.ptr != end) throw std::runtime_error("Invalid number in launch.ini");
    return result;
}
}

namespace launch {
std::vector<int> sampleCounts(const GraphicsDevice& device) {
    std::vector<int> values{1};
    for (int count : {2, 4}) if (device.sampleMask & count) values.push_back(count);
    return values;
}

std::vector<int> filters(const GraphicsDevice& device) {
    std::vector<int> values{1};
    for (int count : {2, 4, 8, 16}) if (count <= device.maxAnisotropy) values.push_back(count);
    return values;
}

std::vector<Presentation> presentations(const GraphicsDevice& device) {
    std::vector<Presentation> values{Presentation::fifo};
    if (device.immediate) values.push_back(Presentation::immediate);
    else if (device.mailbox) values.push_back(Presentation::mailbox);
    return values;
}

std::vector<Resolution> resolutions(const Display& display, WindowMode mode) {
    if (mode == WindowMode::borderless) return {display.desktop.size};
    std::vector<Resolution> values;
    if (mode == WindowMode::windowed) {
        constexpr Resolution common[]{{640, 480}, {800, 600}, {960, 540}, {1024, 768}, {1280, 720},
                                      {1366, 768}, {1600, 900}, {1920, 1080}, {2560, 1440}, {3840, 2160}};
        for (auto size : common) if (fits(size, display.workArea)) values.push_back(size);
        values.push_back(display.workArea);
    } else {
        values.push_back(display.desktop.size);
    }
    for (auto video : display.modes) {
        if (mode == WindowMode::fullscreen || fits(video.size, display.workArea)) values.push_back(video.size);
    }
    sortUnique(values);
    return values;
}

std::vector<int> refreshRates(const Display& display, WindowMode mode, Resolution size) {
    if (mode != WindowMode::fullscreen) return {display.desktop.hz};
    std::vector<int> values;
    if (size == display.desktop.size) values.push_back(display.desktop.hz);
    for (auto video : display.modes) if (video.size == size) values.push_back(video.hz);
    sortUnique(values);
    return values;
}

int glfwRefreshRate(const Display& display, Resolution size, int hz) {
    if (display.desktop.size == size && display.desktop.hz == hz) return display.desktop.glfwHz;
    for (const auto& mode : display.modes) {
        if (mode.size == size && mode.hz == hz) return mode.glfwHz;
    }
    throw std::runtime_error("Selected display mode is no longer available");
}

void resetGraphics(LaunchSettings& settings, const GraphicsDevice& device) {
    settings.samples = sampleCounts(device).back();
    settings.anisotropy = std::min(8, filters(device).back());
    settings.presentation = Presentation::fifo;
}

void resetDisplay(LaunchSettings& settings, const Display& display) {
    settings.size = settings.mode == WindowMode::windowed ? display.workArea : display.desktop.size;
    settings.hz = display.desktop.hz;
}

LaunchSettings defaults(const GraphicsDevice& device, const Display& display) {
    LaunchSettings settings;
    settings.monitor = display.id;
    resetGraphics(settings, device);
    resetDisplay(settings, display);
    return settings;
}

std::string validate(LaunchSettings& s, std::span<const GraphicsDevice> devices, std::span<const Display> displays) {
    if (devices.empty() || displays.empty()) throw std::runtime_error("No compatible device or display");
    std::string changed;
    auto restore = [&](auto& value, auto replacement, const char* name) {
        value = replacement;
        if (!changed.empty()) changed += ", ";
        changed += name;
    };
    auto gpu = s.device == "auto" ? devices.begin() : std::ranges::find(devices, s.device, &GraphicsDevice::id);
    if (gpu == devices.end()) {
        restore(s.device, "auto", "GPU");
        gpu = devices.begin();
    }
    auto display = std::ranges::find(displays, s.monitor, &Display::id);
    if (display == displays.end()) {
        display = displays.begin();
        restore(s.monitor, display->id, "monitor");
    }
    const auto standard = defaults(*gpu, *display);
    if (!contains(sampleCounts(*gpu), s.samples)) restore(s.samples, standard.samples, "MSAA");
    if (!contains(filters(*gpu), s.anisotropy)) restore(s.anisotropy, standard.anisotropy, "filter");
    if (!contains(presentations(*gpu), s.presentation)) restore(s.presentation, standard.presentation, "VSync");
    if (!contains(frameLimits, s.fps)) restore(s.fps, standard.fps, "FPS");
    if (!contains(resolutions(*display, s.mode), s.size)) {
        restore(s.size, s.mode == WindowMode::windowed ? display->workArea : display->desktop.size, "resolution");
    }
    const auto rates = refreshRates(*display, s.mode, s.size);
    if (!contains(rates, s.hz)) {
        restore(s.hz, contains(rates, standard.hz) ? standard.hz : rates.back(), "Hz");
    }
    return changed.empty() ? changed : "Unavailable settings reset - " + changed;
}

std::filesystem::path configPath() {
#ifdef _WIN32
    if (const auto* local = _wgetenv(L"LOCALAPPDATA"); local && *local)
        return std::filesystem::path(local) / "MarsSurface" / "launch.ini";
#else
    if (const char* config = std::getenv("XDG_CONFIG_HOME"); config && *config == '/')
        return std::filesystem::path(config) / "mars-surface" / "launch.ini";
    if (const char* home = std::getenv("HOME"); home && *home)
        return std::filesystem::path(home) / ".config" / "mars-surface" / "launch.ini";
#endif
    throw std::runtime_error("No user configuration directory available");
}

LaunchSettings load(const std::filesystem::path& path, const LaunchSettings& initial) {
    if (!std::filesystem::exists(path)) return initial;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Could not open launch.ini");
    auto s = initial;
    std::string line;
    while (std::getline(file, line)) {
        const auto entry = trim(line);
        if (entry.empty() || entry.front() == ';' || entry.front() == '#' || entry == "[launch]") continue;
        const auto pos = entry.find('=');
        if (pos == entry.npos) throw std::runtime_error("Invalid entry in launch.ini");
        const auto key = trim(entry.substr(0, pos));
        const auto value = trim(entry.substr(pos + 1));
        if (value.empty()) throw std::runtime_error("Missing value in launch.ini");
        if (key == "device") s.device = value;
        else if (key == "monitor") s.monitor = value;
        else if (key == "width") s.size.width = number(value);
        else if (key == "height") s.size.height = number(value);
        else if (key == "refresh_hz") s.hz = number(value);
        else if (key == "fps_limit") s.fps = number(value);
        else if (key == "samples") s.samples = number(value);
        else if (key == "anisotropy") s.anisotropy = number(value);
        else if (key == "window" && value == "windowed") s.mode = WindowMode::windowed;
        else if (key == "window" && value == "borderless") s.mode = WindowMode::borderless;
        else if (key == "window" && value == "fullscreen") s.mode = WindowMode::fullscreen;
        else if (key == "present" && value == "fifo") s.presentation = Presentation::fifo;
        else if (key == "present" && value == "immediate") s.presentation = Presentation::immediate;
        else if (key == "present" && value == "mailbox") s.presentation = Presentation::mailbox;
        else throw std::runtime_error("Unknown setting or mode in launch.ini");
    }
    if (!file.eof() || file.bad()) throw std::runtime_error("Could not read launch.ini");
    return s;
}

void save(const std::filesystem::path& path, const LaunchSettings& s) {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    const auto mode = s.mode == WindowMode::windowed ? "windowed" : s.mode == WindowMode::borderless ? "borderless" : "fullscreen";
    const auto present = s.presentation == Presentation::fifo ? "fifo" :
                         s.presentation == Presentation::immediate ? "immediate" : "mailbox";
    auto temporary = path;
    temporary += ".tmp";
    std::ofstream file(temporary);
    file << "[launch]\ndevice = " << s.device << "\nmonitor = " << s.monitor << "\nwindow = " << mode
         << "\nwidth = " << s.size.width << "\nheight = " << s.size.height << "\nrefresh_hz = " << s.hz
         << "\nfps_limit = " << s.fps << "\nsamples = " << s.samples << "\nanisotropy = " << s.anisotropy
         << "\npresent = " << present << '\n';
    file.close();
    if (!file) throw std::runtime_error("Could not write launch.ini");
    std::filesystem::rename(temporary, path);
}
}

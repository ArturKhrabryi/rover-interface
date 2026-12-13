#include "launcher.hpp"
#include "canvas.hpp"
#include "launcher_font.hpp"
#include "paths.hpp"
#include "renderer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <glm/geometric.hpp>

namespace {
constexpr float width = 540, height = 740;
constexpr float rowHeight = 32;
constexpr int menuRows = 7;

enum Field { gpu, monitor, mode, resolution, refresh, fps, msaa, filter, sync, start, restore, count };
constexpr std::array<hud::Rect, count> boxes{{
    {48, 132, 444, 44}, {48, 215, 444, 44},
    {48, 298, 214, 44}, {278, 298, 214, 44},
    {48, 381, 214, 44}, {278, 381, 214, 44},
    {48, 464, 214, 44}, {278, 464, 214, 44},
    {48, 526, 444, 30}, {48, 591, 444, 48}, {160, 650, 220, 40}
}};
constexpr std::array labels{"Graphics device", "Monitor", "Window mode", "Resolution",
                            "Refresh rate", "FPS limit", "Anti-aliasing", "Anisotropic filter"};

bool contains(hud::Rect box, glm::vec2 p) {
    return p.x >= box.left && p.x < box.left + box.width && p.y >= box.top && p.y < box.top + box.height;
}

glm::vec4 gray(int byte) {
    const float s = byte / 255.0f;
    const float value = s <= 0.04045f ? s / 12.92f : std::pow((s + 0.055f) / 1.055f, 2.4f);
    return {value, value, value, 1};
}

void line(hud::Canvas& canvas, glm::vec2 a, glm::vec2 b, glm::vec4 color) {
    const auto offset = glm::normalize(glm::vec2(a.y - b.y, b.x - a.x));
    canvas.triangle(a - offset, b - offset, a + offset, color);
    canvas.triangle(b - offset, a + offset, b + offset, color);
}

std::string fit(std::string text, std::size_t length) {
    if (text.size() > length) text = text.substr(0, length - 3) + "...";
    for (char& ch : text) if (ch < 32 || ch > 126) ch = '?';
    return text;
}

struct Option {
    std::string label;
    LaunchSettings settings;
};

struct List {
    std::vector<Option> options;
    int selected = 0;

    int size() const { return static_cast<int>(options.size()); }
    void add(std::string label, const LaunchSettings& current, auto member, auto value) {
        if (current.*member == value) selected = size();
        auto& next = options.emplace_back(std::move(label), current).settings;
        next.*member = value;
    }
};

struct Form {
    std::span<const GraphicsDevice> devices;
    std::span<const Display> displays;
    LaunchSettings settings;
    std::string message;
    std::array<List, sync + 1> lists{};
    int focus = gpu;
    bool keyboard = false;
    bool open = false;
    bool launchRequested = false;
    int highlighted = 0;
    int first = 0;
    glm::vec2 cursor{-1, -1};

    void rebuild() {
        lists = {};
        auto& s = settings;
        const auto& device = s.device == "auto" ? devices.front() : *std::ranges::find(devices, s.device, &GraphicsDevice::id);
        const auto& display = *std::ranges::find(displays, s.monitor, &Display::id);
        lists[gpu].add("Auto", s, &LaunchSettings::device, "auto");
        for (const auto& d : devices) lists[gpu].add(d.name, s, &LaunchSettings::device, d.id);
        for (const auto& d : displays) lists[monitor].add(d.name, s, &LaunchSettings::monitor, d.id);
        lists[mode].add("Windowed", s, &LaunchSettings::mode, WindowMode::windowed);
        lists[mode].add("Borderless", s, &LaunchSettings::mode, WindowMode::borderless);
        lists[mode].add("Fullscreen", s, &LaunchSettings::mode, WindowMode::fullscreen);
        for (const auto size : launch::resolutions(display, s.mode))
            lists[resolution].add(std::to_string(size.width) + " x " + std::to_string(size.height), s, &LaunchSettings::size, size);
        for (int hz : launch::refreshRates(display, s.mode, s.size))
            lists[refresh].add(hz > 0 ? std::to_string(hz) + " Hz" : "Default", s, &LaunchSettings::hz, hz);
        for (int limit : launch::frameLimits)
            lists[fps].add(limit ? std::to_string(limit) : "Unlimited", s, &LaunchSettings::fps, limit);
        for (int samples : launch::sampleCounts(device))
            lists[msaa].add(samples == 1 ? "Off" : "MSAA " + std::to_string(samples) + "x", s, &LaunchSettings::samples, samples);
        for (int level : launch::filters(device))
            lists[filter].add(level == 1 ? "Off" : std::to_string(level) + "x", s, &LaunchSettings::anisotropy, level);
        for (auto present : launch::presentations(device)) {
            const auto name = present == Presentation::fifo ? "On" : present == Presentation::mailbox ? "Mailbox" : "Off";
            lists[sync].add(name, s, &LaunchSettings::presentation, present);
        }
    }

    bool enabled(int field) const { return field > sync || lists[field].size() > 1; }
    bool mailbox() const { return lists[sync].options.back().settings.presentation == Presentation::mailbox; }
    int rows() const { return std::min(menuRows, lists[focus].size()); }

    hud::Rect menu() const {
        auto box = boxes[focus];
        if (focus == sync) {
            box.left = 334;
            box.width = 158;
        }
        const float h = rows() * rowHeight + 8;
        box.top += box.top + box.height + h < height - 20 ? box.height + 4 : -h - 4;
        box.height = h;
        return box;
    }

    int rowAtCursor() const {
        const auto box = menu();
        const float y = cursor.y - box.top - 4;
        if (!contains(box, cursor) || y < 0 || y >= rows() * rowHeight) return -1;
        return first + static_cast<int>(y / rowHeight);
    }

    void select(int index) {
        auto next = lists[focus].options[index].settings;
        if (focus == gpu && next.device != settings.device) {
            const auto& device = index == 0 ? devices.front() : devices[index - 1];
            launch::resetGraphics(next, device);
        }
        if (next.monitor != settings.monitor || next.mode != settings.mode)
            launch::resetDisplay(next, *std::ranges::find(displays, next.monitor, &Display::id));
        if (focus == resolution) {
            const auto& display = *std::ranges::find(displays, next.monitor, &Display::id);
            const auto rates = launch::refreshRates(display, next.mode, next.size);
            if (std::ranges::find(rates, next.hz) == rates.end()) next.hz = rates.back();
        }
        settings = std::move(next);
        open = false;
        message.clear();
        rebuild();
    }

    void activate() {
        if (focus == start) launchRequested = true;
        else if (focus == restore) {
            settings = launch::defaults(devices.front(), displays.front());
            message.clear();
            rebuild();
        } else if (focus == sync && !mailbox()) {
            select(1 - lists[focus].selected);
        } else {
            open = true;
            highlighted = lists[focus].selected;
            first = std::clamp(highlighted - rows() / 2, 0, lists[focus].size() - rows());
        }
    }

    void click() {
        keyboard = false;
        if (open) {
            const int item = rowAtCursor();
            if (item >= 0) select(item);
            else open = false;
            return;
        }
        for (int i = 0; i < count; ++i) {
            if (enabled(i) && contains(boxes[i], cursor)) {
                focus = i;
                activate();
                return;
            }
        }
    }

    void key(int key, int mods) {
        keyboard = true;
        const bool enter = key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER;
        const int direction = key == GLFW_KEY_DOWN || key == GLFW_KEY_RIGHT ? 1 :
                              key == GLFW_KEY_UP || key == GLFW_KEY_LEFT ? -1 : 0;
        if (key == GLFW_KEY_TAB) {
            open = false;
            const int step = mods & GLFW_MOD_SHIFT ? -1 : 1;
            do { focus = (focus + step + count) % count; } while (!enabled(focus));
        } else if (open) {
            if (enter || key == GLFW_KEY_SPACE) {
                select(highlighted);
                return;
            }
            if (key == GLFW_KEY_HOME) highlighted = 0;
            if (key == GLFW_KEY_END) highlighted = lists[focus].size() - 1;
            highlighted = std::clamp(highlighted + direction, 0, lists[focus].size() - 1);
            first = std::clamp(first, std::max(0, highlighted - rows() + 1), highlighted);
        } else if (enter) {
            launchRequested = true;
        } else if (key == GLFW_KEY_SPACE) activate();
        else if (direction && focus <= sync) {
            const auto& list = lists[focus];
            select(std::clamp(list.selected + direction, 0, list.size() - 1));
        }
    }

    void draw(std::vector<hud::Vertex>& vertices, const LauncherFont& font) const;
};

void Form::draw(std::vector<hud::Vertex>& vertices, const LauncherFont& font) const {
    vertices.clear();
    using Size = LauncherFont::Size;
    hud::Canvas canvas{vertices, {width, height}, glm::vec2(0.5f) / glm::vec2(font.extent())};
    const auto black = gray(0), white = gray(255);
    // Keep borders at least one framebuffer pixel wide when fitting a short display.
    const float stroke = std::max({1.0f, 1.0f / font.scale().x, 1.0f / font.scale().y});
    const auto panel = [&](hud::Rect box, float radius, int border, int fill) {
        canvas.rounded(box, radius, gray(border));
        canvas.rounded({box.left + stroke, box.top + stroke, box.width - 2 * stroke, box.height - 2 * stroke},
                       std::max(0.0f, radius - stroke), gray(fill));
    };
    canvas.fill({0, 0, width, height}, gray(247));
    panel({20, 20, 500, 700}, 10, 219, 255);
    if (message.empty()) {
        font.draw(canvas, "Launch settings", Size::title, 48, 55, black);
    } else {
        std::string_view remaining = message;
        const std::size_t columns = font.columns(Size::label, 444);
        for (int row = 0; row < 3 && !remaining.empty(); ++row) {
            auto length = remaining.size();
            if (row < 2 && length > columns) {
                length = remaining.rfind(' ', columns);
                if (length == remaining.npos || length == 0) length = columns;
            }
            font.draw(canvas, fit(std::string(remaining.substr(0, length)), columns), Size::label,
                      48, 36 + row * 18, black);
            remaining.remove_prefix(length);
            while (remaining.starts_with(' ')) remaining.remove_prefix(1);
        }
    }
    canvas.fill({48, 87, 444, stroke}, gray(225));
    canvas.fill({48, 570, 444, stroke}, gray(225));
    const auto hovered = [&](int field) {
        return !open && !keyboard && enabled(field) && contains(boxes[field], cursor);
    };
    const auto focused = [&](int field) { return focus == field && (keyboard || open); };
    const auto drawList = [&](int field, hud::Rect box) {
        const auto& list = lists[field];
        const bool active = enabled(field);
        const auto ink = active ? black : gray(115);
        panel(box, 5, focused(field) ? 0 : hovered(field) ? 110 : 203,
              !active ? 245 : hovered(field) ? 249 : 255);
        const float y = box.top + box.height / 2;
        const auto& text = list.options[list.selected].label;
        const auto label = fit(text, font.columns(Size::value, box.width - 44));
        font.draw(canvas, label, Size::value, box.left + 13, y, ink);
        const float x = box.left + box.width - 19;
        const float sign = open && field == focus ? -1 : 1;
        canvas.triangle({x, y + sign * 3}, {x - 5, y - sign * 3}, {x + 5, y - sign * 3}, ink);
    };
    for (int i = gpu; i < sync; ++i) {
        const auto box = boxes[i];
        font.draw(canvas, labels[i], Size::label, box.left, box.top - 16, enabled(i) ? black : gray(105));
        drawList(i, box);
    }
    const auto syncColor = enabled(sync) ? black : gray(115);
    if (mailbox()) {
        font.draw(canvas, "Vertical synchronization", Size::label, 48, 541, syncColor);
        drawList(sync, {334, 525, 158, 32});
    } else {
        const bool checked = settings.presentation == Presentation::fifo;
        if (focused(sync) || hovered(sync)) canvas.rounded({43, 525, 284, 32}, 5, gray(235));
        const int border = enabled(sync) ? 0 : 135;
        panel({48, 531, 20, 20}, 4, border, checked ? border : 255);
        if (checked) {
            line(canvas, {52, 541}, {57, 546}, white);
            line(canvas, {56, 546}, {64, 536}, white);
        }
        font.draw(canvas, "Vertical synchronization", Size::label, 80, 541, syncColor);
    }
    if (focused(start)) canvas.rounded({45, 588, 450, 54}, 8, gray(170));
    canvas.rounded(boxes[start], 5, hovered(start) ? gray(45) : black);
    font.draw(canvas, "Launch", Size::button, 256, 615, white, true);
    line(canvas, {305, 615}, {323, 615}, white);
    line(canvas, {317, 608}, {324, 616}, white);
    line(canvas, {317, 622}, {324, 614}, white);
    if (focused(restore) || hovered(restore)) canvas.rounded(boxes[restore], 5, gray(239));
    font.draw(canvas, "Restore defaults", Size::label, 270, 670, gray(65), true);

    if (!open) return;
    const auto box = menu();
    panel(box, 5, 95, 255);
    const auto& list = lists[focus];
    for (int row = 0; row < rows(); ++row) {
        const int index = first + row;
        const float y = box.top + 4 + rowHeight * row;
        if (index == (keyboard ? highlighted : rowAtCursor()) || index == list.selected)
            canvas.rounded({box.left + 4, y, box.width - 12, rowHeight}, 3, index == list.selected ? gray(225) : gray(242));
        const auto text = fit(list.options[index].label, font.columns(Size::label, box.width - 26));
        font.draw(canvas, text, Size::label, box.left + 12, y + rowHeight / 2, black);
    }
    if (rows() < list.size()) {
        const float track = rowHeight * rows();
        const float thumb = std::max(8.0f, track * rows() / list.size());
        const float offset = (track - thumb) * first / (list.size() - rows());
        canvas.rounded({box.left + box.width - 6, box.top + 4 + offset, 3, thumb}, 1.5f, gray(135));
    }
}

struct Monitors {
    std::vector<Display> displays;
    std::vector<GLFWmonitor*> handles;

    explicit Monitors(GLFWwindow* launcher = nullptr) {
        int n = 0;
        auto monitors = glfwGetMonitors(&n);
        int left = 0, top = 0, right = 0, bottom = 0;
        if (launcher) glfwGetWindowFrameSize(launcher, &left, &top, &right, &bottom);
        for (int i = 0; i < n; ++i) {
            auto* handle = monitors[i];
            const auto* current = glfwGetVideoMode(handle);
            if (!current) continue;
            const auto* name = glfwGetMonitorName(handle);
            std::string prefix = std::string(name ? name : "Display") + "-";
            std::ranges::replace_if(prefix, [](char c) { return c == '\n' || c == '\r'; }, ' ');
            const auto ordinal = std::ranges::count_if(displays, [&](const auto& d) {
                return d.id.substr(0, d.id.rfind('-') + 1) == prefix;
            });
            Display d;
            d.id = prefix + std::to_string(ordinal);
            d.name = "Display " + std::to_string(i + 1);
            if (name && *name) d.name += " - " + std::string(name);
            d.desktop = {{current->width, current->height}, current->refreshRate};
            int w, h;
            glfwGetMonitorWorkarea(handle, nullptr, nullptr, &w, &h);
            d.workArea = {std::max(1, w - left - right), std::max(1, h - top - bottom)};
            int modeCount = 0;
            const auto* modes = glfwGetVideoModes(handle, &modeCount);
            for (int j = 0; j < modeCount; ++j)
                d.modes.push_back({{modes[j].width, modes[j].height}, modes[j].refreshRate});
#ifdef MARS_X11
            correctX11RefreshRates(handle, d.desktop, d.modes);
#endif
            displays.push_back(std::move(d));
            handles.push_back(handle);
        }
        if (displays.empty()) throw std::runtime_error("No active monitor available");
    }
};

Launcher::Window createWindow(int w, int h, const char* title, GLFWmonitor* monitor = nullptr) {
    Launcher::Window window(glfwCreateWindow(w, h, title, monitor, nullptr), glfwDestroyWindow);
    if (!window) throw std::runtime_error("Could not create window");
    return window;
}

void windowHints() {
    glfwDefaultWindowHints();
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
}

void sizeLauncher(GLFWwindow* window, GLFWmonitor* monitor, float scale, bool center) {
    int x, y, w, h;
    glfwGetMonitorWorkarea(monitor, &x, &y, &w, &h);
    scale = std::min({scale, (w - 16) / width, (h - 56) / height});
    const int windowW = std::max(1, int(std::round(width * scale)));
    const int windowH = std::max(1, int(std::round(height * scale)));
    glfwSetWindowSize(window, windowW, windowH);
    if (center) glfwSetWindowPos(window, x + (w - windowW) / 2, y + (h - windowH) / 2);
}

GLFWmonitor* currentMonitor(GLFWwindow* window, const Monitors& monitors) {
    int x, y, w, h;
    glfwGetWindowPos(window, &x, &y);
    glfwGetWindowSize(window, &w, &h);
    for (auto* monitor : monitors.handles) {
        int left, top, mw, mh;
        glfwGetMonitorWorkarea(monitor, &left, &top, &mw, &mh);
        const int cx = x + w / 2 - left, cy = y + h / 2 - top;
        if (cx >= 0 && cy >= 0 && cx < mw && cy < mh) return monitor;
    }
    return monitors.handles.front();
}

Form& formFor(GLFWwindow* w) { return *static_cast<Form*>(glfwGetWindowUserPointer(w)); }

glm::vec2 pointer(GLFWwindow* window) {
    double x, y;
    int w, h;
    glfwGetCursorPos(window, &x, &y);
    glfwGetWindowSize(window, &w, &h);
    return {x * width / std::max(w, 1), y * height / std::max(h, 1)};
}

void connect(GLFWwindow* window, Form& form) {
    glfwSetWindowUserPointer(window, &form);
    glfwSetKeyCallback(window, [](GLFWwindow* w, int key, int, int action, int mods) {
        if (action == GLFW_RELEASE) return;
        if (action == GLFW_REPEAT && key != GLFW_KEY_UP && key != GLFW_KEY_DOWN &&
            key != GLFW_KEY_LEFT && key != GLFW_KEY_RIGHT) return;
        if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
        else formFor(w).key(key, mods);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow* w, double, double) {
        auto& form = formFor(w);
        form.cursor = pointer(w);
        form.keyboard = false;
        if (form.open && form.rowAtCursor() >= 0) form.highlighted = form.rowAtCursor();
    });
    glfwSetCursorEnterCallback(window, [](GLFWwindow* w, int entered) {
        if (!entered) formFor(w).cursor = {-1, -1};
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int button, int action, int) {
        if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return;
        auto& form = formFor(w);
        form.cursor = pointer(w);
        form.click();
    });
    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double delta) {
        auto& form = formFor(w);
        if (!form.open || !delta) return;
        form.keyboard = false;
        form.first = std::clamp(form.first + (delta < 0 ? 1 : -1), 0, form.lists[form.focus].size() - form.rows());
        form.highlighted = form.rowAtCursor() < 0 ? form.first : form.rowAtCursor();
    });
}
}

std::optional<LaunchSettings> Launcher::show(std::optional<LaunchSettings> previous, std::string error) {
    windowHints();
    glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
    const auto window = createWindow(width, height, "Launch settings");
    auto* handle = window.get();
    float scaleX, scaleY;
    auto* screen = glfwGetPrimaryMonitor();
    if (!screen) throw std::runtime_error("No primary monitor available");
    glfwGetMonitorContentScale(screen, &scaleX, &scaleY);
    sizeLauncher(handle, screen, std::min(scaleX, scaleY), true);
    Renderer renderer(handle);
    Monitors monitors(handle);
    Form form{renderer.devices(), monitors.displays, launch::defaults(renderer.devices().front(), monitors.displays.front()),
              std::move(error)};
    if (previous) form.settings = *previous;
    else {
        try {
            form.settings = launch::load(launch::configPath(), form.settings);
        } catch (const std::exception& e) {
            form.message = e.what();
        }
    }
    const auto validate = [&] {
        auto warning = launch::validate(form.settings, form.devices, form.displays);
        if (!warning.empty()) {
            if (!form.message.empty()) form.message += ". ";
            form.message += warning;
        }
        form.open = false;
        form.focus = gpu;
        form.rebuild();
    };
    validate();
    connect(handle, form);
    glfwShowWindow(handle);
    const auto fontPath = executableDirectory() / "fonts" / "JetBrainsMono-Regular.ttf";
    std::optional<LauncherFont> font;
    bool fontPending = false;
    std::vector<hud::Vertex> vertices;
    vertices.reserve(hud::vertexCapacity);
    while (!glfwWindowShouldClose(handle)) {
        int w, h;
        glfwGetFramebufferSize(handle, &w, &h);
        bool retry = false;
        if (w > 0 && h > 0 && !glfwGetWindowAttrib(handle, GLFW_ICONIFIED)) {
            const glm::vec2 scale(w / width, h / height);
            if (!font || font->scale() != scale) {
                font.emplace(fontPath, scale);
                fontPending = true;
            }
            if (fontPending) fontPending = !renderer.trySetLauncherFont(*font);
            if (fontPending) {
                retry = true;
            } else {
                form.draw(vertices, *font);
                retry = !renderer.drawLauncher(vertices, w, h);
            }
        }
        if (retry) glfwWaitEventsTimeout(0.05);
        else glfwWaitEvents();
        if (glfwWindowShouldClose(handle)) break;
        int n = 0;
        const auto handles = glfwGetMonitors(&n);
        if (!std::ranges::equal(monitors.handles, std::span(handles, n))) {
            monitors = Monitors(handle);
            form.displays = monitors.displays;
            form.launchRequested = false;
            validate();
        }
        if (form.launchRequested) return form.settings;
        auto* next = currentMonitor(handle, monitors);
        float sx, sy;
        glfwGetMonitorContentScale(next, &sx, &sy);
        if (next != screen || sx != scaleX || sy != scaleY) {
            screen = next;
            scaleX = sx;
            scaleY = sy;
            sizeLauncher(handle, screen, std::min(sx, sy), false);
        }
    }
    return std::nullopt;
}

Launcher::Window Launcher::openSimulation(const LaunchSettings& settings) {
    Monitors monitors;
    const auto selected = std::ranges::find(monitors.displays, settings.monitor, &Display::id);
    if (selected == monitors.displays.end()) throw std::runtime_error("Monitor disconnected");
    auto* monitor = monitors.handles[selected - monitors.displays.begin()];
    const auto [w, h] = settings.size;
    windowHints();
    if (settings.mode == WindowMode::fullscreen) {
        const int glfwHz = launch::glfwRefreshRate(*selected, settings.size, settings.hz);
        // GLFW compares color depth before refresh rate when matching a video mode.
        int n = 0;
        const auto* modes = glfwGetVideoModes(monitor, &n);
        for (int i = n - 1; i >= 0; --i) {
            const auto& video = modes[i];
            if (video.width != w || video.height != h || video.refreshRate != glfwHz) continue;
            glfwWindowHint(GLFW_RED_BITS, video.redBits);
            glfwWindowHint(GLFW_GREEN_BITS, video.greenBits);
            glfwWindowHint(GLFW_BLUE_BITS, video.blueBits);
            break;
        }
        glfwWindowHint(GLFW_REFRESH_RATE, glfwHz > 0 ? glfwHz : GLFW_DONT_CARE);
        auto window = createWindow(w, h, "Mars Surface", monitor);
        const auto* actual = glfwGetVideoMode(monitor);
        if (!actual || actual->width != w || actual->height != h || (glfwHz > 0 && actual->refreshRate != glfwHz))
            throw std::runtime_error("Could not switch to selected display mode");
        return window;
    }
    const bool borderless = settings.mode == WindowMode::borderless;
    if (borderless) {
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        if (selected->desktop.size != settings.size || selected->desktop.hz != settings.hz)
            throw std::runtime_error("Desktop mode changed");
    }
    auto window = createWindow(w, h, "Mars Surface");
    int x, y;
    if (borderless) glfwGetMonitorPos(monitor, &x, &y);
    else {
        int areaW, areaH, left, top, right, bottom;
        glfwGetMonitorWorkarea(monitor, &x, &y, &areaW, &areaH);
        glfwGetWindowFrameSize(window.get(), &left, &top, &right, &bottom);
        if (w + left + right > areaW || h + top + bottom > areaH)
            throw std::runtime_error("Window does not fit the monitor work area");
        x += (areaW - w + left - right) / 2;
        y += (areaH - h + top - bottom) / 2;
    }
    glfwSetWindowPos(window.get(), x, y);
    glfwShowWindow(window.get());
    return window;
}

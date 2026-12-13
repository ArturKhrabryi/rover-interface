#pragma once

#include <compare>
#include <span>

struct Resolution {
    int width;
    int height;
    auto operator<=>(const Resolution&) const = default;
};

struct DisplayMode {
    Resolution size;
    int hz = 0;
    // GLFW uses its original rate to select the mode, even when the displayed rate differs.
    int glfwHz = hz;
};

#ifdef MARS_X11
struct GLFWmonitor;
void correctX11RefreshRates(GLFWmonitor* monitor, DisplayMode& desktop, std::span<DisplayMode> modes);
#endif

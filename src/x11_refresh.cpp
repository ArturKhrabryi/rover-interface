#include "display_mode.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>

#define GLFW_INCLUDE_NONE
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

void correctX11RefreshRates(GLFWmonitor* monitor, DisplayMode& desktop, std::span<DisplayMode> modes) {
#ifdef GLFW_PLATFORM_X11
    // GLFW 3.4 can use Wayland even when X11 support is compiled in.
    if (glfwGetPlatform() != GLFW_PLATFORM_X11) return;
#endif
    auto* display = glfwGetX11Display();
    const auto outputId = glfwGetX11Monitor(monitor);
    if (!display || !outputId) return;

    const std::unique_ptr<XRRScreenResources, decltype(&XRRFreeScreenResources)> resources(
        XRRGetScreenResourcesCurrent(display, DefaultRootWindow(display)), XRRFreeScreenResources);
    if (!resources) return;
    const std::unique_ptr<XRROutputInfo, decltype(&XRRFreeOutputInfo)> output(
        XRRGetOutputInfo(display, resources.get(), outputId), XRRFreeOutputInfo);
    if (!output || !output->crtc) return;
    const std::unique_ptr<XRRCrtcInfo, decltype(&XRRFreeCrtcInfo)> crtc(
        XRRGetCrtcInfo(display, resources.get(), output->crtc), XRRFreeCrtcInfo);
    if (!crtc) return;

    const std::span timings(resources->modes, resources->nmode);
    const bool rotated = crtc->rotation & (RR_Rotate_90 | RR_Rotate_270);
    std::map<std::pair<Resolution, int>, int> rates;
    for (const auto id : std::span(output->modes, output->nmode)) {
        const auto timing = std::ranges::find(timings, id, &XRRModeInfo::id);
        if (timing == timings.end() || !timing->hTotal || !timing->vTotal ||
            (timing->modeFlags & RR_Interlace)) continue;
        Resolution size{static_cast<int>(timing->width), static_cast<int>(timing->height)};
        if (rotated) std::swap(size.width, size.height);
        const double rate = timing->dotClock / (static_cast<double>(timing->hTotal) * timing->vTotal);
        const int glfwHz = static_cast<int>(std::lround(rate));
        // DoubleScan repeats each line. Round only after correcting the timing.
        const int hz = (timing->modeFlags & RR_DoubleScan) ? static_cast<int>(std::lround(rate / 2)) : glfwHz;
        // GLFW selects the first matching non-interlaced timing on this output.
        rates.try_emplace({size, glfwHz}, hz);
        if (id == crtc->mode && desktop.size == size && desktop.glfwHz == glfwHz) desktop.hz = hz;
    }
    for (auto& mode : modes) {
        const auto entry = rates.find({mode.size, mode.glfwHz});
        if (entry != rates.end()) mode.hz = entry->second;
    }
}

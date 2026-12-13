#include "console.hpp"
#include "hud.hpp"
#include "launcher.hpp"
#include "paths.hpp"
#include "renderer.hpp"
#include "rover.hpp"
#include "rover_model.hpp"
#include "settings.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <glm/vec2.hpp>

namespace {
float applyStickDeadZone(float value, float deadZone) {
    if (!std::isfinite(value)) return 0.0f;
    const float magnitude = std::clamp(std::abs(value), deadZone, 1.0f);
    return std::copysign((magnitude - deadZone) / (1.0f - deadZone), value);
}

struct UsbRadio {
    int joystick;
    RadioSticks sticks;
    std::optional<RoverCamera> cameraPosition;
    std::optional<bool> stopSwitch;
    std::optional<float> zoomAxis;
};

std::optional<UsbRadio> pollUsbRadio(const RadioSettings& radio) {
    const int lastRequiredAxis = std::max({radio.forwardAxis, radio.steeringAxis, radio.lookUpAxis, radio.lookRightAxis});
    for (int joystick = GLFW_JOYSTICK_1; joystick <= GLFW_JOYSTICK_LAST; ++joystick) {
        const char* deviceName = glfwGetJoystickName(joystick);
        if (!deviceName) {
            continue;
        }
        const std::string_view name = deviceName;
        const bool namedRadio = name.find("EdgeTX") != std::string_view::npos ||
                                name.find("OpenTX") != std::string_view::npos ||
                                name.find("RadioMaster") != std::string_view::npos;
        if (!namedRadio) {
            const char* deviceGuid = glfwGetJoystickGUID(joystick);
            const std::string_view guid = deviceGuid ? deviceGuid : "";
            constexpr std::string_view edgeTxVendorProduct = "09120000544f0000";
            if (guid.size() != 32 || !guid.starts_with("0300") || guid.substr(8, 16) != edgeTxVendorProduct) {
                continue;
            }
        }

        int axisCount = 0;
        const float* axes = glfwGetJoystickAxes(joystick, &axisCount);
        if (axes && axisCount > lastRequiredAxis) {
            int buttonCount = 0;
            const auto* buttonData = glfwGetJoystickButtons(joystick, &buttonCount);
            const std::span axisValues(axes, static_cast<std::size_t>(axisCount));
            const std::span buttons(buttonData, static_cast<std::size_t>(buttonCount));
            std::optional<RoverCamera> position;
            if (const auto value = radio.cameraSwitch(axisValues, buttons)) {
                if (*value < -radio.cameraSwitchThreshold) position = RoverCamera::mast;
                else if (*value > radio.cameraSwitchThreshold) position = RoverCamera::rear;
                else position = RoverCamera::front;
            }
            std::optional<float> zoomAxis;
            if (axisCount > radio.zoomAxis && std::isfinite(axes[radio.zoomAxis]))
                zoomAxis = axes[radio.zoomAxis];
            const bool armControls = radio.armModeOnButton >= 0 &&
                buttonCount > std::max({radio.armModeOffButton, radio.armModeOnButton, radio.armModifierButton});
            std::optional<bool> armSwitch;
            if (armControls && buttons[radio.armModeOffButton] != buttons[radio.armModeOnButton])
                armSwitch = buttons[radio.armModeOnButton] == GLFW_PRESS;
            return UsbRadio{
                .joystick = joystick,
                .sticks = {
                    .forward = applyStickDeadZone(axes[radio.forwardAxis], radio.forwardDeadZone),
                    .turn = applyStickDeadZone(axes[radio.steeringAxis], radio.steeringDeadZone),
                    .lookUp = -applyStickDeadZone(axes[radio.lookUpAxis], radio.lookDeadZone),
                    .lookRight = applyStickDeadZone(axes[radio.lookRightAxis], radio.lookDeadZone),
                    .armControls = armControls,
                    .armSwitch = armSwitch,
                    .armModifier = armControls && buttons[radio.armModifierButton] == GLFW_PRESS,
                },
                .cameraPosition = position,
                .stopSwitch = radio.stopSwitch(axisValues, buttons),
                .zoomAxis = zoomAxis,
            };
        }
    }
    return std::nullopt;
}

struct RadioCameraPosition {
    int joystick;
    RoverCamera position;
};

struct AppInput {
    AppInput(const Settings& settings, Rover& rover, const Terrain& terrain)
        : rover(rover), terrain(terrain), radioSettings(settings.radio), console(settings.console) {}

    Rover& rover;
    const Terrain& terrain;
    const RadioSettings& radioSettings;

    DriveMode mode = DriveMode::manual;
    RoverCamera camera = RoverCamera::mast;
    bool consoleOpen = false;
    bool missedTerrain = false;
    bool capturing = false;
    bool forwardEnabled = false;
    bool lostFocus = false;
    CommandConsole console;
    bool suppressShortcutText = false;
    std::optional<glm::dvec2> lastMouse;
    std::optional<RadioCameraPosition> radioCamera;
    std::optional<hud::PointSelection> selection;

    bool canLookWithMouse() const {
        return mode == DriveMode::point && !selection && canRotateCamera(camera) &&
               !(camera == RoverCamera::mast && rover.emergencyLocked());
    }

    void confirmPoint() {
        if (!selection) return;
        rover.selectPoint(selection->point, selection->append, camera);
        selection.reset();
    }

    std::optional<UsbRadio> sampleRadio() {
        const auto radio = pollUsbRadio(radioSettings);
        // A gap between button events is not a disconnect or a release.
        if (!radio) rover.updateStopSwitch(std::nullopt);
        else if (radio->stopSwitch.has_value()) rover.updateStopSwitch(radio->stopSwitch);
        rover.setRadioZoom(radio ? radio->zoomAxis : std::nullopt);
        if (rover.emergencyLocked()) {
            selection.reset();
            forwardEnabled = false;
        }
        return radio;
    }

    RadioSticks readSticks(const std::optional<UsbRadio>& radio, bool focused) {
        auto sticks = radio ? radio->sticks : RadioSticks{};
        sticks.focused = focused && !lostFocus;
        lostFocus = false;
        if (!sticks.focused) {
            sticks.forward = sticks.turn = sticks.lookUp = sticks.lookRight = 0.0f;
        }
        if (rover.driveLocked()) {
            forwardEnabled = false;
            if (!rover.manualArmActive()) sticks.forward = 0.0f;
        } else if (radio && mode == DriveMode::manual && sticks.focused && !forwardEnabled) {
            forwardEnabled = sticks.forward == 0.0f && sticks.turn == 0.0f;
            sticks.forward = sticks.turn = 0.0f;
        }
        return sticks;
    }

    void selectCamera(RoverCamera next) {
        if (camera == next) return;
        camera = next;
        lastMouse.reset();
    }

    void updateRadioCamera(const std::optional<UsbRadio>& radio) {
        if (rover.manualArmActive()) {
            // Remember CH6 for the return to drive, without changing the displayed camera.
            if (radio && radio->cameraPosition) radioCamera = RadioCameraPosition{radio->joystick, *radio->cameraPosition};
            return;
        }
        if (!radio) {
            radioCamera.reset();
            return;
        }
        if (!radio->cameraPosition) return;
        const RadioCameraPosition next{radio->joystick, *radio->cameraPosition};
        if (!radioCamera || radioCamera->joystick != next.joystick || radioCamera->position != next.position) {
            selectCamera(next.position);
        }
        radioCamera = next;
    }

    void captureMouse(GLFWwindow* window, bool capture) {
        if (capturing == capture) return;
        capturing = capture;
        lastMouse.reset();
        if (!capture && glfwRawMouseMotionSupported()) glfwSetInputMode(window, GLFW_RAW_MOUSE_MOTION, GLFW_FALSE);
        glfwSetInputMode(window, GLFW_CURSOR, capture ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
        if (capture && glfwRawMouseMotionSupported()) glfwSetInputMode(window, GLFW_RAW_MOUSE_MOTION, GLFW_TRUE);
    }

    glm::vec2 mouseDelta(GLFWwindow* window) {
        if (!capturing) return glm::vec2(0.0f);
        glm::dvec2 cursor;
        glfwGetCursorPos(window, &cursor.x, &cursor.y);
        const auto delta = lastMouse ? glm::vec2(cursor - *lastMouse) : glm::vec2(0.0f);
        lastMouse = cursor;
        return delta;
    }

    void stop() {
        selection.reset();
        forwardEnabled = false;
        missedTerrain = false;
        rover.start({}, camera);
    }

    void select(DriveMode next) {
        if (rover.manualArmActive()) {
            if (next == DriveMode::terminal) consoleOpen = !consoleOpen;
            if (next == DriveMode::manual) consoleOpen = false;
            return;
        }
        if (mode == next) {
            if (mode == DriveMode::terminal) consoleOpen = !consoleOpen;
            return;
        }
        selection.reset();
        // Preserve the shared autopilot when switching between Point and Terminal.
        if (mode == DriveMode::manual || next == DriveMode::manual) stop();
        mode = next;
        missedTerrain = false;
        consoleOpen = next == DriveMode::terminal;
    }
};

std::optional<glm::vec2> toFramebuffer(GLFWwindow* window, glm::vec2 extent, glm::dvec2 point) {
    int windowWidth = 0;
    int windowHeight = 0;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    if (windowWidth <= 0 || windowHeight <= 0) return std::nullopt;
    return glm::vec2(point * glm::dvec2(extent) / glm::dvec2(windowWidth, windowHeight));
}

void handleClick(AppInput& input, glm::vec2 extent, glm::vec2 cursor, bool append);

void connectInput(GLFWwindow* window, AppInput& input) {
    glfwSetWindowUserPointer(window, &input);
    glfwSetWindowFocusCallback(window, [](GLFWwindow* handle, int focused) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (!focused) state.lostFocus = true;
    });
    glfwSetCharCallback(window, [](GLFWwindow* handle, unsigned int codepoint) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (state.consoleOpen && !state.suppressShortcutText) state.console.insert(codepoint);
    });
    glfwSetKeyCallback(window, [](GLFWwindow* handle, int key, int, int action, int) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        // GLFW key tokens use physical US key positions, independently of text layout.
        if (key == GLFW_KEY_SLASH || key == GLFW_KEY_KP_DIVIDE) {
            if (action == GLFW_RELEASE) state.suppressShortcutText = false;
            if (action == GLFW_PRESS && !state.consoleOpen) {
                if (state.mode != DriveMode::terminal) state.select(DriveMode::terminal);
                state.consoleOpen = true;
                state.suppressShortcutText = true;
                state.captureMouse(handle, false);
            }
            return;
        }
        if (state.selection && action == GLFW_PRESS) {
            if (key == GLFW_KEY_ESCAPE) state.selection.reset();
            else if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) state.confirmPoint();
            return;
        }
        if (!state.consoleOpen || (action != GLFW_PRESS && action != GLFW_REPEAT)) return;
        state.suppressShortcutText = false;
        switch (key) {
        case GLFW_KEY_BACKSPACE: state.console.erasePrevious(); break;
        case GLFW_KEY_DELETE: state.console.eraseNext(); break;
        case GLFW_KEY_LEFT: state.console.moveCaret(-1); break;
        case GLFW_KEY_RIGHT: state.console.moveCaret(1); break;
        case GLFW_KEY_HOME: state.console.moveToEdge(false); break;
        case GLFW_KEY_END: state.console.moveToEdge(true); break;
        case GLFW_KEY_PAGE_UP: state.console.scroll(consoleRows - 1); break;
        case GLFW_KEY_PAGE_DOWN: state.console.scroll(-static_cast<int>(consoleRows - 1)); break;
        case GLFW_KEY_UP: state.console.browseHistory(-1); break;
        case GLFW_KEY_DOWN: state.console.browseHistory(1); break;
        case GLFW_KEY_TAB: if (action == GLFW_PRESS) state.console.complete(); break;
        case GLFW_KEY_ESCAPE: state.consoleOpen = false; break;
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER:
            if (action == GLFW_PRESS) {
                // A reset may arrive inside glfwWaitEvents, between simulation frames.
                state.sampleRadio();
                state.selectCamera(state.console.submit(state.rover, state.camera));
            }
            break;
        default: break;
        }
    });
    glfwSetScrollCallback(window, [](GLFWwindow* handle, double, double delta) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (delta == 0.0) return;
        if (state.consoleOpen) state.console.scroll(delta > 0 ? 3 : -3);
        else if (state.mode == DriveMode::point && !state.selection) state.rover.zoomByScroll(state.camera, delta);
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* handle, int button, int action, int mods) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (state.canLookWithMouse() && button == GLFW_MOUSE_BUTTON_MIDDLE) {
            state.captureMouse(handle, action == GLFW_PRESS && glfwGetWindowAttrib(handle, GLFW_FOCUSED));
            return;
        }
        if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS && !state.capturing) {
            glm::dvec2 cursor;
            glfwGetCursorPos(handle, &cursor.x, &cursor.y);
            int width, height;
            glfwGetFramebufferSize(handle, &width, &height);
            if (width <= 0 || height <= 0) return;
            const glm::vec2 extent(width, height);
            if (const auto point = toFramebuffer(handle, extent, cursor)) {
                handleClick(state, extent, *point, (mods & GLFW_MOD_SHIFT) != 0);
            }
        }
    });
}

std::optional<glm::vec2> cursorPosition(GLFWwindow* window, glm::vec2 extent) {
    glm::dvec2 point;
    glfwGetCursorPos(window, &point.x, &point.y);
    return toFramebuffer(window, extent, point);
}

void handleClick(AppInput& input, glm::vec2 extent, glm::vec2 cursor, bool append) {
    auto& rover = input.rover;
    const bool canSelectPoint = input.mode == DriveMode::point && !rover.driveLocked();
    auto target = canSelectPoint && !input.selection ? hud::mapPoint(extent, cursor) : std::nullopt;
    if (!target) {
        switch (hud::hitTest(extent, cursor, input.mode, input.consoleOpen, input.selection)) {
        case hud::ControlHit::cancel: input.selection.reset(); return;
        case hud::ControlHit::confirm: input.confirmPoint(); return;
        case hud::ControlHit::manual: input.select(DriveMode::manual); return;
        case hud::ControlHit::terminal: input.select(DriveMode::terminal); return;
        case hud::ControlHit::point: input.select(DriveMode::point); return;
        case hud::ControlHit::stop: input.stop(); return;
        case hud::ControlHit::blocked: return;
        case hud::ControlHit::none: break;
        }
        if (!canSelectPoint) return;
        const float aspect = extent.x / extent.y;
        const auto matrix = rover.projection(aspect, input.camera) * rover.view(input.camera, aspect);
        target = pickTerrain(input.terrain, matrix, extent, cursor);
    }
    input.missedTerrain = !target;
    if (target) input.selection = hud::PointSelection{*target, append, cursor / extent};
}

struct Glfw {
    Glfw() {
        glfwSetErrorCallback([](int, const char* message) { std::fprintf(stderr, "GLFW: %s\n", message); });
        if (!glfwInit()) {
            throw std::runtime_error("Could not initialize GLFW");
        }
    }
    ~Glfw() { glfwTerminate(); }
};

void simulate(const LaunchSettings& launchSettings, bool& presented) {
    const auto window = Launcher::openSimulation(launchSettings);
    Renderer renderer(window.get(), launchSettings);
    const auto settings = loadSettings(executableDirectory() / "mars.ini");
    auto model = loadRoverModel();
    const Terrain terrain;
    Rover rover(terrain, settings.rover, model.chassis, model.wheels, model.cameras, model.suspension, std::move(model.arm));
    renderer.loadScene(terrain, std::move(model));
    AppInput input(settings, rover, terrain);
    connectInput(window.get(), input);

    bool radioConnected = false;
    bool routeFailed = false;
    ArmObstacle armObstacle = ArmObstacle::none;
    hud::TelemetryAverage telemetryAverage(rover.telemetry(input.camera));
    const double frameInterval = launchSettings.fps ? 1.0 / launchSettings.fps : 0.0;
    double previous = glfwGetTime();
    while (!glfwWindowShouldClose(window.get())) {
        glfwPollEvents();
        const auto radio = input.sampleRadio();
        if (glfwWindowShouldClose(window.get())) {
            break;
        }

        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(window.get(), &width, &height);
        if (width == 0 || height == 0 || glfwGetWindowAttrib(window.get(), GLFW_ICONIFIED)) {
            input.captureMouse(window.get(), false);
            glfwWaitEvents();
            previous = glfwGetTime();
            continue;
        }

        const double now = glfwGetTime();
        const double elapsed = now - previous;
        if (elapsed < frameInterval) {
            glfwWaitEventsTimeout(frameInterval - elapsed);
            continue;
        }
        const auto seconds = static_cast<float>(std::min(elapsed, settings.maxFrameSeconds));
        previous = now;
        const glm::vec2 extent(width, height);
        const float aspect = extent.x / extent.y;
        const bool focused = glfwGetWindowAttrib(window.get(), GLFW_FOCUSED);
        input.updateRadioCamera(radio);
        if (radioConnected != radio.has_value()) {
            radioConnected = radio.has_value();
            input.forwardEnabled = false;
            std::fputs(radioConnected ? "USB radio connected. Center the left stick to enable forward/backward motion.\n"
                                     : "USB radio disconnected\n", stderr);
        }
        const auto sticks = input.readSticks(radio, focused);
        const bool wasInArmMode = rover.manualArmActive();
        const bool capture = focused && input.canLookWithMouse() &&
                             glfwGetMouseButton(window.get(), GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
        input.captureMouse(window.get(), capture);
        if (capture) rover.look(input.camera, input.mouseDelta(window.get()));
        // WATSON overrides this choice until the very frame the arm finishes stowing.
        const auto camera = rover.usingWatson() && input.radioCamera ? input.radioCamera->position : input.camera;
        const auto frame = rover.update(input.mode, sticks, seconds, camera, aspect);
        if (wasInArmMode && !rover.manualArmActive()) {
            if (input.radioCamera) input.selectCamera(input.radioCamera->position);
            if (input.consoleOpen) input.select(DriveMode::terminal);
        }
        if (frame.telemetry.routeFailed && !routeFailed) input.console.reportRouteFailure(frame.telemetry.routeIndex + 1);
        routeFailed = frame.telemetry.routeFailed;
        if (frame.telemetry.armObstacle != armObstacle) {
            armObstacle = frame.telemetry.armObstacle;
            input.console.reportArmObstacle(armObstacle);
        }
        const auto cursor = focused && !capture ? cursorPosition(window.get(), extent) : std::nullopt;
        const hud::Controls controls{
            .mode = input.mode,
            .console = input.consoleOpen ? std::optional(input.console.view()) : std::nullopt,
            .missedTerrain = input.missedTerrain,
            .route = rover.route(),
            .hoveredMapPoint = cursor && !input.selection ? hud::mapPoint(extent, *cursor) : std::nullopt,
            .selection = input.selection,
            .hoveredButton = cursor && input.selection
                ? hud::hitTest(extent, *cursor, input.mode, false, input.selection) : hud::ControlHit::none,
            .readings = telemetryAverage.update(frame.telemetry, seconds),
        };
        if (renderer.draw(frame, controls, width, height) && !presented) {
            presented = true;
            try {
                launch::save(launch::configPath(), launchSettings);
            } catch (const std::exception& error) {
                std::fprintf(stderr, "Could not save launch settings - %s\n", error.what());
            }
        }
    }
}

void run() {
    const Glfw glfw;
    std::optional<LaunchSettings> settings;
    std::string message;
    while ((settings = Launcher::show(settings, message))) {
        bool presented = false;
        try {
            simulate(*settings, presented);
            return;
        } catch (const std::exception& error) {
            if (presented) throw;
            message = std::string("Launch failed - ") + error.what();
            std::fprintf(stderr, "%s\n", message.c_str());
        }
    }
}
}

int main(int argc, char** argv) {
    constexpr char usage[] = "Usage: mars [--help]\nOpens Launch settings. Reads mars.ini beside the executable.\n";
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::fputs(usage, stdout);
        return 0;
    }
    if (argc != 1) {
        std::fputs(usage, stderr);
        return 1;
    }
    try {
        run();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Mars: %s\n", error.what());
        return 1;
    }
}

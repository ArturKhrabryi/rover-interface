#include "hud.hpp"
#include "renderer.hpp"
#include "rover.hpp"
#include "rover_model.hpp"
#include "settings.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <variant>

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
            std::optional<RoverCamera> position;
            if (axisCount > radio.cameraAxis && std::isfinite(axes[radio.cameraAxis])) {
                const float value = axes[radio.cameraAxis];
                if (value < -radio.cameraSwitchThreshold) position = RoverCamera::mast;
                else if (value > radio.cameraSwitchThreshold) position = RoverCamera::rear;
                else position = RoverCamera::front;
            }
            return UsbRadio{
                .joystick = joystick,
                .sticks = {
                    .forward = applyStickDeadZone(axes[radio.forwardAxis], radio.forwardDeadZone),
                    .turn = applyStickDeadZone(axes[radio.steeringAxis], radio.steeringDeadZone),
                    .lookUp = -applyStickDeadZone(axes[radio.lookUpAxis], radio.lookDeadZone),
                    .lookRight = applyStickDeadZone(axes[radio.lookRightAxis], radio.lookDeadZone),
                },
                .cameraPosition = position,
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
    explicit AppInput(const ConsoleSettings& settings) : console(settings) {}

    DriveMode mode = DriveMode::manual;
    RoverCamera camera = RoverCamera::mast;
    bool consoleOpen = false;
    bool missedTerrain = false;
    bool capturing = false;
    bool forwardEnabled = false;
    CommandConsole console;
    std::optional<RoverOrder> order;
    std::optional<glm::dvec2> click;
    std::optional<glm::dvec2> lastMouse;
    std::optional<RadioCameraPosition> radioCamera;

    bool canLookWithMouse() const { return mode == DriveMode::point; }

    void selectCamera(RoverCamera next) {
        if (camera == next) return;
        camera = next;
        lastMouse.reset();
    }

    void updateRadioCamera(const std::optional<UsbRadio>& radio) {
        if (!radio || !radio->cameraPosition) {
            radioCamera.reset();
            return;
        }
        const RadioCameraPosition next{radio->joystick, *radio->cameraPosition};
        if (radioCamera && radioCamera->joystick == next.joystick && radioCamera->position != next.position) {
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

    void stop(Rover& rover) {
        order.reset();
        forwardEnabled = false;
        missedTerrain = false;
        rover.start({}, camera);
    }

    void select(DriveMode next, Rover& rover) {
        if (mode == next) {
            if (mode == DriveMode::terminal) consoleOpen = !consoleOpen;
            return;
        }
        mode = next;
        consoleOpen = next == DriveMode::terminal;
        stop(rover);
    }
};

void connectInput(GLFWwindow* window, AppInput& input) {
    glfwSetWindowUserPointer(window, &input);
    glfwSetCharCallback(window, [](GLFWwindow* handle, unsigned int codepoint) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (state.consoleOpen) state.console.insert(codepoint);
    });
    glfwSetKeyCallback(window, [](GLFWwindow* handle, int key, int, int action, int) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (!state.consoleOpen || (action != GLFW_PRESS && action != GLFW_REPEAT)) return;
        switch (key) {
        case GLFW_KEY_BACKSPACE: state.console.erasePrevious(); break;
        case GLFW_KEY_DELETE: state.console.eraseNext(); break;
        case GLFW_KEY_LEFT: state.console.moveCaret(-1); break;
        case GLFW_KEY_RIGHT: state.console.moveCaret(1); break;
        case GLFW_KEY_HOME: state.console.moveToEdge(false); break;
        case GLFW_KEY_END: state.console.moveToEdge(true); break;
        case GLFW_KEY_UP: state.console.browseHistory(-1); break;
        case GLFW_KEY_DOWN: state.console.browseHistory(1); break;
        case GLFW_KEY_TAB: if (action == GLFW_PRESS) state.console.complete(); break;
        case GLFW_KEY_ESCAPE: state.consoleOpen = false; break;
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER:
            if (action == GLFW_PRESS) {
                if (const auto command = state.console.submit(state.camera)) {
                    if (const auto* camera = std::get_if<RoverCamera>(&*command)) {
                        state.selectCamera(*camera);
                    } else {
                        state.order = std::get<RoverOrder>(*command);
                    }
                }
            }
            break;
        default: break;
        }
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* handle, int button, int action, int) {
        auto& state = *static_cast<AppInput*>(glfwGetWindowUserPointer(handle));
        if (state.canLookWithMouse() && button == GLFW_MOUSE_BUTTON_MIDDLE) {
            state.captureMouse(handle, action == GLFW_PRESS && glfwGetWindowAttrib(handle, GLFW_FOCUSED));
            return;
        }
        if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS && !state.capturing) {
            glm::dvec2 cursor;
            glfwGetCursorPos(handle, &cursor.x, &cursor.y);
            state.click = cursor;
        }
    });
}

std::optional<glm::vec2> toFramebuffer(GLFWwindow* window, glm::vec2 extent, glm::dvec2 point) {
    int windowWidth = 0;
    int windowHeight = 0;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    if (windowWidth <= 0 || windowHeight <= 0) return std::nullopt;
    return glm::vec2(point * glm::dvec2(extent) / glm::dvec2(windowWidth, windowHeight));
}

std::optional<glm::vec2> hoveredMapPoint(GLFWwindow* window, glm::vec2 extent) {
    glm::dvec2 point;
    glfwGetCursorPos(window, &point.x, &point.y);
    const auto cursor = toFramebuffer(window, extent, point);
    return cursor ? hud::mapPoint(extent, *cursor) : std::nullopt;
}

void handleClick(AppInput& input, Rover& rover, const Terrain& terrain, GLFWwindow* window, glm::vec2 extent) {
    const auto click = std::exchange(input.click, std::nullopt);
    if (!click) return;
    const auto cursor = toFramebuffer(window, extent, *click);
    if (!cursor) return;
    if (input.mode == DriveMode::point) {
        if (const auto target = hud::mapPoint(extent, *cursor)) {
            input.missedTerrain = false;
            rover.start({.kind = OrderKind::point, .point = *target}, input.camera);
            return;
        }
    }
    switch (hud::hitTest(extent, *cursor, input.mode, input.consoleOpen)) {
    case hud::ControlHit::manual: input.select(DriveMode::manual, rover); break;
    case hud::ControlHit::terminal: input.select(DriveMode::terminal, rover); break;
    case hud::ControlHit::point: input.select(DriveMode::point, rover); break;
    case hud::ControlHit::stop: input.stop(rover); break;
    case hud::ControlHit::blocked: break;
    case hud::ControlHit::none:
        if (input.mode == DriveMode::point) {
            const float aspect = extent.x / extent.y;
            const auto viewProjection = rover.projection(aspect) * rover.view(input.camera, aspect);
            const auto target = pickTerrain(terrain, viewProjection, extent, *cursor);
            input.missedTerrain = !target;
            if (target) rover.start({.kind = OrderKind::point, .point = *target}, input.camera);
        }
        break;
    }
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

void run() {
    const auto settings = loadSettings(executableDirectory() / "mars.ini");
    auto model = loadRoverModel();
    const Glfw glfw;
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* mode = monitor ? glfwGetVideoMode(monitor) : nullptr;
    if (!mode) {
        throw std::runtime_error("Could not get the primary monitor's video mode");
    }
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_RED_BITS, mode->redBits);
    glfwWindowHint(GLFW_GREEN_BITS, mode->greenBits);
    glfwWindowHint(GLFW_BLUE_BITS, mode->blueBits);
    glfwWindowHint(GLFW_REFRESH_RATE, mode->refreshRate);
    const std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window(
        glfwCreateWindow(mode->width, mode->height, "Mars Surface", monitor, nullptr), glfwDestroyWindow);
    if (!window) {
        throw std::runtime_error("Could not create window");
    }

    const Terrain terrain;
    Rover rover(terrain, settings.rover, model.chassis, model.wheels, model.cameras, model.suspension);
    Renderer renderer(window.get(), terrain, std::move(model));
    AppInput input(settings.console);
    connectInput(window.get(), input);

    bool radioConnected = false;
    const double frameInterval = 1.0 / settings.frameRate;
    double previous = glfwGetTime();
    while (!glfwWindowShouldClose(window.get())) {
        glfwPollEvents();
        if (glfwWindowShouldClose(window.get())) {
            break;
        }

        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(window.get(), &width, &height);
        if (width == 0 || height == 0 || glfwGetWindowAttrib(window.get(), GLFW_ICONIFIED)) {
            input.captureMouse(window.get(), false);
            input.click.reset();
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
        handleClick(input, rover, terrain, window.get(), extent);
        if (const auto order = std::exchange(input.order, std::nullopt)) rover.start(*order, input.camera);
        const bool focused = glfwGetWindowAttrib(window.get(), GLFW_FOCUSED);
        const bool manualMode = input.mode == DriveMode::manual;
        const auto radio = pollUsbRadio(settings.radio);
        input.updateRadioCamera(radio);
        if (radioConnected != radio.has_value()) {
            radioConnected = radio.has_value();
            input.forwardEnabled = false;
            std::fputs(radioConnected ? "USB radio connected. Center the left stick to enable forward/backward motion.\n"
                                     : "USB radio disconnected\n", stderr);
        }
        auto sticks = focused && radio ? radio->sticks : RadioSticks{};
        if (radio && manualMode && focused && !input.forwardEnabled) {
            input.forwardEnabled = sticks.forward == 0.0f;
            sticks.forward = 0.0f;
        }
        const bool capture = focused && input.canLookWithMouse() &&
                             glfwGetMouseButton(window.get(), GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
        input.captureMouse(window.get(), capture);
        if (capture) rover.look(input.camera, input.mouseDelta(window.get()));
        const auto frame = rover.update(input.mode, sticks, seconds, input.camera, aspect);
        const hud::Controls controls{
            .mode = input.mode,
            .console = input.consoleOpen ? std::optional(input.console.view()) : std::nullopt,
            .missedTerrain = input.missedTerrain,
            .hoveredMapPoint = focused && !capture ? hoveredMapPoint(window.get(), extent) : std::nullopt,
        };
        renderer.draw(frame, controls, static_cast<std::uint32_t>(width), static_cast<std::uint32_t>(height));
    }
}
}

int main(int argc, char** argv) {
    constexpr char usage[] = "Usage: mars [--help]\nReads mars.ini beside the executable.\n";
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

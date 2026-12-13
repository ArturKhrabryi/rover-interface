#include "canvas.hpp"
#include "console.hpp"
#include "hud.hpp"
#include "launcher_font.hpp"
#include "paths.hpp"
#include "rover.hpp"
#include "rover_model.hpp"
#include "settings.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/matrix.hpp>
#include <glm/trigonometric.hpp>

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Simulation {
    Rover rover;
    CommandConsole console;
    RoverCamera camera = RoverCamera::mast;

    Simulation(const Terrain& terrain, const Settings& settings, const RoverModel& model)
        : rover(terrain, settings.rover, model.chassis, model.wheels, model.cameras, model.suspension, model.arm),
          console(settings.console) {
        run(2);
    }

    std::string send(std::string_view command) {
        for (auto c : command) console.insert(c);
        camera = console.submit(rover, camera);
        const auto log = console.view().log;
        return log.empty() ? "" : log.back();
    }

    RoverTelemetry state() const { return rover.telemetry(camera); }

    RoverTelemetry run(float seconds, DriveMode mode = DriveMode::terminal) {
        for (int step = 0; step < std::lround(30 * seconds); ++step) rover.update(mode, {}, 1.0f / 30, camera);
        return state();
    }
};

void checkMatrix(const glm::mat4& a, const glm::mat4& b, const char* message) {
    for (int i = 0; i < 4; ++i) check(glm::length(a[i] - b[i]) < 0.0001f, message);
}

void testTelemetryAverage() {
    const auto checkReadings = [](hud::Readings actual, hud::Readings expected) {
        check(std::abs(actual.speed - expected.speed) < 0.0001f, "HUD average speed");
        check(std::abs(actual.acceleration - expected.acceleration) < 0.0001f, "HUD average acceleration");
        check(std::abs(actual.relativeAltitude - expected.relativeAltitude) < 0.0001f, "HUD average altitude");
    };
    for (int fps : {30, 60, 144}) {
        RoverTelemetry sample{};
        sample.speed = 2;
        sample.relativeAltitude = -1;
        hud::TelemetryAverage average(sample);
        for (int frame = 1; frame <= fps; ++frame) {
            const float time = static_cast<float>(frame) / fps;
            sample.speed = 2 + 3 * time;
            sample.relativeAltitude = -1 + 2 * time;
            const auto displayed = average.update(sample, 1.0f / fps);
            const int intervals = frame * 10 / fps;
            if (intervals == 0) {
                checkReadings(displayed, {2, 0, -1});
            } else {
                const float midpoint = (intervals - 0.5f) * 0.1f;
                checkReadings(displayed, {2 + 3 * midpoint, 3, -1 + 2 * midpoint});
            }
        }
    }

    RoverTelemetry sample{};
    sample.speed = 4;
    hud::TelemetryAverage average(sample);
    // Hold speed for 25 ms, then brake uniformly for the remaining 75 ms.
    average.update(sample, 0.025f);
    sample.speed = 3;
    average.update(sample, 0.025f);
    sample.speed = 1;
    checkReadings(average.update(sample, 0.05f), {2.875f, -30, 0});
    checkReadings(average.update(sample, 0), {2.875f, -30, 0});
    checkReadings(average.update(sample, 0.1f), {1, 0, 0});
}

void testLauncherFont() {
    const auto path = executableDirectory() / "fonts" / "JetBrainsMono-Regular.ttf";
    using Size = LauncherFont::Size;
    for (const glm::vec2 framebuffer : {glm::vec2{397, 544}, glm::vec2{540, 740},
                                       glm::vec2{675, 925}, glm::vec2{810, 1110}}) {
        std::vector<hud::Vertex> vertices;
        hud::Canvas canvas{vertices, {540, 740}};
        const LauncherFont font(path, framebuffer / canvas.extent);
        check(font.columns(Size::label, 214) >= 18, "anisotropic filter label does not fit");
        check(font.columns(Size::value, 170) >= 11, "resolution does not fit");
        check(font.pixels().size() == font.extent().x * font.extent().y * 4 && font.pixels()[3] == 255,
              "launcher font atlas size or white texel");
        font.draw(canvas, "Hg", Size::title, 48, 55, glm::vec4(1));
        check(vertices.size() == 12 && vertices[8].position.y > vertices[2].position.y, "missing g descender");
        for (auto v : vertices) {
            const auto pixel = (v.position + 1.0f) * 0.5f * framebuffer;
            check(std::abs(pixel.x - std::round(pixel.x)) < 0.001f &&
                  std::abs(pixel.y - std::round(pixel.y)) < 0.001f, "fractional glyph position");
        }
        for (int i : {0, 6}) {
            const auto drawn = (vertices[i + 2].position - vertices[i].position) * 0.5f * framebuffer;
            const auto bitmap = (vertices[i + 2].uv - vertices[i].uv) * glm::vec2(font.extent());
            check(glm::length(drawn - bitmap) < 0.001f, "launcher glyph resampled");
        }
    }
}

void testSpawn(const Terrain& terrain, const Settings& settings, const RoverModel& model) {
    // Exercise the first tick directly, before Simulation's usual two seconds of idle time.
    Rover rover(terrain, settings.rover, model.chassis, model.wheels, model.cameras, model.suspension, model.arm);
    const auto initial = rover.update(DriveMode::manual, {}, 0);
    const auto& start = initial.telemetry;
    check(start.position == Terrain::spawnPosition && std::abs(start.yaw) < 0.000001f &&
          start.relativeAltitude == 0 && start.speed == 0 && start.acceleration == 0, "spawn reference pose");
    auto drive = rover;
    auto pivot = rover;
    const float step = 1.0f / settings.rover.physics.stepHz;
    for (int i = 0; i < 5 * settings.rover.physics.stepHz; ++i) {
        const auto frame = rover.update(DriveMode::manual, {}, step);
        const auto& t = frame.telemetry;
        check(glm::length(t.position - start.position) < 0.001f && t.speed < 0.001f, "spawn drift");
        check(std::abs(t.yaw) < 0.001f && std::abs(t.relativeAltitude) < 0.001f &&
              glm::length(frame.chassis[1] - initial.chassis[1]) < 0.001f, "spawn pose changed under load");
    }
    check(drive.update(DriveMode::manual, {.forward = 1}, 1.0f / 30).telemetry.speed > 0.01f,
          "drive input delayed at spawn");
    pivot.update(DriveMode::manual, {.turn = 1}, 1.0f / 30);
    for (int i = 0; i < 30; ++i) pivot.update(DriveMode::manual, {.forward = 1, .turn = 1}, 1.0f / 30);
    const auto turned = pivot.telemetry(RoverCamera::mast);
    check(turned.yaw > 0.1f && glm::length(turned.position - start.position) < 0.2f,
          "manual pivot unavailable at spawn");
}

void testPhysicsTiming(Simulation sim) {
    auto fast = sim.rover;
    const RadioSticks sticks{.forward = 0.6f, .turn = 0.2f};
    for (int i = 0; i < 30; ++i) sim.rover.update(DriveMode::manual, sticks, 1.0f / 30);
    for (int i = 0; i < 360; ++i) fast.update(DriveMode::manual, sticks, 1.0f / 360);
    checkMatrix(sim.rover.update(DriveMode::manual, {}, 0).chassis,
                fast.update(DriveMode::manual, {}, 0).chassis, "physics depends on frame rate");
}

void testCamera(Simulation sim, const Terrain& terrain) {
    check(sim.send("camera right 270deg").find("limit") != std::string::npos, "pan limit feedback");
    check(sim.run(1).mastAngles.x > 0.3f, "relative turn changed direction");
    check(std::abs(glm::degrees(sim.run(5).mastAngles.x) - 181) < 0.01f, "positive mast stop");
    sim.send("camera heading 0deg");
    check(std::abs(sim.run(4).cameraYaw) < 0.02f, "absolute mast heading without route");
    const auto initial = sim.state();
    sim.send("turn up 10deg");
    check(sim.run(1).mastAngles.y > initial.mastAngles.y + 0.15f, "legacy tilt");
    sim.send("camera down 30deg");
    sim.run(0.2f);
    sim.send("camera stop");
    const auto held = sim.state();
    check(std::abs(sim.run(1).mastAngles.y - held.mastAngles.y) < 0.001f, "camera stop");
    sim.send("camera reset");
    sim.run(2);
    const auto matrix = sim.rover.projection(16.0f / 9, sim.camera);
    sim.send("camera zoom 2");
    check(sim.state().zoom == 1, "terminal zoom jumped before update");
    sim.run(0.2f);
    const auto zoomed = sim.rover.projection(16.0f / 9, sim.camera);
    check(zoomed[0][0] == 2 * matrix[0][0], "zoom projection");
    const auto view = sim.rover.view();
    const auto a = pickTerrain(terrain, zoomed * view, {1280,720}, {768,504});
    const auto b = pickTerrain(terrain, matrix * view, {1280,720}, {704,432});
    check(a && b && glm::length(*a - *b) < 0.01f, "zoomed picking");
    for (auto command : {"camera front", "camera rear"}) {
        sim.send(command);
        check(sim.state().zoom == 1, "per camera zoom");
        check(sim.send("camera target").find("fixed") != std::string::npos, "mast only targeting");
        check(sim.send("camera left 15deg").find("fixed") != std::string::npos, "locked Hazcam pan");
        check(sim.send("camera up 30deg").find("fixed") != std::string::npos, "locked Hazcam tilt");
        const auto start = sim.rover.update(DriveMode::terminal, {}, 0, sim.camera);
        const auto localView = start.view * start.chassis;
        const bool front = sim.camera == RoverCamera::front;
        const auto pitch = glm::degrees(std::asin(-localView[1][2]));
        const auto yaw = glm::degrees(std::atan2(-localView[0][2], localView[2][2]));
        check(std::abs(pitch + (front ? 28 : 45)) < 0.01f, "fixed Hazcam pitch");
        check(std::abs(std::abs(yaw) - (front ? 10 : 180)) < 0.01f, "fixed Hazcam yaw");
        sim.rover.look(sim.camera, {500, -500});
        const auto frame = sim.rover.update(DriveMode::point, {.lookUp = 1, .lookRight = 1}, 1, sim.camera);
        checkMatrix(frame.view * frame.chassis, localView, "Hazcam rotated with input");
    }
    sim.send("camera debug");
    const auto start = sim.state().cameraYaw - sim.state().yaw;
    sim.send("camera left 270deg");
    const auto rotated = sim.run(6);
    const auto delta = std::remainder(glm::degrees(rotated.cameraYaw - rotated.yaw - start), 360.0f);
    check(std::abs(delta - 90) < 0.1f, "debug orbit still crosses 180");
    sim.send("camera mast");
    check(sim.state().zoom == 2, "restore mast zoom");
    sim.send("camera reset");
    check(sim.state().zoom == 2 && sim.run(0.2f).zoom == 1, "reset zoom");
    sim.send("goto 18.44500 77.45120");
    const auto goal = sim.state().destination;
    sim.send("camera target");
    sim.send("camera track on");
    check(sim.run(2).tracking && sim.state().destination == goal, "tracking interrupted drive");
    sim.send("camera right 20deg");
    check(!sim.state().tracking && sim.state().destination == goal, "manual camera interrupted drive");
}

void testPointZoom(Simulation sim, const Terrain& terrain) {
    auto& rover = sim.rover;
    const auto scroll = [&](double delta) { rover.zoomByScroll(sim.camera, delta); };
    const auto settle = [&] { return sim.run(0.8f, DriveMode::point).zoom; };
    const auto view = rover.view();
    const auto projection = rover.projection(16.0f / 9);
    scroll(0.5);
    check(std::abs(settle() - std::sqrt(1.2f)) < 0.00001f, "fractional zoom");
    scroll(0.5);
    check(std::abs(settle() - 1.2f) < 0.00001f, "two half-scrolls");
    const auto zoomed = rover.projection(16.0f / 9);
    const auto a = pickTerrain(terrain, zoomed * view, {1280,720}, {736,528});
    const auto b = pickTerrain(terrain, projection * view, {1280,720}, {720,500});
    check(a && b && glm::length(*a - *b) < 0.01f, "wheel zoom changed point picking");
    scroll(-1);
    check(std::abs(settle() - 1) < 0.00001f, "reverse scroll");
    sim.send("camera zoom 9");
    check(settle() == 9, "zoom beyond previous maximum");
    sim.send("camera zoom 0.5x");
    check(settle() == 0.5f, "terminal zoom lower bound");
    const auto wide = pickTerrain(terrain, rover.projection(16.0f / 9) * view, {1280,720}, {644,370});
    sim.send("camera zoom 16");
    check(settle() == 16, "terminal zoom upper bound");
    const auto narrow = pickTerrain(terrain, rover.projection(16.0f / 9) * view, {1280,720}, {768,680});
    check(wide && narrow && glm::length(*wide - *narrow) < 0.01f, "point picking at zoom limits");
    for (auto invalid : {"camera zoom 0.49", "camera zoom 16.01x"}) {
        check(sim.send(invalid).find("0.5 to 16") != std::string::npos && sim.state().zoom == 16,
              "out-of-range zoom changed camera");
    }
    sim.send("camera zoom 2");
    scroll(2);
    check(std::abs(settle() - 2.88f) < 0.00001f, "wheel ignored terminal zoom");
    sim.send("camera zoom 2.88x");
    scroll(-2);
    check(std::abs(settle() - 2) < 0.00001f, "wheel zoom out");
    for (auto command : {"camera front", "camera rear", "camera debug", "camera watson"}) {
        sim.send(command);
        check(sim.state().zoom == 1, "wheel zoom leaked to another camera");
        scroll(100);
        check(settle() == 16, "wheel upper bound");
        scroll(-100);
        check(settle() == 0.5f, "wheel lower bound");
        scroll(1);
    }
    sim.send("camera mast");
    check(std::abs(sim.state().zoom - 2) < 0.00001f, "mast zoom lost on camera switch");
    sim.send("camera track on");
    rover.selectPoint({6, -12}, false, sim.camera);
    scroll(1);
    check(sim.state().tracking && sim.state().destination == glm::vec2{6, -12}, "zoom interrupted tracking or route");
}

void testRadioSwitches(Simulation sim, const RadioSettings& radio) {
    std::array<float, 5> axes{};
    std::array<unsigned char, 11> buttons{};
    const auto camera = [&] { return radio.cameraSwitch(axes, buttons); };
    const auto sample = [&] {
        const auto stop = radio.stopSwitch(axes, buttons);
        if (stop.has_value()) sim.rover.updateStopSwitch(stop);
        return stop;
    };
    buttons[0] = buttons[2] = buttons[5] = buttons[8] = 1;
    check(camera() == -1 && sample() == false, "Pocket initial positions");
    check(radio.zoomAxis == 4, "Pocket CH10 must use Rudder");
    axes[4] = -4816.0f / 32767;
    sim.rover.setRadioZoom(axes[radio.zoomAxis]);
    check(std::abs(sim.run(1).zoom - std::exp2(axes[4])) < 0.00001f, "Pocket SF zoom");

    buttons[2] = 0;
    check(!camera(), "CH6 position gap");
    buttons[3] = 1;
    check(camera() == 0, "CH6 front");
    buttons[4] = 1;
    check(!camera(), "CH6 overlapping positions");
    buttons[3] = 0;
    check(camera() == 1, "CH6 rear");

    buttons[8] = 0;
    buttons[9] = 1;
    check(sample() == true && sim.rover.emergencyLocked(), "CH8 press");
    buttons[9] = 0;
    check(!sample().has_value() && sim.send("reset").starts_with("Reset denied"), "CH8 gap allowed reset");
    buttons[8] = buttons[9] = 1;
    check(sample() == true && sim.rover.emergencyLocked(), "CH8 overlap released stop");
    buttons[9] = 0;
    check(sample() == false && !sim.state().stopSwitchActive, "CH8 release");
    check(sim.run(2).emergency == EmergencyState::off, "CH8 release did not clear after braking");
    sim.send("estop");
    check(sample() == false && sim.rover.emergencyLocked(), "held OFF reset terminal stop");
    check(!radio.stopSwitch(axes, std::span(buttons).first(9)).has_value(), "truncated buttons released stop");
    check(!radio.cameraSwitch(axes, {}), "missing camera buttons");

    RadioSettings classic{};
    classic.cameraAxis = 5;
    std::array<float, 8> oldAxes{};
    oldAxes[5] = -1;
    oldAxes[7] = 1;
    check(classic.cameraSwitch(oldAxes, buttons) == -1 && classic.stopSwitch(oldAxes, buttons) == true,
          "classic axis mappings");
    check(!classic.cameraSwitch(axes, {}) && !classic.stopSwitch(axes, {}).has_value(), "missing classic axes");
}

void testRadioZoom(Simulation sim) {
    auto& rover = sim.rover;
    sim.send("camera zoom 2");
    sim.run(1);
    rover.setRadioZoom(0.5f);
    const auto mid = sim.run(0.1f, DriveMode::manual).zoom;
    check(mid > 2 && mid < 4, "radio zoom must animate");
    sim.run(1, DriveMode::manual);
    for (auto command : {"camera front", "camera rear", "camera debug", "camera watson", "camera mast"}) {
        sim.send(command);
        check(sim.state().zoom == 4, "camera switch lost absolute zoom");
    }

    rover.setRadioZoom(0.503f);
    rover.zoomByScroll(sim.camera, 3);
    check(sim.send("camera zoom 8").find("radio") != std::string::npos, "radio zoom priority");
    sim.send("camera reset");
    check(sim.run(1, DriveMode::point).zoom == 4, "noise or other controls overrode radio");
    rover.setRadioZoom(0.51f);
    check(sim.run(1).zoom > 4, "slow dial movement ignored");
    rover.setRadioZoom(-0.5f);
    check(std::abs(sim.run(1).zoom - std::sqrt(0.5f)) < 0.00001f, "negative zoom curve");
    rover.setRadioZoom(-1);
    check(sim.run(1).zoom == cameraMinZoom, "radio zoom minimum");
    rover.setRadioZoom(0.002f);
    check(sim.run(1).zoom == 1, "radio zoom center");
    rover.updateStopSwitch(true);
    rover.setRadioZoom(1);
    check(sim.run(1).zoom == cameraMaxZoom && rover.emergencyLocked(), "CH10 interfered with CH8");
    rover.updateStopSwitch(false);

    rover.setRadioZoom(std::nullopt);
    sim.send("camera zoom 2");
    check(sim.run(1).zoom == 2, "terminal zoom after disconnect");
    rover.zoomByScroll(sim.camera, 1);
    check(std::abs(sim.run(1, DriveMode::point).zoom - 2.4f) < 0.00001f, "wheel zoom after disconnect");
    rover.setRadioZoom(1);
    check(sim.run(1).zoom == cameraMaxZoom, "reconnected dial ignored");
}

void testZoomAnimation(Simulation sim, const Terrain& terrain) {
    auto& rover = sim.rover;
    const auto scroll = [&](double delta) { rover.zoomByScroll(sim.camera, delta); };
    const auto projection = rover.projection(16.0f / 9);
    scroll(0.5);
    scroll(0.5);
    check(sim.state().zoom == 1, "scroll changed the displayed frame");
    auto fast = rover;
    float previous = 1;
    for (int i = 1; i <= 6; ++i) {
        const auto frame = rover.update(DriveMode::point, {}, 1.0f / 30);
        for (int j = 0; j < 4; ++j) fast.update(DriveMode::point, {}, 1.0f / 120);
        const float zoom = frame.telemetry.zoom;
        check(zoom > previous && (i < 6 ? zoom < 1.2f : zoom == 1.2f), "wheel zoom timing or overshoot");
        check(std::abs(fast.telemetry(sim.camera).zoom - zoom) < 0.00001f, "zoom depends on frame rate");
        if (i == 3) {
            check(std::abs(zoom - std::sqrt(1.2f)) < 0.00001f, "zoom midpoint");
            checkMatrix(frame.projection, rover.projection(16.0f / 9), "zoom render vs picking");
            const auto a = pickTerrain(terrain, frame.projection * frame.view, {1280,720},
                                       glm::vec2{640,360} + zoom * glm::vec2{80,140});
            const auto b = pickTerrain(terrain, projection * frame.view, {1280,720}, {720,500});
            check(a && b && glm::length(*a - *b) < 0.01f, "point picking during zoom");
        }
        previous = zoom;
    }

    scroll(1);
    const float mid = sim.run(0.1f, DriveMode::point).zoom;
    scroll(-1);
    check(sim.state().zoom == mid && sim.run(1.0f / 30, DriveMode::point).zoom < mid, "wheel reversal");
    check(std::abs(sim.run(0.2f).zoom - 1.2f) < 0.00001f, "wheel reversal target");
    sim.send("camera zoom 16");
    const float moving = sim.run(0.1f).zoom;
    check(moving > 1.2f && moving < 16, "terminal zoom not animated");
    sim.send("camera stop");
    check(sim.run(1).zoom == moving, "camera stop did not hold zoom");
    sim.send("camera reset");
    sim.send("camera front");
    sim.send("camera zoom 4");
    const float front = sim.run(0.1f).zoom;
    sim.send("camera stop");
    check(front > 1 && front < 4 && sim.run(1).zoom == front, "fixed camera zoom stop");
    sim.send("camera mast");
    check(sim.state().zoom == 1, "hidden camera reset stalled");
}

void testMastLimits(Simulation sim) {
    const auto initialAngles = sim.state().mastAngles;
    sim.send("camera up 180deg");
    auto previous = sim.rover.view();
    for (int step = 0; step < 100; ++step) {
        const auto frame = sim.rover.update(DriveMode::terminal, {}, 1.0f / 30);
        for (int i = 0; i < 3; ++i) {
            check(glm::length(frame.view[i] - previous[i]) < 0.1f, "mast flipped near zenith");
        }
        previous = frame.view;
    }
    check(std::abs(glm::degrees(sim.state().mastAngles.y) - 91) < 0.01f, "positive mast pitch stop");
    const auto low = sim.rover.update(DriveMode::point, {.lookUp = -1, .lookRight = -1}, 3);
    check(std::abs(glm::degrees(low.telemetry.mastAngles.y) + 87) < 0.01f, "negative pitch stop");
    check(std::abs(glm::degrees(low.telemetry.mastAngles.x) + 181) < 0.01f, "negative pan stop");
    sim.rover.look(sim.camera, {-900, 900});
    check(sim.run(1, DriveMode::point).mastAngles == low.telemetry.mastAngles, "mouse crossed mast stops");
    sim.send("camera reset");
    check(glm::length(sim.run(5).mastAngles - initialAngles) < 0.001f, "reset after stop");
    sim.send("camera right 181deg");
    sim.run(5);
    sim.send("camera heading 210deg");
    const auto moving = sim.run(1);
    check(moving.mastAngles.x > 1.5f && moving.mastAngles.x < 3.0f, "heading jumped through hard stop");
    check(std::abs(glm::degrees(sim.run(6).cameraYaw) + 150) < 1.0f, "heading beyond hard stop");
}

void testMastMotion(Simulation sim, const RoverModel& model, const Terrain& terrain) {
    check(model.cameras.mast.has_value(), "missing mast pivots");
    const auto& rig = *model.cameras.mast;
    const glm::vec4 yawPivot(rig.yawPivot, 1), pitchPivot(rig.pitchPivot, 1), eye(model.chassis.cameraMount, 1);
    auto& rover = sim.rover;
    const auto checkPose = [&] {
        const auto frame = rover.update(DriveMode::terminal, {}, 0, RoverCamera::mast);
        const auto& [yaw, head] = frame.mastTransforms;
        check(glm::length(yaw * yawPivot - frame.chassis * yawPivot) < 0.0001f, "mast yaw pivot drift");
        check(glm::length(head * pitchPivot - yaw * pitchPivot) < 0.0001f, "mast pitch pivot drift");
        const auto relative = frame.view * head;
        check(glm::length(relative * eye - glm::vec4(0,0,0,1)) < 0.0001f, "eye detached from NavCam");
        for (int i = 0; i < 3; ++i) {
            check(glm::length(relative[i] - glm::mat4(1)[i]) < 0.0001f, "NavCam orientation");
        }
        checkMatrix(frame.view, rover.view(), "mast render vs picking");
        return glm::inverse(frame.chassis) * head * eye;
    };
    const auto start = checkPose();
    sim.send("camera right 180deg");
    sim.send("camera debug");
    check(std::abs(glm::degrees(sim.run(5).mastAngles.x) - 180) < 0.01f, "mast froze in debug");
    const auto rear = checkPose();
    check(glm::length(rear - start) > 0.5f, "mast eye did not pan");
    sim.send("camera mast");
    sim.send("camera up 180deg");
    sim.run(4);
    check(glm::length(checkPose() - rear) > 0.2f, "mast eye did not tilt");
    sim.send("camera reset");
    sim.run(5);
    check(glm::length(checkPose() - start) < 0.0001f, "mast reset did not restore eye");

    const auto point = sim.state().position + glm::vec2{3, 1};
    rover.selectPoint(point, false, sim.camera);
    check(rover.pause(true), "could not hold rover for aiming");
    sim.send("camera track on");
    sim.run(4);
    const auto target = rover.view() * glm::vec4(point.x, terrain.heightAt(point.x, point.y), point.y, 1);
    check(target.z < 0 && glm::length(glm::vec2(target)) < 0.01f, "offset lens missed nearby target");
}

void testMastCommands(Simulation sim) {
    const auto initial = sim.state().mastAngles;
    sim.send("camera zoom 3");
    sim.send("camera debug");
    sim.send("camera zoom 2");
    for (char c : std::string_view("mast ri")) sim.console.insert(c);
    sim.console.complete();
    check(sim.console.view().input == "mast right ", "mast autocomplete");
    sim.send("90deg");
    sim.send("mast up 30deg");
    const auto moved = sim.run(3);
    check(moved.camera == RoverCamera::debug && moved.zoom == 2, "mast commands changed debug view");
    check(glm::length(glm::degrees(moved.mastAngles - initial) - glm::vec2{90, 30}) < 0.01f, "mast pan and tilt");
    check(sim.send("mast status").starts_with("Mast pan 90.0"), "mast status in debug");
    sim.send("mast left 90deg");
    sim.send("mast down 45deg");
    const auto moving = sim.run(0.3f);
    check(moving.mastAngles.x < moved.mastAngles.x && moving.mastAngles.y < moved.mastAngles.y, "reverse mast axes");
    sim.send("mast stop");
    check(sim.run(2).mastAngles == moving.mastAngles, "mast stop in debug");
    for (auto invalid : {"mast rear", "mast right -15", "mast reset now", "mast track on"}) {
        check(sim.send(invalid).find("accepted") == std::string::npos, "invalid mast command");
    }
    check(sim.camera == RoverCamera::debug && sim.run(1).mastAngles == moving.mastAngles, "invalid mast command changed view");
    sim.send("mast reset");
    check(glm::length(sim.run(3).mastAngles - initial) < 0.001f, "mast reset from debug");
    check(sim.camera == RoverCamera::debug && sim.state().zoom == 2 &&
          sim.rover.telemetry(RoverCamera::mast).zoom == 1, "mast reset zoom isolation");
    sim.send("camera front");
    check(sim.send("mast left 270deg").find("limit") != std::string::npos, "mast limit feedback");
    check(std::abs(glm::degrees(sim.run(5).mastAngles.x) + 181) < 0.01f && sim.camera == RoverCamera::front,
          "mast travel from a fixed camera");
}

void testWatson(Simulation sim, const RoverArmCamera& lens) {
    sim.send("camera arm");
    check(sim.camera == RoverCamera::watson, "WATSON alias");
    const auto checkPose = [&](const RoverFrame& frame) {
        const auto local = frame.view * frame.armTransforms.back();
        check(glm::length(local * glm::vec4(lens.eye, 1) - glm::vec4(0,0,0,1)) < 0.0001f, "WATSON position");
        check(glm::length(glm::mat3(local) * lens.forward - glm::vec3(0,0,-1)) < 0.0001f, "WATSON lens axis");
        check(glm::length(glm::mat3(local) * lens.up - glm::vec3(0,1,0)) < 0.0001f, "WATSON roll");
        checkMatrix(frame.view, sim.rover.view(sim.camera), "WATSON render vs picking");
    };
    const auto stowed = sim.rover.update(DriveMode::terminal, {}, 0, sim.camera);
    checkPose(stowed);
    const auto close = stowed.projection * glm::vec4(0, 0, -0.015f, 1);
    check(close.z > 0 && close.z < close.w, "WATSON clipped a close object");
    check(sim.send("camera right").find("fixed") != std::string::npos, "WATSON cannot pan");
    sim.send("camera zoom 4");
    check(sim.run(0.3f).zoom == 4, "WATSON zoom");
    sim.send("camera reset");
    check(sim.run(0.3f).zoom == 1, "WATSON reset");
    sim.send("camera mast");
    sim.send("camera watson");
    check(sim.camera == RoverCamera::watson, "WATSON by name");
    sim.send("arm deploy");
    for (int i = 0; i < 150; ++i) {
        sim.rover.look(sim.camera, {400, 300});
        checkPose(sim.rover.update(DriveMode::point, {.lookUp = 1, .lookRight = 1}, 1.0f / 30, sim.camera));
    }
    check(sim.rover.armStatus().state == RoverArmState::deployed, "WATSON deployment");
    for (int joint = 1; joint <= 5; ++joint) {
        const int angle = joint == 2 ? -15 : 15;
        sim.send("arm joint " + std::to_string(joint) + " " + std::to_string(angle) + "deg");
        const auto frame = sim.rover.update(DriveMode::terminal, {}, 1, sim.camera);
        check(sim.rover.armStatus().angles[joint - 1] == angle, "WATSON joint move");
        checkPose(frame);
    }
    sim.send("arm stow");
    sim.run(6);
    check(!sim.rover.driveLocked(), "WATSON stow");
    checkPose(sim.rover.update(DriveMode::terminal, {}, 0, sim.camera));
}

void testPointArrival(const Simulation& initial, const AutopilotSettings& autopilot) {
    // Include the crater descent, a steeper short descent, an uphill run and a traverse.
    for (glm::vec2 goal : {glm::vec2{6,-12}, {6,-5}, {10,0}, {8,-8}}) {
        for (int fps : {30, 60, 144}) {
            auto rover = initial.rover;
            rover.selectPoint(goal, false, initial.camera);
            bool inside = false;
            for (int frame = 0; frame < 15 * fps; ++frame) {
                const auto t = rover.update(DriveMode::point, {}, 1.0f / fps).telemetry;
                const float distance = glm::distance(t.position, goal);
                check(!t.routeFailed, "point arrival failed");
                if (goal.x == 6) {
                    check(t.motion != RoverMotion::turning && t.position.y >= goal.y, "passed a downhill target");
                }
                if (distance < autopilot.arrivalTolerance) {
                    if (!inside) check(t.speed < 0.15f, "excessive entry speed");
                    inside = true;
                } else {
                    check(!inside, "left arrival radius after first approach");
                }
                if (!t.destination) break;
            }
            const auto stopped = rover.telemetry(initial.camera);
            check(inside && !stopped.destination && stopped.motion == RoverMotion::idle &&
                  stopped.speed < autopilot.stopSpeed, "point did not stop on first approach");
        }
    }

    auto terminal = initial;
    terminal.send("goto 18.44483285 77.45088");
    const auto target = terminal.state().destination;
    check(target && glm::distance(*target, glm::vec2{6,-12}) < 0.01f, "goto descent target");
    const auto arrived = terminal.run(10);
    check(!arrived.destination && !arrived.routeFailed && arrived.speed < autopilot.stopSpeed &&
          glm::distance(arrived.position, *target) < autopilot.arrivalTolerance, "goto descent stop");
}

void testPointCorrection(const Terrain& terrain, Settings settings, const RoverModel& model) {
    // Overestimate available braking on the steep descent to force a real overshoot.
    auto descend = [&](float deceleration) {
        settings.rover.autopilot.plannedDeceleration = deceleration;
        Simulation sim(terrain, settings, model);
        sim.rover.selectPoint({6,-5}, false, sim.camera);
        for (int i = 0; i < 10 * 120; ++i) {
            const auto t = sim.rover.update(DriveMode::point, {}, 1.0f / 120).telemetry;
            if (t.position.y < -5.1f && t.speed < settings.rover.autopilot.stopSpeed) return sim;
        }
        throw std::runtime_error("expected a stop beyond the target");
    };
    auto sim = descend(1.85f);
    const auto start = sim.state();
    check(start.position.y > -6 && start.destination, "expected a short overshoot");
    for (int i = 0; i < 60; ++i) {
        if (sim.rover.update(DriveMode::point, {}, 1.0f / 120).telemetry.motion == RoverMotion::moving) break;
    }
    check(sim.state().motion == RoverMotion::moving, "reverse correction did not start");
    auto reverse = sim;
    for (int i = 0; i < 8 * 120; ++i) {
        const auto t = reverse.rover.update(DriveMode::point, {}, 1.0f / 120).telemetry;
        check(t.speed <= 0.3f && std::abs(t.yaw - start.yaw) < 0.5f &&
              t.motion != RoverMotion::turning, "correction speed or heading");
        if (!t.destination) break;
    }
    const auto end = reverse.state();
    check(!end.destination && !end.routeFailed && end.speed < settings.rover.autopilot.stopSpeed &&
          glm::distance(end.position, glm::vec2{6,-5}) < settings.rover.autopilot.arrivalTolerance,
          "reverse correction missed the target");

    auto stalled = sim;
    check(stalled.rover.setSpeedLimit(0.001f), "correction speed limit");
    check(stalled.run(2, DriveMode::point).motion == RoverMotion::moving, "premature correction timeout");
    check(stalled.run(1.5f, DriveMode::point).motion == RoverMotion::turning, "stalled correction did not replan");

    auto paused = sim;
    check(paused.rover.pause(true) && paused.run(1, DriveMode::point).speed < 0.05f, "pause during correction");
    check(paused.rover.pause(false) && paused.run(1, DriveMode::point).motion == RoverMotion::turning,
          "restarted correction after pause");
    auto cancelled = sim;
    cancelled.send("stop");
    check(!cancelled.run(1).destination && cancelled.rover.route().empty(), "cancel correction");
    auto replaced = sim;
    const glm::vec2 next{6, -12};
    const auto reversing = replaced.run(0.5f, DriveMode::point);
    check(reversing.position.y > start.position.y && reversing.speed > 0.1f, "expected reverse motion");
    replaced.rover.selectPoint(next, false, replaced.camera);
    // The new route may first have to turn the chassis to face the target.
    const auto redirected = replaced.run(1, DriveMode::point);
    check(redirected.destination == next && redirected.position.y < reversing.position.y + 0.1f,
          "old correction continued after replacing target");
    const auto arrived = replaced.run(9, DriveMode::point);
    check(!arrived.routeFailed && !arrived.destination &&
          glm::distance(arrived.position, next) < settings.rover.autopilot.arrivalTolerance,
          "failed to reach replacement target");
    sim.rover.emergencyStop();
    const auto locked = sim.run(1, DriveMode::point);
    check(locked.driveLocked && !locked.destination && locked.speed < 0.05f, "emergency stop during correction");

    auto far = descend(2.2f);
    check(far.state().position.y < -6 && far.run(1, DriveMode::point).motion == RoverMotion::turning,
          "long overshoot must use the route planner");
}

void testPoint(Simulation sim) {
    auto& rover = sim.rover;
    const glm::vec2 first{6,-12}, last{6,-26};
    rover.selectPoint(first, true, sim.camera);
    sim.run(1, DriveMode::point);
    rover.selectPoint(last, true, sim.camera);
    check(sim.state().destination == first && rover.route().size() == 2, "shift append");
    bool passed = false;
    for (int frame = 0; frame < 1200; ++frame) {
        const auto t = sim.run(1.0f / 30, DriveMode::point);
        check(!t.routeFailed, "route failed");
        if (!passed && t.destination == last) {
            check(glm::length(t.position - first) < 1.1f && t.speed > 0.2f, "stopped or missed intermediate point");
            passed = true;
        }
        if (!t.destination) break;
    }
    check(passed && rover.route().empty() && glm::length(sim.state().position - last) < 0.1f, "final stop");
    rover.selectPoint(first, false, sim.camera);
    rover.selectPoint(last, true, sim.camera);
    rover.selectPoint({2,-10}, false, sim.camera);
    check(rover.route().size() == 1 && sim.state().destination == glm::vec2(2,-10), "plain click replaces queue");
    sim.send("stop");
    check(rover.route().empty() && !sim.state().destination, "stop clears queue");
}

void testEmergencyStop(Simulation sim) {
    auto& rover = sim.rover;
    rover.updateStopSwitch(true);
    check(sim.state().stopSwitchActive && rover.driveLocked(), "CH8 high at startup");
    check(sim.send("reset").starts_with("Reset denied"), "reset while CH8 high");
    rover.updateStopSwitch(std::nullopt);
    check(rover.emergencyLocked() && !sim.state().stopSwitchActive, "lost radio released latch");
    rover.updateStopSwitch(false);
    check(rover.emergencyLocked(), "reconnect low released latch");
    sim.send("reset");
    check(!rover.driveLocked(), "terminal reset");
    rover.updateStopSwitch(true);
    rover.updateStopSwitch(false);
    check(!rover.emergencyLocked(), "CH8 falling edge");

    rover.selectPoint({6, -40}, false, sim.camera);
    rover.selectPoint({8, -60}, true, sim.camera);
    const auto moving = sim.run(2, DriveMode::point);
    check(moving.speed > 1, "expected motion before emergency stop");
    auto reference = sim;
    reference.send("stop");
    rover.updateStopSwitch(true);
    check(rover.route().empty() && !sim.state().destination, "emergency route cancellation");
    // Tire contact and slope can increase chassis speed briefly even with full braking.
    const auto first = sim.run(1.0f / 30);
    check(first.speed > 0 && first.motion == RoverMotion::braking &&
          std::abs(first.speed - reference.run(1.0f / 30).speed) < 0.0001f, "first braking step");
    const auto braking = sim.run(1);
    check(braking.speed > 0 && braking.speed < moving.speed && braking.motion == RoverMotion::braking,
          "expected physical braking");
    rover.updateStopSwitch(false);
    check(sim.state().emergency == EmergencyState::releasing &&
          sim.send("move 10m").starts_with("Emergency"), "reset bypassed braking");
    const auto stopped = sim.run(5);
    check(!rover.emergencyLocked() && stopped.speed < 0.05f && !stopped.destination &&
          glm::distance(moving.position, stopped.position) > 0.1f, "braking distance or reset");

    sim.send("estop");
    rover.updateStopSwitch(false);
    sim.send("stop");
    sim.send("resume");
    check(sim.send("status").starts_with("Emergency stop active"), "terminal latch");
    for (auto command : {"move 5m", "turn left", "goto home", "route add home", "route start",
                         "mast left", "arm deploy"}) {
        check(sim.send(command).starts_with("Emergency"), command);
    }
    rover.selectPoint({4,-8}, true, sim.camera);
    const auto mast = sim.state().mastAngles;
    rover.look(sim.camera, {55, 55});
    for (int i = 0; i < 60; ++i)
        rover.update(DriveMode::manual, {1, 1, 1, 1}, 1.0f / 30);
    check(rover.route().empty() && sim.state().speed < 0.05f && sim.state().mastAngles == mast,
          "radio or mouse bypassed lock");
    sim.send("camera rear");
    check(sim.camera == RoverCamera::rear, "camera selection while locked");
    sim.send("reset");
    sim.send("arm deploy");
    sim.send("mast right 60deg");
    sim.run(0.5f);
    sim.send("estop");
    const auto held = rover.armStatus();
    const auto angles = sim.state().mastAngles;
    sim.run(2);
    check(held.progress > 0 && held.progress < 1 && held.progress == rover.armStatus().progress &&
          sim.state().mastAngles == angles, "emergency joint hold");
    sim.send("reset");
    sim.run(1);
    check(rover.armStatus().progress == held.progress && rover.driveLocked(), "reset restarted arm");
}

void testEmergencyMotion(Simulation sim) {
    for (auto command : {"move backward 30m", "turn right 180deg"}) {
        sim.send(command);
        const auto moving = sim.run(1);
        check(moving.motion != RoverMotion::idle, "missing motion before stop");
        sim.send("estop");
        check(sim.state().motion == RoverMotion::braking, "missing braking state");
        const auto stopped = sim.run(4);
        check(stopped.motion == RoverMotion::idle && stopped.speed < 0.05f && sim.rover.emergencyLocked(),
              "emergency stop did not settle");
        sim.rover.updateStopSwitch(true);
        sim.rover.updateStopSwitch(std::nullopt);
        sim.send("reset");
        const auto idle = sim.run(1);
        check(!sim.rover.emergencyLocked() && idle.motion == RoverMotion::idle &&
              std::abs(stopped.yaw - idle.yaw) < 0.01f, "motion resumed after reset");
    }
}

void testConfirmation(Simulation sim, const AutopilotSettings& autopilot) {
    using Hit = hud::ControlHit;
    auto& rover = sim.rover;
    const glm::vec2 target{6, -12};
    rover.selectPoint(target, false, sim.camera);
    const auto moving = sim.run(1, DriveMode::point);
    auto reference = sim;
    hud::Controls controls{DriveMode::point, std::nullopt, false, rover.route()};
    controls.selection = hud::PointSelection{{6, -26}, true, {0.35f, 0.4f}};
    std::vector<hud::Vertex> vertices;
    const auto hit = [&](glm::vec2 extent, glm::vec2 cursor) {
        return hud::hitTest(extent, cursor, controls.mode, false, controls.selection);
    };
    for (auto extent : {glm::vec2{1280,720}, glm::vec2{1920,1080}, glm::vec2{1024,768}}) {
        const float scale = std::min(extent.x / 1280, extent.y / 720);
        const auto click = extent * controls.selection->clickUV;
        const auto row = click + glm::vec2(0, 69) * scale;
        const auto offset = glm::vec2(45, 0) * scale;
        check(hit(extent, row - offset) == Hit::cancel && hit(extent, row + offset) == Hit::confirm &&
              hit(extent, row) == Hit::blocked && hit(extent, click) == Hit::blocked, "dialog below click");
        controls.hoveredButton = Hit::confirm;
        hud::build(vertices, extent, moving, controls);
        check(!vertices.empty() && vertices.size() <= hud::vertexCapacity, "confirmation HUD");
    }
    const glm::vec2 extent{1280, 720};
    controls.selection->clickUV = glm::vec2(1260, 700) / extent;
    check(hit(extent, {1125, 665}) == Hit::cancel && hit(extent, {1215, 665}) == Hit::confirm,
          "dialog above bottom-right map click");
    check(hit(extent, {1160, 610}) == Hit::blocked, "map click leaked");
    controls.selection->append = false;
    controls.selection->clickUV = glm::vec2(2, 100) / extent;
    check(hit(extent, {65, 169}) == Hit::cancel && hit(extent, {155, 169}) == Hit::confirm,
          "dialog at left edge");
    controls.selection->clickUV = glm::vec2(300, 620) / extent;
    check(hit(extent, {345, 585}) == Hit::confirm && hit(extent, {290, 690}) == Hit::stop &&
          hit(extent, {220, 690}) == Hit::point, "dialog overlaps drive controls");
    controls.selection->clickUV = glm::vec2(300, 719) / extent;
    check(hit(extent, {345, 633}) == Hit::confirm && hit(extent, {255, 633}) == Hit::cancel,
          "dialog below drive controls must clear the entire row");
    controls.selection->append = true;
    // The preview opens one second into the route. Compare both runs through arrival.
    constexpr int fps = 30;
    for (int frame = 1; frame <= (15 - 1) * fps; ++frame) {
        const auto actual = sim.run(1.0f / fps, DriveMode::point);
        const auto expected = reference.run(1.0f / fps, DriveMode::point);
        controls.route = rover.route();
        hud::build(vertices, {1280,720}, actual, controls);
        hud::build(vertices, {1280,720}, expected, {DriveMode::point, std::nullopt, false, reference.rover.route()});
        check(actual.position == expected.position && actual.yaw == expected.yaw && actual.speed == expected.speed &&
              actual.destination == expected.destination && !actual.routeFailed, "preview changed route or motion");
        if (frame == fps) {
            check(actual.destination == moving.destination && rover.route().size() == 1 &&
                  glm::distance(actual.position, moving.position) > 0.5f, "preview affected route");
        }
        if (!actual.destination) break;
    }
    const auto stopped = sim.state();
    check(rover.route().empty() && reference.rover.route().empty() && stopped.motion == RoverMotion::idle &&
          stopped.speed < autopilot.stopSpeed && glm::distance(stopped.position, target) < autopilot.arrivalTolerance,
          "route should finish at the target within 15 seconds during preview");
    rover.selectPoint(controls.selection->point, controls.selection->append, sim.camera);
    check(sim.state().destination == controls.selection->point && rover.route().size() == 1, "late append");
}

void testNavigation(Simulation sim) {
    sim.send("waypoint add");
    sim.send("waypoint add 18.44485 n 77.45088 e");
    check(sim.send("waypoint list").starts_with("2."), "list");
    const auto distance = sim.send("distance 2");
    check(distance.starts_with("Distance ") && std::abs(std::stof(distance.substr(9)) - 13) < 0.05f, "distance");
    sim.send("route add 2");
    sim.send("route add 18.44510 77.45088");
    check(!sim.state().destination && sim.rover.route().size() == 2, "route draft");
    sim.send("speed 2");
    sim.send("route start");
    auto t = sim.run(2);
    check(t.destination && t.speed > 1 && t.speed < 2.3f, "speed limit");
    sim.send("pause");
    const auto paused = sim.run(4);
    check(paused.paused && paused.speed < 0.05f && paused.destination == t.destination, "pause");
    sim.send("speed reset");
    check(sim.rover.speedLimit() == sim.rover.maxSpeed(), "speed reset");
    sim.send("resume");
    check(sim.run(2).speed > 1 && !sim.state().paused, "resume");
    sim.send("route clear");
    check(!sim.state().destination && sim.rover.route().empty(), "clear");
    sim.send("goto 1");
    check(sim.state().destination.has_value(), "goto waypoint");
    sim.send("goto home");
    check(sim.state().destination == Terrain::spawnPosition, "goto home");
    sim.send("stop");
    sim.run(4);
    sim.send("turn to 90deg");
    for (int i = 0; i < 300 && sim.state().motion != RoverMotion::idle; ++i) sim.run(1.0f / 30);
    check(sim.state().motion == RoverMotion::idle && std::abs(glm::degrees(sim.state().yaw) - 90) < 1.1f, "absolute turn");
    sim.send("move 10m");
    t = sim.run(1);
    check(t.destination.has_value(), "move shorthand");
    sim.send("pause");
    sim.run(3);
    sim.send("resume");
    check(sim.run(1).destination == t.destination, "resume must not restart move");
}

RoverTelemetry manualSteps(Simulation& sim, RadioSticks sticks, int frames, DriveMode mode = DriveMode::manual) {
    RoverFrame frame{};
    for (int i = 0; i < frames; ++i) frame = sim.rover.update(mode, sticks, 1.0f / 60, sim.camera);
    return frame.telemetry;
}

void testManualPivot(Simulation sim) {
    const auto origin = sim.run(3); // Let the suspension settle on the spawn slope.
    auto terminal = sim;
    terminal.send("turn right 180deg");
    terminal.run(1);
    const auto reference = terminal.rover.update(DriveMode::terminal, {}, 0);
    const auto checkStance = [&](const RoverFrame& frame) {
        // Compare wheel axles relative to the chassis, independent of wheel spin and rover yaw.
        for (std::size_t i = 0; i < roverWheelCount; ++i) {
            const float actual = glm::dot(frame.chassis[2], frame.wheelTransforms[i][0]);
            const float expected = glm::dot(reference.chassis[2], reference.wheelTransforms[i][0]);
            check(std::abs(actual - expected) < 0.02f, "manual and terminal wheel angles differ");
        }
    };

    for (float turn : {-0.4f, 1.0f}) {
        auto ready = sim;
        const auto waiting = manualSteps(ready, {.turn = turn}, 60);
        check(glm::length(waiting.position - origin.position) < 0.01f &&
              std::abs(waiting.yaw - origin.yaw) < 0.01f, "steering alone moved the rover");
        checkStance(ready.rover.update(DriveMode::manual, {}, 0));
        auto reverse = ready;
        const auto held = manualSteps(reverse, {.forward = -1, .turn = turn}, 60);
        check(glm::length(held.position - waiting.position) < 0.01f &&
              std::abs(held.yaw - waiting.yaw) < 0.01f, "reverse powered a manual pivot");

        auto slow = ready;
        const auto half = manualSteps(slow, {.forward = 0.5f, .turn = turn}, 60);
        const auto full = manualSteps(ready, {.forward = 1, .turn = turn}, 60);
        const float direction = std::copysign(1.0f, turn);
        check((half.yaw - waiting.yaw) * direction > 0.2f && (full.yaw - half.yaw) * direction > 0.15f &&
              glm::length(full.position - waiting.position) < 0.25f, "manual pivot direction, speed or drift");
        auto braking = slow;
        const auto coasting = manualSteps(slow, {.turn = turn}, 120);
        const auto reversed = manualSteps(braking, {.forward = -1, .turn = turn}, 120);
        check(std::abs(reversed.yaw - coasting.yaw) < 0.001f && reversed.speed < 0.05f,
              "reverse did not brake like neutral");
        checkStance(slow.rover.update(DriveMode::manual, {}, 0));

        // Even a centre sample shorter than a physics tick must block further power.
        ready.rover.update(DriveMode::manual, {.forward = 1}, 0.001f);
        const auto stopped = manualSteps(ready, {.forward = 1, .turn = -turn}, 120);
        manualSteps(ready, {.focused = false}, 1);
        const auto blocked = manualSteps(ready, {.forward = 1}, 60);
        check(stopped.speed < 0.05f && blocked.speed < 0.05f &&
              std::abs(stopped.yaw - blocked.yaw) < 0.05f &&
              std::abs(stopped.yaw - full.yaw) < 0.4f, "pivot resumed before throttle neutral");
        manualSteps(ready, {}, 30);
        check(manualSteps(ready, {.forward = 1}, 60).speed > 1, "throttle neutral did not release pivot");
    }

    auto early = sim;
    manualSteps(early, {.turn = 1}, 1);
    const auto aligning = manualSteps(early, {.forward = 1, .turn = 1}, 10);
    check(std::abs(aligning.yaw - origin.yaw) < 0.01f && aligning.speed < 0.05f, "pivot before alignment");
    auto emergency = early;
    emergency.rover.emergencyStop();
    manualSteps(emergency, {}, 90);
    check(emergency.rover.resetEmergencyStop() && manualSteps(emergency, {.forward = 1}, 60).speed > 1,
          "manual pivot survived emergency stop");
    manualSteps(early, {}, 60, DriveMode::terminal);
    check(manualSteps(early, {.forward = 1}, 60).speed > 1, "manual pivot survived mode change");
    const auto arc = manualSteps(sim, {.forward = 1, .turn = 0.6f}, 60);
    check(arc.speed > 1 && arc.yaw > origin.yaw + 0.1f, "simultaneous input must drive an arc");
}

void testManualArm(Simulation sim) {
    auto& rover = sim.rover;
    RadioSticks off{.armControls = true, .armSwitch = false};
    auto on = off;
    on.armSwitch = true;
    for (auto mode : {DriveMode::terminal, DriveMode::point}) {
        manualSteps(sim, off, 5, mode);
        check(manualSteps(sim, on, 5, mode).manualArm == ManualArm::off, "SA outside manual");
    }
    check(manualSteps(sim, on, 10).armSwitchNeedsOff && !rover.manualArmActive(), "SA on at startup");
    manualSteps(sim, off, 6);
    rover.update(DriveMode::manual, on, 0.001f);
    rover.update(DriveMode::manual, off, 0.002f);
    check(manualSteps(sim, on, 2).manualArm == ManualArm::off, "SA debounce");
    manualSteps(sim, off, 10);
    auto driving = off;
    driving.forward = 1;
    check(manualSteps(sim, driving, 75).speed > 1, "manual drive before SA");
    driving.armSwitch = true;
    const auto braking = manualSteps(sim, driving, 4);
    check(braking.manualArm == ManualArm::braking && braking.driveLocked && braking.speed > 0 &&
          braking.arm.progress == 0, "SA must brake before deployment");
    auto ready = manualSteps(sim, driving, 720);
    check(ready.manualArm == ManualArm::centering && ready.arm.angles == JointAngles{} &&
          ready.camera == RoverCamera::watson && ready.driveLocked, "non-centering throttle during deployment");
    check(manualSteps(sim, on, 6).manualArm == ManualArm::active, "sticks not armed at neutral");

    sim.camera = RoverCamera::rear;
    check(manualSteps(sim, on, 2).camera == RoverCamera::watson, "CH6 switched away from WATSON");
    for (auto command : {"camera debug", "mast right", "arm stow", "move 3m", "route start"})
        check(sim.send(command).starts_with("Manual arm"), command);
    check(sim.send("camera status").starts_with("watson") && sim.send("arm status").starts_with("Joints"),
          "arm diagnostics");
    rover.setRadioZoom(0.5f);
    check(manualSteps(sim, on, 60).zoom == 4, "WATSON radio zoom");

    auto axes = on;
    axes.turn = 0.5f;
    axes.forward = 0.4f;
    axes.lookUp = 0.3f;
    axes.lookRight = -0.5f;
    const auto moving = manualSteps(sim, axes, 30);
    const auto angles = moving.arm.angles;
    const JointAngles expected{-7.5f, -6, 4.5f, -7.5f, 0};
    for (std::size_t j = 0; j < angles.size(); ++j)
        check(std::abs(angles[j] - expected[j]) < 0.01f, "proportional arm rates");
    axes = on;
    axes.lookRight = -0.5f;
    axes.armModifier = true;
    const auto turret = manualSteps(sim, axes, 30);
    check(turret.armModifier && turret.arm.angles[3] == angles[3] &&
          std::abs(turret.arm.angles[4] + 7.5f) < 0.01f, "SE switched J4 to J5");
    axes.armModifier = false;
    const auto wrist = manualSteps(sim, axes, 10);
    check(wrist.arm.angles[4] == turret.arm.angles[4] && wrist.arm.angles[3] < angles[3], "SE release");
    check(manualSteps(sim, on, 10).arm.angles == wrist.arm.angles, "neutral drift");
    axes.focused = false;
    manualSteps(sim, axes, 3);
    axes.focused = true;
    check(manualSteps(sim, axes, 30).arm.angles == wrist.arm.angles, "focus recovery ignored neutral");
    manualSteps(sim, on, 4);
    check(manualSteps(sim, axes, 10).arm.angles[3] < wrist.arm.angles[3], "focus recovery");

    std::vector<hud::Vertex> vertices;
    hud::build(vertices, {1280,720}, turret, {DriveMode::manual, sim.console.view(), false});
    check(vertices.size() <= hud::vertexCapacity, "manual arm HUD capacity");
    check(manualSteps(sim, off, 6).manualArm == ManualArm::stowing, "SA off must stow");
    const auto stowed = manualSteps(sim, off, 480);
    check(stowed.manualArm == ManualArm::off && !stowed.driveLocked && stowed.arm.state == RoverArmState::stowed &&
          stowed.camera == RoverCamera::rear, "manual arm exit");
}

void testManualArmStops(Simulation sim) {
    RadioSticks off{.armControls = true, .armSwitch = false};
    auto on = off;
    on.armSwitch = true;
    manualSteps(sim, off, 120);
    check(manualSteps(sim, on, 30).manualArm == ManualArm::deploying, "deploy before hold");
    const auto checkStop = [](Simulation copy, RadioSticks sticks) {
        const auto initial = copy.rover.armStatus();
        copy.send("estop");
        manualSteps(copy, sticks, 30);
        copy.send("reset");
        const auto t = manualSteps(copy, sticks, 60);
        check(t.manualArm == ManualArm::held && t.driveLocked && t.arm.progress == initial.progress &&
              t.arm.angles == initial.angles, "emergency reset restarted arm");
    };
    checkStop(sim, on);
    const auto lost = manualSteps(sim, {}, 30);
    check(lost.manualArm == ManualArm::held && lost.driveLocked, "radio loss");
    check(manualSteps(sim, on, 30).arm.progress == lost.arm.progress, "reconnect restarted arm");
    manualSteps(sim, off, 180);
    check(manualSteps(sim, on, 360).manualArm == ManualArm::active, "recovery after disconnect");
    checkStop(sim, on);
    auto axes = on;
    axes.forward = -1;
    check(manualSteps(sim, axes, 5).jointLimits == (1u << 1), "J2 upper limit");
    axes.forward = 1;
    const auto blocked = manualSteps(sim, axes, 240);
    check(blocked.armObstacle == ArmObstacle::body && blocked.driveLocked, "manual arm collision");
    axes.forward = -1;
    const auto away = manualSteps(sim, axes, 20);
    check(away.armObstacle == ArmObstacle::none && away.arm.angles[1] > blocked.arm.angles[1], "manual retreat");
    manualSteps(sim, off, 15);
    checkStop(sim, off);
}

void testBlockedManualStow(Simulation sim) {
    RadioSticks off{.armControls = true, .armSwitch = false};
    auto on = off;
    on.armSwitch = true;
    manualSteps(sim, off, 120);
    manualSteps(sim, on, 360);
    // This pose is reachable one joint at a time, but the simultaneous return crosses the body.
    auto motion = on;
    motion.turn = -1;
    manualSteps(sim, motion, 230);
    motion = on;
    motion.forward = 1;
    manualSteps(sim, motion, 270);
    motion = on;
    motion.lookUp = 1;
    manualSteps(sim, motion, 210);
    const auto held = manualSteps(sim, off, 120);
    check(held.manualArm == ManualArm::held && held.armObstacle == ArmObstacle::body &&
          held.driveLocked && held.camera == RoverCamera::watson, "blocked manual stow");
    const auto resumed = manualSteps(sim, on, 10);
    check(resumed.manualArm == ManualArm::active && resumed.arm.angles == held.arm.angles, "resume from blocked pose");
    motion.lookUp = -1;
    const auto away = manualSteps(sim, motion, 10);
    check(away.armObstacle == ArmObstacle::none && away.arm.angles[2] < held.arm.angles[2] - 4.9f,
          "blocked stow retreat");
    const auto nextContact = manualSteps(sim, motion, 50);
    check(nextContact.armObstacle == ArmObstacle::body && nextContact.driveLocked, "second body contact");
}

void testArm(Simulation sim) {
    check(sim.send("arm joint 1 10").starts_with("Deploy"), "deploy interlock");
    sim.send("arm deploy");
    sim.send("route add home");
    sim.send("route clear");
    check(sim.rover.armStatus().state == RoverArmState::deploying, "clearing draft held arm");
    sim.run(5);
    for (int i = 1; i <= 5; ++i) sim.send("arm joint " + std::to_string(i) + " -45deg");
    sim.run(0.5f);
    sim.send("arm stop");
    const auto held = sim.rover.armStatus();
    sim.run(0.5f);
    check(held.angles == sim.rover.armStatus().angles && held.angles[4] < -10, "joint stop");
    const auto frame = sim.rover.update(DriveMode::terminal, {}, 0);
    sim.send("arm home");
    sim.run(2);
    check(sim.rover.armStatus().angles == JointAngles{} && sim.rover.driveLocked(), "home");
    const auto home = sim.rover.update(DriveMode::terminal, {}, 0);
    for (std::size_t i = 0; i < roverArmJointCount; ++i) {
        const auto relative = glm::inverse(i ? frame.armTransforms[i-1] : frame.chassis) * frame.armTransforms[i];
        const auto neutral = glm::inverse(i ? home.armTransforms[i-1] : home.chassis) * home.armTransforms[i];
        const auto rotation = glm::quat_cast(glm::mat3(glm::inverse(neutral) * relative));
        check(std::abs(glm::degrees(glm::angle(rotation)) - std::abs(held.angles[i])) < 0.05f, "joint transform");
    }
    sim.send("arm joint 2 -60deg");
    sim.run(3);
    check(sim.send("arm joint 2 1deg").find("-178 to 0") != std::string::npos, "shoulder range feedback");
    sim.run(0.5f);
    check(sim.rover.armStatus().angles[1] == -60, "joint limits");
    sim.rover.selectPoint({4,-2}, true, sim.camera);
    check(sim.rover.route().empty(), "arm interlock");
    sim.send("arm stow");
    sim.run(7);
    check(!sim.rover.driveLocked() && sim.rover.armStatus().angles == JointAngles{}, "stow via home");
}

void testArmLimits(Simulation sim) {
    for (char c : std::string_view("arm lim")) sim.console.insert(c);
    sim.console.complete();
    check(sim.console.view().input == "arm limits ", "arm limits autocomplete");
    check(sim.send("").find("Turret -180 to 180") != std::string::npos, "arm limits listing");
    for (char c : std::string_view("arm joint 2 ")) sim.console.insert(c);
    const auto suggestions = sim.console.view();
    check(suggestions.guide.find("-178 to 0") != std::string::npos &&
          std::ranges::find(suggestions.suggestions, "15deg") == suggestions.suggestions.end(), "joint suggestions");
    sim.send("-15deg");
    sim.send("arm deploy");
    sim.run(5);
    auto& rover = sim.rover;
    constexpr JointAngles low{-90, -178, -72, -117, -180};
    constexpr JointAngles high{177, 0, 250, 98, 180};
    for (std::size_t i = 0; i < low.size(); ++i) {
        for (const float angle : {low[i], high[i]}) {
            check(rover.commandArm(ArmOrder::joint, i + 1, angle) == RoverOrderResult::accepted, "limit rejected");
        }
        for (const float angle : {low[i] - 0.1f, high[i] + 0.1f, std::numeric_limits<float>::quiet_NaN()}) {
            check(rover.commandArm(ArmOrder::joint, i + 1, angle) == RoverOrderResult::invalidJoint, "invalid angle accepted");
        }
    }
    sim.send("arm stop");
    sim.send("arm joint 4 -117deg");
    sim.send("arm joint 5 180deg");
    sim.run(7);
    check(rover.armStatus().angles == JointAngles{0, 0, 0, -117, 180}, "wrist and turret travel");
    sim.send("arm home");
    sim.run(7);
    check(rover.armStatus().angles == JointAngles{}, "home after extreme angles");
}

void testArmObstacle(Simulation sim, ArmObstacle expected, const RoverModel& model, const Terrain& ground) {
    const bool terrain = expected == ArmObstacle::terrain;
    sim.send("arm deploy");
    sim.run(5);
    sim.send(terrain ? "arm joint 3 250deg" : "arm joint 2 -178deg");
    const auto frame = sim.rover.update(DriveMode::terminal, {}, 9.0f);
    const auto held = sim.rover.armStatus();
    check(frame.telemetry.armObstacle == expected && held.obstacle == expected &&
          !held.adjusting && sim.rover.driveLocked(), "obstacle did not hold arm");
    check(terrain ? held.angles[2] > 90 && held.angles[2] < 180 : held.angles[1] < -45 && held.angles[1] > -100,
          "obstacle stopped arm outside expected range");
    if (terrain) {
        // Check the rendered vertices independently of the sampled contact points.
        constexpr auto firstLink = 1 + roverWheelCount + roverSuspensionPartCount;
        float gap = std::numeric_limits<float>::max();
        for (const auto& part : model.parts) {
            if (part.transform < firstLink || part.transform >= firstLink + roverArmJointCount) continue;
            const auto& link = frame.armTransforms[part.transform - firstLink];
            for (auto i = part.firstIndex; i < part.firstIndex + part.indexCount; ++i) {
                const auto p = link * glm::vec4(model.vertices[model.indices[i]].position, 1);
                gap = std::min(gap, p.y - ground.heightAt(p.x, p.z));
            }
        }
        check(gap > 0 && gap < 0.08f, "arm mesh did not stop just above terrain");
    }
    check(sim.send("arm status").find(terrain ? "terrain" : "rover") != std::string::npos, "arm obstacle feedback");
    sim.run(1);
    check(sim.rover.armStatus().angles == held.angles, "blocked pose drifted");
    sim.send(terrain ? "arm joint 3 90deg" : "arm joint 2 -45deg");
    check(sim.run(4).armObstacle == ArmObstacle::none, "could not back away from obstacle");
    sim.send("arm stow");
    sim.run(8);
    check(!sim.rover.driveLocked() && sim.rover.armStatus().state == RoverArmState::stowed, "stow after obstacle");
}

void testConsole(Simulation sim) {
    for (const auto text : {"speed -1", "move nan", "turn to -90", "goto 0 0", "goto 42", "route add 0",
                            "goto 18.44500 n 77.45120 e extra", "camera zoom 17", "arm joint 9 2deg"}) {
        sim.send(text);
    }
    check(sim.state().motion == RoverMotion::idle && sim.state().zoom == 1 && sim.rover.route().empty(), "invalid commands");
    sim.send("clear");
    check(sim.console.view().log.empty(), "clear");
    sim.send("history");
    sim.send("help camera");
    sim.console.scroll(4);
    check(sim.console.view().scrollOffset == 4, "scroll up");
    sim.console.scroll(-9);
    check(!sim.console.view().scrollOffset, "scroll down");
    for (auto c : std::string_view("camera tr")) sim.console.insert(c);
    sim.console.complete();
    check(sim.console.view().input == "camera track ", "autocomplete");
    sim.console.browseHistory(-1);
    sim.console.browseHistory(1);
    check(sim.console.view().input == "camera track ", "history preserves draft");
    sim.send("off");
    for (int i = 0; i < 10; ++i) sim.send(std::string(60, 'w'));
    sim.send("history");
    for (int i = 0; i < 128; ++i) sim.rover.appendPoint({0, 0});
    std::vector<hud::Vertex> vertices;
    hud::build(vertices, {1280,720}, sim.state(), {DriveMode::terminal, sim.console.view(), false, sim.rover.route()});
    check(!vertices.empty() && vertices.size() <= hud::vertexCapacity, "HUD capacity");
    sim.send("estop");
    hud::build(vertices, {1280,720}, sim.state(), {DriveMode::terminal, sim.console.view(), false});
    check(vertices.size() <= hud::vertexCapacity && vertices.back().tint.r > vertices.back().tint.g,
          "emergency overlay");
}
}

int main(int argc, char** argv) try {
    check(argc == 2, "expected the default ini path");
    const auto settings = loadSettings(argv[1]);
    const Terrain terrain;
    const auto model = loadRoverModel();
    const Simulation sim(terrain, settings, model);
    const auto atlas = hud::buildAtlas();
    check(atlas.size() == hud::atlasWidth * hud::atlasHeight * 4 && atlas.back() == 255 &&
          atlas[3] == 0 && atlas[(2 * hud::atlasWidth + 260) * 4 + 3] == 255, "HUD glyph atlas");
    testTelemetryAverage();
    testLauncherFont();
    testSpawn(terrain, settings, model);
    testPhysicsTiming(sim);
    testCamera(sim, terrain);
    testPointZoom(sim, terrain);
    testRadioSwitches(sim, settings.radio);
    testRadioZoom(sim);
    testZoomAnimation(sim, terrain);
    testMastLimits(sim);
    testMastMotion(sim, model, terrain);
    testMastCommands(sim);
    check(model.arm && model.arm->watson, "missing WATSON frame");
    testWatson(sim, *model.arm->watson);
    Rover legacy(terrain, settings.rover, model.chassis);
    CommandConsole console(settings.console);
    for (char c : std::string_view("camera watson")) console.insert(c);
    check(console.submit(legacy, RoverCamera::rear) == RoverCamera::rear &&
          console.view().log.back().find("unavailable") != std::string::npos, "legacy camera selection");
    testPointArrival(sim, settings.rover.autopilot);
    testPointCorrection(terrain, settings, model);
    testPoint(sim);
    testNavigation(sim);
    testEmergencyStop(sim);
    testEmergencyMotion(sim);
    testConfirmation(sim, settings.rover.autopilot);
    testArm(sim);
    testManualPivot(sim);
    testManualArm(sim);
    testManualArmStops(sim);
    testBlockedManualStow(sim);
    testArmLimits(sim);
    testArmObstacle(sim, ArmObstacle::body, model, terrain);
    testArmObstacle(sim, ArmObstacle::terrain, model, terrain);
    testConsole(sim);
    auto blockedSettings = settings;
    blockedSettings.rover.autopilot.plannedDeceleration = 0;
    Simulation blocked(terrain, blockedSettings, model);
    blocked.send("route add 18.44500 77.45088");
    blocked.send("route add home");
    blocked.send("route start");
    const auto failed = blocked.run(1);
    check(failed.routeFailed && failed.routeIndex == 0 && !failed.destination, "failed target must not advance");
    std::cout << "Terminal and Point checks passed\n";
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}

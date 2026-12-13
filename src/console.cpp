#include "console.hpp"
#include "rover.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <optional>
#include <system_error>
#include <utility>

#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>

namespace {
constexpr std::size_t maxInput = 60;
constexpr std::size_t maxLog = 512;
constexpr std::size_t maxHistory = 100;
constexpr std::size_t maxWaypoints = 128;
using Arguments = std::span<const std::string_view>;
struct Topic {
    std::string_view name;
    std::string_view usage;
};
constexpr Topic topics[]{
    {"move", "move 25m / move forward/backward 10m"},
    {"turn", "turn left/right 45deg / turn to 270deg / turn up/down"},
    {"goto", "goto home / goto 1 / goto 18.44500 77.45120"},
    {"stop", "stop cancels the route, brakes and holds the arm and camera"},
    {"estop", "estop brakes, cancels the route and locks all motor commands"},
    {"reset", "reset clears emergency stop when CH8 is not active"},
    {"help", "help or help followed by a command name"},
    {"camera", "camera mast/front/rear/debug/watson / help camera for controls"},
    {"mast", "mast left/right 45deg / up/down 15deg / reset/stop/status"},
    {"arm", "arm deploy/stow/stop/status/home/limits / arm joint 2 -15deg"},
    {"speed", "speed shows speed and limit / speed 3 in m/s / speed reset"},
    {"pause", "pause brakes and keeps the remaining drive or turn"},
    {"resume", "resume continues the paused drive or turn"},
    {"status", "status shows motion, position, heading, speed, camera and arm"},
    {"position", "position shows coordinates and height relative to spawn"},
    {"heading", "heading shows rover and camera azimuths from north"},
    {"distance", "distance 18.44500 77.45120 / distance 1 / distance home"},
    {"route", "route / route add 1 / route add lat lon / route start/clear"},
    {"waypoint", "waypoint add saves here / waypoint add lat lon / waypoint list"},
    {"history", "history shows recent commands. Use arrows to recall"},
    {"clear", "clear removes output, keeping command history"},
};
constexpr std::array<std::string_view, 7> mastCommands{"left", "right", "up", "down", "reset", "stop", "status"};
constexpr std::array<std::string_view, 7> armCommands{"deploy", "stow", "stop", "status", "home", "joint", "limits"};
constexpr std::array armLabels{"unavailable", "stowed", "deploying", "deployed", "stowing", "stopped"};
constexpr std::array motions{"idle", "braking", "turning", "driving"};

std::string_view orderError(RoverOrderResult result) {
    switch (result) {
    case RoverOrderResult::emergencyLocked: return "Emergency stop. Motion locked.";
    case RoverOrderResult::manualArmLocked: return "Manual arm active. Use SA and the sticks.";
    case RoverOrderResult::radioZoomActive: return "Zoom is controlled by the radio.";
    case RoverOrderResult::armNotStowed: return "Stow the arm before driving.";
    case RoverOrderResult::armUnavailable: return "Arm unavailable on this rover model.";
    case RoverOrderResult::roverMoving: return "Stop the rover before moving the arm.";
    case RoverOrderResult::deployFirst: return "Deploy the arm fully before adjusting joints.";
    case RoverOrderResult::invalidJoint: return "Use arm joint 1 to 5 and an angle in deg. See arm limits.";
    case RoverOrderResult::noTarget: return "No active destination.";
    case RoverOrderResult::mastOnly: return "Select camera mast first.";
    case RoverOrderResult::cameraLimited: return "Requested angle exceeds mast travel. Moving to the limit.";
    case RoverOrderResult::hazcamFixed: return "Selected Hazcam is fixed to the chassis.";
    case RoverOrderResult::watsonFixed: return "WATSON is fixed. Use arm joint to aim it.";
    case RoverOrderResult::emptyRoute: return "No route. Use route add first.";
    case RoverOrderResult::accepted: return {};
    }
    return {};
}

bool isTiltDirection(std::string_view direction) {
    return direction == "up" || direction == "down";
}

std::string amountLabel(float value, std::string_view unit, int precision = -1) {
    std::array<char, 64> buffer;
    const auto end = buffer.data() + buffer.size();
    const auto formatted = precision < 0 ? std::to_chars(buffer.data(), end, value, std::chars_format::fixed)
        : std::to_chars(buffer.data(), end, value, std::chars_format::fixed, precision);
    return std::string(buffer.data(), formatted.ptr).append(unit);
}

std::string jointRange(std::size_t joint) {
    const auto& limit = armJointLimits[joint - 1];
    return "J" + std::to_string(joint) + " " + std::string(limit.name) + " " +
           amountLabel(limit.minimum, "") + " to " + amountLabel(limit.maximum, " deg");
}

std::string coordinates(glm::vec2 position) {
    const auto [lat, lon] = Terrain::toMarsCoordinates(position);
    char text[48];
    std::snprintf(text, sizeof(text), "%.6f N %.6f E", lat, lon);
    return text;
}

std::string heading(float radians) {
    const int degrees = static_cast<int>(std::lround(glm::degrees(radians)));
    return std::to_string((degrees % 360 + 360) % 360) + "deg";
}

std::vector<std::string_view> split(std::string_view line) {
    std::vector<std::string_view> words;
    while (!line.empty()) {
        const auto start = line.find_first_not_of(' ');
        if (start == std::string_view::npos) break;
        line.remove_prefix(start);
        const auto space = line.find(' ');
        words.push_back(line.substr(0, space));
        if (space == std::string_view::npos) break;
        line.remove_prefix(space);
    }
    return words;
}

std::optional<float> measure(Arguments args, std::string_view unit, float maximum,
                             std::optional<float> defaultValue = {}, bool positive = true) {
    if (args.empty()) return defaultValue;
    if (args.size() > 2 || (args.size() == 2 && args.back() != unit)) return {};
    const auto value = args.front();
    float number = 0.0f;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, number, std::chars_format::fixed);
    if (parsed.ec != std::errc{} || !std::isfinite(number) || (positive && number <= 0.0f) ||
        std::abs(number) > maximum) return {};
    if (parsed.ptr != end && (std::string_view(parsed.ptr, end) != unit || args.size() != 1)) return {};
    return number;
}

std::optional<std::size_t> indexNumber(std::string_view text) {
    std::size_t value = 0;
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, value);
    if (parsed.ec != std::errc{} || parsed.ptr != end || value == 0) return {};
    return value;
}

std::optional<double> coordinate(Arguments& args, std::string_view hemisphere) {
    if (args.empty()) return {};
    const auto value = args.front();
    args = args.subspan(1);
    double number = 0.0;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, number, std::chars_format::fixed);
    if (parsed.ec != std::errc{} || !std::isfinite(number)) return {};
    const std::string_view suffix(parsed.ptr, end);
    if (!suffix.empty() && suffix != hemisphere) return {};
    if (suffix.empty() && !args.empty() && args.front() == hemisphere) args = args.subspan(1);
    return number;
}
}

CommandConsole::CommandConsole(const ConsoleSettings& settings)
    : settings_(settings), defaultMoveText_(amountLabel(settings.defaultMoveMeters, "m")),
      defaultTurnText_(amountLabel(settings.defaultTurnDegrees, "deg")),
      defaultTiltText_(amountLabel(settings.defaultTiltDegrees, "deg")),
      log_{"Type help or start with move forward " + defaultMoveText_ + "."} {}

void CommandConsole::insert(unsigned int codepoint) {
    if (codepoint >= 'A' && codepoint <= 'Z') {
        codepoint += 'a' - 'A';
    }
    if (input_.size() < maxInput && ((codepoint >= 'a' && codepoint <= 'z') ||
        (codepoint >= '0' && codepoint <= '9') || codepoint == ' ' || codepoint == '.' || codepoint == '-')) {
        input_.insert(caret_, 1, static_cast<char>(codepoint));
        ++caret_;
    }
}

void CommandConsole::erasePrevious() {
    if (caret_ > 0) {
        input_.erase(--caret_, 1);
    }
}

void CommandConsole::eraseNext() {
    if (caret_ < input_.size()) {
        input_.erase(caret_, 1);
    }
}

void CommandConsole::moveCaret(int direction) {
    if (direction < 0 && caret_ > 0) {
        --caret_;
    } else if (direction > 0 && caret_ < input_.size()) {
        ++caret_;
    }
}

void CommandConsole::moveToEdge(bool end) {
    caret_ = end ? input_.size() : 0;
}

std::size_t CommandConsole::wordStart() const {
    const auto space = caret_ > 0 ? input_.rfind(' ', caret_ - 1) : std::string::npos;
    return space == std::string::npos ? 0 : space + 1;
}

ConsoleView CommandConsole::view() const {
    const auto end = log_.size() - scrollOffset_;
    const auto rows = std::min(consoleRows, end);
    ConsoleView result{input_, caret_, std::span(log_).subspan(end - rows, rows), {},
                       "Type help or start with move forward " + defaultMoveText_, scrollOffset_};
    const auto start = wordStart();
    const auto words = split(std::string_view(input_).substr(0, start));
    const auto prefix = std::string_view(input_).substr(start, caret_ - start);
    const auto command = words.empty() ? prefix : words.front();
    const auto topic = std::ranges::find(topics, command, &Topic::name);
    if (topic != std::end(topics)) result.guide = topic->usage;
    decltype(result.suggestions) options{};
    static_assert(std::size(topics) <= options.size());
    if (words.empty() || (command == "help" && words.size() == 1)) {
        std::ranges::transform(topics, options.begin(), &Topic::name);
    } else if (command == "move") {
        result.guide = "Default distance is " + defaultMoveText_ + ". move goes forward";
        if (words.size() == 1) options = {"forward", "backward", defaultMoveText_};
        if (words.size() == 2 && (words[1] == "forward" || words[1] == "backward")) {
            options = {defaultMoveText_, settings_.maxMoveMeters >= 40.0f ? "40m" : "",
                       settings_.maxMoveMeters >= 100.0f ? "100m" : ""};
        }
    } else if (command == "turn" || command == "camera" || command == "mast") {
        if (words.size() == 1) {
            if (command == "turn") options = {"right", "left", "up", "down", "to"};
            else if (command == "mast") std::ranges::copy(mastCommands, options.begin());
            else options = {"mast", "front", "rear", "debug", "watson", "arm", "left", "right", "up", "down", "status",
                            "reset", "stop", "heading", "target", "track", "zoom"};
        } else if (words.size() == 2) {
            const auto action = words[1];
            if (isTiltDirection(action)) {
                options = {defaultTiltText_, settings_.maxAngleDegrees >= 30.0f ? "30deg" : "",
                           settings_.maxAngleDegrees >= 45.0f ? "45deg" : ""};
            } else if (action == "left" || action == "right") {
                options = {defaultTurnText_, settings_.maxAngleDegrees >= 90.0f ? "90deg" : "",
                           settings_.maxAngleDegrees >= 180.0f ? "180deg" : ""};
            } else if ((command == "turn" && action == "to") || (command == "camera" && action == "heading")) {
                options = {"0deg", "90deg", "180deg", "270deg"};
            } else if (command == "camera" && action == "track") options = {"on", "off"};
            else if (command == "camera" && action == "zoom") options = {"0.5", "1", "2", "4", "8", "16"};
        }
    } else if (command == "goto" || command == "distance") {
        if (words.size() == 1) options = {"home", "18.44500"};
        if (words.size() == 2 || (words.size() == 3 && words[2] == "n")) options = {"77.45120"};
    } else if (command == "arm") {
        if (words.size() == 1) std::ranges::copy(armCommands, options.begin());
        if (words.size() == 2 && words[1] == "joint") options = {"1", "2", "3", "4", "5"};
        if (words.size() == 3 && words[1] == "joint") {
            if (const auto joint = indexNumber(words[2]); joint && *joint <= roverArmJointCount) {
                result.guide = jointRange(*joint) + " from home";
                const auto& limit = armJointLimits[*joint - 1];
                options = {"0deg", limit.maximum >= 15 ? "15deg" : "", limit.minimum <= -15 ? "-15deg" : ""};
            }
        }
    } else if (words.size() == 1) {
        if (command == "route") options = {"add", "start", "clear"};
        if (command == "waypoint") options = {"add", "list"};
        if (command == "speed") options = {"reset"};
    }
    std::size_t index = 0;
    for (const auto option : options) {
        if (!option.empty() && option.starts_with(prefix) && std::ranges::find(result.suggestions, option) == result.suggestions.end()) {
            result.suggestions[index++] = option;
        }
    }
    return result;
}

void CommandConsole::browseHistory(int direction) {
    const auto end = history_.size();
    if (direction < 0 && historyIndex_ > 0) {
        if (historyIndex_ == end) {
            historyDraft_ = input_;
            historyDraftCaret_ = caret_;
        }
        --historyIndex_;
    } else if (direction > 0 && historyIndex_ < end) {
        ++historyIndex_;
    } else {
        return;
    }

    if (historyIndex_ == end) {
        input_ = std::move(historyDraft_);
        caret_ = historyDraftCaret_;
    } else {
        input_ = history_[historyIndex_];
        caret_ = input_.size();
    }
}

void CommandConsole::complete() {
    const auto option = view().suggestions.front();
    if (option.empty()) {
        return;
    }
    const auto start = wordStart();
    const auto space = input_.find(' ', caret_);
    const auto end = space == std::string::npos ? input_.size() : space;
    if (input_.size() - (end - start) + option.size() + 1 <= maxInput) {
        input_.replace(start, end - start, option);
        caret_ = start + option.size();
        if (caret_ == input_.size()) input_ += ' ';
        ++caret_;
    }
}

void CommandConsole::append(std::string message) {
    scrollOffset_ = 0;
    if (log_.size() == maxLog) {
        log_.erase(log_.begin());
    }
    log_.push_back(std::move(message));
}

void CommandConsole::scroll(int lines) {
    const auto maximum = static_cast<int>(log_.size() - std::min(log_.size(), consoleRows));
    scrollOffset_ = std::clamp(static_cast<int>(scrollOffset_) + lines, 0, maximum);
}

void CommandConsole::report(RoverOrderResult result, std::string message) {
    if (result == RoverOrderResult::accepted) append(std::move(message));
    else append(std::string(orderError(result)));
}

void CommandConsole::reportRouteFailure(std::size_t point) {
    append("Route stopped. Could not reach point " + std::to_string(point) + ".");
}

void CommandConsole::reportArmObstacle(ArmObstacle obstacle) {
    if (obstacle == ArmObstacle::body) append("Arm stopped before contact with the rover.");
    if (obstacle == ArmObstacle::terrain) append("Arm stopped before contact with terrain.");
}

void CommandConsole::help(std::string_view topic) {
    if (topic.empty()) {
        append("move turn goto speed pause resume stop estop reset");
        append("status position heading distance waypoint route");
        append("camera mast arm clear history help");
        append("Type help followed by a command, e.g. help camera.");
        return;
    }
    const auto found = std::ranges::find(topics, topic, &Topic::name);
    if (found == std::end(topics)) {
        append("Unknown topic. Type help for a list.");
        return;
    }
    append(std::string(found->usage));
    if (topic == "camera") {
        append("camera watson or camera arm. Aim with arm joint.");
        append("Mast/debug only. camera left/right 30deg / camera up/down 15deg");
        append("Mast pan -181 to 181 deg. Tilt -87 to 91 deg.");
        append("Front and rear Hazcams are fixed to the chassis.");
        append("camera reset / stop / status / zoom 0.5 to 16. Point uses wheel.");
        append("A connected zoom axis overrides wheel and terminal zoom.");
        append("Mast only. camera heading 270deg / target / track on/off");
        append("target aims once. track follows the active destination.");
        append("Use mast commands to move the mast from any view.");
    } else if (topic == "mast") {
        append("Move the mast without switching views. Try camera debug.");
        append("Pan limits -181 to 181 deg. Tilt limits -87 to 91 deg.");
        append("mast stop holds the current angles. mast status shows them.");
        append("mast reset restores the initial angles and mast zoom.");
    } else if (topic == "arm") {
        append("Deploy at rest. arm limits lists angles from home.");
        append("arm joint 3 60deg sets the elbow to 60 deg from home.");
        append("Arm stops before contact. Check arm status and back away.");
        append("home returns to deployed pose. Stow before driving.");
    } else if (topic == "move") {
        append("Default forward " + defaultMoveText_ + ". Max " + amountLabel(settings_.maxMoveMeters, "m") + ".");
    } else if (topic == "turn") {
        append("Default right " + defaultTurnText_ + ". Mast up/down " + defaultTiltText_ + ".");
        append("turn to uses compass degrees. North 0, east 90.");
    } else if (topic == "goto") {
        append("goto alone returns to spawn. Use waypoint list for IDs.");
    } else if (topic == "route") {
        append("Add IDs or coordinates in order, then route start.");
        append("Shift click in Point adds a point. Click replaces the route.");
        append("Pass within 1m of intermediate points. Stop at the last.");
    } else if (topic == "waypoint") {
        append("Use goto 1 or route add 1. Points last for this session.");
    }
}

RoverCamera CommandConsole::cameraCommand(Arguments words, Rover& rover, RoverCamera active) {
    const bool mast = words.front() == "mast";
    const auto camera = mast ? RoverCamera::mast : active;
    const auto args = words.subspan(1);
    const auto action = args.empty() ? std::string_view{} : args.front();
    if (mast && std::ranges::find(mastCommands, action) == mastCommands.end()) {
        append("Unknown mast command. Type help mast.");
        return active;
    }
    const auto selected = std::ranges::find(roverCameraNames, action == "arm" ? "watson" : action);
    if (!mast && args.size() == 1 && selected != roverCameraNames.end()) {
        if (*selected == "watson" && !rover.hasWatson()) {
            append("WATSON unavailable on this rover model.");
            return camera;
        }
        append("Camera set to " + std::string(*selected) + ".");
        return static_cast<RoverCamera>(selected - roverCameraNames.begin());
    }
    const auto send = [&](CameraOrder order, float value = 0.0f) {
        report(rover.commandCamera(camera, order, value), (mast ? "Mast " : "Camera ") + std::string(action) + " accepted.");
    };
    if (action == "left" || action == "right" || isTiltDirection(action)) {
        const bool tilt = isTiltDirection(action);
        const auto angle = measure(args.subspan(1), "deg", settings_.maxAngleDegrees,
                                   tilt ? settings_.defaultTiltDegrees : settings_.defaultTurnDegrees);
        if (!angle) append(mast ? "Invalid mast angle. Use mast left 30deg." : "Invalid camera angle. Use camera left 30deg.");
        else send(tilt ? CameraOrder::tilt : CameraOrder::pan,
                  glm::radians(action == "left" || action == "down" ? -*angle : *angle));
    } else if (action == "heading") {
        const auto angle = measure(args.subspan(1), "deg", 360.0f, {}, false);
        if (angle && *angle >= 0.0f) send(CameraOrder::heading, glm::radians(*angle));
        else append("Use camera heading 0 to 360 deg.");
    } else if (action == "zoom") {
        const auto zoom = measure(args.subspan(1), "x", cameraMaxZoom);
        if (zoom && *zoom >= cameraMinZoom) send(CameraOrder::zoom, *zoom);
        else append("Use camera zoom 0.5 to 16.");
    } else if (action == "track" && args.size() == 2 && (args[1] == "on" || args[1] == "off")) {
        send(CameraOrder::track, args[1] == "on" ? 1.0f : 0.0f);
    } else if (args.size() == 1 && action == "stop") send(CameraOrder::stop);
    else if (args.size() == 1 && action == "reset") send(CameraOrder::reset);
    else if (args.size() == 1 && action == "target") send(CameraOrder::target);
    else if (args.size() == 1 && action == "status") {
        const auto t = rover.telemetry(camera);
        if (camera == t.camera) {
            append(std::string(cameraName(camera)) + " heading " + heading(t.cameraYaw) + " pitch " +
                   amountLabel(glm::degrees(t.cameraPitch), "deg", 1) + " zoom " + amountLabel(t.zoom, "x"));
        }
        if (camera == RoverCamera::mast) {
            append("Mast pan " + amountLabel(glm::degrees(t.mastAngles.x), "deg", 1) +
                   " tilt " + amountLabel(glm::degrees(t.mastAngles.y), "deg", 1) +
                   (t.tracking ? " tracking on" : " tracking off"));
        }
    } else append(mast ? "Unknown mast command. Type help mast." : "Unknown camera command. Type help camera.");
    return active;
}

void CommandConsole::armCommand(Arguments args, Rover& rover) {
    const auto selected = args.empty() ? armCommands.end() : std::ranges::find(armCommands, args.front());
    if (selected == armCommands.end() || (*selected != "joint" && args.size() != 1)) {
        append("Unknown arm command. Type help arm.");
        return;
    }
    if (*selected == "limits") {
        append("Joint ranges from arm home. Obstacles can limit travel.");
        for (std::size_t joint = 1; joint <= roverArmJointCount; ++joint) append(jointRange(joint));
        return;
    }
    const auto order = static_cast<ArmOrder>(selected - armCommands.begin());
    RoverOrderResult result;
    if (order == ArmOrder::joint) {
        const auto joint = args.size() >= 3 ? indexNumber(args[1]) : std::nullopt;
        if (!joint || *joint > roverArmJointCount) {
            append(std::string(orderError(RoverOrderResult::invalidJoint)));
            return;
        }
        const auto& limit = armJointLimits[*joint - 1];
        const auto angle = measure(args.subspan(2), "deg", std::max(-limit.minimum, limit.maximum), {}, false);
        result = angle ? rover.commandArm(order, *joint, *angle) : RoverOrderResult::invalidJoint;
        if (result == RoverOrderResult::invalidJoint) {
            append("Use " + jointRange(*joint) + " from home.");
            return;
        }
    } else {
        result = rover.commandArm(order);
    }
    if (result != RoverOrderResult::accepted) {
        append(std::string(orderError(result)));
        return;
    }
    const auto arm = rover.armStatus();
    const auto percent = std::lround(100.0f * arm.progress);
    append(std::string("Arm ") + armLabels[static_cast<std::size_t>(arm.state)] + " " +
           std::to_string(percent) + (arm.adjusting ? "%. Adjusting joints." : "%."));
    if (order == ArmOrder::status && arm.progress == 1.0f) {
        std::string angles = "Joints 1-5 deg";
        for (const float angle : arm.angles) angles += " " + amountLabel(angle, "", 1);
        append(std::move(angles));
    }
    if (order == ArmOrder::status) reportArmObstacle(arm.obstacle);
}

void CommandConsole::navigation(Arguments args, Rover& rover, RoverCamera camera) {
    const auto command = args.front();
    args = args.subspan(1);
    const auto t = rover.telemetry(camera);
    if (command == "waypoint") {
        if (args.size() == 1 && args.front() == "list") {
            if (waypoints_.empty()) append("No saved waypoints.");
            for (std::size_t i = 0; i < waypoints_.size(); ++i) {
                append(std::to_string(i + 1) + ". " + coordinates(waypoints_[i]));
            }
            return;
        }
        if (args.empty() || args.front() != "add") {
            append("Use waypoint list or waypoint add with optional coordinates.");
            return;
        }
        if (waypoints_.size() >= maxWaypoints) {
            append("Waypoint list is full.");
            return;
        }
        args = args.subspan(1);
    } else if (command == "route") {
        if (args.empty()) {
            if (t.routeFailed) reportRouteFailure(t.routeIndex + 1);
            else if (t.destination) {
                const auto point = t.routeSize ? std::to_string(t.routeIndex + 1) + "/" + std::to_string(t.routeSize) : "move";
                append(std::string(t.paused ? "Paused " : "Active ") + point + " " + coordinates(*t.destination));
                append("Distance " + amountLabel(glm::length(*t.destination - t.position), "m", 2));
            } else if (t.routeSize) append("Ready. Use route start.");
            else append("No route.");
            const auto route = rover.route();
            for (std::size_t i = t.routeIndex; i < route.size(); ++i) {
                append(std::to_string(i + 1) + ". " + coordinates(route[i]));
            }
            return;
        }
        if (args.size() == 1 && args.front() == "start") {
            report(rover.startRoute(camera), "Route started.");
            return;
        }
        if (args.size() == 1 && args.front() == "clear") {
            rover.clearRoute();
            append("Route cleared.");
            return;
        }
        if (args.front() != "add" || args.size() == 1) {
            append("Use route add 1 or route add latitude longitude.");
            return;
        }
        args = args.subspan(1);
    }
    glm::vec2 point;
    if (args.empty() && command == "waypoint") point = t.position;
    else if ((args.empty() && command == "goto") || (args.size() == 1 && args.front() == "home")) {
        point = Terrain::spawnPosition;
    } else if (args.size() == 1 && command != "waypoint") {
        const auto index = indexNumber(args.front());
        if (!index || *index > waypoints_.size()) {
            append("Unknown waypoint. Use waypoint list.");
            return;
        }
        point = waypoints_[*index - 1];
    } else {
        const auto latitude = coordinate(args, "n");
        const auto longitude = coordinate(args, "e");
        if (!latitude || !longitude || !args.empty()) {
            append("Enter latitude and longitude, e.g. 18.44500 77.45120.");
            return;
        }
        const auto position = Terrain::fromMarsCoordinates({*latitude, *longitude});
        // Map labels round to five decimal places.
        constexpr double mapLimit = Terrain::halfSize + 0.30;
        if (std::abs(position.x) > mapLimit || std::abs(position.y) > mapLimit) {
            append("Coordinates outside the map.");
            return;
        }
        point = glm::vec2(position);
    }
    if (command == "waypoint") {
        waypoints_.push_back(point);
        append("Saved waypoint " + std::to_string(waypoints_.size()) + " " + coordinates(point));
    } else if (command == "route") {
        const auto result = rover.appendPoint(point);
        report(result, "Added route point " + std::to_string(rover.route().size()) + ".");
    } else if (command == "distance") {
        append("Distance " + amountLabel(glm::length(point - t.position), "m", 2));
    } else {
        report(rover.start({.kind = OrderKind::point, .point = point}, camera),
               point == Terrain::spawnPosition ? "Returning to the spawn point." : "Route accepted.");
    }
}

RoverCamera CommandConsole::submit(Rover& rover, RoverCamera camera) {
    const std::string line = std::exchange(input_, {});
    caret_ = 0;
    historyIndex_ = history_.size();
    historyDraft_.clear();
    const auto words = split(line);
    if (words.empty()) return camera;
    if (history_.size() == maxHistory) history_.erase(history_.begin());
    history_.push_back(line);
    historyIndex_ = history_.size();
    append("> " + line);
    const auto command = words.front();
    const auto args = Arguments(words).subspan(1);
    const auto action = args.empty() ? std::string_view{} : args.front();
    if (rover.manualArmActive()) {
        const bool cameraControl = (command == "camera" || command == "mast") && action != "status";
        const bool armControl = command == "arm" && action != "status" && action != "limits" && action != "stop";
        if (cameraControl || armControl || command == "move" || command == "turn" || command == "goto" ||
            command == "resume" || (command == "route" && !args.empty())) {
            append(std::string(orderError(RoverOrderResult::manualArmLocked)));
            return camera;
        }
        if (command == "camera" && rover.usingWatson()) {
            cameraCommand(words, rover, RoverCamera::watson);
            return camera;
        }
    }
    if (command == "camera" || command == "mast") return cameraCommand(words, rover, camera);
    if (command == "arm") {
        armCommand(args, rover);
    } else if (command == "goto" || command == "distance" || command == "waypoint" || command == "route") {
        navigation(words, rover, camera);
    } else if (command == "move") {
        const bool backward = action == "backward";
        const auto distance = measure(backward || action == "forward" ? args.subspan(1) : args,
                                      "m", settings_.maxMoveMeters, settings_.defaultMoveMeters);
        if (distance) report(rover.start({.kind = OrderKind::move, .amount = backward ? -*distance : *distance}, camera),
                             "Move accepted. Stops at the map edge.");
        else append("Use move, move 25m or move backward 10m.");
    } else if (command == "turn") {
        const bool tilt = isTiltDirection(action);
        const bool absolute = action == "to";
        const auto amount = args.empty() ? args : args.subspan(1);
        const auto angle = absolute ? measure(amount, "deg", 360.0f, {}, false)
            : measure(amount, "deg", settings_.maxAngleDegrees, tilt ? settings_.defaultTiltDegrees : settings_.defaultTurnDegrees);
        if (!angle || *angle < 0 || !(action.empty() || absolute || tilt || action == "left" || action == "right")) {
            append("Use turn left 45deg, turn to 270deg or turn up.");
        } else if (tilt && camera != RoverCamera::mast) {
            append("Select camera mast to adjust tilt.");
        } else {
            const auto kind = absolute ? OrderKind::heading : tilt ? OrderKind::tilt : OrderKind::turn;
            const auto radians = glm::radians(action == "left" || action == "down" ? -*angle : *angle);
            report(rover.start({.kind = kind, .amount = radians}, camera), tilt ? "Mast tilt accepted." : "Turn accepted.");
        }
    } else if (command == "speed") {
        if (args.empty()) {
            append("Speed " + amountLabel(rover.telemetry(camera).speed, "m/s", 2) +
                   " limit " + amountLabel(rover.speedLimit(), "m/s"));
        } else {
            const auto speed = args.size() == 1 && action == "reset"
                ? std::optional(rover.maxSpeed()) : measure(args, "", rover.maxSpeed());
            if (speed && rover.setSpeedLimit(*speed)) append("Autopilot limit " + amountLabel(*speed, "m/s"));
            else append("Use speed above 0 up to " + amountLabel(rover.maxSpeed(), "m/s") + " or speed reset.");
        }
    } else if (command == "help" && args.size() <= 1) {
        help(action);
    } else if (!args.empty()) {
        append("Unknown arguments. Type help for examples.");
    } else if (command == "estop") {
        rover.emergencyStop();
        append("Emergency stop active.");
    } else if (command == "reset") {
        if (!rover.emergencyLocked()) append("Emergency stop is not active.");
        else if (!rover.resetEmergencyStop()) append("Reset denied. Release CH8 first.");
        else append(rover.emergencyLocked() ? "Reset accepted. Finishing braking." : "Emergency stop cleared.");
    } else if (command == "stop") {
        report(rover.start({}, camera), "Braking.");
    } else if (command == "pause" || command == "resume") {
        const bool pause = command == "pause";
        if (rover.pause(pause)) append(pause ? "Drive paused." : "Drive resumed.");
        else append(pause ? "No active drive to pause." : "No paused drive.");
    } else if (command == "clear") {
        log_.clear();
    } else if (command == "history") {
        for (const auto& entry : history_) append(entry);
    } else if (command == "status" || command == "heading" || command == "position") {
        const auto t = rover.telemetry(camera);
        if (command != "heading") append(coordinates(t.position) + " height " + amountLabel(t.relativeAltitude, "m", 2));
        if (command != "position") append("Rover " + heading(t.yaw) + " camera " + heading(t.cameraYaw));
        if (command == "status") {
            const auto motion = t.emergency != EmergencyState::off && t.motion == RoverMotion::idle ? "stopped" :
                                t.paused ? "paused" : t.routeFailed ? "route failed" : motions[static_cast<std::size_t>(t.motion)];
            append(std::string(motion) + " " + amountLabel(t.speed, "m/s", 2) +
                   " limit " + amountLabel(rover.speedLimit(), "m/s"));
            if (t.destination) append("Target " + amountLabel(glm::length(*t.destination - t.position), "m", 2));
            append("Camera " + std::string(cameraName(t.camera)) + " arm " +
                   armLabels[static_cast<std::size_t>(rover.armStatus().state)]);
            if (t.emergency != EmergencyState::off) {
                append(t.stopSwitchActive ? "Emergency stop active. Release CH8 first." :
                       t.emergency == EmergencyState::releasing ? "Emergency stop. Finishing braking." :
                       "Emergency stop active. Type reset to unlock.");
            }
        }
    } else append("Unknown command. Type help for examples.");
    return camera;
}

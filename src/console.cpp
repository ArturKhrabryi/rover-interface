#include "console.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <utility>

#include <glm/trigonometric.hpp>

namespace {
constexpr std::size_t maxInput = 60;
constexpr std::size_t maxLog = 4;
constexpr std::size_t maxHistory = 100;
constexpr char cameraUsage[] = "camera mast/front/rear/debug";

bool isTiltDirection(std::string_view direction) {
    return direction == "up" || direction == "down";
}

std::string amountLabel(float value, std::string_view unit) {
    std::array<char, 64> buffer;
    const auto formatted = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, std::chars_format::fixed);
    std::string result(buffer.data(), formatted.ptr);
    return result.append(unit);
}

struct Words {
    std::array<std::string_view, 6> word{};
    std::size_t count = 0;
};

Words split(std::string_view line) {
    Words words;
    while (!line.empty() && words.count < words.word.size()) {
        const auto start = line.find_first_not_of(' ');
        if (start == std::string_view::npos) {
            break;
        }
        line.remove_prefix(start);
        const auto space = line.find(' ');
        words.word[words.count++] = line.substr(0, space);
        line.remove_prefix(space == std::string_view::npos ? line.size() : space);
    }
    return words;
}

std::optional<float> measure(const Words& words, std::string_view unit, float maximum, float defaultValue) {
    if (words.count < 3) return defaultValue;
    if (words.count > 4 || (words.count == 4 && words.word[3] != unit)) {
        return std::nullopt;
    }
    const auto value = words.word[2];
    float number = 0.0f;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, number, std::chars_format::fixed);
    if (parsed.ec != std::errc{} || !std::isfinite(number) || number <= 0.0f || number > maximum) {
        return std::nullopt;
    }
    const std::string_view suffix(parsed.ptr, end);
    if (!suffix.empty() && (suffix != unit || words.count == 4)) {
        return std::nullopt;
    }
    return number;
}

std::optional<double> coordinate(const Words& words, std::size_t& index, std::string_view hemisphere) {
    if (index >= words.count) return std::nullopt;
    const auto value = words.word[index++];
    double number = 0.0;
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, number, std::chars_format::fixed);
    if (parsed.ec != std::errc{} || !std::isfinite(number)) return std::nullopt;

    const std::string_view suffix(parsed.ptr, end);
    if (!suffix.empty() && suffix != hemisphere) return std::nullopt;
    if (suffix.empty() && index < words.count && words.word[index] == hemisphere) ++index;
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
    ConsoleView result{input_, caret_, log_, {}, "move forward " + defaultMoveText_ + " / goto 18.44500 77.45120 / camera debug"};
    const auto start = wordStart();
    const auto words = split(std::string_view(input_).substr(0, start));
    const auto prefix = std::string_view(input_).substr(start, caret_ - start);
    const auto command = words.count == 0 ? prefix : words.word[0];
    decltype(result.suggestions) options{};
    if (words.count == 0) {
        options = {"move", "turn", "goto", "stop", "help", "camera"};
    }
    if (command == "move") {
        result.guide = "Default distance is " + defaultMoveText_ + ". move goes forward";
        if (words.count == 1) options = {"forward", "backward"};
        if (words.count == 2) {
            options = {defaultMoveText_, settings_.maxMoveMeters >= 40.0f ? "40m" : "",
                       settings_.maxMoveMeters >= 100.0f ? "100m" : ""};
        }
    } else if (command == "turn") {
        const auto direction = words.count == 1 ? prefix : words.word[1];
        const bool tilt = isTiltDirection(direction);
        result.guide = tilt ? "Mast tilt defaults to " + defaultTiltText_
                            : "turn left/right " + defaultTurnText_ + ", up/down " + defaultTiltText_ + ". Default direction is right";
        if (words.count == 1) options = {"right", "left", "up", "down"};
        if (words.count == 2) {
            if (tilt) {
                options = {defaultTiltText_, settings_.maxAngleDegrees >= 30.0f ? "30deg" : "",
                           settings_.maxAngleDegrees >= 45.0f ? "45deg" : ""};
            } else {
                options = {defaultTurnText_, settings_.maxAngleDegrees >= 90.0f ? "90deg" : "",
                           settings_.maxAngleDegrees >= 180.0f ? "180deg" : ""};
            }
        }
    } else if (command == "goto") {
        result.guide = "goto alone returns to spawn, or enter latitude longitude";
        if (words.count == 1) options = {"18.44500"};
        if (words.count == 2 || (words.count == 3 && words.word[2] == "n")) options = {"77.45120"};
    } else if (command == "camera") {
        result.guide = cameraUsage;
        if (words.count == 1) std::ranges::copy(roverCameraNames, options.begin());
    } else if (command == "stop") {
        result.guide = "stop cancels the route and brakes";
    } else if (command == "help") {
        result.guide = "help shows command examples";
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
    if (log_.size() == maxLog) {
        log_.erase(log_.begin());
    }
    log_.push_back(std::move(message));
}

std::optional<ConsoleCommand> CommandConsole::submit(RoverCamera camera) {
    std::string line = std::exchange(input_, {});
    caret_ = 0;
    historyIndex_ = history_.size();
    historyDraft_.clear();
    const auto words = split(line);
    if (words.count == 0) {
        return std::nullopt;
    }
    if (history_.size() == maxHistory) history_.erase(history_.begin());
    history_.push_back(line);
    historyIndex_ = history_.size();
    append("> " + line);
    const auto command = words.word[0];
    const auto direction = words.word[1];
    if (command == "move") {
        const auto distance = measure(words, "m", settings_.maxMoveMeters, settings_.defaultMoveMeters);
        if (distance && (direction.empty() || direction == "forward" || direction == "backward")) {
            append("Move accepted. Stops at the map edge.");
            return RoverOrder{.kind = OrderKind::move, .amount = direction == "backward" ? -*distance : *distance};
        }
        append("Use move, move forward " + defaultMoveText_ + " or move backward.");
    } else if (command == "turn") {
        const bool tilt = isTiltDirection(direction);
        const auto angle = measure(words, "deg", settings_.maxAngleDegrees,
                                   tilt ? settings_.defaultTiltDegrees : settings_.defaultTurnDegrees);
        if (angle && (direction.empty() || tilt || direction == "left" || direction == "right")) {
            if (tilt && camera != RoverCamera::mast) {
                append("Select camera mast to adjust tilt.");
                return std::nullopt;
            }
            append(tilt ? "Mast tilt accepted." : "Turn accepted.");
            return RoverOrder{.kind = tilt ? OrderKind::tilt : OrderKind::turn,
                              .amount = glm::radians(direction == "left" || direction == "down" ? -*angle : *angle)};
        }
        append("Use turn, turn left " + defaultTurnText_ + " or turn up.");
    } else if (command == "goto") {
        if (words.count == 1) {
            append("Returning to the spawn point.");
            return RoverOrder{.kind = OrderKind::point, .point = Terrain::spawnPosition};
        }
        std::size_t index = 1;
        const auto latitude = coordinate(words, index, "n");
        const auto longitude = coordinate(words, index, "e");
        if (!latitude || !longitude || index != words.count) {
            append("Use goto or goto 18.44500 77.45120.");
            return std::nullopt;
        }
        const auto position = Terrain::fromMarsCoordinates({*latitude, *longitude});
        // The map displays five decimal places, with up to 0.30 m of rounding.
        constexpr double mapLimit = Terrain::halfSize + 0.30;
        if (std::abs(position.x) > mapLimit || std::abs(position.y) > mapLimit) {
            append("Coordinates outside the map.");
            return std::nullopt;
        }
        append("Route accepted.");
        return RoverOrder{.kind = OrderKind::point, .point = glm::vec2(position)};
    } else if (command == "camera") {
        const auto selected = std::ranges::find(roverCameraNames, direction);
        if (words.count == 2 && selected != roverCameraNames.end()) {
            append("Camera set to " + std::string(*selected) + ".");
            return static_cast<RoverCamera>(selected - roverCameraNames.begin());
        }
        append(std::string("Use ") + cameraUsage + ".");
    } else if (words.count == 1 && command == "stop") {
        append("Braking.");
        return RoverOrder{.kind = OrderKind::stop};
    } else if (words.count == 1 && command == "help") {
        append("move forward/backward " + defaultMoveText_ + ", default direction forward");
        append("turn left/right " + defaultTurnText_ + ", up/down " + defaultTiltText_ + ", default right");
        append("goto returns to spawn / goto 18.44500 77.45120 / stop");
        append(cameraUsage);
    } else {
        append("Unknown command. Type help for examples.");
    }
    return std::nullopt;
}

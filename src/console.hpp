#pragma once

#include "console_settings.hpp"
#include "console_view.hpp"
#include "rover_types.hpp"

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/vec2.hpp>

class Rover;

class CommandConsole {
public:
    explicit CommandConsole(const ConsoleSettings& settings);
    void insert(unsigned int codepoint);
    void erasePrevious();
    void eraseNext();
    void moveCaret(int direction);
    void moveToEdge(bool end);
    void browseHistory(int direction);
    void complete();
    void scroll(int lines);
    RoverCamera submit(Rover& rover, RoverCamera camera);
    void reportRouteFailure(std::size_t point);
    void reportArmObstacle(ArmObstacle obstacle);
    ConsoleView view() const;

private:
    using Arguments = std::span<const std::string_view>;
    RoverCamera cameraCommand(Arguments words, Rover& rover, RoverCamera active);
    void armCommand(Arguments args, Rover& rover);
    void navigation(Arguments args, Rover& rover, RoverCamera camera);
    void help(std::string_view topic);
    void report(RoverOrderResult result, std::string message);
    void append(std::string message);
    std::size_t wordStart() const;

    const ConsoleSettings settings_;
    const std::string defaultMoveText_;
    const std::string defaultTurnText_;
    const std::string defaultTiltText_;
    std::string input_;
    std::size_t caret_ = 0;
    std::vector<std::string> history_;
    std::size_t historyIndex_ = 0;
    std::string historyDraft_;
    std::size_t historyDraftCaret_ = 0;
    std::vector<std::string> log_;
    std::size_t scrollOffset_ = 0;
    std::vector<glm::vec2> waypoints_;
};

#pragma once

#include "rover.hpp"

#include <array>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

using ConsoleCommand = std::variant<RoverOrder, RoverCamera>;

struct ConsoleView {
    std::string_view input;
    std::size_t caret;
    std::span<const std::string> log;
    std::array<std::string_view, 6> suggestions;
    std::string guide;
};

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
    std::optional<ConsoleCommand> submit(RoverCamera camera = RoverCamera::mast);
    ConsoleView view() const;

private:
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
};

#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>

inline constexpr std::size_t consoleRows = 10;

struct ConsoleView {
    std::string_view input;
    std::size_t caret;
    std::span<const std::string> log;
    std::array<std::string_view, 22> suggestions;
    std::string guide;
    std::size_t scrollOffset = 0;
};

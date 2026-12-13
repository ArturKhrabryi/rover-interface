#pragma once

#include "console_settings.hpp"
#include "radio_settings.hpp"
#include "rover_settings.hpp"

#include <filesystem>

struct Settings {
    RoverSettings rover;
    double frameRate;
    double maxFrameSeconds;
    RadioSettings radio;
    ConsoleSettings console;
};

Settings loadSettings(const std::filesystem::path& path);

#include "hud.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string_view>

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>

namespace {
constexpr int mapPixels = 256;
constexpr float margin = 14.0f;
constexpr float coordinateScale = 1.22f;
constexpr float coordinateTextHeight = 7.0f * coordinateScale;
constexpr float statusScale = 1.2f;
constexpr std::string_view pointHint = "CLICK GROUND/MAP  MMB LOOK";
constexpr glm::vec2 atlasSize{hud::atlasWidth, hud::atlasHeight};
constexpr glm::vec4 panel{0.012f, 0.012f, 0.012f, 0.50f};
constexpr glm::vec4 insetPanel{0.007f, 0.007f, 0.007f, 0.50f};
constexpr glm::vec4 activePanel{0.10f, 0.10f, 0.10f, 0.50f};
constexpr glm::vec4 border{0.0f, 0.0f, 0.0f, 0.42f};
constexpr glm::vec4 text{0.95f, 0.95f, 0.95f, 1.0f};
constexpr glm::vec4 muted{0.72f, 0.72f, 0.72f, 1.0f};
constexpr glm::vec4 minorTick{0.60f, 0.60f, 0.60f, 0.40f};
constexpr glm::vec4 shadow{0.015f, 0.015f, 0.015f, 0.90f};

struct Glyph {
    char character;
    std::array<unsigned, 7> rows;
};

constexpr std::array glyphs{
    Glyph{'0', {14, 17, 19, 21, 25, 17, 14}}, Glyph{'1', {4, 12, 4, 4, 4, 4, 14}},
    Glyph{'2', {14, 17, 1, 2, 4, 8, 31}}, Glyph{'3', {30, 1, 1, 14, 1, 1, 30}},
    Glyph{'4', {2, 6, 10, 18, 31, 2, 2}}, Glyph{'5', {31, 16, 16, 30, 1, 1, 30}},
    Glyph{'6', {14, 16, 16, 30, 17, 17, 14}}, Glyph{'7', {31, 1, 2, 4, 8, 8, 8}},
    Glyph{'8', {14, 17, 17, 14, 17, 17, 14}}, Glyph{'9', {14, 17, 17, 15, 1, 1, 14}},
    Glyph{'A', {14, 17, 17, 31, 17, 17, 17}}, Glyph{'C', {14, 17, 16, 16, 16, 17, 14}},
    Glyph{'B', {30, 17, 17, 30, 17, 17, 30}},
    Glyph{'D', {30, 17, 17, 17, 17, 17, 30}}, Glyph{'E', {31, 16, 16, 30, 16, 16, 31}},
    Glyph{'F', {31, 16, 16, 30, 16, 16, 16}}, Glyph{'G', {14, 17, 16, 23, 17, 17, 14}},
    Glyph{'H', {17, 17, 17, 31, 17, 17, 17}}, Glyph{'L', {16, 16, 16, 16, 16, 16, 31}},
    Glyph{'I', {14, 4, 4, 4, 4, 4, 14}}, Glyph{'K', {17, 18, 20, 24, 20, 18, 17}},
    Glyph{'M', {17, 27, 21, 21, 17, 17, 17}}, Glyph{'N', {17, 25, 21, 19, 17, 17, 17}},
    Glyph{'O', {14, 17, 17, 17, 17, 17, 14}}, Glyph{'Y', {17, 17, 10, 4, 4, 4, 4}},
    Glyph{'P', {30, 17, 17, 30, 16, 16, 16}}, Glyph{'R', {30, 17, 17, 30, 20, 18, 17}},
    Glyph{'S', {15, 16, 16, 14, 1, 1, 30}}, Glyph{'T', {31, 4, 4, 4, 4, 4, 4}},
    Glyph{'U', {17, 17, 17, 17, 17, 17, 14}}, Glyph{'V', {17, 17, 17, 17, 17, 10, 4}},
    Glyph{'W', {17, 17, 17, 21, 21, 27, 17}},
    Glyph{'m', {0, 0, 26, 21, 21, 21, 21}}, Glyph{'s', {0, 0, 15, 16, 14, 1, 30}},
    Glyph{'a', {0, 0, 14, 1, 15, 17, 15}}, Glyph{'b', {16, 16, 22, 25, 17, 17, 30}},
    Glyph{'c', {0, 0, 14, 17, 16, 17, 14}}, Glyph{'d', {1, 1, 13, 19, 17, 17, 15}},
    Glyph{'e', {0, 0, 14, 17, 31, 16, 14}}, Glyph{'f', {6, 9, 8, 28, 8, 8, 8}},
    Glyph{'g', {0, 15, 17, 17, 15, 1, 14}}, Glyph{'h', {16, 16, 22, 25, 17, 17, 17}},
    Glyph{'i', {4, 0, 12, 4, 4, 4, 14}}, Glyph{'j', {2, 0, 6, 2, 2, 18, 12}},
    Glyph{'k', {16, 16, 18, 20, 24, 20, 18}}, Glyph{'l', {12, 4, 4, 4, 4, 4, 14}},
    Glyph{'n', {0, 0, 22, 25, 17, 17, 17}}, Glyph{'o', {0, 0, 14, 17, 17, 17, 14}},
    Glyph{'p', {0, 0, 30, 17, 30, 16, 16}}, Glyph{'q', {0, 0, 15, 17, 15, 1, 1}},
    Glyph{'r', {0, 0, 22, 25, 16, 16, 16}}, Glyph{'t', {8, 8, 28, 8, 8, 9, 6}},
    Glyph{'u', {0, 0, 17, 17, 17, 19, 13}}, Glyph{'v', {0, 0, 17, 17, 17, 10, 4}},
    Glyph{'w', {0, 0, 17, 17, 21, 21, 10}}, Glyph{'x', {0, 0, 17, 10, 4, 10, 17}},
    Glyph{'y', {0, 0, 17, 17, 15, 1, 14}}, Glyph{'z', {0, 0, 31, 2, 4, 8, 31}},
    Glyph{'+', {0, 4, 4, 31, 4, 4, 0}}, Glyph{'-', {0, 0, 0, 31, 0, 0, 0}},
    Glyph{'.', {0, 0, 0, 0, 0, 12, 12}}, Glyph{'/', {1, 1, 2, 4, 8, 16, 16}},
    Glyph{'>', {0, 16, 8, 4, 8, 16, 0}}, Glyph{',', {0, 0, 0, 0, 0, 4, 8}},
    Glyph{'\xB0', {0, 12, 18, 12, 0, 0, 0}}, Glyph{'\xB2', {6, 9, 2, 4, 15, 0, 0}},
};

constexpr glm::ivec2 glyphOrigin(std::size_t index) {
    return {mapPixels + 2 + static_cast<int>(index % 8) * 16, 2 + static_cast<int>(index / 8) * 20};
}

struct Rect {
    float left;
    float top;
    float width;
    float height;
};

constexpr float labelWidth(std::string_view label, float scale) {
    return (static_cast<float>(label.size()) * 6.0f - 1.0f) * scale;
}

Rect telemetryBox() { return {margin, margin, 168.0f, 48.0f}; }
Rect headingBox(glm::vec2 extent) { return {extent.x * 0.5f - 144.0f, margin, 288.0f, 51.0f}; }
Rect fpsBox(glm::vec2 extent) { return {extent.x - margin - 82.0f, margin, 82.0f, 22.0f}; }
Rect mapBox(glm::vec2 extent) {
    constexpr float mapSide = 168.0f;
    return {extent.x - margin - mapSide, extent.y - margin - mapSide, mapSide, mapSide};
}
Rect coordinateBox(Rect map) {
    constexpr float width = labelWidth("00.00000 N  000.00000 E", coordinateScale);
    return {map.left + map.width - width, map.top - 15.0f, width + 1.0f, 11.0f};
}
Rect consoleBox(glm::vec2 extent) { return {margin, extent.y - 246.0f, 482.0f, 180.0f}; }
Rect controlButton(glm::vec2 extent, std::size_t index) {
    return {margin + static_cast<float>(index) * 88.0f, extent.y - margin - 26.0f, 82.0f, 26.0f};
}
Rect statusBox(glm::vec2 extent, std::string_view label = pointHint) {
    return {margin, extent.y - 60.0f, labelWidth(label, statusScale) + 12.0f, 15.0f};
}

std::size_t controlCount(DriveMode mode) { return mode == DriveMode::point ? 4 : 3; }

bool contains(Rect box, glm::vec2 point) {
    return point.x >= box.left && point.x < box.left + box.width && point.y >= box.top && point.y < box.top + box.height;
}

float canvasScale(glm::vec2 framebuffer) { return std::min(framebuffer.x / 1280.0f, framebuffer.y / 720.0f); }

struct Canvas {
    std::vector<hud::Vertex>& vertices;
    glm::vec2 extent;
    static constexpr glm::vec2 whiteTile{(atlasSize - glm::vec2(2.5f)) / atlasSize};

    void point(glm::vec2 position, glm::vec2 uv, glm::vec4 color) {
        vertices.push_back({2.0f * position / extent - glm::vec2(1.0f), uv, color});
    }

    void quad(Rect rect, glm::vec2 uvMin, glm::vec2 uvMax, glm::vec4 color) {
        const float right = rect.left + rect.width;
        const float bottom = rect.top + rect.height;
        point({rect.left, rect.top}, uvMin, color);
        point({right, rect.top}, {uvMax.x, uvMin.y}, color);
        point({right, bottom}, uvMax, color);
        point({rect.left, rect.top}, uvMin, color);
        point({right, bottom}, uvMax, color);
        point({rect.left, bottom}, {uvMin.x, uvMax.y}, color);
    }

    void fill(Rect rect, glm::vec4 color) { quad(rect, whiteTile, whiteTile, color); }

    void outline(Rect rect) {
        constexpr float width = 1.0f;
        fill({rect.left, rect.top, rect.width, width}, border);
        fill({rect.left, rect.top + rect.height - width, rect.width, width}, border);
        fill({rect.left, rect.top + width, width, rect.height - 2.0f * width}, border);
        fill({rect.left + rect.width - width, rect.top + width, width, rect.height - 2.0f * width}, border);
    }

    void tile(Rect rect, glm::vec4 color = panel) {
        fill(rect, color);
        outline(rect);
    }

    void triangle(glm::vec2 tip, glm::vec2 left, glm::vec2 right, glm::vec4 color) {
        point(tip, whiteTile, color);
        point(left, whiteTile, color);
        point(right, whiteTile, color);
    }

    void label(std::string_view value, float left, float top, float scale, glm::vec4 color) {
        for (const char character : value) {
            const auto glyph = std::ranges::find(glyphs, character, &Glyph::character);
            if (glyph != glyphs.end()) {
                const glm::vec2 origin(glyphOrigin(static_cast<std::size_t>(glyph - glyphs.begin())));
                quad({left, top, 5.0f * scale, 7.0f * scale}, origin / atlasSize,
                     (origin + glm::vec2(10.0f, 14.0f)) / atlasSize, color);
            }
            left += 6.0f * scale;
        }
    }

    void center(std::string_view value, float middle, float top, float scale, glm::vec4 color) {
        label(value, middle - labelWidth(value, scale) * 0.5f, top, scale, color);
    }

    void overlayLabel(std::string_view value, float left, float top, float scale, glm::vec4 color) {
        label(value, left + 1.0f, top + 1.0f, scale, {0.0f, 0.0f, 0.0f, 0.85f * color.a});
        label(value, left, top, scale, color);
    }
};

void drawTelemetry(Canvas& canvas, const RoverTelemetry& telemetry) {
    const Rect box = telemetryBox();
    const float rowHeight = box.height / 3.0f;
    char speed[24];
    char acceleration[24];
    char altitude[24];
    std::snprintf(speed, sizeof(speed), "%.1f", telemetry.speed);
    std::snprintf(acceleration, sizeof(acceleration), "%+.1f", telemetry.acceleration);
    std::snprintf(altitude, sizeof(altitude), "%+.1f", telemetry.relativeAltitude);
    const auto drawRow = [&](int row, std::string_view name, std::string_view value, std::string_view unit) {
        constexpr float valueScale = 1.48f;
        const float top = box.top + rowHeight * static_cast<float>(row);
        const float right = box.left + box.width - 41.0f;
        canvas.overlayLabel(name, box.left, top + 2.0f, 1.22f, muted);
        canvas.overlayLabel(value, right - labelWidth(value, valueScale), top + 1.0f, valueScale, text);
        canvas.overlayLabel(unit, right + 8.0f, top + 2.0f, 1.15f, muted);
    };
    drawRow(0, "SPEED", speed, "m/s");
    drawRow(1, "ACCEL", acceleration, "m/s\xB2");
    drawRow(2, "REL ALT", altitude, "m");
}

int wrapDegrees(int degrees) { return (degrees % 360 + 360) % 360; }

void drawFrameRate(Canvas& canvas, float framesPerSecond) {
    const Rect box = fpsBox(canvas.extent);
    canvas.overlayLabel("FPS", box.left + 7.0f, box.top + 7.0f, 1.2f, muted);
    char rate[12] = "--";
    if (framesPerSecond > 0.0f) {
        std::snprintf(rate, sizeof(rate), "%.1f", framesPerSecond);
    }
    constexpr float rateScale = 1.5f;
    canvas.overlayLabel(rate, box.left + 56.0f - labelWidth(rate, rateScale) * 0.5f, box.top + 6.0f, rateScale, text);
}

void drawHeading(Canvas& canvas, const RoverTelemetry& telemetry) {
    constexpr std::array directions{"N", "E", "S", "W"};
    constexpr float halfSpan = 60.0f;
    const Rect box = headingBox(canvas.extent);
    const float middle = box.left + box.width * 0.5f;
    const float baseline = box.top + 17.0f;
    const float heading = glm::degrees(telemetry.cameraYaw);
    canvas.fill({box.left, baseline + 1.0f, box.width, 1.0f}, border);
    canvas.fill({box.left, baseline, box.width, 1.0f}, minorTick);
    const int first = static_cast<int>(std::ceil((heading - halfSpan) / 5.0f)) * 5;
    for (int tick = first; tick <= heading + halfSpan; tick += 5) {
        const float offset = static_cast<float>(tick) - heading;
        const float tickX = middle + offset * (box.width / (2.0f * halfSpan));
        const float fade = glm::smoothstep(0.0f, 12.0f, halfSpan - std::abs(offset));
        const int angle = wrapDegrees(tick);
        const bool cardinal = angle % 90 == 0;
        const bool major = angle % 15 == 0;
        const float length = major ? 5.0f : 3.0f;
        auto color = major ? text : minorTick;
        color.a *= fade;
        canvas.fill({tickX - 0.5f, baseline - length, 1.0f, length}, color);
        if (cardinal) {
            constexpr float scale = 1.38f;
            const std::string_view direction = directions[angle / 90];
            canvas.overlayLabel(direction, tickX - labelWidth(direction, scale) * 0.5f, box.top, scale, color);
        }
    }
    canvas.fill({middle - 0.5f, baseline, 1.0f, 5.0f}, text);
    constexpr float readoutScale = 1.55f;
    char readout[8];
    std::snprintf(readout, sizeof(readout), "%03d%c", wrapDegrees(static_cast<int>(std::lround(heading))), '\xB0');
    canvas.overlayLabel(readout, middle - labelWidth(readout, readoutScale) * 0.5f, baseline + 7.0f, readoutScale, text);
    constexpr float cameraScale = 1.24f;
    const auto camera = "camera " + std::string(cameraName(telemetry.camera));
    canvas.overlayLabel(camera, middle - labelWidth(camera, cameraScale) * 0.5f, box.top + 39.0f, cameraScale, text);
}

void drawCoordinates(Canvas& canvas, glm::vec2 position, glm::vec2 anchor, bool centered) {
    const auto [latitude, longitude] = Terrain::toMarsCoordinates(position);
    char coordinates[32];
    std::snprintf(coordinates, sizeof(coordinates), "%08.5f N  %09.5f E", latitude, longitude);
    const float width = labelWidth(coordinates, coordinateScale);
    const float left = std::clamp(anchor.x - (centered ? 0.5f * width : width), margin, canvas.extent.x - margin - width);
    canvas.overlayLabel(coordinates, left, anchor.y, coordinateScale, text);
}

void drawMap(Canvas& canvas, const RoverTelemetry& telemetry, std::optional<glm::vec2> hoveredPoint) {
    const Rect map = mapBox(canvas.extent);
    const Rect coordinateStrip = coordinateBox(map);
    drawCoordinates(canvas, telemetry.position, {map.left + map.width, coordinateStrip.top}, false);

    canvas.quad(map, glm::vec2(0.5f) / atlasSize, glm::vec2(mapPixels - 0.5f) / atlasSize, glm::vec4(1.0f));

    const auto onMap = [&](glm::vec2 position) {
        return glm::vec2(map.left, map.top) + (position / Terrain::halfSize + 1.0f) * (map.width * 0.5f);
    };
    if (telemetry.destination) {
        const auto goal = onMap(*telemetry.destination);
        canvas.fill({goal.x - 4.0f, goal.y - 4.0f, 8.0f, 8.0f}, shadow);
        canvas.fill({goal.x - 2.0f, goal.y - 2.0f, 4.0f, 4.0f}, text);
    }
    const glm::vec2 marker = onMap(telemetry.position);
    const glm::vec2 direction{std::sin(telemetry.cameraYaw), -std::cos(telemetry.cameraYaw)};
    const glm::vec2 right{-direction.y, direction.x};
    canvas.triangle(marker + direction * 9.0f, marker - direction * 6.0f - right * 6.0f,
                    marker - direction * 6.0f + right * 6.0f, shadow);
    canvas.triangle(marker + direction * 7.0f, marker - direction * 4.0f - right * 4.0f,
                    marker - direction * 4.0f + right * 4.0f, text);
    if (hoveredPoint) {
        const auto cursor = onMap(*hoveredPoint);
        float top = cursor.y - coordinateTextHeight - 10.0f;
        if (top < coordinateStrip.top + coordinateStrip.height && top + coordinateTextHeight + 1.0f > coordinateStrip.top) {
            top = coordinateStrip.top - coordinateTextHeight - 4.0f;
        }
        drawCoordinates(canvas, *hoveredPoint, {cursor.x, top}, true);
    }
}

void drawConsole(Canvas& canvas, const ConsoleView& console) {
    const Rect box = consoleBox(canvas.extent);
    canvas.tile(box);
    canvas.label("COMMAND CONSOLE", box.left + 10.0f, box.top + 10.0f, 1.3f, text);
    float lineY = box.top + 29.0f;
    for (const auto& line : console.log) {
        canvas.label(line, box.left + 10.0f, lineY, 1.18f, line.starts_with('>') ? text : muted);
        lineY += 13.0f;
    }
    constexpr float inputScale = 1.2f;
    canvas.tile({box.left + 8.0f, box.top + 83.0f, box.width - 16.0f, 23.0f}, insetPanel);
    canvas.label(">", box.left + 14.0f, box.top + 90.0f, inputScale, muted);
    canvas.label(console.input, box.left + 28.0f, box.top + 90.0f, inputScale, text);
    canvas.fill({box.left + 28.0f + static_cast<float>(console.caret) * 6.0f * inputScale, box.top + 101.0f,
                 6.0f, 1.0f}, text);
    canvas.label(console.guide, box.left + 10.0f, box.top + 113.0f, 1.12f, muted);
    float optionX = box.left + 10.0f;
    for (std::size_t index = 0; index < console.suggestions.size(); ++index) {
        const auto option = console.suggestions[index];
        if (option.empty()) break;
        const float width = labelWidth(option, inputScale) + 12.0f;
        canvas.tile({optionX, box.top + 129.0f, width, 18.0f}, index == 0 ? activePanel : insetPanel);
        canvas.label(option, optionX + 6.0f, box.top + 134.0f, inputScale, index == 0 ? text : muted);
        optionX += width + 6.0f;
    }
    canvas.label("UP/DOWN HISTORY   TAB COMPLETE   ENTER RUN", box.left + 10.0f, box.top + 159.0f, 1.12f, muted);
}

void drawControls(Canvas& canvas, const RoverTelemetry& telemetry, const hud::Controls& controls) {
    constexpr std::array labels{"MANUAL", "TERMINAL", "POINT", "STOP"};
    const auto selected = static_cast<std::size_t>(controls.mode);
    for (std::size_t index = 0; index < controlCount(controls.mode); ++index) {
        const auto box = controlButton(canvas.extent, index);
        canvas.tile(box, index == selected ? activePanel : panel);
        canvas.center(labels[index], box.left + box.width * 0.5f, box.top + 8.0f, 1.35f, index == selected ? text : muted);
    }
    std::string_view status;
    switch (telemetry.motion) {
    case RoverMotion::braking: status = "BRAKING"; break;
    case RoverMotion::turning: status = "TURNING"; break;
    case RoverMotion::moving: status = "DRIVING"; break;
    case RoverMotion::idle:
        if (controls.mode == DriveMode::manual) status = "USB RADIO CONTROL";
        if (controls.mode == DriveMode::terminal) status = controls.console ? "READY" : "CLICK TERMINAL TO OPEN";
        if (controls.mode == DriveMode::point) status = controls.missedTerrain ? "NO TERRAIN HIT" : pointHint;
        break;
    }
    const auto box = statusBox(canvas.extent, status);
    canvas.tile(box);
    canvas.label(status, box.left + 6.0f, box.top + 3.0f, statusScale, text);
    if (controls.console) drawConsole(canvas, *controls.console);
}

std::size_t pixelOffset(int column, int row) { return (static_cast<std::size_t>(row) * hud::atlasWidth + column) * 4; }
}

std::vector<std::uint8_t> hud::buildAtlas(const Terrain& terrain) {
    std::vector<std::uint8_t> pixels(atlasWidth * atlasHeight * 4, 255);
    for (std::size_t alpha = 3; alpha < pixels.size(); alpha += 4) {
        pixels[alpha] = 0;
    }

    constexpr float step = 2.0f * Terrain::halfSize / mapPixels;
    const glm::vec3 sun = glm::normalize(Terrain::sunDirection);
    for (int row = 0; row < mapPixels; ++row) {
        for (int column = 0; column < mapPixels; ++column) {
            const float worldX = (static_cast<float>(column) + 0.5f) * step - Terrain::halfSize;
            const float worldZ = (static_cast<float>(row) + 0.5f) * step - Terrain::halfSize;
            const float elevation = terrain.heightAt(worldX, worldZ);
            const float slopeX = terrain.heightAt(worldX - step, worldZ) - terrain.heightAt(worldX + step, worldZ);
            const float slopeZ = terrain.heightAt(worldX, worldZ - step) - terrain.heightAt(worldX, worldZ + step);
            const auto normal = glm::normalize(glm::vec3(slopeX, 1.6f * step, slopeZ));
            const float light = glm::dot(normal, sun);
            const float rock = glm::mix(0.24f, 0.64f, glm::smoothstep(-15.0f, 15.0f, elevation));
            auto hash = static_cast<std::uint32_t>(row * mapPixels + column) * 0x9E3779B1u;
            hash ^= hash >> 16;
            const float grain = (static_cast<float>(hash & 255u) / 255.0f - 0.5f) * 0.045f;
            const float shade = glm::clamp(rock * (0.76f + 0.49f * light) + grain, 0.0f, 1.0f);
            const auto offset = pixelOffset(column, row);
            std::fill_n(pixels.begin() + offset, 3, static_cast<std::uint8_t>(shade * 255.0f + 0.5f));
            pixels[offset + 3] = 255;
        }
    }

    for (std::size_t index = 0; index < glyphs.size(); ++index) {
        const auto origin = glyphOrigin(index);
        for (int row = 0; row < 14; ++row) {
            for (int column = 0; column < 10; ++column) {
                if (glyphs[index].rows[row / 2] & (1u << (4 - column / 2))) {
                    pixels[pixelOffset(origin.x + column, origin.y + row) + 3] = 255;
                }
            }
        }
    }
    for (int row = atlasHeight - 4; row < static_cast<int>(atlasHeight); ++row) {
        for (int column = atlasWidth - 4; column < static_cast<int>(atlasWidth); ++column) {
            pixels[pixelOffset(column, row) + 3] = 255;
        }
    }
    return pixels;
}

hud::ControlHit hud::hitTest(glm::vec2 framebuffer, glm::vec2 cursor, DriveMode mode, bool consoleOpen) {
    const float scale = canvasScale(framebuffer);
    const auto extent = framebuffer / scale;
    const auto point = cursor / scale;
    constexpr std::array buttons{ControlHit::manual, ControlHit::terminal, ControlHit::point, ControlHit::stop};
    for (std::size_t index = 0; index < controlCount(mode); ++index) {
        if (contains(controlButton(extent, index), point)) return buttons[index];
    }
    if ((consoleOpen && contains(consoleBox(extent), point)) || contains(telemetryBox(), point) ||
        contains(mapBox(extent), point) || contains(coordinateBox(mapBox(extent)), point) ||
        contains(fpsBox(extent), point) || contains(headingBox(extent), point) ||
        contains(statusBox(extent), point)) {
        return ControlHit::blocked;
    }
    return ControlHit::none;
}

std::optional<glm::vec2> hud::mapPoint(glm::vec2 framebuffer, glm::vec2 cursor) {
    const float scale = canvasScale(framebuffer);
    const Rect map = mapBox(framebuffer / scale);
    const auto point = cursor / scale;
    if (!contains(map, point)) {
        return std::nullopt;
    }
    const auto uv = (point - glm::vec2(map.left, map.top)) / glm::vec2(map.width, map.height);
    return (2.0f * uv - 1.0f) * Terrain::halfSize;
}

void hud::build(std::vector<Vertex>& vertices, glm::vec2 framebuffer, const RoverTelemetry& telemetry, float framesPerSecond,
                const Controls& controls) {
    vertices.clear();
    Canvas canvas{vertices, framebuffer / canvasScale(framebuffer)};
    drawTelemetry(canvas, telemetry);
    drawHeading(canvas, telemetry);
    drawFrameRate(canvas, framesPerSecond);
    drawMap(canvas, telemetry, controls.hoveredMapPoint);
    drawControls(canvas, telemetry, controls);
}

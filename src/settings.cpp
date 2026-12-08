#include "settings.hpp"
#include "terrain.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
constexpr double positive = 0.000001f;
constexpr double belowOne = 0.999999f;
constexpr double belowVertical = std::numbers::pi_v<float> / 2.0f - 0.0001f;

struct Field {
    std::string_view key;
    std::variant<float*, double*, int*> target;
    double minimum = -1'000'000.0;
    double maximum = 1'000'000.0;
    std::size_t line = 0;
};

std::string_view trim(std::string_view text) {
    constexpr std::string_view whitespace = " \t\r\n";
    const auto first = text.find_first_not_of(whitespace);
    if (first == std::string_view::npos) return {};
    return text.substr(first, text.find_last_not_of(whitespace) - first + 1);
}

[[noreturn]] void configError(const std::filesystem::path& path, std::size_t line, std::string_view message) {
    auto location = path.string();
    if (line != 0) location += ':' + std::to_string(line);
    throw std::runtime_error(location + " - " + std::string(message));
}

void readNumber(const std::filesystem::path& path, std::size_t line, Field& field, std::string_view input) {
    if (input.starts_with('+') && !input.starts_with("+-")) input.remove_prefix(1);
    std::visit([&](auto* target) {
        using Number = std::remove_pointer_t<decltype(target)>;
        Number value{};
        if (input.empty()) configError(path, line, "Missing value for " + std::string(field.key));
        const auto end = input.data() + input.size();
        const auto parsed = std::from_chars(input.data(), end, value);
        if (parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(value)) {
            configError(path, line, "Invalid number for " + std::string(field.key));
        }
        if (value < field.minimum || value > field.maximum) {
            configError(path, line, std::string(field.key) + " must be between " + std::to_string(field.minimum)
                                      + " and " + std::to_string(field.maximum));
        }
        *target = value;
    }, field.target);
    field.line = line;
}
}

std::filesystem::path executableDirectory() {
#ifdef _WIN32
    std::array<wchar_t, 32768> buffer;
    const auto length = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (length == 0 || length >= buffer.size()) {
        throw std::runtime_error("Could not locate the application on disk");
    }
    const std::filesystem::path executable(std::wstring_view(buffer.data(), length));
#else
    const auto executable = std::filesystem::read_symlink("/proc/self/exe");
#endif
    return executable.parent_path();
}

Settings loadSettings(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) configError(path, 0, "Could not open configuration beside the executable");

    Settings settings{};
    auto& [physics, drive, autopilot, camera] = settings.rover;
    auto& radio = settings.radio;
    auto& console = settings.console;
    const float maxEdgeMargin = Terrain::halfSize - std::max(std::abs(Terrain::spawnPosition.x), std::abs(Terrain::spawnPosition.y));
    auto fields = std::to_array<Field>({
        {"simulation.frame_rate_hz", &settings.frameRate, positive, 1000},
        {"simulation.max_frame_seconds", &settings.maxFrameSeconds, positive, 1},
        {"simulation.physics_step_hz", &physics.stepHz, 1, 1000},
        {"physics.gravity_mps2", &physics.gravity, 0},
        {"physics.contact_solver_iterations", &physics.solverIterations, 1, 128},
        {"physics.wheel_friction", &physics.wheelFriction, 0},
        {"physics.chassis_friction", &physics.chassisFriction, 0},
        {"physics.contact_correction_fraction", &physics.contactCorrectionFraction, 0, 1},
        {"physics.max_contact_separation_speed_mps", &physics.maxSeparationSpeed, 0},
        {"physics.map_edge_margin_m", &physics.mapEdgeMargin, 0, maxEdgeMargin},
        {"suspension.droop_m", &physics.suspensionDroop, positive},
        {"suspension.bump_m", &physics.suspensionBump, 0},
        {"suspension.damping_per_s", &physics.suspensionDamping, 0},
        {"suspension.min_contact_alignment", &physics.minimumContactAlignment, positive, belowOne},
        {"chassis.center_of_mass_height_m", &physics.centerOfMassHeight},
        {"chassis.inertia_x_m2", &physics.inertiaX, positive},
        {"chassis.inertia_y_m2", &physics.inertiaY, positive},
        {"chassis.inertia_z_m2", &physics.inertiaZ, positive},
        {"chassis.wheel_inertia_ratio", &physics.wheelInertiaRatio, positive},
        {"chassis.collision_half_width_m", &physics.hullHalfWidth, positive},
        {"chassis.collision_bottom_m", &physics.hullBottom},
        {"chassis.collision_top_m", &physics.hullTop},
        {"drive.motor_acceleration_mps2", &drive.motorAcceleration, 0},
        {"drive.brake_acceleration_mps2", &drive.brakeAcceleration, 0},
        {"drive.target_speed_limit_mps", &drive.targetSpeedLimit, positive},
        {"drive.wheel_rim_target_limit_mps", &drive.wheelRimTargetLimit, 0},
        {"drive.steering_rate_rad_s", &drive.steeringRate, 0},
        {"drive.pivot_steering_tolerance_rad", &drive.steeringAlignmentTolerance, positive},
        {"drive.max_curvature_per_m", &drive.maxCurvature, 0},
        {"drive.cornering_acceleration_mps2", &drive.corneringAcceleration, positive},
        {"drive.reverse_brake_threshold_mps", &drive.reverseBrakeThreshold, 0},
        {"autopilot.arrival_tolerance_m", &autopilot.arrivalTolerance, positive},
        {"autopilot.stop_speed_mps", &autopilot.stopSpeed, positive},
        {"autopilot.stop_yaw_rate_rad_s", &autopilot.stopYawRate, positive},
        {"autopilot.turn_tolerance_rad", &autopilot.turnTolerance, positive},
        {"autopilot.max_pivot_rate_rad_s", &autopilot.maxPivotRate, 0},
        {"autopilot.pivot_gain_per_s", &autopilot.pivotGain, positive},
        {"autopilot.route_reorient_angle_rad", &autopilot.routeReorientAngle, positive, std::numbers::pi_v<float>},
        {"autopilot.route_resume_angle_rad", &autopilot.routeResumeAngle, positive},
        {"autopilot.route_resume_yaw_rate_rad_s", &autopilot.routeResumeYawRate, positive},
        {"autopilot.move_finish_lookahead_m", &autopilot.moveFinishLookahead, 0},
        {"autopilot.min_lookahead_m", &autopilot.minLookahead, positive},
        {"autopilot.max_lookahead_m", &autopilot.maxLookahead, positive},
        {"autopilot.planned_deceleration_mps2", &autopilot.plannedDeceleration, positive},
        {"autopilot.slope_preview_distance_m", &autopilot.slopePreviewDistance, 0},
        {"autopilot.slope_sample_count", &autopilot.slopeSamples, 2, 128},
        {"autopilot.slope_speed_reduction", &autopilot.slopeSpeedReduction, 0},
        {"autopilot.approach_speed_gain_per_s", &autopilot.approachSpeedGain, positive},
        {"camera.vertical_fov_deg", &camera.verticalFovDegrees, 0.1f, 179.9f},
        {"camera.near_clip_m", &camera.nearClip, positive},
        {"camera.far_clip_m", &camera.farClip, positive},
        {"camera.mouse_sensitivity_rad_px", &camera.mouseSensitivity, 0},
        {"camera.mouse_max_lead_rad", &camera.mouseMaxLead, 0},
        {"camera.look_acceleration_rad_s2", &camera.lookAcceleration, 0},
        {"camera.max_yaw_rate_rad_s", &camera.maxYawRate, 0},
        {"camera.max_pitch_rate_rad_s", &camera.maxPitchRate, 0},
        {"camera.radio_look_rate_rad_s", &camera.radioLookSpeed, 0},
        {"camera.pitch_limit_rad", &camera.pitchLimit, 0, belowVertical},
        {"camera.mast_initial_pitch_rad", &camera.mastInitialPitch, -belowVertical, belowVertical},
        {"camera.hazard_initial_pitch_rad", &camera.hazardInitialPitch, -belowVertical, belowVertical},
        {"camera.debug_initial_pitch_rad", &camera.debugInitialPitch, -belowVertical, belowVertical},
        {"camera.debug_min_pitch_rad", &camera.debugMinPitch, -belowVertical, belowVertical},
        {"camera.debug_max_pitch_rad", &camera.debugMaxPitch, -belowVertical, belowVertical},
        {"camera.debug_fit_fraction", &camera.debugFitFraction, positive, 1},
        {"camera.debug_fit_padding_m", &camera.debugFitPadding, 0},
        {"camera.debug_side_offset", &camera.debugSideOffset},
        {"camera.debug_terrain_clearance_m", &camera.debugTerrainClearance, 0},
        {"camera.debug_terrain_samples", &camera.debugTerrainSamples, 1, 1024},
        {"radio.forward_axis", &radio.forwardAxis, 0},
        {"radio.steering_axis", &radio.steeringAxis, 0},
        {"radio.look_up_axis", &radio.lookUpAxis, 0},
        {"radio.look_right_axis", &radio.lookRightAxis, 0},
        {"radio.camera_axis", &radio.cameraAxis, 0},
        {"radio.forward_dead_zone", &radio.forwardDeadZone, 0, belowOne},
        {"radio.steering_dead_zone", &radio.steeringDeadZone, 0, belowOne},
        {"radio.look_dead_zone", &radio.lookDeadZone, 0, belowOne},
        {"radio.camera_switch_threshold", &radio.cameraSwitchThreshold, 0, belowOne},
        {"console.default_move_m", &console.defaultMoveMeters, positive},
        {"console.max_move_m", &console.maxMoveMeters, positive},
        {"console.default_turn_deg", &console.defaultTurnDegrees, positive},
        {"console.default_tilt_deg", &console.defaultTiltDegrees, positive},
        {"console.max_angle_deg", &console.maxAngleDegrees, positive},
    });

    std::string sectionPrefix;
    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(file, line)) {
        ++lineNumber;
        std::string_view entry(line);
        if (lineNumber == 1 && entry.starts_with("\xef\xbb\xbf")) entry.remove_prefix(3);
        entry = trim(entry.substr(0, entry.find_first_of(";#")));
        if (entry.empty()) continue;

        if (entry.front() == '[') {
            if (entry.back() != ']') configError(path, lineNumber, "Expected a section name in brackets");
            const auto section = trim(entry.substr(1, entry.size() - 2));
            sectionPrefix = std::string(section) + '.';
            if (std::ranges::none_of(fields, [&](const auto& field) { return field.key.starts_with(sectionPrefix); })) {
                configError(path, lineNumber, "Unknown section [" + std::string(section) + ']');
            }
            continue;
        }

        const auto equals = entry.find('=');
        if (sectionPrefix.empty() || equals == std::string_view::npos) {
            configError(path, lineNumber, "Expected key = value inside a section");
        }
        const auto key = sectionPrefix + std::string(trim(entry.substr(0, equals)));
        const auto field = std::ranges::find(fields, key, &Field::key);
        if (field == fields.end()) configError(path, lineNumber, "Unknown setting " + key);
        if (field->line != 0) configError(path, lineNumber, "Duplicate setting " + key);
        readNumber(path, lineNumber, *field, trim(entry.substr(equals + 1)));
    }
    if (file.bad() || !file.eof()) configError(path, 0, "Could not read configuration");
    for (const auto& field : fields) {
        if (field.line == 0) configError(path, 0, "Missing setting " + std::string(field.key));
    }

    const auto require = [&](bool valid, std::string_view key, std::string_view message) {
        if (valid) return;
        const auto field = std::ranges::find(fields, key, &Field::key);
        configError(path, field->line, std::string(key) + ' ' + std::string(message));
    };
    require(physics.gravity > 0.0f || physics.suspensionDamping > 0.0f, "suspension.damping_per_s",
            "must be positive when gravity is zero");
    require(physics.hullTop > physics.hullBottom, "chassis.collision_top_m", "must be above collision_bottom_m");
    require(autopilot.minLookahead <= autopilot.maxLookahead, "autopilot.min_lookahead_m", "must not exceed max_lookahead_m");
    require(autopilot.routeResumeAngle <= autopilot.routeReorientAngle, "autopilot.route_resume_angle_rad",
            "must not exceed route_reorient_angle_rad");
    require(camera.farClip > camera.nearClip, "camera.far_clip_m", "must be greater than near_clip_m");
    require(std::abs(camera.mastInitialPitch) <= camera.pitchLimit, "camera.mast_initial_pitch_rad", "must be within pitch_limit_rad");
    require(std::abs(camera.hazardInitialPitch) <= camera.pitchLimit, "camera.hazard_initial_pitch_rad", "must be within pitch_limit_rad");
    require(camera.debugMinPitch <= camera.debugMaxPitch, "camera.debug_min_pitch_rad", "must not exceed debug_max_pitch_rad");
    require(camera.debugMinPitch <= camera.debugInitialPitch && camera.debugInitialPitch <= camera.debugMaxPitch,
            "camera.debug_initial_pitch_rad", "must be between debug_min_pitch_rad and debug_max_pitch_rad");
    require(console.defaultMoveMeters <= console.maxMoveMeters, "console.default_move_m", "must not exceed max_move_m");
    require(console.defaultTurnDegrees <= console.maxAngleDegrees, "console.default_turn_deg", "must not exceed max_angle_deg");
    require(console.defaultTiltDegrees <= console.maxAngleDegrees, "console.default_tilt_deg", "must not exceed max_angle_deg");
    return settings;
}

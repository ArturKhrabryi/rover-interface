#pragma once

#include <optional>
#include <span>

struct RadioSettings {
    int forwardAxis;
    int steeringAxis;
    int lookUpAxis;
    int lookRightAxis;
    int cameraAxis = -1;
    int cameraMastButton = -1;
    int cameraFrontButton = -1;
    int cameraRearButton = -1;
    int emergencyStopOffButton = -1;
    int emergencyStopOnButton = -1;
    int armModeOffButton = -1;
    int armModeOnButton = -1;
    int armModifierButton = -1;
    int emergencyStopAxis = 7;
    float emergencyStopThreshold = 0.5f;
    int zoomAxis = 9;
    float forwardDeadZone;
    float steeringDeadZone;
    float lookDeadZone;
    float cameraSwitchThreshold;

    // A missing value means the switch has no unambiguous reading in this sample.
    std::optional<float> cameraSwitch(std::span<const float> axes, std::span<const unsigned char> buttons) const;
    std::optional<bool> stopSwitch(std::span<const float> axes, std::span<const unsigned char> buttons) const;
};

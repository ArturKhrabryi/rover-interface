#pragma once

#include <filesystem>

struct PhysicsSettings {
    float gravity;
    float stepHz;
    int solverIterations;
    float suspensionDroop;
    float suspensionBump;
    float suspensionDamping;
    float minimumContactAlignment;
    float wheelFriction;
    float chassisFriction;
    float contactCorrectionFraction;
    float maxSeparationSpeed;
    float wheelInertiaRatio;
    float inertiaX;
    float inertiaY;
    float inertiaZ;
    float centerOfMassHeight;
    float hullHalfWidth;
    float hullBottom;
    float hullTop;
    float mapEdgeMargin;
};

struct DriveSettings {
    float motorAcceleration;
    float brakeAcceleration;
    float targetSpeedLimit;
    float wheelRimTargetLimit;
    float steeringRate;
    float steeringAlignmentTolerance;
    float maxCurvature;
    float corneringAcceleration;
    float reverseBrakeThreshold;
};

struct AutopilotSettings {
    float arrivalTolerance;
    float stopSpeed;
    float stopYawRate;
    float turnTolerance;
    float maxPivotRate;
    float pivotGain;
    float routeReorientAngle;
    float routeResumeAngle;
    float routeResumeYawRate;
    float moveFinishLookahead;
    float minLookahead;
    float maxLookahead;
    float plannedDeceleration;
    float slopePreviewDistance;
    int slopeSamples;
    float slopeSpeedReduction;
    float approachSpeedGain;
};

struct CameraSettings {
    float verticalFovDegrees;
    float nearClip;
    float farClip;
    float mouseSensitivity;
    float mouseMaxLead;
    float lookAcceleration;
    float maxYawRate;
    float maxPitchRate;
    float radioLookSpeed;
    float pitchLimit;
    float mastInitialPitch;
    float hazardInitialPitch;
    float debugInitialPitch;
    float debugMinPitch;
    float debugMaxPitch;
    float debugFitFraction;
    float debugFitPadding;
    float debugSideOffset;
    float debugTerrainClearance;
    int debugTerrainSamples;
};

struct RoverSettings {
    PhysicsSettings physics;
    DriveSettings drive;
    AutopilotSettings autopilot;
    CameraSettings camera;
};

struct RadioSettings {
    int forwardAxis;
    int steeringAxis;
    int lookUpAxis;
    int lookRightAxis;
    int cameraAxis;
    float forwardDeadZone;
    float steeringDeadZone;
    float lookDeadZone;
    float cameraSwitchThreshold;
};

struct ConsoleSettings {
    float defaultMoveMeters;
    float maxMoveMeters;
    float defaultTurnDegrees;
    float defaultTiltDegrees;
    float maxAngleDegrees;
};

struct Settings {
    RoverSettings rover;
    double frameRate;
    double maxFrameSeconds;
    RadioSettings radio;
    ConsoleSettings console;
};

std::filesystem::path executableDirectory();
Settings loadSettings(const std::filesystem::path& path);

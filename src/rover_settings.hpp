#pragma once

#include <numbers>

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
    // Perseverance Remote Sensing Mast mechanical travel, relative to the rover.
    static constexpr float mastYawLimit = 181.0f * std::numbers::pi_v<float> / 180.0f;
    static constexpr float mastMinPitch = -87.0f * std::numbers::pi_v<float> / 180.0f;
    static constexpr float mastMaxPitch = 91.0f * std::numbers::pi_v<float> / 180.0f;

    float verticalFovDegrees;
    float nearClip;
    float farClip;
    float mouseSensitivity;
    float mouseMaxLead;
    float lookAcceleration;
    float maxYawRate;
    float maxPitchRate;
    float radioLookSpeed;
    float mastInitialPitch;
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

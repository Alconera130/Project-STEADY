#pragma once

#include <Arduino.h>

// Inverse kinematics for a Stewart platform whose servo shafts are radial and
// horizontal. All dimensions are millimetres; all angles in Pose are degrees.
class StewartKinematics {
public:
    static constexpr uint8_t kLegCount = 6;

    struct Vec3 {
        float x;
        float y;
        float z;
    };

    struct Pose {
        float x;
        float y;
        float z;
        float roll;
        float pitch;
        float yaw;
    };

    struct Solution {
        float hornAngleDeg[kLegCount];
        Vec3 hornJoint[kLegCount];
    };

    struct Geometry {
        Vec3 base[kLegCount];
        Vec3 platformHome[kLegCount];
        Vec3 hornReference[kLegCount];
        Vec3 platformCentreHome;
        float rodLengthMm;
        float hornLengthMm;
    };

    static Geometry defaultGeometry();

    explicit StewartKinematics(const Geometry &geometry);

    Pose homePose() const;
    void setServoCalibration(uint8_t leg, float trimDeg, float direction);
    bool solve(const Pose &pose, Solution &out) const;
    bool solveServoCommands(const Pose &pose, float output[kLegCount]) const;

private:
    static float wrapRadians(float value);
    void rebuild();
    int8_t branchAtHome(uint8_t leg) const;

    Geometry geometry_;
    Vec3 platformLocal_[kLegCount];
    float tangentX_[kLegCount];
    float tangentY_[kLegCount];
    float servoTrimDeg_[kLegCount];
    float servoDirection_[kLegCount];
    int8_t branchSign_[kLegCount];
};

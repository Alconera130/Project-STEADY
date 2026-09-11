#include "computations/StewartKinematics.h"

StewartKinematics::Geometry StewartKinematics::defaultGeometry() {
    Geometry g = {};

    g.base[0] = {45.68f, 56.68f, 23.0f};
    g.base[1] = {71.93f, 11.22f, 23.0f};
    g.base[2] = {26.25f, -67.90f, 23.0f};
    g.base[3] = {-26.25f, -67.90f, 23.0f};
    g.base[4] = {-71.93f, 11.22f, 23.0f};
    g.base[5] = {-45.68f, 56.68f, 23.0f};

    g.platformHome[0] = {11.25f, 71.53f, 143.44f};
    g.platformHome[1] = {67.57f, -26.02f, 143.44f};
    g.platformHome[2] = {56.32f, -45.51f, 143.44f};
    g.platformHome[3] = {-56.32f, -45.51f, 143.44f};
    g.platformHome[4] = {-67.57f, -26.02f, 143.44f};
    g.platformHome[5] = {-11.25f, 71.53f, 143.44f};

    g.hornReference[0] = {52.40f, 45.04f, 23.0f};
    g.hornReference[1] = {65.21f, 22.86f, 23.0f};
    g.hornReference[2] = {12.81f, -67.90f, 23.0f};
    g.hornReference[3] = {-12.81f, -67.90f, 23.0f};
    g.hornReference[4] = {-65.21f, 22.86f, 23.0f};
    g.hornReference[5] = {-52.40f, 45.04f, 23.0f};

    g.platformCentreHome = {0.0f, 0.0f, 143.44f};
    g.rodLengthMm = 130.0f;
    g.hornLengthMm = 13.44f;
    return g;
}

StewartKinematics::StewartKinematics(const Geometry &geometry) : geometry_(geometry) {
    rebuild();
}

StewartKinematics::Pose StewartKinematics::homePose() const {
    return {geometry_.platformCentreHome.x, geometry_.platformCentreHome.y,
            geometry_.platformCentreHome.z, 0.0f, 0.0f, 0.0f};
}

void StewartKinematics::setServoCalibration(uint8_t leg, float trimDeg, float direction) {
    if (leg >= kLegCount) return;
    servoTrimDeg_[leg] = trimDeg;
    servoDirection_[leg] = direction >= 0.0f ? 1.0f : -1.0f;
}

bool StewartKinematics::solve(const Pose &pose, Solution &out) const {
    const float d2r = DEG_TO_RAD;
    const float cr = cosf(pose.roll * d2r);
    const float sr = sinf(pose.roll * d2r);
    const float cp = cosf(pose.pitch * d2r);
    const float sp = sinf(pose.pitch * d2r);
    const float cy = cosf(pose.yaw * d2r);
    const float sy = sinf(pose.yaw * d2r);

    // Z-Y-X rotation matrix: yaw, then pitch, then roll.
    const float m00 = cy * cp;
    const float m01 = cy * sp * sr - sy * cr;
    const float m02 = cy * sp * cr + sy * sr;
    const float m10 = sy * cp;
    const float m11 = sy * sp * sr + cy * cr;
    const float m12 = sy * sp * cr - cy * sr;
    const float m20 = -sp;
    const float m21 = cp * sr;
    const float m22 = cp * cr;
    const float hornLength = geometry_.hornLengthMm;

    for (uint8_t i = 0; i < kLegCount; ++i) {
        const Vec3 &local = platformLocal_[i];
        const Vec3 platformJoint = {
            pose.x + m00 * local.x + m01 * local.y + m02 * local.z,
            pose.y + m10 * local.x + m11 * local.y + m12 * local.z,
            pose.z + m20 * local.x + m21 * local.y + m22 * local.z};

        const float qx = platformJoint.x - geometry_.base[i].x;
        const float qy = platformJoint.y - geometry_.base[i].y;
        const float qz = platformJoint.z - geometry_.base[i].z;
        const float tangentDistance = qx * tangentX_[i] + qy * tangentY_[i];
        const float verticalDistance = qz;
        const float k = (qx * qx + qy * qy + qz * qz + hornLength * hornLength -
                         geometry_.rodLengthMm * geometry_.rodLengthMm) /
                        (2.0f * hornLength);
        const float radius = sqrtf(tangentDistance * tangentDistance +
                                   verticalDistance * verticalDistance);

        if (radius < 1e-6f || fabsf(k) > radius + 0.002f) return false;

        const float phase = atan2f(verticalDistance, tangentDistance);
        const float delta = acosf(constrain(k / radius, -1.0f, 1.0f));
        const float hornAngle = wrapRadians(phase + branchSign_[i] * delta);

        out.hornAngleDeg[i] = hornAngle / d2r;
        out.hornJoint[i] = {
            geometry_.base[i].x + hornLength * tangentX_[i] * cosf(hornAngle),
            geometry_.base[i].y + hornLength * tangentY_[i] * cosf(hornAngle),
            geometry_.base[i].z + hornLength * sinf(hornAngle)};
    }

    return true;
}

bool StewartKinematics::solveServoCommands(const Pose &pose,
                                            float output[kLegCount]) const {
    Solution solution;
    if (!solve(pose, solution)) return false;

    for (uint8_t i = 0; i < kLegCount; ++i) {
        output[i] = servoTrimDeg_[i] + servoDirection_[i] * solution.hornAngleDeg[i];
    }
    return true;
}

float StewartKinematics::wrapRadians(float value) {
    while (value > PI) value -= TWO_PI;
    while (value <= -PI) value += TWO_PI;
    return value;
}

void StewartKinematics::rebuild() {
    for (uint8_t i = 0; i < kLegCount; ++i) {
        const float dx = geometry_.hornReference[i].x - geometry_.base[i].x;
        const float dy = geometry_.hornReference[i].y - geometry_.base[i].y;
        const float length = sqrtf(dx * dx + dy * dy);

        tangentX_[i] = dx / length;
        tangentY_[i] = dy / length;
        platformLocal_[i] = {
            geometry_.platformHome[i].x - geometry_.platformCentreHome.x,
            geometry_.platformHome[i].y - geometry_.platformCentreHome.y,
            geometry_.platformHome[i].z - geometry_.platformCentreHome.z};
        servoTrimDeg_[i] = 90.0f;
        servoDirection_[i] = 1.0f;
    }

    for (uint8_t i = 0; i < kLegCount; ++i) {
        branchSign_[i] = branchAtHome(i);
    }
}

int8_t StewartKinematics::branchAtHome(uint8_t leg) const {
    const float qx = geometry_.platformHome[leg].x - geometry_.base[leg].x;
    const float qy = geometry_.platformHome[leg].y - geometry_.base[leg].y;
    const float qz = geometry_.platformHome[leg].z - geometry_.base[leg].z;
    const float tangentDistance = qx * tangentX_[leg] + qy * tangentY_[leg];
    const float hornLength = geometry_.hornLengthMm;
    const float k = (qx * qx + qy * qy + qz * qz + hornLength * hornLength -
                     geometry_.rodLengthMm * geometry_.rodLengthMm) /
                    (2.0f * hornLength);
    const float phase = atan2f(qz, tangentDistance);
    const float delta = acosf(constrain(
        k / sqrtf(tangentDistance * tangentDistance + qz * qz), -1.0f, 1.0f));

    return fabsf(wrapRadians(phase + delta)) <= fabsf(wrapRadians(phase - delta)) ? 1 : -1;
}

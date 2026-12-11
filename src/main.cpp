#include <Arduino.h>
#include <esp_system.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <strings.h>
#include <string.h>
#include <stdlib.h>

#include "computations/StewartKinematics.h"
#include "indicators/TemperatureIndicatorAndAlarm.h"
#include "sensors/Lsm6ds3Imu.h"

constexpr uint8_t LEG_COUNT = 6;
constexpr int SERVO_PINS[LEG_COUNT] = {3, 2, 1, 20, 6, 4};
constexpr float SERVO_MIN_DEG = 0.0f;
constexpr float SERVO_MAX_DEG = 180.0f;

// GPIO0 is an ADC-capable pin and is intentionally kept free of the servos.
// NTC divider: 3.3 V -> 10 k fixed resistor -> GPIO0 -> NTC -> GND.
constexpr uint8_t NTC_PIN = 0;
constexpr uint8_t RGB_LED_PIN = 7; // WS2812 DI/DIN, not DO/DOUT.
constexpr uint8_t BUZZER_PIN = 10; // Passive buzzer + terminal.

// The LSM6DS3 shares the I2C bus only. Its pull-ups must go to 3.3 V.
constexpr int IMU_SDA_PIN = 8;
constexpr int IMU_SCL_PIN = 9;
constexpr uint8_t IMU_ADDRESS = 0x6B;

constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t PATTERN_TIME_MS = 1500;
constexpr float X_AMPLITUDE_MM = 8.0f;
constexpr float Y_AMPLITUDE_MM = 8.0f;
constexpr float HEAVE_AMPLITUDE_MM = 7.0f;
constexpr float ROLL_AMPLITUDE_DEG = 6.0f;
constexpr float PITCH_AMPLITUDE_DEG = 6.0f;
constexpr float YAW_AMPLITUDE_DEG = 5.0f;

// These tuning values are deliberately variables, not constexpr, so serial
// commands can change them without reflashing.  P is rate-to-angle gain in
// deg / (deg/s). Keep I and D at zero during first-pass rate damping.
struct PidTuning {
    float kp;
    float ki;
    float kd;
};

constexpr PidTuning DEFAULT_ROLL_PID  = {0.045f, 0.0f, 0.0f};
constexpr PidTuning DEFAULT_PITCH_PID = {0.035f, 0.0f, 0.0f};
constexpr PidTuning DEFAULT_YAW_PID   = {0.02f, 0.0f, 0.0f};
constexpr PidTuning DEFAULT_TRANSLATION_PID = {0.02f, 0.02f, 0.02f};

PidTuning rollTuning = DEFAULT_ROLL_PID;
PidTuning pitchTuning = DEFAULT_PITCH_PID;
PidTuning yawTuning = DEFAULT_YAW_PID;
PidTuning swayTuning = DEFAULT_TRANSLATION_PID;
PidTuning surgeTuning = DEFAULT_TRANSLATION_PID;
PidTuning heaveTuning = DEFAULT_TRANSLATION_PID;

// Keep corrections small while identifying each axis and control direction.
float maxDampCorrectionDeg = 5.0f;
float maxTranslationCorrectionMm = 10.0f;
constexpr float MAX_ALLOWED_DAMP_CORRECTION_DEG = 5.0f;
constexpr float MAX_ALLOWED_TRANSLATION_CORRECTION_MM = 10.0f;

constexpr float ACCEL_HIGHPASS_TIME_CONSTANT_S = 0.25f;

float rollDampSign = 1.0f;
float pitchDampSign = 1.0f;
float yawDampSign = 1.0f;
float swayDampSign = 1.0f;
float surgeDampSign = 1.0f;
float heaveDampSign = 1.0f;

// The IMU sees small noise even while stationary. Filtering and a deadband
// stop the servos chasing that noise; neither reduces a real, larger tremor.
float gyroFilterTimeConstantS = 0.020f;
float gyroDeadbandDps = 0.40f;
constexpr float MAX_GYRO_FILTER_TIME_CONSTANT_S = 0.25f;
constexpr float MAX_GYRO_DEADBAND_DPS = 10.0f;

struct LeakyVelocityState {
    float value = 0.0f;  // g·s; a short-lived velocity estimate
};

constexpr float TRANSLATION_VELOCITY_WASHOUT_S = 0.35f;
constexpr float MAX_TRANSLATION_VELOCITY_GS = 0.20f;

constexpr float GRAVITY_MM_PER_S2 = 9806.65f;
constexpr float GRAVITY_M_PER_S2 = 9.80665f;

// Body-frame vector from the end effector to the IMU. Assumes IMU axes match
// mechanism axes, +Z points up, and the sensor is centered in X/Y.
constexpr float IMU_OFFSET_X_M = 0.0f;
constexpr float IMU_OFFSET_Y_M = 0.0f;
constexpr float IMU_OFFSET_Z_M = -0.07227f;

LeakyVelocityState swayVelocity;
LeakyVelocityState surgeVelocity;
LeakyVelocityState heaveVelocity;

bool servoLimitsEnabled = true;

StewartKinematics::Geometry makeGeometry() {
    StewartKinematics::Geometry geometry = StewartKinematics::defaultGeometry();
    geometry.rodLengthMm = 130.0f;
    geometry.hornLengthMm = 13.44f;
    return geometry;
}

StewartKinematics platform(makeGeometry());
Servo servo[LEG_COUNT];
Lsm6ds3Imu imu;
TemperatureIndicatorAndAlarm temperatureIndicator(
    NTC_PIN, RGB_LED_PIN, BUZZER_PIN, 10000.0f, 10000.0f, 3435.0f);

struct RatePidState {
    float integral = 0.0f;
    float previousRate = 0.0f;
};

struct AccelPidState {
    float integral = 0.0f;
    float previousAccel = 0.0f;
};

struct HighPassState {
    float lowPass = 0.0f;
    bool initialized = false;
};

struct LowPassState {
    float value = 0.0f;
    bool initialized = false;
};

struct AngularRateState {
    float xRadS = 0.0f;
    float yRadS = 0.0f;
    float zRadS = 0.0f;
    bool initialized = false;
};

RatePidState rollPid;
RatePidState pitchPid;
RatePidState yawPid;
AccelPidState swayPid;
AccelPidState surgePid;
AccelPidState heavePid;
HighPassState accelXFilter;
HighPassState accelYFilter;
HighPassState accelZFilter;
LowPassState gyroXFilter;
LowPassState gyroYFilter;
LowPassState gyroZFilter;
AngularRateState angularRateState;

bool armed = false;
bool autoCycle = false;
bool dampingEnabled = false;
bool imuReady = false;
bool targetValid = false;
bool autoFaultReported = false;

uint8_t patternIndex = 0;
uint32_t patternStartedAt = 0;
uint32_t lastControlAt = 0;

StewartKinematics::Pose targetPose = {0, 0, 143.44f, 0, 0, 0};
char line[96];
size_t lineLength = 0;

void help() {
    Serial.println("ARM | OFF | HOME | AUTO | STOP | POSE x y z roll pitch yaw");
    Serial.println("DAMP ON|OFF|STATUS | LIMITS ON|OFF|STATUS | CALIMU | HELP");
    Serial.println("TEMP STATUS | TESTREMINDER");
    Serial.println("PID STATUS | PID <ROLL|PITCH|YAW|SWAY|SURGE|HEAVE> <P> <I> <D>");
    Serial.println("PID <axis> SIGN <-1|1> | PID MAXROT <deg> | PID MAXTRANS <mm>");
    Serial.println("PID FILTER <seconds> | PID DEADBAND <dps> | PID RESET | PID DEFAULT");
}

// User and mechanism translations have inverse signs in this particular build.
// Keep this transform separate from the general IK solver so hardware-specific
// coordinate convention changes do not alter the geometry calculation.
StewartKinematics::Pose toMechanismPose(const StewartKinematics::Pose &userPose) {
    const StewartKinematics::Pose home = platform.homePose();
    return {2.0f * home.x - userPose.x,
            2.0f * home.y - userPose.y,
            2.0f * home.z - userPose.z,
            userPose.roll, userPose.pitch, userPose.yaw};
}

bool moveTo(const StewartKinematics::Pose &userPose, bool report = true) {
    float command[LEG_COUNT];

    if (!platform.solveServoCommands(toMechanismPose(userPose), command)) {
        if (report) Serial.println("ERR: pose is kinematically unreachable");
        return false;
    }

    if (servoLimitsEnabled) {
        for (uint8_t i = 0; i < LEG_COUNT; ++i) {
            if (command[i] < SERVO_MIN_DEG || command[i] > SERVO_MAX_DEG) {
                if (report) {
                    Serial.printf("ERR: leg %u requests %.2f deg\n", i + 1, command[i]);
                }
                return false;
            }
        }
    }

    if (!armed) {
        if (report) Serial.println("ERR: outputs are off; type ARM first");
        return false;
    }

    for (uint8_t i = 0; i < LEG_COUNT; ++i) {
        servo[i].write(command[i]);
    }

    if (report) {
        Serial.print("OK:");
        for (uint8_t i = 0; i < LEG_COUNT; ++i) {
            Serial.printf(" %.2f", command[i]);
        }
        Serial.println();
    }
    return true;
}

bool poseHasValidServoCommands(const StewartKinematics::Pose &userPose) {
    float command[LEG_COUNT];
    if (!platform.solveServoCommands(toMechanismPose(userPose), command)) return false;

    if (servoLimitsEnabled) {
        for (uint8_t i = 0; i < LEG_COUNT; ++i) {
            if (command[i] < SERVO_MIN_DEG || command[i] > SERVO_MAX_DEG) return false;
        }
    }
    return true;
}

StewartKinematics::Pose interpolatePose(const StewartKinematics::Pose &from,
                                        const StewartKinematics::Pose &to,
                                        float fraction) {
    return {from.x + (to.x - from.x) * fraction,
            from.y + (to.y - from.y) * fraction,
            from.z + (to.z - from.z) * fraction,
            from.roll + (to.roll - from.roll) * fraction,
            from.pitch + (to.pitch - from.pitch) * fraction,
            from.yaw + (to.yaw - from.yaw) * fraction};
}

bool moveToBestDampedPose(const StewartKinematics::Pose &base,
                          const StewartKinematics::Pose &corrected) {
    if (moveTo(corrected, false)) return true;

    // Preserve as much of the measured counter-motion as the servo workspace
    // allows instead of dropping the whole correction after one failed IK.
    if (!poseHasValidServoCommands(base)) return false;

    float low = 0.0f;
    float high = 1.0f;
    StewartKinematics::Pose best = base;
    constexpr uint8_t SEARCH_STEPS = 10;
    for (uint8_t i = 0; i < SEARCH_STEPS; ++i) {
        const float fraction = (low + high) * 0.5f;
        const StewartKinematics::Pose candidate = interpolatePose(base, corrected, fraction);
        if (poseHasValidServoCommands(candidate)) {
            low = fraction;
            best = candidate;
        } else {
            high = fraction;
        }
    }
    return moveTo(best, false);
}

void resetPids() {
    rollPid = {};
    pitchPid = {};
    yawPid = {};
    swayPid = {};
    surgePid = {};
    heavePid = {};
    accelXFilter = {};
    accelYFilter = {};
    accelZFilter = {};
    gyroXFilter = {};
    gyroYFilter = {};
    gyroZFilter = {};
    angularRateState = {};
    swayVelocity = {};
    surgeVelocity = {};
    heaveVelocity = {};
}

float lowPassGyro(float input, LowPassState &state, float dt) {
    if (!state.initialized) {
        state.value = input;
        state.initialized = true;
        return input;
    }

    const float alpha = dt / (gyroFilterTimeConstantS + dt);
    state.value += alpha * (input - state.value);
    return state.value;
}

float ratePid(float rateDps, RatePidState &state, float kp, float ki, float kd,
              float sign, float dt) {
    if (fabsf(rateDps) < gyroDeadbandDps) rateDps = 0.0f;

    state.integral = constrain(state.integral + rateDps * dt, -50.0f, 50.0f);
    const float derivative = (rateDps - state.previousRate) / dt;
    state.previousRate = rateDps;
    const float correction = -sign * (kp * rateDps + ki * state.integral + kd * derivative);
    return constrain(correction, -maxDampCorrectionDeg, maxDampCorrectionDeg);
}

float highPassAccel(float accelG, HighPassState &state, float dt) {
    if (!state.initialized) {
        state.lowPass = accelG;
        state.initialized = true;
        return 0.0f;
    }

    const float alpha = dt / (ACCEL_HIGHPASS_TIME_CONSTANT_S + dt);
    state.lowPass += alpha * (accelG - state.lowPass);
    return accelG - state.lowPass;
}

void compensateAccelForImuOffset(float gyroXDps, float gyroYDps, float gyroZDps,
                                 float dt, float &accelXG, float &accelYG,
                                 float &accelZG) {
    constexpr float D2R = DEG_TO_RAD;
    const float omegaX = gyroXDps * D2R;
    const float omegaY = gyroYDps * D2R;
    const float omegaZ = gyroZDps * D2R;

    float alphaX = 0.0f;
    float alphaY = 0.0f;
    float alphaZ = 0.0f;
    if (angularRateState.initialized) {
        alphaX = (omegaX - angularRateState.xRadS) / dt;
        alphaY = (omegaY - angularRateState.yRadS) / dt;
        alphaZ = (omegaZ - angularRateState.zRadS) / dt;
    } else {
        angularRateState.initialized = true;
    }
    angularRateState.xRadS = omegaX;
    angularRateState.yRadS = omegaY;
    angularRateState.zRadS = omegaZ;

    // A sensor displaced by r measures a = a_effector + alpha×r + omega×(omega×r).
    const float tangentX = alphaY * IMU_OFFSET_Z_M - alphaZ * IMU_OFFSET_Y_M;
    const float tangentY = alphaZ * IMU_OFFSET_X_M - alphaX * IMU_OFFSET_Z_M;
    const float tangentZ = alphaX * IMU_OFFSET_Y_M - alphaY * IMU_OFFSET_X_M;

    const float omegaCrossRX = omegaY * IMU_OFFSET_Z_M - omegaZ * IMU_OFFSET_Y_M;
    const float omegaCrossRY = omegaZ * IMU_OFFSET_X_M - omegaX * IMU_OFFSET_Z_M;
    const float omegaCrossRZ = omegaX * IMU_OFFSET_Y_M - omegaY * IMU_OFFSET_X_M;
    const float centripetalX = omegaY * omegaCrossRZ - omegaZ * omegaCrossRY;
    const float centripetalY = omegaZ * omegaCrossRX - omegaX * omegaCrossRZ;
    const float centripetalZ = omegaX * omegaCrossRY - omegaY * omegaCrossRX;

    accelXG -= (tangentX + centripetalX) / GRAVITY_M_PER_S2;
    accelYG -= (tangentY + centripetalY) / GRAVITY_M_PER_S2;
    accelZG -= (tangentZ + centripetalZ) / GRAVITY_M_PER_S2;
}

float leakyVelocityFromAccel(float highPassedAccelG,
                             LeakyVelocityState &state, float dt) {
    const float retention =
        expf(-dt / TRANSLATION_VELOCITY_WASHOUT_S);

    state.value = (state.value + highPassedAccelG * dt) * retention;
    return constrain(state.value,
                     -MAX_TRANSLATION_VELOCITY_GS,
                      MAX_TRANSLATION_VELOCITY_GS);
}

float accelerationPid(float accelG, AccelPidState &state, float kp, float ki,
                      float kd, float sign, float dt) {
    state.integral = constrain(state.integral + accelG * dt, -2.0f, 2.0f);
    const float derivative = (accelG - state.previousAccel) / dt;
    state.previousAccel = accelG;
    const float correction = -sign * (kp * accelG + ki * state.integral + kd * derivative);
    return constrain(correction, -maxTranslationCorrectionMm,
                     maxTranslationCorrectionMm);
}

StewartKinematics::Pose dampedPose(const StewartKinematics::Pose &base, float dt) {
    if (!dampingEnabled || !imuReady) return base;

    Lsm6ds3Imu::Sample sample;
    if (!imu.read(sample)) return base;

    StewartKinematics::Pose result = base;
    const float gyroX = lowPassGyro(sample.gyroDpsX, gyroXFilter, dt);
    const float gyroY = lowPassGyro(sample.gyroDpsY, gyroYFilter, dt);
    const float gyroZ = lowPassGyro(sample.gyroDpsZ, gyroZFilter, dt);

    result.roll += ratePid(gyroX, rollPid, rollTuning.kp, rollTuning.ki, rollTuning.kd,
                           rollDampSign, dt);
    result.pitch += ratePid(gyroY, pitchPid, pitchTuning.kp, pitchTuning.ki,
                            pitchTuning.kd, pitchDampSign, dt);
    result.yaw += ratePid(gyroZ, yawPid, yawTuning.kp, yawTuning.ki, yawTuning.kd,
                          yawDampSign, dt);

    float accelXAtEffectorG = sample.accelGX;
    float accelYAtEffectorG = sample.accelGY;
    float accelZAtEffectorG = sample.accelGZ;
    compensateAccelForImuOffset(gyroX, gyroY, gyroZ, dt,
                                accelXAtEffectorG, accelYAtEffectorG,
                                accelZAtEffectorG);

    const float accelX = highPassAccel(accelXAtEffectorG, accelXFilter, dt);
    const float accelY = highPassAccel(accelYAtEffectorG, accelYFilter, dt);
    const float accelZ = highPassAccel(accelZAtEffectorG, accelZFilter, dt);

    const float velocityX = leakyVelocityFromAccel(accelX, swayVelocity, dt);
    const float velocityY = leakyVelocityFromAccel(accelY, surgeVelocity, dt);
    const float velocityZ = leakyVelocityFromAccel(accelZ, heaveVelocity, dt);

    float velocityXmmS = velocityX * GRAVITY_MM_PER_S2;
    float velocityYmmS = velocityY * GRAVITY_MM_PER_S2;
    float velocityZmmS = velocityZ * GRAVITY_MM_PER_S2;

    constexpr float TRANSLATION_VELOCITY_DEADBAND_MM_S = 40.0f;

    if (fabsf(velocityXmmS) < TRANSLATION_VELOCITY_DEADBAND_MM_S) velocityXmmS = 0.0f;
    if (fabsf(velocityYmmS) < TRANSLATION_VELOCITY_DEADBAND_MM_S) velocityYmmS = 0.0f;
    if (fabsf(velocityZmmS) < TRANSLATION_VELOCITY_DEADBAND_MM_S) velocityZmmS = 0.0f;

    result.x += accelerationPid(velocityXmmS, swayPid, swayTuning.kp,
                                swayTuning.ki, swayTuning.kd,
                                swayDampSign, dt);
    result.y += accelerationPid(velocityYmmS, surgePid, surgeTuning.kp,
                                surgeTuning.ki, surgeTuning.kd,
                                surgeDampSign, dt);
    result.z += accelerationPid(velocityZmmS, heavePid, heaveTuning.kp,
                                heaveTuning.ki, heaveTuning.kd,
                                heaveDampSign, dt);
    
    return result;
}

void startAutoCycle() {
    patternIndex = 0;
    patternStartedAt = millis();
    autoFaultReported = false;
    autoCycle = true;
    targetValid = true;
    resetPids();
    Serial.println("OK: automatic pattern cycle started");
}

StewartKinematics::Pose automaticPose(uint32_t now) {
    uint32_t elapsed = now - patternStartedAt;
    if (elapsed >= PATTERN_TIME_MS) {
        patternIndex = (patternIndex + 1) % 7;
        patternStartedAt = now;
        elapsed = 0;
    }

    const float phase = TWO_PI * static_cast<float>(elapsed) / PATTERN_TIME_MS;
    const float wave = sinf(phase);
    StewartKinematics::Pose pose = platform.homePose();

    switch (patternIndex) {
        case 0: pose.x += X_AMPLITUDE_MM * wave; break;
        case 1: pose.y += Y_AMPLITUDE_MM * wave; break;
        case 2: pose.z += HEAVE_AMPLITUDE_MM * wave; break;
        case 3: pose.roll = ROLL_AMPLITUDE_DEG * wave; break;
        case 4: pose.pitch = PITCH_AMPLITUDE_DEG * wave; break;
        case 5: pose.yaw = YAW_AMPLITUDE_DEG * wave; break;
        default:
            pose.z += HEAVE_AMPLITUDE_MM * 0.40f * wave;
            pose.roll = ROLL_AMPLITUDE_DEG * 0.40f * wave;
            pose.pitch = PITCH_AMPLITUDE_DEG * 0.40f * sinf(2.0f * phase);
            break;
    }
    return pose;
}

void updateMotion() {
    if (!armed || !targetValid) return;

    const uint32_t now = millis();
    if (now - lastControlAt < CONTROL_PERIOD_MS) return;

    const float dt = (lastControlAt == 0) ? 0.01f : (now - lastControlAt) * 0.001f;
    lastControlAt = now;

    if (autoCycle) targetPose = automaticPose(now);
    if (!autoCycle && !dampingEnabled) return;

    const StewartKinematics::Pose corrected =
        dampedPose(targetPose, constrain(dt, 0.002f, 0.05f));

    if (!moveToBestDampedPose(targetPose, corrected)) {
        if (!moveTo(targetPose, false) && autoCycle && !autoFaultReported) {
            Serial.printf("ERR: automatic pattern %u is outside the current geometry; cycle stopped\n",
                          patternIndex + 1);
            autoFaultReported = true;
            autoCycle = false;
        }
    }
}

bool parsePose(char *text, StewartKinematics::Pose &pose) {
    char *context = nullptr;
    strtok_r(text, " \t", &context); // Discard POSE.

    float *values[] = {&pose.x, &pose.y, &pose.z, &pose.roll, &pose.pitch, &pose.yaw};
    for (uint8_t i = 0; i < 6; ++i) {
        char *token = strtok_r(nullptr, " \t", &context);
        char *end = nullptr;
        if (!token) return false;

        *values[i] = strtof(token, &end);
        if (end == token || *end) return false;
    }
    return strtok_r(nullptr, " \t", &context) == nullptr;
}

void printTemperatureStatus() {
    if (!temperatureIndicator.hasValidTemperature()) {
        Serial.printf("TEMP=INVALID ADC=%u (check NTC divider)\n", temperatureIndicator.rawAdc());
        return;
    }
    Serial.printf("TEMP=%.1f C ADC=%u\n", temperatureIndicator.temperatureC(),
                  temperatureIndicator.rawAdc());
}

bool selectPidAxis(const char *axis, PidTuning *&tuning, float *&sign) {
    if (!strcasecmp(axis, "ROLL")) {
        tuning = &rollTuning; sign = &rollDampSign;
    } else if (!strcasecmp(axis, "PITCH")) {
        tuning = &pitchTuning; sign = &pitchDampSign;
    } else if (!strcasecmp(axis, "YAW")) {
        tuning = &yawTuning; sign = &yawDampSign;
    } else if (!strcasecmp(axis, "SWAY")) {
        tuning = &swayTuning; sign = &swayDampSign;
    } else if (!strcasecmp(axis, "SURGE")) {
        tuning = &surgeTuning; sign = &surgeDampSign;
    } else if (!strcasecmp(axis, "HEAVE")) {
        tuning = &heaveTuning; sign = &heaveDampSign;
    } else {
        return false;
    }
    return true;
}

void printPidStatus() {
    Serial.printf("ROLL  P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  rollTuning.kp, rollTuning.ki, rollTuning.kd, rollDampSign);
    Serial.printf("PITCH P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  pitchTuning.kp, pitchTuning.ki, pitchTuning.kd, pitchDampSign);
    Serial.printf("YAW   P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  yawTuning.kp, yawTuning.ki, yawTuning.kd, yawDampSign);
    Serial.printf("SWAY  P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  swayTuning.kp, swayTuning.ki, swayTuning.kd, swayDampSign);
    Serial.printf("SURGE P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  surgeTuning.kp, surgeTuning.ki, surgeTuning.kd, surgeDampSign);
    Serial.printf("HEAVE P=%.4f I=%.4f D=%.4f SIGN=%.0f\n",
                  heaveTuning.kp, heaveTuning.ki, heaveTuning.kd, heaveDampSign);
    Serial.printf("MAXROT=%.2f deg MAXTRANS=%.2f mm FILTER=%.3f s DEADBAND=%.2f dps\n",
                  maxDampCorrectionDeg, maxTranslationCorrectionMm,
                  gyroFilterTimeConstantS, gyroDeadbandDps);
}

bool processPidCommand(char *text) {
    if (strcasecmp(text, "PID") && strncasecmp(text, "PID ", 4)) return false;

    char axis[12] = {};
    float p, i, d, value;
    int signValue;
    PidTuning *tuning;
    float *sign;

    if (!strcasecmp(text, "PID STATUS")) {
        printPidStatus();
    } else if (!strcasecmp(text, "PID RESET")) {
        resetPids();
        Serial.println("OK: PID filter and integrator state reset");
    } else if (!strcasecmp(text, "PID DEFAULT")) {
        rollTuning = DEFAULT_ROLL_PID;
        pitchTuning = DEFAULT_PITCH_PID;
        yawTuning = DEFAULT_YAW_PID;
        swayTuning = DEFAULT_TRANSLATION_PID;
        surgeTuning = DEFAULT_TRANSLATION_PID;
        heaveTuning = DEFAULT_TRANSLATION_PID;

        rollDampSign = pitchDampSign = yawDampSign = 1.0f;
        swayDampSign = surgeDampSign = heaveDampSign = 1.0f;
        maxDampCorrectionDeg = MAX_ALLOWED_DAMP_CORRECTION_DEG;
        maxTranslationCorrectionMm = MAX_ALLOWED_TRANSLATION_CORRECTION_MM;
        gyroFilterTimeConstantS = 0.020f;
        gyroDeadbandDps = 0.40f;
        resetPids();
        Serial.println("OK: PID defaults restored");
    } else if (sscanf(text, "PID MAXROT %f", &value) == 1) {
        if (value > 0.0f && value <= MAX_ALLOWED_DAMP_CORRECTION_DEG) {
            maxDampCorrectionDeg = value;
            resetPids();
            Serial.println("OK: maximum rotation correction updated");
        } else {
            Serial.printf("ERR: MAXROT must be > 0 and <= %.1f\n",
                          MAX_ALLOWED_DAMP_CORRECTION_DEG);
        }
    } else if (sscanf(text, "PID MAXTRANS %f", &value) == 1) {
        if (value > 0.0f && value <= MAX_ALLOWED_TRANSLATION_CORRECTION_MM) {
            maxTranslationCorrectionMm = value;
            resetPids();
            Serial.println("OK: maximum translation correction updated");
        } else {
            Serial.printf("ERR: MAXTRANS must be > 0 and <= %.1f\n",
                          MAX_ALLOWED_TRANSLATION_CORRECTION_MM);
        }
    } else if (sscanf(text, "PID FILTER %f", &value) == 1) {
        if (value >= 0.0f && value <= MAX_GYRO_FILTER_TIME_CONSTANT_S) {
            gyroFilterTimeConstantS = value;
            resetPids();
            Serial.println("OK: gyro filter updated");
        } else {
            Serial.printf("ERR: FILTER must be 0 to %.2f seconds\n",
                          MAX_GYRO_FILTER_TIME_CONSTANT_S);
        }
    } else if (sscanf(text, "PID DEADBAND %f", &value) == 1) {
        if (value >= 0.0f && value <= MAX_GYRO_DEADBAND_DPS) {
            gyroDeadbandDps = value;
            resetPids();
            Serial.println("OK: gyro deadband updated");
        } else {
            Serial.printf("ERR: DEADBAND must be 0 to %.1f dps\n",
                          MAX_GYRO_DEADBAND_DPS);
        }
    } else if (sscanf(text, "PID %11s SIGN %d", axis, &signValue) == 2) {
        if (!selectPidAxis(axis, tuning, sign) ||
            (signValue != -1 && signValue != 1)) {
            Serial.println("ERR: use PID <axis> SIGN -1 or PID <axis> SIGN 1");
        } else {
            *sign = static_cast<float>(signValue);
            resetPids();
            Serial.println("OK: PID direction updated");
        }
    } else if (sscanf(text, "PID %11s %f %f %f", axis, &p, &i, &d) == 4) {
        if (!selectPidAxis(axis, tuning, sign) || p < 0.0f || i < 0.0f || d < 0.0f) {
            Serial.println("ERR: use PID <axis> <P> <I> <D>; values must be non-negative");
        } else {
            tuning->kp = p;
            tuning->ki = i;
            tuning->kd = d;
            resetPids();
            Serial.println("OK: PID tuning updated");
        }
    } else {
        Serial.println("ERR: invalid PID command; type HELP");
    }

    return true;
}

void command(char *text) {
    if (!strcasecmp(text, "HELP")) {
        help();
    } else if (!strcasecmp(text, "ARM")) {
        if (!armed) {
            for (uint8_t i = 0; i < LEG_COUNT; ++i) {
                servo[i].attach(SERVO_PINS[i]);
            }
        }

        armed = true;
        targetPose = platform.homePose();
        targetValid = true;
        lastControlAt = 0;
        moveTo(targetPose);
        Serial.println("OK: outputs armed at HOME; use HOME, POSE, or AUTO");
    } else if (!strcasecmp(text, "AUTO")) {
        if (!armed) Serial.println("ERR: type ARM first");
        else startAutoCycle();
    } else if (!strcasecmp(text, "STOP")) {
        autoCycle = false;
        resetPids();
        Serial.println("OK: automatic movement stopped; holding target pose");
    } else if (!strcasecmp(text, "OFF")) {
        autoCycle = false;
        dampingEnabled = false;
        for (uint8_t i = 0; i < LEG_COUNT; ++i) {
            servo[i].detach();
        }
        armed = false;
        Serial.println("OK: outputs and damping off");
    } else if (!strcasecmp(text, "HOME")) {
        autoCycle = false;
        targetPose = platform.homePose();
        targetValid = true;
        resetPids();
        moveTo(targetPose);
    } else if (!strcasecmp(text, "DAMP ON")) {
        if (!imuReady) {
            Serial.println("ERR: IMU is not ready");
        } else {
            dampingEnabled = true;
            resetPids();
            lastControlAt = 0;
            Serial.println("OK: rate damping enabled");
        }
    } else if (!strcasecmp(text, "DAMP OFF")) {
        dampingEnabled = false;
        resetPids();
        Serial.println("OK: rate damping disabled");
    } else if (!strcasecmp(text, "DAMP STATUS")) {
        Serial.printf("DAMP=%s IMU=%s\n", dampingEnabled ? "ON" : "OFF",
                      imuReady ? "READY" : "NOT FOUND");
    } else if (!strcasecmp(text, "CALIMU")) {
        if (!imuReady) {
            Serial.println("ERR: IMU is not ready");
        } else {
            dampingEnabled = false;
            resetPids();
            Serial.println("Keep platform still: calibrating gyro for 2 seconds...");
            Serial.println(imu.calibrateGyro() ? "OK: IMU gyro calibrated"
                                               : "ERR: IMU calibration failed");
        }
    } else if (!strncasecmp(text, "POSE ", 5)) {
        autoCycle = false;
        StewartKinematics::Pose pose;
        if (parsePose(text, pose)) {
            targetPose = pose;
            targetValid = true;
            resetPids();
            moveTo(targetPose);
        } else {
            Serial.println("ERR: use POSE x y z roll pitch yaw");
        }
    } else if (!strcasecmp(text, "LIMITS ON")) {
        servoLimitsEnabled = true;
        Serial.printf("OK: servo angle limits enabled (%.0f to %.0f deg)\n",
                      SERVO_MIN_DEG, SERVO_MAX_DEG);
    } else if (!strcasecmp(text, "LIMITS OFF")) {
        servoLimitsEnabled = false;
        Serial.println("WARNING: servo angle limits disabled");
    } else if (!strcasecmp(text, "LIMITS STATUS")) {
        Serial.printf("LIMITS=%s (%.0f to %.0f deg)\n",
                      servoLimitsEnabled ? "ON" : "OFF", SERVO_MIN_DEG, SERVO_MAX_DEG);
    } else if (!strcasecmp(text, "TEMP STATUS")) {
        printTemperatureStatus();
    } else if (!strcasecmp(text, "TESTREMINDER")) {
        temperatureIndicator.startHydrationReminder();
        Serial.println("OK: hydration reminder started");
    } else if (processPidCommand(text)) {
        // PID command processed. 
    } else  {
        Serial.println("ERR: unknown command; type HELP");
    }
}

void printResetReason() {
    const esp_reset_reason_t reason = esp_reset_reason();
    Serial.printf("RESET_REASON=%d%s\n", static_cast<int>(reason),
                  reason == ESP_RST_BROWNOUT ? " (BROWNOUT: check servo power)" : "");
}

void setup() {
    Serial.begin(115200);
    printResetReason();

    for (uint8_t i = 0; i < LEG_COUNT; ++i) {
        platform.setServoCalibration(i, 90.0f, (i % 2 == 0) ? 1.0f : -1.0f);
    }

    temperatureIndicator.begin();

    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    imuReady = imu.begin(Wire, IMU_ADDRESS);
    if (imuReady) {
        Serial.println("Keep platform still: calibrating IMU...");
        imuReady = imu.calibrateGyro();
    }

    Serial.println(imuReady ? "LSM6DS3 ready."
                            : "ERR: LSM6DS3 not found; check I2C pins/address.");
    printTemperatureStatus();
    Serial.println("Stewart ready. Outputs are OFF until ARM.");
    help();
}

void loop() {
    while (Serial.available()) {
        const char character = static_cast<char>(Serial.read());
        if (character == '\r') continue;

        if (character == '\n') {
            line[lineLength] = '\0';
            command(line);
            lineLength = 0;
        } else if (lineLength < sizeof(line) - 1) {
            line[lineLength++] = character;
        } else {
            lineLength = 0;
            Serial.println("ERR: command too long");
        }
    }

    updateMotion();
    temperatureIndicator.update();
}

#pragma once

#include <Arduino.h>
#include <Wire.h>

// Minimal LSM6DS3 / LSM6DS3TR-C I2C driver. It reports raw gyro rates and
// acceleration; higher-level code deliberately decides how to use them.
class Lsm6ds3Imu {
public:
    struct Sample {
        float gyroDpsX;
        float gyroDpsY;
        float gyroDpsZ;
        float accelGX;
        float accelGY;
        float accelGZ;
    };

    bool begin(TwoWire &wire, uint8_t address);
    bool read(Sample &out);
    bool calibrateGyro(uint16_t samples = 250, uint16_t intervalMs = 8);

private:
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t &value);
    bool readRegisters(uint8_t reg, uint8_t *buffer, size_t count);

    TwoWire *wire_ = nullptr;
    uint8_t address_ = 0x6A;
    float biasX_ = 0.0f;
    float biasY_ = 0.0f;
    float biasZ_ = 0.0f;
};

#include "sensors/Lsm6ds3Imu.h"

bool Lsm6ds3Imu::begin(TwoWire &wire, uint8_t address) {
    wire_ = &wire;
    address_ = address;

    uint8_t whoAmI = 0;
    if (!readRegister(0x0F, whoAmI) || whoAmI != 0x69) return false;

    // CTRL3_C: block data update + auto-increment register address.
    // CTRL1_XL: 104 Hz, +/-2 g.  CTRL2_G: 104 Hz, +/-245 dps.
    return writeRegister(0x12, 0x44) &&
           writeRegister(0x10, 0x40) &&
           writeRegister(0x11, 0x40);
}

bool Lsm6ds3Imu::read(Sample &out) {
    uint8_t data[12];
    if (!readRegisters(0x22, data, sizeof(data))) return false;

    const int16_t gx = static_cast<int16_t>(data[0] | (data[1] << 8));
    const int16_t gy = static_cast<int16_t>(data[2] | (data[3] << 8));
    const int16_t gz = static_cast<int16_t>(data[4] | (data[5] << 8));

    // +/-245 dps sensitivity is 8.75 mdps/LSB.
    out.gyroDpsX = static_cast<float>(gx) * 0.00875f - biasX_;
    out.gyroDpsY = static_cast<float>(gy) * 0.00875f - biasY_;
    out.gyroDpsZ = static_cast<float>(gz) * 0.00875f - biasZ_;

    const int16_t ax = static_cast<int16_t>(data[6] | (data[7] << 8));
    const int16_t ay = static_cast<int16_t>(data[8] | (data[9] << 8));
    const int16_t az = static_cast<int16_t>(data[10] | (data[11] << 8));

    // +/-2 g sensitivity is 0.061 mg/LSB.
    out.accelGX = static_cast<float>(ax) * 0.000061f;
    out.accelGY = static_cast<float>(ay) * 0.000061f;
    out.accelGZ = static_cast<float>(az) * 0.000061f;
    return true;
}

bool Lsm6ds3Imu::calibrateGyro(uint16_t samples, uint16_t intervalMs) {
    if (samples == 0) return false;

    biasX_ = biasY_ = biasZ_ = 0.0f;
    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumZ = 0.0f;
    uint16_t successfulSamples = 0;

    for (uint16_t i = 0; i < samples; ++i) {
        Sample sample;
        if (read(sample)) {
            sumX += sample.gyroDpsX;
            sumY += sample.gyroDpsY;
            sumZ += sample.gyroDpsZ;
            ++successfulSamples;
        }
        delay(intervalMs);
    }

    if (successfulSamples == 0) return false;

    biasX_ = sumX / successfulSamples;
    biasY_ = sumY / successfulSamples;
    biasZ_ = sumZ / successfulSamples;
    return true;
}

bool Lsm6ds3Imu::writeRegister(uint8_t reg, uint8_t value) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    wire_->write(value);
    return wire_->endTransmission() == 0;
}

bool Lsm6ds3Imu::readRegister(uint8_t reg, uint8_t &value) {
    return readRegisters(reg, &value, 1);
}

bool Lsm6ds3Imu::readRegisters(uint8_t reg, uint8_t *buffer, size_t count) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return false;

    const size_t received = wire_->requestFrom(address_, count);
    if (received != count) {
        while (wire_->available()) wire_->read();
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        buffer[i] = wire_->read();
    }
    return true;
}

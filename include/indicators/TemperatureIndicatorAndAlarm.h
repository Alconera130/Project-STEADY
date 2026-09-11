#pragma once

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <esp_timer.h>

// Owns the NTC, one WS2812/"NeoPixel" and a passive buzzer.
//
// The buzzer square wave is made with esp_timer, not LEDC. That matters on an
// ESP32-C3 because six direct servo outputs already consume its six LEDC/PWM
// channels. The WS2812 likewise uses its one-wire data protocol, not LEDC.
class TemperatureIndicatorAndAlarm {
public:
    TemperatureIndicatorAndAlarm(uint8_t ntcPin, uint8_t ledPin, uint8_t buzzerPin,
                                 float fixedResistanceOhm = 10000.0f,
                                 float ntcResistanceAt25Ohm = 10000.0f,
                                 float beta = 3435.0f);

    void begin();
    void update();

    // Starts the hydration tune immediately. Intended for the serial command
    // TESTREMINDER; the normal reminder still runs every 15 minutes.
    void startHydrationReminder();

    bool hasValidTemperature() const { return temperatureValid_; }
    float temperatureC() const { return temperatureC_; }
    uint16_t rawAdc() const { return rawAdc_; }

private:
    struct Note {
        uint16_t frequencyHz;
        uint16_t durationMs;
        uint16_t gapMs;
    };

    static constexpr uint32_t kSamplePeriodMs = 500;
    static constexpr uint32_t kHydrationIntervalMs = 15UL * 60UL * 1000UL;
    static constexpr uint8_t kAdcSamples = 16;

    static void buzzerTimerCallback(void *argument);
    void toggleBuzzer();
    void startTone(uint16_t frequencyHz);
    void stopTone();
    void updateBuzzer(uint32_t now);
    void sampleTemperature();
    void updateLed();
    void setColor(uint8_t red, uint8_t green, uint8_t blue);

    uint8_t ntcPin_;
    uint8_t buzzerPin_;
    float fixedResistanceOhm_;
    float ntcResistanceAt25Ohm_;
    float beta_;

    Adafruit_NeoPixel pixel_;
    esp_timer_handle_t buzzerTimer_ = nullptr;
    volatile bool buzzerLevel_ = false;
    bool toneActive_ = false;

    bool temperatureValid_ = false;
    float temperatureC_ = NAN;
    uint16_t rawAdc_ = 0;
    uint32_t lastSampleAt_ = 0;
    uint32_t lastReminderAt_ = 0;

    bool reminderPlaying_ = false;
    bool tuneInGap_ = false;
    uint8_t tuneIndex_ = 0;
    uint32_t tunePhaseStartedAt_ = 0;
};

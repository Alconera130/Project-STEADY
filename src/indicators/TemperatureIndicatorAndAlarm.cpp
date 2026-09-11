#include "indicators/TemperatureIndicatorAndAlarm.h"

#include <math.h>

namespace {
constexpr float kKelvinAt25C = 298.15f;

// A short, recognisable four-note hydration reminder. The silence after every
// note is scheduled independently, so it never stalls the 50 Hz motion loop.
constexpr uint16_t kFirstTuneFrequencyHz = 784; // G5
}

TemperatureIndicatorAndAlarm::TemperatureIndicatorAndAlarm(
    uint8_t ntcPin, uint8_t ledPin, uint8_t buzzerPin, float fixedResistanceOhm,
    float ntcResistanceAt25Ohm, float beta)
    : ntcPin_(ntcPin),
      buzzerPin_(buzzerPin),
      fixedResistanceOhm_(fixedResistanceOhm),
      ntcResistanceAt25Ohm_(ntcResistanceAt25Ohm),
      beta_(beta),
      pixel_(1, ledPin, NEO_GRB + NEO_KHZ800) {}

void TemperatureIndicatorAndAlarm::begin() {
    pinMode(buzzerPin_, OUTPUT);
    digitalWrite(buzzerPin_, LOW);

    pixel_.begin();
    pixel_.setBrightness(40); // Low current, still easy to see indoors.
    pixel_.clear();
    pixel_.show();

    analogReadResolution(12); // ESP32-C3 ADC: 0 through 4095.
    analogSetPinAttenuation(ntcPin_, ADC_11db);

    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = &TemperatureIndicatorAndAlarm::buzzerTimerCallback;
    timerArgs.arg = this;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name = "hydrate_buzz";

    if (esp_timer_create(&timerArgs, &buzzerTimer_) != ESP_OK) {
        buzzerTimer_ = nullptr;
    }

    const uint32_t now = millis();
    lastSampleAt_ = now;
    lastReminderAt_ = now;
    sampleTemperature();
    updateLed();
}

void TemperatureIndicatorAndAlarm::update() {
    const uint32_t now = millis();

    if (now - lastSampleAt_ >= kSamplePeriodMs) {
        lastSampleAt_ = now;
        sampleTemperature();
        updateLed();
    }

    // Unsigned subtraction remains correct if millis() wraps around.
    if (now - lastReminderAt_ >= kHydrationIntervalMs) {
        lastReminderAt_ = now;
        startHydrationReminder();
    }

    updateBuzzer(now);
}

void TemperatureIndicatorAndAlarm::startHydrationReminder() {
    if (reminderPlaying_) return;

    reminderPlaying_ = true;
    tuneInGap_ = false;
    tuneIndex_ = 0;
    tunePhaseStartedAt_ = millis();
    startTone(kFirstTuneFrequencyHz);
}

void TemperatureIndicatorAndAlarm::buzzerTimerCallback(void *argument) {
    static_cast<TemperatureIndicatorAndAlarm *>(argument)->toggleBuzzer();
}

void TemperatureIndicatorAndAlarm::toggleBuzzer() {
    buzzerLevel_ = !buzzerLevel_;
    digitalWrite(buzzerPin_, buzzerLevel_ ? HIGH : LOW);
}

void TemperatureIndicatorAndAlarm::startTone(uint16_t frequencyHz) {
    stopTone();
    if (!buzzerTimer_ || frequencyHz == 0) return;

    // One full square-wave cycle contains two pin changes.
    const uint64_t halfPeriodUs = 500000ULL / frequencyHz;
    buzzerLevel_ = false;
    digitalWrite(buzzerPin_, LOW);

    if (esp_timer_start_periodic(buzzerTimer_, halfPeriodUs) == ESP_OK) {
        toneActive_ = true;
    }
}

void TemperatureIndicatorAndAlarm::stopTone() {
    if (buzzerTimer_ && toneActive_) {
        esp_timer_stop(buzzerTimer_);
    }
    toneActive_ = false;
    buzzerLevel_ = false;
    digitalWrite(buzzerPin_, LOW);
}

void TemperatureIndicatorAndAlarm::updateBuzzer(uint32_t now) {
    static constexpr Note hydrationTune[] = {
        {784, 120, 50},  // G5
        {988, 120, 50},  // B5
        {1175, 180, 100},// D6
        {988, 120, 50},  // B5
        {1319, 260, 0}   // E6
    };
    constexpr uint8_t noteCount = sizeof(hydrationTune) / sizeof(hydrationTune[0]);

    if (!reminderPlaying_) return;

    const Note &note = hydrationTune[tuneIndex_];
    const uint32_t phaseDuration = tuneInGap_ ? note.gapMs : note.durationMs;
    if (now - tunePhaseStartedAt_ < phaseDuration) return;

    tunePhaseStartedAt_ = now;

    if (!tuneInGap_) {
        stopTone();
        tuneInGap_ = true;
        return;
    }

    ++tuneIndex_;
    if (tuneIndex_ >= noteCount) {
        reminderPlaying_ = false;
        tuneInGap_ = false;
        return;
    }

    tuneInGap_ = false;
    startTone(hydrationTune[tuneIndex_].frequencyHz);
}

void TemperatureIndicatorAndAlarm::sampleTemperature() {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < kAdcSamples; ++i) {
        sum += analogRead(ntcPin_);
    }

    const float raw = static_cast<float>(sum) / kAdcSamples;
    rawAdc_ = static_cast<uint16_t>(raw + 0.5f);

    // At either rail the divider is shorted/open or the ADC input is invalid.
    if (raw <= 3.0f || raw >= 4092.0f) {
        temperatureValid_ = false;
        temperatureC_ = NAN;
        return;
    }

    // Divider wiring required by this formula:
    // 3.3 V -> 10 k fixed resistor -> ADC node -> NTC -> GND.
    const float ntcResistanceOhm = fixedResistanceOhm_ * raw / (4095.0f - raw);

    if (ntcResistanceOhm < 100.0f || ntcResistanceOhm > 1000000.0f) {
        temperatureValid_ = false;
        temperatureC_ = NAN;
        return;
    }

    const float inverseTemperature = (1.0f / kKelvinAt25C) +
                                     logf(ntcResistanceOhm / ntcResistanceAt25Ohm_) / beta_;
    temperatureC_ = (1.0f / inverseTemperature) - 273.15f;
    temperatureValid_ = isfinite(temperatureC_);
}

void TemperatureIndicatorAndAlarm::updateLed() {
    constexpr float kColdC = 15.0f;
    constexpr float kRoomC = 23.0f;
    constexpr float kHotC = 30.0f;

    if (!temperatureValid_) {
        setColor(180, 0, 180); // Purple: ADC/sensor fault.
    } else if (temperatureC_ <= kColdC) {
        setColor(0, 0, 255); // Blue: cold.
    } else if (temperatureC_ < kRoomC) {
        const float blend = (temperatureC_ - kColdC) / (kRoomC - kColdC);
        setColor(0, static_cast<uint8_t>(255.0f * blend),
                 static_cast<uint8_t>(255.0f * (1.0f - blend)));
    } else if (temperatureC_ < kHotC) {
        const float blend = (temperatureC_ - kRoomC) / (kHotC - kRoomC);
        setColor(static_cast<uint8_t>(255.0f * blend),
                 static_cast<uint8_t>(255.0f * (1.0f - blend)), 0);
    } else {
        setColor(255, 0, 0); // Red: hot.
    }
}

void TemperatureIndicatorAndAlarm::setColor(uint8_t red, uint8_t green, uint8_t blue) {
    pixel_.setPixelColor(0, pixel_.Color(red, green, blue));
    pixel_.show();
}
#include <Arduino.h>
#include <math.h>

#include "ultrasonic.h"
#include "amr_config.h"
#include "amr_state.h"
#include "motor.h"
#include "controller.h"

namespace {
constexpr uint8_t SENSOR_COUNT = 3;
constexpr uint8_t REQUIRED_SAFE_SAMPLES = 3;
constexpr uint8_t DANGER_SAMPLES = 2;

const uint8_t trigger_pins[SENSOR_COUNT] = {
    static_cast<uint8_t>(trigPin1),
    static_cast<uint8_t>(trigPin2),
    static_cast<uint8_t>(trigPin3)
};
const uint8_t echo_pins[SENSOR_COUNT] = {
    static_cast<uint8_t>(echoPin1),
    static_cast<uint8_t>(echoPin2),
    static_cast<uint8_t>(echoPin3)
};

float distance_cm[SENSOR_COUNT] = {NAN, NAN, NAN};
uint32_t last_valid_ms[SENSOR_COUNT] = {};
uint8_t safe_samples[SENSOR_COUNT] = {};
uint8_t danger_samples[SENSOR_COUNT] = {};
bool has_valid_sample[SENSOR_COUNT] = {};

uint32_t last_trigger_ms = 0;
uint32_t last_display_ms = 0;
uint8_t next_sensor = 0;
bool display_enabled = false;
volatile bool stop_latched = true;
bool stop_reported = false;
bool timeout_reported = false;

bool sensorIsFresh(uint8_t sensor, uint32_t now) {
    return has_valid_sample[sensor]
        && now - last_valid_ms[sensor] <= ULTRASONIC_TIMEOUT_MS;
}

void tripStop(const char *reason) {
    if (stop_latched && stop_reported) return;
    stop_latched = true;
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) safe_samples[i] = 0;
    stop_reported = true;
    motionEmergencyStop();
    Serial.printf("\r\n!!!!!!!!!! %s !!!!!!!!!!\n", reason);
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        if (has_valid_sample[i]) Serial.printf("Sensor %u : %.1f cm\n", i + 1, distance_cm[i]);
        else Serial.printf("Sensor %u : N/A\n", i + 1);
    }
    Serial.println("Action   : EMERGENCY STOP");
    Serial.println("Status   : MOTOR STOPPED; issue a new command after all sensors are SAFE");
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
}

const char *statusName(uint8_t sensor, uint32_t now) {
    if (!sensorIsFresh(sensor, now)) return "SENSOR ERROR";
    if (distance_cm[sensor] < ULTRASONIC_STOP_CM) return "DANGER";
    if (distance_cm[sensor] <= ULTRASONIC_WARNING_CM) return "WARNING";
    return "SAFE";
}

void handleMeasurement(uint8_t sensor, uint32_t pulse_us, uint32_t now) {
    float measured = pulse_us * 0.0343f * 0.5f;
    if (pulse_us == 0 || pulse_us > 30000 || !isfinite(measured)) {
        safe_samples[sensor] = 0;
        danger_samples[sensor] = 0;
        return;
    }

    distance_cm[sensor] = measured;
    has_valid_sample[sensor] = true;
    last_valid_ms[sensor] = now;

    if (measured < ULTRASONIC_STOP_CM) {
        safe_samples[sensor] = 0;
        if (danger_samples[sensor] < DANGER_SAMPLES) ++danger_samples[sensor];
        if (danger_samples[sensor] >= DANGER_SAMPLES) tripStop("OBSTACLE DETECTED");
    } else {
        danger_samples[sensor] = 0;
        if (safe_samples[sensor] < REQUIRED_SAFE_SAMPLES) ++safe_samples[sensor];
    }
}

void showStatus(uint32_t now) {
    if (!display_enabled || now - last_display_ms < 1000) return;
    last_display_ms = now;
    Serial.println("========== ULTRASONIC SENSORS ==========");
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        if (sensorIsFresh(i, now))
            Serial.printf("Cam bien %u (Trig:%u, Echo:%u): %.1f cm | %s\n",
                i + 1, trigger_pins[i], echo_pins[i], distance_cm[i], statusName(i, now));
        else
            Serial.printf("Cam bien %u (Trig:%u, Echo:%u): Out of range | SENSOR ERROR\n",
                i + 1, trigger_pins[i], echo_pins[i]);
    }
    Serial.println("========================================");
}
}

void ultrasonicInit() {
    stop_latched = true;
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        pinMode(trigger_pins[i], OUTPUT);
        digitalWrite(trigger_pins[i], LOW);
        pinMode(echo_pins[i], INPUT);
    }
    Serial.println("[ULTRASONIC] 3 sensors initialized; waiting for safe samples");
}

void ultrasonicService() {
    uint32_t now = millis();

    // Leave enough time for pulseIn's 30 ms timeout before the next transducer.
    constexpr uint32_t SENSOR_TRIGGER_INTERVAL_MS = ULTRASONIC_SAMPLE_PERIOD_MS / 2;
    if (now - last_trigger_ms >= SENSOR_TRIGGER_INTERVAL_MS) {
        last_trigger_ms = now;
        digitalWrite(trigger_pins[next_sensor], LOW);
        delayMicroseconds(2);
        digitalWrite(trigger_pins[next_sensor], HIGH);
        delayMicroseconds(10);
        digitalWrite(trigger_pins[next_sensor], LOW);
        // Match the reference implementation: time the HIGH pulse directly.
        uint32_t pulse = pulseIn(echo_pins[next_sensor], HIGH, 30000UL);
        handleMeasurement(next_sensor, pulse, millis());
        next_sensor = (next_sensor + 1) % SENSOR_COUNT;
    }

    // pulseIn may block for up to 30 ms; refresh time before checking sample age.
    now = millis();
    bool all_fresh = true;
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        if (!sensorIsFresh(i, now)) {
            all_fresh = false;
            safe_samples[i] = 0;
        }
    }
    if (all_fresh) timeout_reported = false;
    else if (!timeout_reported && now > ULTRASONIC_TIMEOUT_MS) {
        timeout_reported = true;
        tripStop("ULTRASONIC SENSOR ERROR / TIMEOUT");
    }
    showStatus(now);
}

bool ultrasonicCanStartMotion() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        if (safe_samples[i] < REQUIRED_SAFE_SAMPLES || !sensorIsFresh(i, now)
            || distance_cm[i] < ULTRASONIC_STOP_CM) return false;
    }
    return !stop_latched;
}

bool ultrasonicStopLatched() { return stop_latched; }

bool ultrasonicAcknowledgeStop() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
        if (safe_samples[i] < REQUIRED_SAFE_SAMPLES || !sensorIsFresh(i, now)
            || distance_cm[i] < ULTRASONIC_STOP_CM) {
            Serial.printf("[SAFETY] Motion rejected: sensor %u is not confirmed SAFE\n", i + 1);
            return false;
        }
    }
    stop_latched = false;
    stop_reported = false;
    return true;
}

void ultrasonicSetDisplay(bool enabled) {
    display_enabled = enabled;
    last_display_ms = 0;
}

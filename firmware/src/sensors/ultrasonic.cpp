#include <Arduino.h>
#include <math.h>

#include "ultrasonic.h"
#include "amr_config.h"
#include "amr_state.h"
#include "motor.h"
#include "controller.h"

namespace {
constexpr uint8_t REQUIRED_SAFE_SAMPLES = 3;
constexpr uint8_t DANGER_SAMPLES = 2;

volatile uint32_t echo_rise_us = 0;
volatile uint32_t echo_pulse_us = 0;
volatile bool echo_ready = false;
volatile bool echo_waiting_fall = false;

uint32_t last_trigger_ms = 0;
uint32_t last_valid_ms = 0;
uint32_t last_display_ms = 0;
volatile uint8_t safe_samples = 0;
uint8_t danger_samples = 0;
float distance_cm = NAN;
bool has_valid_sample = false;
bool display_enabled = false;
volatile bool stop_latched = true;
bool stop_reported = false;
bool timeout_reported = false;

void IRAM_ATTR echoIsr() {
    uint32_t now = micros();
    if (digitalRead(ULTRASONIC_ECHO_PIN)) {
        echo_rise_us = now;
        echo_waiting_fall = true;
    } else if (echo_waiting_fall) {
        echo_pulse_us = now - echo_rise_us;
        echo_ready = true;
        echo_waiting_fall = false;
    }
}

void tripStop(const char *reason) {
    if (stop_latched && stop_reported) return;
    stop_latched = true;
    safe_samples = 0;
    stop_reported = true;
    motionEmergencyStop();
    Serial.printf("\r\n!!!!!!!!!! %s !!!!!!!!!!\n", reason);
    if (has_valid_sample) Serial.printf("Distance : %.1f cm\n", distance_cm);
    else Serial.println("Distance : SENSOR ERROR / TIMEOUT");
    Serial.println("Action   : EMERGENCY STOP");
    Serial.println("Status   : MOTOR STOPPED; issue a new command after SAFE is confirmed");
    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
}

const char *statusName(uint32_t now) {
    if (!has_valid_sample || now - last_valid_ms > ULTRASONIC_TIMEOUT_MS) return "SENSOR ERROR";
    if (distance_cm < ULTRASONIC_STOP_CM) return "DANGER";
    if (distance_cm <= ULTRASONIC_WARNING_CM) return "WARNING";
    return "SAFE";
}

void handleMeasurement(uint32_t pulse_us, uint32_t now) {
    float measured = pulse_us * 0.0343f * 0.5f;
    if (pulse_us < 120 || pulse_us > 25000 || !isfinite(measured)) {
        safe_samples = 0;
        danger_samples = 0;
        return;
    }

    distance_cm = measured;
    has_valid_sample = true;
    last_valid_ms = now;
    timeout_reported = false;

    if (measured < ULTRASONIC_STOP_CM) {
        safe_samples = 0;
        if (danger_samples < DANGER_SAMPLES) ++danger_samples;
        if (danger_samples >= DANGER_SAMPLES) tripStop("OBSTACLE DETECTED");
    } else {
        danger_samples = 0;
        if (safe_samples < REQUIRED_SAFE_SAMPLES) ++safe_samples;
    }
}

void showStatus(uint32_t now) {
    if (!display_enabled || now - last_display_ms < 500) return;
    last_display_ms = now;
    Serial.println("========== ULTRASONIC SENSOR ==========");
    if (has_valid_sample && now - last_valid_ms <= ULTRASONIC_TIMEOUT_MS)
        Serial.printf("Front Distance : %.1f cm\n", distance_cm);
    else
        Serial.println("Front Distance : N/A");
    Serial.printf("Sensor Status  : %s\n", statusName(now));
    Serial.println("=======================================");
}
}

void ultrasonicInit() {
    stop_latched = true;
    if (ULTRASONIC_TRIG_PIN < 0 || ULTRASONIC_ECHO_PIN < 0) {
        Serial.println("[ULTRASONIC] HC-SR05 pins not configured; motion safety interlock active");
        return;
    }
    pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
    digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
    pinMode(ULTRASONIC_ECHO_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(ULTRASONIC_ECHO_PIN), echoIsr, CHANGE);
    Serial.println("[ULTRASONIC] HC-SR05 initialized; waiting for safe samples");
}

void ultrasonicService() {
    uint32_t now = millis();
#if ULTRASONIC_TRIG_PIN >= 0 && ULTRASONIC_ECHO_PIN >= 0
    bool got_sample = false;
    uint32_t pulse = 0;
    noInterrupts();
    if (echo_ready) {
        pulse = echo_pulse_us;
        echo_ready = false;
        got_sample = true;
    }
    interrupts();
    if (got_sample) handleMeasurement(pulse, now);

    if (now - last_trigger_ms >= ULTRASONIC_SAMPLE_PERIOD_MS) {
        last_trigger_ms = now;
        digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
        delayMicroseconds(2);
        digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
    }
#endif
    if (!has_valid_sample || now - last_valid_ms > ULTRASONIC_TIMEOUT_MS) {
        safe_samples = 0;
        if (!timeout_reported && now > ULTRASONIC_TIMEOUT_MS) {
            timeout_reported = true;
            tripStop("ULTRASONIC SENSOR ERROR / TIMEOUT");
        }
    }
    showStatus(now);
}

bool ultrasonicCanStartMotion() {
    return !stop_latched && safe_samples >= REQUIRED_SAFE_SAMPLES
        && has_valid_sample && millis() - last_valid_ms <= ULTRASONIC_TIMEOUT_MS;
}

bool ultrasonicStopLatched() { return stop_latched; }

bool ultrasonicAcknowledgeStop() {
    if (safe_samples < REQUIRED_SAFE_SAMPLES || !has_valid_sample
        || millis() - last_valid_ms > ULTRASONIC_TIMEOUT_MS
        || distance_cm < ULTRASONIC_STOP_CM) {
        Serial.println("[SAFETY] Motion rejected: waiting for 3 valid SAFE sensor samples");
        return false;
    }
    stop_latched = false;
    stop_reported = false;
    return true;
}

void ultrasonicSetDisplay(bool enabled) {
    display_enabled = enabled;
    last_display_ms = 0;
}

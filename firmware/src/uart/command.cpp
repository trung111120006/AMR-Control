#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "command.h"
#include "amr_state.h"
#include "amr_config.h"
#include "controller.h"
#include "motor.h"
#include "ultrasonic.h"

namespace {
constexpr size_t RX_BUFFER_SIZE = 96;
constexpr uint32_t ESCAPE_TIMEOUT_MS = 40;

char rx_buffer[RX_BUFFER_SIZE];
size_t rx_index = 0;
bool keyboard_enabled = false;
bool keyboard_safety_rearm_required = false;
bool keyboard_was_motion_permitted = false;
bool sensor_display_enabled = false;
uint8_t escape_state = 0;
uint32_t escape_started = 0;
bool discard_until_eol = false;
bool previous_was_cr = false;

bool parseArguments(char *text, float *values, size_t capacity, size_t &count) {
    count = 0;
    char *p = text;
    while (*p) {
        while (isspace(static_cast<unsigned char>(*p))) ++p;
        if (!*p) break;
        if (count == capacity) return false;
        char *end = nullptr;
        float value = strtof(p, &end);
        if (end == p || !isfinite(value)) return false;
        values[count++] = value;
        p = end;
        if (*p && !isspace(static_cast<unsigned char>(*p))) return false;
    }
    return true;
}

void printUsage(char command) {
    Serial.printf("[ERROR] Invalid arguments for '%c'\n", command);
    Serial.println("Usage: g <cm> [cm/s] | t <deg> [cm/s] | v <vl> <vr> | o <pwm%>");
    Serial.println("       k <kp> <ki> <ksync> | b <cm> | y | x | r | h | c | s");
}

void handleArrow(char direction) {
    float left = 0.0f, right = 0.0f;
    if (direction == 'A') left = right = KEYBOARD_SPEED_CMS;
    if (direction == 'B') left = right = -KEYBOARD_SPEED_CMS;
    if (direction == 'C') { left = KEYBOARD_SPEED_CMS; right = -KEYBOARD_SPEED_CMS; }
    if (direction == 'D') { left = -KEYBOARD_SPEED_CMS; right = KEYBOARD_SPEED_CMS; }
    if (keyboard_safety_rearm_required) {
        Serial.println("\r\n[SAFETY] Keyboard locked after emergency stop; exit and re-enable with c");
        return;
    }
    if (ultrasonicAcknowledgeStop()) {
        keyboard_was_motion_permitted = true;
        motionSetVelocity(left, right);
    }
}

void executeCommand(char *line) {
    char *p = line;
    while (isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) return;
    char command = *p++;
    float a[3] = {};
    size_t n = 0;
    if (!parseArguments(p, a, 3, n)) {
        Serial.println("[ERROR] Invalid or too many numeric parameters");
        return;
    }

    if (command == 'g' && (n == 1 || n == 2)) {
        if (a[0] == 0.0f) { printUsage(command); return; }
        if (ultrasonicAcknowledgeStop()) motionStartGo(a[0], n == 2 ? a[1] : 30.0f);
    } else if (command == 't' && (n == 1 || n == 2)) {
        if (a[0] == 0.0f) { printUsage(command); return; }
        if (ultrasonicAcknowledgeStop()) motionStartTurn(a[0], n == 2 ? a[1] : 20.0f);
    } else if (command == 'v' && n == 2) {
        if (ultrasonicAcknowledgeStop()) motionSetVelocity(a[0], a[1]);
    } else if (command == 'o' && n == 1) {
        if (!ultrasonicAcknowledgeStop()) return;
        motionStop();
        g_amr.start_left = g_amr.left.total;
        g_amr.start_right = g_amr.right.total;
        g_amr.open_pwm = constrain(static_cast<int>(a[0]), -100, 100);
        g_amr.mode = MotionMode::OPEN;
        Serial.printf("[OPEN] PWM = %d%%\n", g_amr.open_pwm);
    } else if (command == 'k' && n == 3) {
        g_amr.params.kp_v = a[0];
        g_amr.params.ki_v = a[1];
        g_amr.params.ksync = a[2];
        Serial.printf("[PID] KP=%.2f KI=%.2f KSYNC=%.2f\n", a[0], a[1], a[2]);
    } else if (command == 'b' && n == 1 && a[0] > 0.0f) {
        g_amr.params.b_cm = a[0];
        Serial.printf("[CONFIG] B = %.2f cm\n", a[0]);
    } else if (command == 'y' && n == 0) {
        Serial.printf("[IMU] YAW=%.2f deg | GZ=%.2f deg/s\n", g_amr.yaw_deg, g_amr.gz_dps);
    } else if (command == 'x' && n == 0) {
        motionStop();
        Serial.println("[STOP] Motor stopped");
    } else if (command == 'r' && n == 0) {
        g_amr.start_left = g_amr.left.total;
        g_amr.start_right = g_amr.right.total;
        g_amr.yaw_deg = 0.0f;
        Serial.println("[RESET] Distance and yaw reset");
    } else if (command == 'h' && n == 0) {
        commandPrintHelp();
    } else {
        printUsage(command);
    }
}

void processTextByte(char ch) {
    if (ch == '\r' || ch == '\n') {
        if (ch == '\n' && previous_was_cr) { previous_was_cr = false; return; }
        previous_was_cr = (ch == '\r');
        Serial.print("\r\n");
        if (discard_until_eol) { discard_until_eol = false; rx_index = 0; return; }
        rx_buffer[rx_index] = '\0';
        executeCommand(rx_buffer);
        rx_index = 0;
        return;
    }
    previous_was_cr = false;
    if (ch == '\b' || static_cast<uint8_t>(ch) == 0x7f) {
        if (rx_index && !discard_until_eol) {
            --rx_index;
            Serial.print("\b \b");
        }
        return;
    }
    if (discard_until_eol) return;
    if (rx_index >= RX_BUFFER_SIZE - 1) {
        rx_index = 0;
        discard_until_eol = true;
        Serial.println("\r\n[ERROR] Command too long; discarded until Enter");
        return;
    }
    rx_buffer[rx_index++] = ch;
    Serial.write(ch);
}
}

void commandPrintHelp() {
    Serial.println();
    Serial.println("========== AMR COMMANDS ==========");
    Serial.println("g <cm> [cm/s]        : Move distance");
    Serial.println("t <deg> [cm/s]       : Rotate");
    Serial.println("v <vl> <vr>          : Wheel speed cm/s");
    Serial.println("o <pwm%>             : Open-loop motor");
    Serial.println("k <kp> <ki> <ksync>  : Change PID");
    Serial.println("b <cm>               : Wheel distance");
    Serial.println("y                    : Read yaw");
    Serial.println("x                    : Stop");
    Serial.println("r                    : Reset distance/yaw");
    Serial.println("h                    : Help");
    Serial.println("c                    : Toggle keyboard control");
    Serial.println("s                    : Toggle ultrasonic display");
    Serial.println("Keyboard: arrows move, Space stops, c exits (serial terminal must send raw keys)");
    Serial.println("==================================");
    Serial.printf("VMAX=%.1f | PWM_MIN=%.1f | KP=%.2f | KI=%.2f | KSYNC=%.2f\n",
        g_amr.params.vmax_cms, g_amr.params.pwm_min,
        g_amr.params.kp_v, g_amr.params.ki_v, g_amr.params.ksync);
}

void commandInit() {
    Serial.begin(UART_BAUDRATE);
    delay(200);
    commandPrintHelp();
}

void commandHandle() {
    while (Serial.available() > 0) {
        char ch = static_cast<char>(Serial.read());
        uint8_t byte = static_cast<uint8_t>(ch);

        if (keyboard_enabled) {
            if (keyboard_was_motion_permitted && ultrasonicStopLatched())
                keyboard_safety_rearm_required = true;
            if (escape_state) {
                if (escape_state == 1 && ch == '[') escape_state = 2;
                else if (escape_state == 2 && ch >= 'A' && ch <= 'D') {
                    handleArrow(ch);
                    escape_state = 0;
                } else escape_state = 0;
                continue;
            }
            if (byte == 0x1b) { escape_state = 1; escape_started = millis(); continue; }
            if (ch == 'c' || ch == 'C') {
                keyboard_enabled = false;
                keyboard_was_motion_permitted = false;
                motionStop();
                Serial.println("\r\n[KEYBOARD] Disabled; robot stopped");
            } else if (ch == 's' || ch == 'S') {
                sensor_display_enabled = !sensor_display_enabled;
                commandSetSensorDisplay(sensor_display_enabled);
                Serial.printf("\r\n[ULTRASONIC] Display %s (1 Hz)\n",
                    sensor_display_enabled ? "ON" : "OFF");
            } else if (ch == ' ' || ch == 'x' || ch == 'X') {
                motionStop();
                Serial.println("\r\n[STOP] Motor stopped");
            }
            continue;
        }

        // Stop immediately on a single x key, without waiting for Enter.
        if (rx_index == 0 && !discard_until_eol && (ch == 'x' || ch == 'X')) {
            motionStop();
            Serial.println("\r\n[STOP] Motor stopped");
            continue;
        }

        if (rx_index == 0 && !discard_until_eol && ch == 'c') {
            keyboard_enabled = true;
            keyboard_safety_rearm_required = false;
            keyboard_was_motion_permitted = false;
            motionStop();
            Serial.println("\r\n[KEYBOARD] Enabled (arrows move, Space/x stop, c exits)");
            continue;
        }
        if (rx_index == 0 && !discard_until_eol && (ch == 's' || ch == 'S')) {
            sensor_display_enabled = !sensor_display_enabled;
            commandSetSensorDisplay(sensor_display_enabled);
            Serial.printf("\r\n[ULTRASONIC] Display %s (1 Hz)\n",
                sensor_display_enabled ? "ON" : "OFF");
            continue;
        }
        processTextByte(ch);
    }
    if (escape_state && millis() - escape_started >= ESCAPE_TIMEOUT_MS) escape_state = 0;
}

bool commandSensorDisplayEnabled() { return sensor_display_enabled; }
void commandSetSensorDisplay(bool enabled) {
    sensor_display_enabled = enabled;
    ultrasonicSetDisplay(enabled);
}


#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "command.h"

#include "amr_state.h"
#include "amr_config.h"

#include "controller.h"
#include "motor.h"

// =====================================================
// UART COMMAND BUFFER
// =====================================================

static char rx_buffer[96];

static size_t rx_index = 0;

// =====================================================
// PRINT HELP
// =====================================================

void commandPrintHelp() {

    Serial.println();
    Serial.println("========== AMR COMMANDS ==========");

    Serial.println("g <cm> <cm/s>       : Move distance");
    Serial.println("t <deg> <cm/s>      : Rotate");
    Serial.println("v <vl> <vr>         : Wheel speed cm/s");
    Serial.println("o <pwm%>            : Open-loop motor");

    Serial.println("k <kp> <ki> <ksync> : Change PID");
    Serial.println("b <cm>             : Wheel distance");

    Serial.println("y                  : Read yaw");
    Serial.println("x                  : Stop");
    Serial.println("r                  : Reset distance/yaw");

    Serial.println("h                  : Help");

    Serial.println("=================================");

    Serial.printf(
        "VMAX=%.1f | PWM_MIN=%.1f | "
        "KP=%.2f | KI=%.2f | KSYNC=%.2f\n",

        g_amr.params.vmax_cms,
        g_amr.params.pwm_min,

        g_amr.params.kp_v,
        g_amr.params.ki_v,
        g_amr.params.ksync
    );

    Serial.println();
}

// =====================================================
// INITIALIZATION
// =====================================================

void commandInit() {

    Serial.begin(UART_BAUDRATE);

    delay(200);

    commandPrintHelp();
}

// =====================================================
// EXECUTE COMMAND
// =====================================================

static void executeCommand(char *line) {

    if (line[0] == '\0') {
        return;
    }

    char command = line[0];

    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;

    int n = sscanf(
        line + 1,
        "%f %f %f",
        &a,
        &b,
        &c
    );

    // ---------------------------------------------
    // GO
    // ---------------------------------------------

    if (command == 'g' && n >= 1) {

        motionStartGo(
            a,
            n >= 2 ? b : 30.0f
        );
    }

    // ---------------------------------------------
    // TURN
    // ---------------------------------------------

    else if (command == 't' && n >= 1) {

        motionStartTurn(
            a,
            n >= 2 ? b : 20.0f
        );
    }

    else if (command == 'v' && n >= 2) {

        motionSetVelocity(a, b);
    }

    // ---------------------------------------------
    // OPEN LOOP
    // ---------------------------------------------

    else if (command == 'o' && n >= 1) {

        motionStop();

        g_amr.start_left = g_amr.left.total;
        g_amr.start_right = g_amr.right.total;

        g_amr.open_pwm = constrain(
            (int)a,
            -100,
            100
        );

        g_amr.mode = MotionMode::OPEN;

        Serial.printf(
            "[OPEN] PWM = %d%%\n",
            g_amr.open_pwm
        );
    }

    // ---------------------------------------------
    // PID PARAMETERS
    // ---------------------------------------------

    else if (command == 'k' && n >= 3) {

        g_amr.params.kp_v = a;
        g_amr.params.ki_v = b;
        g_amr.params.ksync = c;

        Serial.printf(
            "[PID] KP=%.2f KI=%.2f KSYNC=%.2f\n",
            a,
            b,
            c
        );
    }

    // ---------------------------------------------
    // WHEEL DISTANCE
    // ---------------------------------------------

    else if (command == 'b' && n >= 1 && a > 0.0f) {

        g_amr.params.b_cm = a;

        Serial.printf(
            "[CONFIG] B = %.2f cm\n",
            a
        );
    }

    // ---------------------------------------------
    // READ YAW
    // ---------------------------------------------

    else if (command == 'y') {

        Serial.printf(
            "[IMU] YAW=%.2f deg | GZ=%.2f deg/s\n",
            g_amr.yaw_deg,
            g_amr.gz_dps
        );
    }

    // ---------------------------------------------
    // STOP
    // ---------------------------------------------

    else if (command == 'x') {

        motionStop();

        Serial.println("[STOP] Motor stopped");
    }

    // ---------------------------------------------
    // RESET
    // ---------------------------------------------

    else if (command == 'r') {

        g_amr.start_left = g_amr.left.total;
        g_amr.start_right = g_amr.right.total;

        g_amr.yaw_deg = 0.0f;

        Serial.println(
            "[RESET] Distance and yaw reset"
        );
    }

    // ---------------------------------------------
    // HELP
    // ---------------------------------------------

    else if (command == 'h') {

        commandPrintHelp();
    }

    else {

        Serial.println("[ERROR] Unknown command");

        commandPrintHelp();
    }
}

// =====================================================
// NON-BLOCKING UART RECEIVE
// =====================================================

void commandHandle() {

    while (Serial.available() > 0) {

        char ch = Serial.read();

        if (ch == '\r') {
            continue;
        }

        // End of command
        if (ch == '\n') {

            rx_buffer[rx_index] = '\0';

            executeCommand(rx_buffer);

            rx_index = 0;

            continue;
        }

        // Buffer overflow protection
        if (rx_index >= sizeof(rx_buffer) - 1) {

            rx_index = 0;

            Serial.println("[ERROR] UART buffer overflow");

            continue;
        }

        rx_buffer[rx_index++] = ch;
    }
}

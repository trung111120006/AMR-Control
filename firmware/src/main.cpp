
#include <Arduino.h>

#include "amr_config.h"
#include "amr_state.h"

#include "motor.h"
#include "encoder.h"
#include "mpu6050.h"

#include "controller.h"
#include "command.h"
#include "ultrasonic.h"

// =====================================================
// SETUP
// =====================================================

void setup() {

    // ---------------------------------------------
    // 1. UART
    // ---------------------------------------------

    commandInit();

    Serial.println("[SYSTEM] Starting AMR firmware");

    // ---------------------------------------------
    // 2. MOTOR
    // ---------------------------------------------

    motorInit();

    Serial.println("[MOTOR] Initialized");

    // ---------------------------------------------
    // 3. ENCODER
    // ---------------------------------------------

    pinMode(ENC_L_A, INPUT);
    pinMode(ENC_L_B, INPUT);

    pinMode(ENC_R_A, INPUT);
    pinMode(ENC_R_B, INPUT);

    encoderInit(g_amr.left);
    encoderInit(g_amr.right);

    Serial.println("[ENCODER] Initialized");

    // ---------------------------------------------
    // 4. CONTROLLER
    // ---------------------------------------------

    controllerInit();

    Serial.println("[PID] Initialized");

    // ---------------------------------------------
    // 5. MPU6050
    // ---------------------------------------------

    mpu6050Init();

    // HC-SR05 monitor and safety interlock (runs from the non-blocking loop).
    ultrasonicInit();

    // ---------------------------------------------
    // 6. FREERTOS TASKS
    // ---------------------------------------------

    BaseType_t control_result =
        xTaskCreatePinnedToCore(
            controlTask,
            "AMR_Control",
            4096,
            nullptr,
            3,
            nullptr,
            1
        );

    BaseType_t gyro_result =
        xTaskCreatePinnedToCore(
            gyroTask,
            "MPU_Gyro",
            4096,
            nullptr,
            4,
            nullptr,
            0
        );

    if (
        control_result != pdPASS
        || gyro_result != pdPASS
    ) {

        motorStop();

        Serial.println(
            "[FATAL] FreeRTOS task creation failed"
        );

        while (true) {
            delay(1000);
        }
    }

    Serial.println("[SYSTEM] Firmware ready");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

    // Receive UART commands
    commandHandle();

    // Sample ultrasonic data and enforce the latched emergency stop.
    ultrasonicService();

    // Motion completion + telemetry
    motionService();

    delay(1);
}

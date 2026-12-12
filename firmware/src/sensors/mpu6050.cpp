
#include <Arduino.h>
#include <Wire.h>

#include "mpu6050.h"
#include "amr_state.h"
#include "amr_config.h"

// =====================================================
// WRITE MPU6050 REGISTER
// =====================================================

static bool mpuWrite(uint8_t reg, uint8_t value) {

    Wire.beginTransmission(MPU_ADDR);

    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

// =====================================================
// INITIALIZATION
// =====================================================

void mpu6050Init() {

    Wire.begin(SDA_PIN, SCL_PIN);

    Wire.setClock(400000);

    // Wake up MPU6050
    if (!mpuWrite(0x6B, 0x00)) {
        Serial.println("[MPU] Initialization failed");
        return;
    }

    delay(100);

    // DLPF ~44Hz
    mpuWrite(0x1A, 0x03);

    // Gyroscope range +/-500 deg/s
    mpuWrite(0x1B, 0x08);

    Serial.println("[MPU] Initialization OK");
}

// =====================================================
// READ RAW GYRO Z
// =====================================================

bool mpu6050ReadGz(float &gz) {

    Wire.beginTransmission(MPU_ADDR);

    Wire.write(0x47);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(
        (uint8_t)MPU_ADDR,
        (uint8_t)2
    ) != 2) {
        return false;
    }

    uint8_t high = Wire.read();
    uint8_t low = Wire.read();

    int16_t raw =
        (int16_t)((high << 8) | low);

    // Convert raw value to deg/s
    float raw_dps = raw / GYRO_LSB;

    // Bias calibration
    gz = YAW_SIGN
        * GYRO_SCALE
        * (raw_dps - GZ_BIAS);

    return true;
}

// =====================================================
// GYROSCOPE TASK
// =====================================================

void gyroTask(void *parameter) {

    uint32_t previous_time = micros();

    while (true) {

        vTaskDelay(pdMS_TO_TICKS(GYRO_PERIOD_MS));

        float gz = 0.0f;

        if (!mpu6050ReadGz(gz)) {
            continue;
        }

        uint32_t current_time = micros();

        float dt =
            (current_time - previous_time)
            * 1e-6f;

        previous_time = current_time;

        // Update angular velocity
        g_amr.gz_dps = gz;

        // Integrate yaw
        g_amr.yaw_deg += gz * dt;
    }
}

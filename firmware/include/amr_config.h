
#pragma once
#include <stdint.h> 
// =====================================================
// 1. MOTOR GPIO
// =====================================================

#define MOTOR_L_IN1 26
#define MOTOR_L_IN2 25

#define MOTOR_R_IN1 33
#define MOTOR_R_IN2 32

// =====================================================
// 2. ENCODER GPIO
// =====================================================

#define ENC_L_A 34
#define ENC_L_B 35

#define ENC_R_A 36
#define ENC_R_B 39

// =====================================================
// 3. MPU6050 GPIO
// =====================================================

#define MPU_ADDR 0x68

#define SDA_PIN 21
#define SCL_PIN 22

// =====================================================
// 4. MECHANICAL PARAMETERS
// =====================================================

constexpr float GEAR_RATIO = 45.0f;
constexpr float BASIC_PPR = 11.0f;
constexpr float QUADRATURE_FACTOR = 4.0f;

constexpr float PULSES_PER_REV =
    BASIC_PPR * GEAR_RATIO * QUADRATURE_FACTOR;

constexpr float WHEEL_DIAMETER_MM = 68.0f;

constexpr float PI_F = 3.14159265f;

constexpr float WHEEL_CIRC_CM =
    PI_F * WHEEL_DIAMETER_MM / 10.0f;

constexpr float CM_PER_PULSE =
    WHEEL_CIRC_CM / PULSES_PER_REV;

// Encoder direction
constexpr bool INVERT_L = true;
constexpr bool INVERT_R = true;

// =====================================================
// 5. PWM PARAMETERS
// =====================================================

constexpr int PWM_FREQ = 5000;
constexpr int PWM_RES = 8;
constexpr int PWM_MAX = 255;

// =====================================================
// 6. CONTROL PARAMETERS
// =====================================================

// Control loop: 20 ms
constexpr float CONTROL_DT = 0.02f;

// Speed profile
constexpr float DEFAULT_VMAX_CMS = 42.0f;
constexpr float DEFAULT_PWM_MIN = 50.0f;

constexpr float DEFAULT_ACCEL = 40.0f;
constexpr float DEFAULT_DECEL = 40.0f;

constexpr float DEFAULT_V_CREEP = 8.0f;
constexpr float DEFAULT_TOL_CM = 0.3f;

// PI speed controller
constexpr float DEFAULT_KP_V = 2.0f;
constexpr float DEFAULT_KI_V = 10.0f;

// Synchronize left/right wheels
constexpr float DEFAULT_KSYNC = 1.0f;
constexpr float SYNC_LIM = 8.0f;

// =====================================================
// 7. MPU6050 PARAMETERS
// =====================================================

constexpr float GYRO_LSB = 65.5f;
constexpr float GZ_BIAS = 2.167f;
constexpr float GYRO_SCALE = 1.0f;

constexpr float YAW_SIGN = 1.0f;

constexpr float DEG2RAD = 0.0174533f;

// =====================================================
// 8. TURN PARAMETERS
// =====================================================

constexpr float DEFAULT_B_CM = 15.0f;
constexpr float DEFAULT_TOL_DEG = 1.0f;
constexpr float DEFAULT_KW = 0.3f;

// =====================================================
// 9. SYSTEM PARAMETERS
// =====================================================

constexpr uint32_t UART_BAUDRATE = 115200;

constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t GYRO_PERIOD_MS = 5;

constexpr uint32_t TELEMETRY_PERIOD_MS = 100;

// Teleop velocity commands must be refreshed inside this window.
constexpr uint32_t VELOCITY_TIMEOUT_MS = 300;

// Keyboard teleoperation speed (wheel velocity, cm/s).
constexpr float KEYBOARD_SPEED_CMS = 20.0f;

// =====================================================
// 10. ULTRASONIC GPIO
// =====================================================
// Cảm biến 1
const int trigPin1 = 27;
const int echoPin1 = 15;

// Cảm biến 2
const int trigPin2 = 14;
const int echoPin2 = 13;

// Cảm biến 3
const int trigPin3 = 12;
const int echoPin3 = 5;
constexpr float ULTRASONIC_STOP_CM = 20.0f;
constexpr float ULTRASONIC_WARNING_CM = 30.0f;
constexpr uint32_t ULTRASONIC_SAMPLE_PERIOD_MS = 70;
constexpr uint32_t ULTRASONIC_TIMEOUT_MS = 250;


#pragma once

#include <Arduino.h> 
#include "driver/pcnt.h"

// =====================================================
// ROBOT MODES
// =====================================================

enum class MotionMode {
    IDLE,
    GO,
    OPEN,
    SETTLE,
    TURN,
    VELOCITY
};

// =====================================================
// WHEEL DATA
// =====================================================

struct WheelState {

    pcnt_unit_t unit;

    int pinA;
    int pinB;

    bool invert;

    // Encoder
    long total;

    // Filtered speed (cm/s)
    float speed;

    // PI integral
    float integ;
};

// =====================================================
// CONTROL PARAMETERS
// =====================================================

struct ControlParams {

    float vmax_cms;
    float pwm_min;

    float accel;
    float decel;

    float v_creep;
    float tol_cm;

    float kp_v;
    float ki_v;

    float ksync;

    float b_cm;
    float tol_deg;
    float kw;
};

// =====================================================
// GLOBAL ROBOT STATE
// =====================================================

struct AmrState {

    WheelState left;
    WheelState right;

    ControlParams params;

    MotionMode mode;

    // Distance movement
    float target_cm;
    float v_max_cmd;
    float v_profile;

    long start_left;
    long start_right;

    // Open-loop
    int open_pwm;

    // Debug data
    float dbg_dist;
    float dbg_v;
    float dbg_vl;
    float dbg_vr;
    float dbg_sync;

    // MPU6050
    float yaw_deg;
    float gz_dps;

    float turn_target;
    float yaw_start;

    bool last_was_turn;

    // Settling
    uint32_t settle_t0;

    // Closed-loop wheel velocity (cm/s) with a command watchdog.
    float vel_left;
    float vel_right;
    uint32_t vel_deadline;

    int pwm_left;
    int pwm_right;
};

// Global instance
extern AmrState g_amr;

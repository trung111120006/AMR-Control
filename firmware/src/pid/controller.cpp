
#include <Arduino.h>
#include <math.h>

#include "controller.h"

#include "amr_state.h"
#include "amr_config.h"

#include "motor.h"
#include "encoder.h"
#include "command.h"
#include "ultrasonic.h"

// =====================================================
// UTILITY
// =====================================================

static float signFloat(float value) {

    if (value > 0.0f) return 1.0f;
    if (value < 0.0f) return -1.0f;

    return 0.0f;
}

// =====================================================
// CONTROLLER INITIALIZATION
// =====================================================

void controllerInit() {

    g_amr.v_profile = 0.0f;

    g_amr.left.integ = 0.0f;
    g_amr.right.integ = 0.0f;
}

// =====================================================
// PI + FEEDFORWARD SPEED CONTROLLER
// =====================================================

int speedController(
    WheelState &wheel,
    float reference_speed
) {

    ControlParams &p = g_amr.params;

    if (fabsf(reference_speed) < 0.5f) {

        wheel.integ = 0.0f;

        return 0;
    }

    // Feedforward
    float ratio = fminf(
        fabsf(reference_speed) / p.vmax_cms,
        1.0f
    );

    float ff =
        signFloat(reference_speed)
        * (
            p.pwm_min
            + (PWM_MAX - p.pwm_min) * ratio
        );

    // Speed error
    float error =
        reference_speed - wheel.speed;

    // Integral
    wheel.integ +=
        p.ki_v * error * CONTROL_DT;

    // Anti-windup
    wheel.integ = constrain(
        wheel.integ,
        -80.0f,
        80.0f
    );

    // PI output
    float output =
        ff
        + p.kp_v * error
        + wheel.integ;

    return (int)constrain(
        output,
        -(float)PWM_MAX,
        (float)PWM_MAX
    );
}

// =====================================================
// STOP ALL MOTORS
// =====================================================

void motionStop() {

    g_amr.mode = MotionMode::IDLE;

    motorStop();

    g_amr.left.integ = 0.0f;
    g_amr.right.integ = 0.0f;

    g_amr.v_profile = 0.0f;
    g_amr.vel_left = 0.0f;
    g_amr.vel_right = 0.0f;
    g_amr.vel_deadline = 0;
    g_amr.pwm_left = 0;
    g_amr.pwm_right = 0;
}

void motionEmergencyStop() {
    motionStop();
    Serial.println("[SAFETY] Emergency stop latched");
}

// =====================================================
// START DISTANCE MOVEMENT
// =====================================================

void motionStartGo(
    float distance_cm,
    float max_speed
) {

    if (!ultrasonicCanStartMotion()) {
        Serial.println("[SAFETY] GO rejected: ultrasonic interlock is active");
        return;
    }

    motionStop();

    ControlParams &p = g_amr.params;

    g_amr.v_max_cmd = constrain(
        max_speed,
        p.v_creep + 2.0f,
        p.vmax_cms * 0.9f
    );

    g_amr.target_cm = distance_cm;

    g_amr.v_profile = 0.0f;

    g_amr.start_left =
        g_amr.left.total;

    g_amr.start_right =
        g_amr.right.total;

    g_amr.last_was_turn = false;

    g_amr.mode = MotionMode::GO;

    Serial.printf(
        "[MOTION] GO %.2f cm, Vmax %.2f cm/s\n",
        distance_cm,
        g_amr.v_max_cmd
    );
}

// =====================================================
// START TURNING
// =====================================================

void motionStartTurn(
    float angle_deg,
    float wheel_speed
) {

    if (!ultrasonicCanStartMotion()) {
        Serial.println("[SAFETY] TURN rejected: ultrasonic interlock is active");
        return;
    }

    motionStop();

    ControlParams &p = g_amr.params;

    g_amr.turn_target = angle_deg;

    g_amr.v_max_cmd = constrain(
        wheel_speed,
        p.v_creep + 2.0f,
        p.vmax_cms * 0.9f
    );

    g_amr.v_profile = 0.0f;

    g_amr.start_left = g_amr.left.total;
    g_amr.start_right = g_amr.right.total;

    g_amr.yaw_start = g_amr.yaw_deg;

    g_amr.last_was_turn = true;

    g_amr.mode = MotionMode::TURN;

    Serial.printf(
        "[MOTION] TURN %.2f deg\n",
        angle_deg
    );
}

// =====================================================
// WHEEL VELOCITY WITH WATCHDOG
// =====================================================

void motionSetVelocity(
    float left_cms,
    float right_cms
) {

    if (!ultrasonicCanStartMotion()) {
        Serial.println("[SAFETY] Velocity command rejected: ultrasonic interlock is active");
        return;
    }

    float limit = g_amr.params.vmax_cms;

    g_amr.vel_left = constrain(left_cms, -limit, limit);
    g_amr.vel_right = constrain(right_cms, -limit, limit);
    g_amr.vel_deadline = millis() + VELOCITY_TIMEOUT_MS;

    if (g_amr.mode != MotionMode::VELOCITY) {

        g_amr.left.integ = 0.0f;
        g_amr.right.integ = 0.0f;
        g_amr.mode = MotionMode::VELOCITY;
    }
}

// =====================================================
// CONTROL LOOP - 20ms
// =====================================================

void controlStep() {

    // Safety interlock has priority over every motion mode.
    if (!ultrasonicCanStartMotion()) {
        if (g_amr.mode != MotionMode::IDLE) motionStop();
        return;
    }

    ControlParams &p = g_amr.params;

    WheelState &left = g_amr.left;
    WheelState &right = g_amr.right;

    // ---------------------------------------------
    // 1. Encoder feedback
    // ---------------------------------------------

    encoderUpdateSpeed(left, CONTROL_DT);
    encoderUpdateSpeed(right, CONTROL_DT);

    float dL = encoderGetDistance(
        left,
        g_amr.start_left
    );

    float dR = encoderGetDistance(
        right,
        g_amr.start_right
    );

    float distance = 0.5f * (dL + dR);

    g_amr.dbg_dist = distance;

    // ---------------------------------------------
    // 2. OPEN LOOP
    // ---------------------------------------------

    if (g_amr.mode == MotionMode::VELOCITY) {

        if (
            g_amr.vel_deadline == 0
            || (int32_t)(millis() - g_amr.vel_deadline) >= 0
        ) {

            motionStop();

            return;
        }

        float vL_ref = g_amr.vel_left;
        float vR_ref = g_amr.vel_right;

        g_amr.dbg_vl = vL_ref;
        g_amr.dbg_vr = vR_ref;

        int pwmL = speedController(left, vL_ref);
        int pwmR = speedController(right, vR_ref);

        g_amr.pwm_left = pwmL;
        g_amr.pwm_right = pwmR;

        motorSet(pwmL, pwmR);

        return;
    }

    if (g_amr.mode == MotionMode::OPEN) {

        int pwm =
            g_amr.open_pwm * PWM_MAX / 100;

        g_amr.pwm_left = pwm;
        g_amr.pwm_right = pwm;

        motorSet(pwm, pwm);

        return;
    }

    // ---------------------------------------------
    // 3. SETTLE
    // ---------------------------------------------

    if (g_amr.mode == MotionMode::SETTLE) {

        g_amr.pwm_left = 0;
        g_amr.pwm_right = 0;

        motorStop();

        return;
    }

    // ---------------------------------------------
    // 4. TURN MODE
    // ---------------------------------------------

    if (g_amr.mode == MotionMode::TURN) {

        float rem_deg =
            g_amr.turn_target
            - (g_amr.yaw_deg - g_amr.yaw_start);

        if (fabsf(rem_deg) <= p.tol_deg) {

            motorStop();

            left.integ = 0.0f;
            right.integ = 0.0f;

            g_amr.settle_t0 = millis();

            g_amr.mode = MotionMode::SETTLE;

            return;
        }

        float direction = signFloat(rem_deg);

        float k = p.b_cm * 0.5f;

        float remaining_outer =
            fabsf(rem_deg) * DEG2RAD * k;

        float vp = g_amr.v_profile;

        vp = fminf(
            vp + p.accel * CONTROL_DT,
            g_amr.v_max_cmd
        );

        g_amr.v_profile = vp;

        float vo = fminf(
            vp,
            sqrtf(2.0f * p.decel * remaining_outer)
        );

        vo = fmaxf(vo, p.v_creep);

        vo = fminf(vo, g_amr.v_max_cmd);

        float w_ref = direction * vo / k;

        float w_cmd =
            w_ref
            + p.kw * (
                w_ref
                - g_amr.gz_dps * DEG2RAD
            );

        float vL_ref = -w_cmd * k;
        float vR_ref =  w_cmd * k;

        g_amr.dbg_v = vo;

        g_amr.dbg_vl = vL_ref;
        g_amr.dbg_vr = vR_ref;

        int pwmL = speedController(left, vL_ref);
        int pwmR = speedController(right, vR_ref);

        g_amr.pwm_left = pwmL;
        g_amr.pwm_right = pwmR;

        motorSet(pwmL, pwmR);

        return;
    }

    // ---------------------------------------------
    // 5. NORMAL DISTANCE MOVEMENT
    // ---------------------------------------------

    if (g_amr.mode != MotionMode::GO) {
        return;
    }

    float remaining =
        g_amr.target_cm - distance;

    float rem = fabsf(remaining);

    // Target reached
    if (rem <= p.tol_cm) {

        motorStop();

        left.integ = 0.0f;
        right.integ = 0.0f;

        g_amr.settle_t0 = millis();

        g_amr.mode = MotionMode::SETTLE;

        return;
    }

    // ---------------------------------------------
    // 6. ACCELERATION PROFILE
    // ---------------------------------------------

    float vp = g_amr.v_profile;

    vp = fminf(
        vp + p.accel * CONTROL_DT,
        g_amr.v_max_cmd
    );

    g_amr.v_profile = vp;

    // Braking speed
    float v_dec = sqrtf(
        2.0f * p.decel * rem
    );

    float v_mag = fminf(vp, v_dec);

    v_mag = fmaxf(v_mag, p.v_creep);

    v_mag = fminf(v_mag, g_amr.v_max_cmd);

    float velocity =
        signFloat(remaining) * v_mag;

    g_amr.dbg_v = velocity;

    // ---------------------------------------------
    // 7. LEFT / RIGHT SYNCHRONIZATION
    // ---------------------------------------------

    float sync_error = dL - dR;

    float correction = constrain(
        p.ksync * sync_error,
        -SYNC_LIM,
        SYNC_LIM
    );

    g_amr.dbg_sync = sync_error;

    float vL_ref = velocity - correction;
    float vR_ref = velocity + correction;

    g_amr.dbg_vl = vL_ref;
    g_amr.dbg_vr = vR_ref;

    // ---------------------------------------------
    // 8. PI CONTROL
    // ---------------------------------------------

    int pwmL = speedController(left, vL_ref);
    int pwmR = speedController(right, vR_ref);

    g_amr.pwm_left = pwmL;
    g_amr.pwm_right = pwmR;

    motorSet(pwmL, pwmR);
}

static const char * motionModeName() {

    switch (g_amr.mode) {

        case MotionMode::IDLE:
            return "IDLE";

        case MotionMode::GO:
            return "GO";

        case MotionMode::OPEN:
            return "OPEN";

        case MotionMode::SETTLE:
            return "SETTLE";

        case MotionMode::TURN:
            return "TURN";

        case MotionMode::VELOCITY:
            return "VELOCITY";
    }

    return "UNKNOWN";
}

// =====================================================
// FREERTOS CONTROL TASK
// =====================================================

void controlTask(void *parameter) {

    TickType_t last = xTaskGetTickCount();

    while (true) {

        vTaskDelayUntil(
            &last,
            pdMS_TO_TICKS(CONTROL_PERIOD_MS)
        );

        controlStep();
    }
}

// =====================================================
// TELEMETRY + MOTION COMPLETION
// =====================================================

void motionService() {

    static uint32_t last_print = 0;

    uint32_t now = millis();

    // Motion finished
    if (
        g_amr.mode == MotionMode::SETTLE
        && now - g_amr.settle_t0 > 500
    ) {

        float dL = encoderGetDistance(
            g_amr.left,
            g_amr.start_left
        );

        float dR = encoderGetDistance(
            g_amr.right,
            g_amr.start_right
        );

        if (g_amr.last_was_turn) {

            float yaw_rel =
                g_amr.yaw_deg - g_amr.yaw_start;

            Serial.printf(
                "[DONE] Target %.2f deg | Actual %.2f deg\n",
                g_amr.turn_target,
                yaw_rel
            );

            if (fabsf(yaw_rel) > 20.0f) {

                float effective_b =
                    (dR - dL) / (yaw_rel * DEG2RAD);

                Serial.printf(
                    "[CALIBRATION] B effective = %.2f cm\n",
                    effective_b
                );
            }

        } else {

            Serial.printf(
                "[DONE] Target %.2f cm | Actual %.2f cm\n",
                g_amr.target_cm,
                0.5f * (dL + dR)
            );

            Serial.printf(
                "[DONE] Left %.2f | Right %.2f | Error %.2f cm\n",
                dL,
                dR,
                dL - dR
            );
        }

        g_amr.mode = MotionMode::IDLE;
    }

    // Telemetry
    if (now - last_print < TELEMETRY_PERIOD_MS) {
        return;
    }

    last_print = now;

    if (g_amr.mode == MotionMode::TURN) {

        Serial.printf(
            "[TURN] yaw %.2f / %.2f | GZ %.2f | "
            "VL %.2f/%.2f | VR %.2f/%.2f\n",

            g_amr.yaw_deg - g_amr.yaw_start,
            g_amr.turn_target,

            g_amr.gz_dps,

            g_amr.left.speed,
            g_amr.dbg_vl,

            g_amr.right.speed,
            g_amr.dbg_vr
        );
    }

    else if (
        g_amr.mode == MotionMode::GO
        || g_amr.mode == MotionMode::OPEN
    ) {

        Serial.printf(
            "[MOTION] Dist %.2f | Ref %.2f | "
            "VL %.2f/%.2f | VR %.2f/%.2f | Sync %.2f\n",

            g_amr.dbg_dist,
            g_amr.dbg_v,

            g_amr.left.speed,
            g_amr.dbg_vl,

            g_amr.right.speed,
            g_amr.dbg_vr,

            g_amr.dbg_sync
        );
    }

    Serial.printf(
        "[TEL] %s %.2f %.2f %.2f %.2f %ld %ld %d %d\n",
        motionModeName(),
        g_amr.yaw_deg,
        g_amr.gz_dps,
        g_amr.left.speed,
        g_amr.right.speed,
        g_amr.left.total,
        g_amr.right.total,
        g_amr.pwm_left,
        g_amr.pwm_right
    );
}

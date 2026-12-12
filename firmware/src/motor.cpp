
#include <Arduino.h>

#include "motor.h"
#include "amr_config.h"
#include "ultrasonic.h"

// =====================================================
// PWM INITIALIZATION
// =====================================================

void motorInit() {

    ledcSetup(0, PWM_FREQ, PWM_RES);
    ledcSetup(1, PWM_FREQ, PWM_RES);
    ledcSetup(2, PWM_FREQ, PWM_RES);
    ledcSetup(3, PWM_FREQ, PWM_RES);

    ledcAttachPin(MOTOR_L_IN1, 0);
    ledcAttachPin(MOTOR_L_IN2, 1);

    ledcAttachPin(MOTOR_R_IN1, 2);
    ledcAttachPin(MOTOR_R_IN2, 3);

    motorStop();
}

// =====================================================
// PWM OUTPUT
// =====================================================

static void pwmWrite(int channel, int duty) {

    duty = constrain(duty, 0, PWM_MAX);

    ledcWrite(channel, duty);
}

// =====================================================
// MOTOR CONTROL
// =====================================================

void motorSet(int left_pwm, int right_pwm) {

    // Keep the obstacle interlock at the final actuator boundary too.
    if (!ultrasonicCanStartMotion()) {
        left_pwm = 0;
        right_pwm = 0;
    }

    left_pwm = constrain(left_pwm, -PWM_MAX, PWM_MAX);
    right_pwm = constrain(right_pwm, -PWM_MAX, PWM_MAX);

    // Left motor
    pwmWrite(0, left_pwm > 0 ? left_pwm : 0);
    pwmWrite(1, left_pwm < 0 ? -left_pwm : 0);

    // Right motor
    pwmWrite(2, right_pwm > 0 ? right_pwm : 0);
    pwmWrite(3, right_pwm < 0 ? -right_pwm : 0);
}

// =====================================================
// STOP
// =====================================================

void motorStop() {

    motorSet(0, 0);
}

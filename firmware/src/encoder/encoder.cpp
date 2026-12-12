
#include <Arduino.h>
#include <math.h>

#include "encoder.h"
#include "amr_config.h"

// =====================================================
// PCNT INITIALIZATION
// =====================================================

void encoderInit(WheelState &wheel) {

    pcnt_config_t config = {};

    // Channel 0
    config.pulse_gpio_num = wheel.pinA;
    config.ctrl_gpio_num = wheel.pinB;

    config.unit = wheel.unit;
    config.channel = PCNT_CHANNEL_0;

    config.pos_mode = PCNT_COUNT_INC;
    config.neg_mode = PCNT_COUNT_DEC;

    config.lctrl_mode = PCNT_MODE_REVERSE;
    config.hctrl_mode = PCNT_MODE_KEEP;

    config.counter_h_lim = 32767;
    config.counter_l_lim = -32768;

    pcnt_unit_config(&config);

    // Channel 1
    config.pulse_gpio_num = wheel.pinB;
    config.ctrl_gpio_num = wheel.pinA;

    config.channel = PCNT_CHANNEL_1;

    config.lctrl_mode = PCNT_MODE_KEEP;
    config.hctrl_mode = PCNT_MODE_REVERSE;

    pcnt_unit_config(&config);

    // Hardware glitch filter
    pcnt_set_filter_value(wheel.unit, 100);
    pcnt_filter_enable(wheel.unit);

    // Reset counter
    pcnt_counter_pause(wheel.unit);
    pcnt_counter_clear(wheel.unit);
    pcnt_counter_resume(wheel.unit);

    wheel.total = 0;
    wheel.speed = 0.0f;
}

// =====================================================
// READ ENCODER PULSES
// =====================================================

long encoderUpdate(WheelState &wheel) {

    int16_t count = 0;

    pcnt_get_counter_value(wheel.unit, &count);

    pcnt_counter_clear(wheel.unit);

    long delta = wheel.invert
        ? -(long)count
        : (long)count;

    wheel.total += delta;

    return delta;
}

// =====================================================
// SPEED CALCULATION + EMA FILTER
// =====================================================

void encoderUpdateSpeed(
    WheelState &wheel,
    float dt
) {

    long delta_pulse = encoderUpdate(wheel);

    // Raw speed: cm/s
    float raw_speed =
        (delta_pulse * CM_PER_PULSE) / dt;

    // EMA filter
    constexpr float ALPHA = 0.4f;

    wheel.speed =
        ALPHA * raw_speed
        + (1.0f - ALPHA) * wheel.speed;
}

// =====================================================
// DISTANCE CALCULATION
// =====================================================

float encoderGetDistance(
    const WheelState &wheel,
    long start_count
) {

    long delta_count =
        wheel.total - start_count;

    return delta_count * CM_PER_PULSE;
}

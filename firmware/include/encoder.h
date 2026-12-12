
#pragma once

#include <amr_state.h>

void encoderInit(WheelState &wheel);

long encoderUpdate(WheelState &wheel);

void encoderUpdateSpeed(
    WheelState &wheel,
    float dt
);

float encoderGetDistance(
    const WheelState &wheel,
    long start_count
);

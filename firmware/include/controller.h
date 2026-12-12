
#pragma once
#include <amr_state.h>

void controllerInit();

int speedController(
    WheelState &wheel,
    float reference_speed
);

void controlStep();

void controlTask(void *parameter);

// Motion commands
void motionStop();

void motionStartGo(
    float distance_cm,
    float max_speed
);

void motionStartTurn(
    float angle_deg,
    float wheel_speed
);

void motionSetVelocity(
    float left_cms,
    float right_cms
);

void motionService();

void motionEmergencyStop();

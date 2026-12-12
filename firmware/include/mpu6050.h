
#pragma once

void mpu6050Init();

bool mpu6050ReadGz(float &gz);

void gyroTask(void *parameter);

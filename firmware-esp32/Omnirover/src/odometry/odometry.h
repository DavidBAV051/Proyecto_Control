#pragma once
#include <Arduino.h>

// Mecanum dead-reckoning: integrates the 4 wheel RPMs (motors.cpp) with the IMU yaw
// (imu.cpp) into a world-frame position in meters. Heading always comes from the IMU.

struct OdometryPose {
    float x = 0; // meters, world frame (matches dashboard: +x when yaw=0 strafing right)
    float y = 0; // meters, world frame (matches dashboard: +y when yaw=0 driving forward)
};

void odometry_init();
void odometry_reset();

// wheelRpm: indexed by motor (0=FL, 1=FR, 2=BL, 3=BR). yawDeg: 0 = forward, + = clockwise
// (same convention as IMU_Data.yaw). elapsedMs: time since the previous call.
void odometry_update(const float wheelRpm[4], float yawDeg, uint32_t elapsedMs);

OdometryPose odometry_getPose();

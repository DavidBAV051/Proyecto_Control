#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

// IMU sample: accel in m/s^2 (gravity included), gyro in rad/s.
struct IMU_Data {
    float accelX;
    float accelY;
    float accelZ;
    float gyroX;
    float gyroY;
    float gyroZ;
    float temp;
    float yaw; // degrees, clockwise-positive, 0 = heading at boot/last reset
};

bool init_IMU();
void update_IMU();
IMU_Data get_IMU_Data();

// Makes the current heading read as yaw = 0 (re-captures the zero offset on the next sample).
void imu_zeroYaw();
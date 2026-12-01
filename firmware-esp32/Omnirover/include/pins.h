#pragma once
#include <Arduino.h>

// Centralized GPIO pin map (ESP32, mhetesp32devkit). Unused GPIOs: 0, 2, 12, 15.

// ---- Motor 1 ----
#define M1_IN1_PIN   26
#define M1_IN2_PIN   27
#define M1_ENC_A_PIN 13
#define M1_ENC_B_PIN 14   // strapping pin (must float/HIGH at boot); OK as encoder input w/ pull-up

// ---- Motor 2 ----
#define M2_IN1_PIN   18
#define M2_IN2_PIN   19
#define M2_ENC_A_PIN 36   // VP/SENSOR_VP, input-only, needs external 10k pull-up
#define M2_ENC_B_PIN 39   // VN/SENSOR_VN, input-only, needs external 10k pull-up

// ---- Motor 3 ----
#define M3_IN1_PIN   23
#define M3_IN2_PIN   25
#define M3_ENC_A_PIN 34 // input-only, needs external 10k pull-up to 3.3V
#define M3_ENC_B_PIN 35 // input-only, needs external 10k pull-up to 3.3V

// ---- Motor 4 ----
#define M4_IN1_PIN   32
#define M4_IN2_PIN   33
#define M4_ENC_A_PIN 4
#define M4_ENC_B_PIN 5

// ---- Raspberry Pi 4 vision link (UART2) ----
// Pi GPIO14 (TXD) -> ESP32 RX2, Pi GPIO15 (RXD) <- ESP32 TX2, common GND. Both 3.3 V.
#define PI_UART_RX_PIN 16
#define PI_UART_TX_PIN 17
#define PI_UART_BAUD   115200

// ---- Shared I2C bus: GY-BNO08X IMU ----
// I2C-mode wiring (breakout has no CS pin): PS0/PS1 -> GND, ADO -> GND (address 0x4A; HIGH = 0x4B).
// RST is active-low: tie it to the regulated 3V3 rail ONLY. GND holds the chip in permanent
// reset (it never ACKs on I2C) and board 5V must NEVER be used.
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22

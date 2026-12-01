#pragma once
#include <Arduino.h>

// Build-time link profile, selected with ROVER_LINK_MODE (see src/espnow_link/README.md).
#define LINK_MODE_LOCAL        0 // single board: sensors, WiFi AP and dashboard (default)
#define LINK_MODE_ESPNOW_ROVER 1 // rover: sensors and motors, telemetry over ESP-NOW, no web server
#define LINK_MODE_ESPNOW_BASE  2 // base: no sensors, serves the dashboard from ESP-NOW telemetry

#ifndef ROVER_LINK_MODE
#define ROVER_LINK_MODE LINK_MODE_LOCAL
#endif

// ---- WiFi Access Point (dashboard host) ----
#define WIFI_AP_SSID     "Omnirover"
#define WIFI_AP_PASSWORD "omnirover123" // >=8 chars, use "" for an open network
#define WIFI_AP_CHANNEL  1
#define WEB_SERVER_PORT  80
// Radio TX power. Max range is WIFI_POWER_19_5dBm; if the shared LiPo sags under motor
// load and the ESP32 brownouts/drops the AP, try a lower step (e.g. WIFI_POWER_11dBm).
#define WIFI_AP_TX_POWER WIFI_POWER_19_5dBm

// ---- Telemetry ----
#define TELEMETRY_BROADCAST_INTERVAL_MS 100 // 10 Hz push rate over WebSocket/ESP-NOW

// ---- ESP-NOW pairing ----
// Replace with the peer's real MAC address once the base/rover pair is known.
// Broadcast address (all 0xFF) reaches every ESP-NOW listener on the channel.
static const uint8_t ESPNOW_PEER_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

#pragma once
#include <stdint.h>

namespace RobotConfig {

// ==========================================
// 1. PINOUT & HARDWARE
// ==========================================
// TODO: Define robot-specific GPIO pins here.

// ==========================================
// 2. OTA (OVER-THE-AIR) SETTINGS
// ==========================================
constexpr char OTA_AP_SSID[] = "ROBOT-OTA";
constexpr char OTA_AP_PASSWORD[] = "heslo_pro_ota";
constexpr char OTA_HOSTNAME[] = "battlebot-ota";

// ==========================================
// 3. RTOS THREAD TIMING
// ==========================================
constexpr uint32_t TASK_CONTROL_HZ = 200;
static_assert(TASK_CONTROL_HZ > 0 && TASK_CONTROL_HZ <= 1000,
              "TASK_CONTROL_HZ must be in the range 1..1000");

// ==========================================
// 4. TELEMETRY
// ==========================================
constexpr bool TELEMETRY_ENABLED = false;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 500;

} // namespace RobotConfig

// Telemetry packet configuration.
// Format: X(fieldName, fieldType)
#define TELEMETRY_FIELD_MAP(X) \
    X(mode, uint8_t)

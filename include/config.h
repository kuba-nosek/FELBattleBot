/**
 * @file config.h
 * @brief Compile-time hardware pinout, RTOS timing, calibration, RC mapping, and telemetry configuration.
 */

#pragma once
#include <stdint.h>

/**
 * @namespace RobotConfig
 * @brief Global compile-time constants configuring hardware peripherals and runtime behavior.
 */
namespace RobotConfig {

/** @name 1. Pinout & Hardware
 *  @{ */
constexpr uint8_t PIN_CRSF_RX = 1;      ///< UART RX GPIO pin connected to the CRSF receiver TX.
constexpr uint8_t PIN_CRSF_TX = 2;      ///< UART TX GPIO pin connected to the CRSF receiver RX.

constexpr uint8_t PIN_MOTOR_L = 41;     ///< Bidirectional DShot signal GPIO pin for the left ESC.
constexpr uint8_t PIN_MOTOR_R = 42;     ///< Bidirectional DShot signal GPIO pin for the right ESC.
constexpr uint8_t PIN_MOTOR_L_TLM = 15; ///< Reserved telemetry GPIO pin for the left ESC.
constexpr uint8_t PIN_MOTOR_R_TLM = 16; ///< Reserved telemetry GPIO pin for the right ESC.

constexpr uint8_t PIN_LED = 14;         ///< GPIO pin driving the discrete status indicator LED.
constexpr uint8_t PIN_LED_STRIP = 17;   ///< RMT GPIO pin driving the WS2812B POV LED strip.

constexpr uint8_t PIN_SPI_SCK = 12;     ///< SPI clock (SCK) GPIO pin shared by accelerometers.
constexpr uint8_t PIN_SPI_MISO = 13;    ///< SPI MISO GPIO pin shared by accelerometers.
constexpr uint8_t PIN_SPI_MOSI = 11;    ///< SPI MOSI GPIO pin shared by accelerometers.
constexpr uint8_t PIN_SPI_CS1 = 9;      ///< SPI chip select (CS) GPIO pin for accelerometer 1.
constexpr uint8_t PIN_SPI_CS2 = 10;     ///< SPI chip select (CS) GPIO pin for accelerometer 2.
constexpr uint8_t PIN_ACCEL1_INT1 = 5;  ///< Data-ready interrupt (INT1) GPIO pin for accelerometer 1.
constexpr uint8_t PIN_ACCEL2_INT1 = 7;  ///< Data-ready interrupt (INT1) GPIO pin for accelerometer 2.
/** @} */

/** @name 2. OTA (Over-The-Air) Settings
 *  @{ */
constexpr char OTA_AP_SSID[] = "MELTY-OTA";         ///< Wi-Fi SoftAP SSID broadcast in OTA mode.
constexpr char OTA_AP_PASSWORD[] = "heslo_pro_ota"; ///< Wi-Fi SoftAP password required for OTA connection.
constexpr char OTA_HOSTNAME[] = "meltybrain-ota";   ///< mDNS/ArduinoOTA hostname advertised during OTA.
/** @} */

/** @name 3. RTOS Thread Timing
 *  @{ */
constexpr uint32_t TASK_CONTROL_HZ = 200;  ///< Nominal control task rate in Hz.
constexpr uint32_t TASK_RECEIVER_HZ = 500; ///< CRSF receiver polling task rate in Hz.
constexpr uint32_t TASK_LED_HZ = 1000;     ///< Status LED and POV strip update task rate in Hz.
/** @} */

/** @name 4. Motor & Drive Settings
 *  @{ */
constexpr bool MOTOR_LEFT_REVERSED = false;  ///< Direction inversion flag for the left motor.
constexpr bool MOTOR_RIGHT_REVERSED = false; ///< Direction inversion flag for the right motor.
constexpr uint8_t MOTOR_POLE_PAIRS = 7;      ///< Magnetic pole pair count used to convert eRPM to RPM.
/** @} */

/** @name 5. Accelerometer Calibration [g]
 *  @{ */
constexpr float ACCEL1_OFFSET_X_G = -2.08f; ///< Accelerometer 1 static X-axis bias in g.
constexpr float ACCEL1_OFFSET_Y_G = -2.08f; ///< Accelerometer 1 static Y-axis bias in g.
constexpr float ACCEL1_OFFSET_Z_G = 6.00f;  ///< Accelerometer 1 static Z-axis bias in g.

constexpr float ACCEL2_OFFSET_X_G = -0.89f; ///< Accelerometer 2 static X-axis bias in g.
constexpr float ACCEL2_OFFSET_Y_G = -0.34f; ///< Accelerometer 2 static Y-axis bias in g.
constexpr float ACCEL2_OFFSET_Z_G = 1.76f;  ///< Accelerometer 2 static Z-axis bias in g.
/** @} */

/** @name 6. RC & Signal Processing
 *  @{ */
constexpr uint16_t RC_CHANNEL_MIN = 988;     ///< Minimum valid RC pulse width in microseconds.
constexpr uint16_t RC_CHANNEL_MAX = 2012;    ///< Maximum valid RC pulse width in microseconds.
constexpr uint16_t RC_CHANNEL_CENTER = 1500; ///< Center RC pulse width in microseconds.

constexpr uint16_t RC_DEADBAND = 20;      ///< Center deadband (+/- us) applied to stick channels.
constexpr int32_t RC_OUTPUT_SCALE = 1000; ///< Normalized output magnitude (range: -1000..1000).

constexpr uint16_t RC_SWITCH_LOW_THRESHOLD = 1300;  ///< Upper pulse threshold (us) for 3-state switch low position (-1).
constexpr uint16_t RC_SWITCH_HIGH_THRESHOLD = 1700; ///< Lower pulse threshold (us) for 3-state switch high position (+1).
/** @} */

/** @name 7. Drive Modes Configuration
 *  @{ */
constexpr int32_t FORWARD_MAX_MOVING_TURN_PERCENT = 40; ///< Maximum turn mixing percentage while moving in Forward mode.
constexpr int32_t FORWARD_MAX_STANDING_TURN_POWER = 50; ///< Maximum in-place turn power percentage in Forward mode.
/** @} */

/** @name 8. POV LED Strip
 *  @{ */
constexpr bool USE_LED_STRIP = true;           ///< Master enable flag for WS2812B POV strip updates.
constexpr uint16_t LED_STRIP_LED_COUNT = 10;   ///< Number of physical LEDs along one radius (index 0 at outer edge).
constexpr uint16_t LED_STRIP_SECTOR_COUNT = 96; ///< Number of angular sectors per full rotation.
/// Per-pixel angular sector divisors allowing inner LEDs to share pre-blended colors over wider arcs.
constexpr uint8_t LED_STRIP_SECTOR_DIVISORS[LED_STRIP_LED_COUNT] = {1, 1, 1, 1, 2, 2, 4, 4, 8, 16};
constexpr uint16_t LED_STRIP_REFRESH_HZ = 1200; ///< Maximum POV strip refresh rate in Hz.
constexpr uint8_t LED_STRIP_BRIGHTNESS = 32;    ///< Global LED strip brightness scaling (0..255).

static_assert(LED_STRIP_LED_COUNT > 1, "The POV strip needs at least two LEDs");
static_assert(LED_STRIP_SECTOR_COUNT > 0, "The POV strip needs at least one angular sector");
static_assert(LED_STRIP_REFRESH_HZ > 0, "The POV strip refresh rate must be positive");
static_assert(LED_STRIP_REFRESH_HZ <= 1000000, "The POV strip refresh interval must be at least one microsecond");
/** @} */

/** @name 9. Telemetry
 *  @note Uses private payload subtype 0xF3 inside CRSF frame type 0x80.
 *        Do not enable together with ArduPilot/Yaapu passthrough telemetry.
 *  @{ */
constexpr bool TELEMETRY_ENABLED = true;       ///< Master enable flag for CRSF telemetry transmission.
constexpr uint32_t TELEMETRY_INTERVAL_MS = 500; ///< Periodic telemetry transmission interval in milliseconds.
/** @} */

} // namespace RobotConfig

// ==========================================
// COMPILE-TIME MAPPINGS
// ==========================================

/**
 * @def RECEIVER_INPUT_MAP(X)
 * @brief X-macro mapping 1-based CRSF channels to strongly typed ReceiverInput fields.
 *
 * Format: `X(fieldName, inputType, oneBasedChannel)`
 * Supported input types: `Stick`, `Potentiometer`, `TwoStateSwitch`, `ThreeStateSwitch`, `SixStateSwitch`.
 */
#define RECEIVER_INPUT_MAP(X)                                                                                          \
    X(rightStickHorizontal, Stick, 1)                                                                                  \
    X(rightStickVertical, Stick, 2)                                                                                    \
    X(leftStickVertical, Stick, 3)                                                                                     \
    X(leftStickHorizontal, Stick, 4)                                                                                   \
    X(leftSwitch, TwoStateSwitch, 5)                                                                                   \
    X(left3StateSwitch, ThreeStateSwitch, 6)                                                                           \
    X(right3StateSwitch, ThreeStateSwitch, 7)                                                                          \
    X(rightSwitch, TwoStateSwitch, 8)                                                                                  \
    X(leftPot, Potentiometer, 9)                                                                                       \
    X(rightPot, Potentiometer, 10)                                                                                     \
    X(sixStateSwitch, SixStateSwitch, 11)                                                                              \
    X(leftShoulderSwitch, TwoStateSwitch, 12)

/**
 * @def TELEMETRY_FIELD_MAP(X)
 * @brief X-macro defining the TelemetryData struct fields and CRSF wire layout.
 *
 * Format: `X(fieldName, fieldType)`
 * Supported field types: `int8_t`, `uint8_t`, `int16_t`, `uint16_t`, `int32_t`, `uint32_t`, `float`.
 * Also parsed by `scripts/generate_telemetry_lua.py` to keep EdgeTX Lua scripts synchronized.
 */
#define TELEMETRY_FIELD_MAP(X)                                                                                         \
    X(mode, uint8_t)                                                                                                   \
    X(rpm, float)                                                                                                      \
    X(accel1X, float)                                                                                                  \
    X(accel1Y, float)                                                                                                  \
    X(accel1Z, float)                                                                                                  \
    X(accel2X, float)                                                                                                  \
    X(accel2Y, float)                                                                                                  \
    X(accel2Z, float)                                                                                                  \
    X(escLeftRpm, int32_t)                                                                                             \
    X(escLeftVolts, float)                                                                                             \
    X(escRightRpm, int32_t)                                                                                            \
    X(escRightVolts, float)

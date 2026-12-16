/**
 * @file IRobot.h
 * @brief Core robot state, hardware registry, and drive mode interface definitions.
 */

#pragma once

#include "IAccel.h"
#include "IReceiver.h"
#include "ITelemetryLink.h"
#include "IMotor.h"
#include "IEscFeedback.h"

#include "IndicatorLED.h"
#include "POVDisplay.h"
#include "DriveModeType.h"
#include "ReceiverInput.h"
#include "ThreadSafe.h"

#include <stdint.h>

/**
 * @struct RobotState
 * @brief Thread-safe runtime state shared across FreeRTOS tasks and CPU cores.
 */
struct RobotState {
    ThreadSafe<uint32_t> currentMs{0};                        ///< Current control loop timestamp in milliseconds.
    ThreadSafe<bool> isConnected{false};                      ///< True when the RC radio link is active.
    ThreadSafe<DriveModeType> requestedMode{DriveModeType::Idle}; ///< Target drive mode decoded from RC switches.
    ThreadSafe<DriveModeType> currentMode{DriveModeType::Idle};   ///< Currently executing drive mode.

    ThreadSafe<AccelData> accel1{}; ///< Latest calibrated reading from accelerometer 1.
    ThreadSafe<AccelData> accel2{}; ///< Latest calibrated reading from accelerometer 2.

    // --- ESC Telemetry ---
    ThreadSafe<int32_t> escLeftRpm{0};    ///< Left ESC mechanical speed in RPM.
    ThreadSafe<float> escLeftVolts{0.0f}; ///< Left ESC battery voltage in volts.
    ThreadSafe<int32_t> escRightRpm{0};   ///< Right ESC mechanical speed in RPM.
    ThreadSafe<float> escRightVolts{0.0f}; ///< Right ESC battery voltage in volts.
};

/**
 * @struct RobotHardware
 * @brief Non-owning pointers to initialized hardware driver instances.
 */
struct RobotHardware {
    IMotor* leftMotor = nullptr;              ///< Left drive motor controller.
    IMotor* rightMotor = nullptr;             ///< Right drive motor controller.
    IEscFeedback* leftEscFeedback = nullptr;  ///< Left ESC telemetry feedback interface.
    IEscFeedback* rightEscFeedback = nullptr; ///< Right ESC telemetry feedback interface.
    IReceiver* rx = nullptr;                  ///< RC receiver driver.
    ITelemetryLink* telemetryLink = nullptr;  ///< Downlink telemetry transmitter.
    IAccel* accel1 = nullptr;                 ///< Primary high-g accelerometer.
    IAccel* accel2 = nullptr;                 ///< Secondary high-g accelerometer.
    IndicatorLED* indicator = nullptr;        ///< Discrete status indicator LED controller.
    POVDisplay* povDisplay = nullptr;         ///< Rotating WS2812B POV LED strip controller.
};

/**
 * @struct RobotCore
 * @brief Top-level context combining shared RobotState and RobotHardware pointers.
 */
struct RobotCore {
    RobotState state; ///< Thread-safe dynamic runtime state.
    RobotHardware hw; ///< Pointers to physical hardware drivers.
};

/**
 * @class IRobotMode
 * @brief Abstract interface implemented by all robot drive modes (e.g., Idle, Forward, Spin).
 */
class IRobotMode {
  public:
    virtual ~IRobotMode() = default;

    /**
     * @brief Called once whenever this mode becomes active (or after recovering from failsafe).
     *
     * @param robot Shared robot state and hardware context.
     */
    virtual void init(RobotCore& robot) = 0;

    /**
     * @brief Executes one control loop iteration for this drive mode.
     *
     * @param robot Shared robot state and hardware context.
     * @param input Normalized RC transmitter inputs for the current cycle.
     */
    virtual void execute(RobotCore& robot, const ReceiverInput& input) = 0;

    /**
     * @brief Populates mode-relevant fields of an outgoing telemetry packet.
     *
     * Fields left unset remain empty optionals and are flagged invalid on the wire.
     *
     * @param robot Read-only shared robot context.
     * @param[out] data Outgoing TelemetryData structure to populate.
     */
    virtual void fillTelemetryData(const RobotCore& robot, TelemetryData& data) const = 0;
};

/**
 * @file DriveModeType.h
 * @brief Enumeration of available robot operating modes.
 */

#pragma once

#include <stdint.h>

/**
 * @enum DriveModeType
 * @brief Identifies the active or requested drive mode of the robot state machine.
 */
enum DriveModeType : uint8_t {
    Invalid, ///< Uninitialized or invalid mode value.
    Idle,    ///< Safe disarmed mode with all motors stopped.
    Forward, ///< Conventional differential drive mode.
    Spin     ///< Melty Brain rotational translation mode.
};

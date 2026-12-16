/**
 * @file IMotor.h
 * @brief Abstract hardware interface for bidirectional motor/ESC drivers.
 */

#pragma once
#include <stdint.h>

/**
 * @class IMotor
 * @brief Common control interface for motor and ESC actuators.
 */
class IMotor {
  public:
    virtual ~IMotor() = default;

    /**
     * @brief Initializes hardware peripherals required to drive the motor.
     *
     * @return true if initialization succeeded, false otherwise.
     */
    virtual bool init() = 0;

    /**
     * @brief Configures logical direction inversion for commanded motor speeds.
     *
     * @param reversed True to invert the motor direction, false for normal polarity.
     */
    virtual void setReversed(bool reversed) = 0;

    /**
     * @brief Immediately commands zero throttle to stop the motor.
     */
    virtual void stop() = 0;

    /**
     * @brief Commands a normalized bidirectional motor speed.
     *
     * @param speed Target speed normalized to [-1000, 1000] (0 stops the motor).
     * @param currentMs Current system time in milliseconds used for timing guards.
     */
    virtual void setSpeed(int16_t speed, uint32_t currentMs) = 0;
};

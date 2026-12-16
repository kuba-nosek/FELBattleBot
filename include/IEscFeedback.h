/**
 * @file IEscFeedback.h
 * @brief Abstract interface for reading real-time telemetry feedback from an ESC.
 */

#pragma once
#include <stdint.h>

/**
 * @class IEscFeedback
 * @brief Provides access to motor speed and electrical telemetry reported by an ESC.
 */
class IEscFeedback {
  public:
    virtual ~IEscFeedback() = default;

    /**
     * @brief Checks whether the most recent telemetry reply from the ESC was valid.
     *
     * @return true if fresh, error-free telemetry is available, false otherwise.
     */
    virtual bool isFeedbackValid() const = 0;

    /**
     * @brief Returns the latest measured mechanical motor speed.
     *
     * @return Motor speed in revolutions per minute (RPM).
     */
    virtual int32_t getRpm() const = 0;

    /**
     * @brief Returns the latest measured supply/battery voltage.
     *
     * @return Voltage in volts (or NAN if unavailable).
     */
    virtual float getVoltage() const = 0;

    /**
     * @brief Returns the latest measured motor current draw.
     *
     * @return Current in amperes (or NAN if unavailable).
     */
    virtual float getCurrent() const = 0;
};

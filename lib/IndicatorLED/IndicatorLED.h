/**
 * @file IndicatorLED.h
 * @brief Status LED driver supporting persistent indications, priority animations, and timed flashes.
 */

#pragma once

#include <freertos/FreeRTOS.h>
#include <stdint.h>

/**
 * @enum LEDIndication
 * @brief Persistent base visual patterns representing robot operating state or errors.
 */
enum class LEDIndication : uint8_t {
    Off = 0,       ///< LED permanently off.
    Idle,          ///< Double-blink heartbeat every 2 seconds.
    Forward,       ///< Continuous solid light.
    Spin,          ///< Externally scheduled microsecond flashes (e.g., heading indicator).
    Failsafe,      ///< Slow 2 Hz blink indicating RC link loss.
    LowBattery,    ///< Double-blink every 1 second.
    HardwareError, ///< Rapid ~16 Hz strobe indicating fatal hardware initialization error.
    OTA_Waiting,   ///< OTA AP active, waiting for Wi-Fi client (3 blinks / 2 s).
    OTA_Connected, ///< Wi-Fi client connected to OTA AP (3 blinks + long pulse / 2 s).
    OTA_Updating   ///< Firmware flash write in progress (10 Hz strobe).
};

/**
 * @enum LEDAnimation
 * @brief Short, high-priority one-shot animations that temporarily override the base indication.
 */
enum class LEDAnimation : uint8_t {
    None = 0,     ///< No active animation.
    Bootup,       ///< 4 Hz blink for 2000 ms on startup.
    ModeChanged,  ///< 10 Hz blink for 500 ms on drive mode transition.
    ErrorAlert,   ///< 5 Hz blink for 3000 ms on recoverable error.
    TelemetrySent ///< Single 50 ms pulse over a 100 ms window.
};

/**
 * @class IndicatorLED
 * @brief Manages a single GPIO status LED with thread-safe flash scheduling.
 */
class IndicatorLED {
  public:
    /**
     * @brief Constructs an IndicatorLED driver instance.
     *
     * @param pin GPIO pin connected to the status LED.
     */
    explicit IndicatorLED(uint8_t pin);

    /**
     * @brief Configures the LED GPIO pin as an output and sets it LOW.
     */
    void init();

    /**
     * @brief Sets the persistent base indication mode.
     *
     * Clears any running or pending scheduled flash when switching to a different mode.
     *
     * @param mode Target persistent LEDIndication state.
     */
    void setIndication(LEDIndication mode);

    /**
     * @brief Starts a timed one-shot animation that temporarily overrides the base indication.
     *
     * @param mode Animation pattern to play.
     */
    void playAnimation(LEDAnimation mode);

    /**
     * @brief Schedules a single microsecond-timed flash relative to the current time.
     *
     * Thread-safe via a FreeRTOS spinlock. Respects the minimum gap after any running
     * or recently completed flash and replaces a pending flash only if the new start is earlier.
     *
     * @param startTimeFromNowUs Delay before the flash turns ON, in microseconds.
     * @param flashDurationUs Flash ON duration, in microseconds (must be > 0).
     * @param minimumTimeBetweenFlashesUs Minimum OFF gap required between consecutive flashes, in microseconds.
     */
    void scheduleFlash(uint32_t startTimeFromNowUs, uint32_t flashDurationUs, uint32_t minimumTimeBetweenFlashesUs);

    /**
     * @brief Cancels any pending scheduled flash without interrupting a flash already in progress.
     */
    void cancelScheduledFlash();

    /**
     * @brief Evaluates active animations, scheduled flashes, and base patterns and updates the GPIO output.
     *
     * Must be called cyclically from the main loop or a dedicated LED task.
     */
    void update();

  private:
    uint8_t _pin;                     ///< Status LED GPIO pin.
    LEDIndication _currentIndication; ///< Active persistent indication state.
    LEDAnimation _currentAnimation;   ///< Active one-shot animation.

    bool _animationActive;         ///< True while a one-shot animation is running.
    uint32_t _animationStartMs;    ///< Start timestamp of the active animation (ms).
    uint32_t _animationDurationMs; ///< Duration of the active animation (ms).

    uint32_t _lastToggleMs; ///< Reserved blink timer variable.
    bool _ledState;         ///< Cached physical LED output state.
    uint8_t _stepCounter;   ///< Reserved pattern step counter.

    bool _flashRunning;   ///< True while a scheduled flash pulse is ON.
    uint32_t _flashEndUs; ///< Microsecond deadline when the running flash ends.

    bool _flashPending;             ///< True when a future flash is queued.
    uint32_t _pendingFlashStartUs;  ///< Scheduled start timestamp (us).
    uint32_t _pendingFlashDurationUs; ///< Scheduled pulse duration (us).
    uint32_t _pendingMinimumGapUs;  ///< Minimum OFF gap before this flash can start (us).

    bool _hasLastFlashEnd;  ///< True if at least one flash has finished in the current indication.
    uint32_t _lastFlashEndUs; ///< Timestamp (us) when the last flash turned OFF.

    portMUX_TYPE _flashStateLock = portMUX_INITIALIZER_UNLOCKED; ///< Spinlock protecting flash state across cores.
};

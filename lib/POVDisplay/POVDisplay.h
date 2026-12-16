/**
 * @file POVDisplay.h
 * @brief Hardware RMT driver for a radial WS2812B Persistence-of-Vision (POV) LED strip.
 */

#pragma once

#include "GeneratedLEDStripImages.h"
#include "config.h"

#include <driver/rmt_tx.h>
#include <freertos/FreeRTOS.h>
#include <stdint.h>

/**
 * @enum POVDisplayMode
 * @brief Operating mode of the WS2812B LED strip.
 */
enum class POVDisplayMode : uint8_t {
    Static,  ///< Time-based solid or blinking status patterns across all pixels.
    Spinning ///< Angle-integrated polar image rendering for Melty Brain rotation.
};

/**
 * @class POVDisplay
 * @brief Renders static animations and spinning polar POV images onto a WS2812B strip via ESP32 RMT.
 */
class POVDisplay {
  public:
    /**
     * @brief Constructs a POVDisplay controller for a WS2812B strip on a given GPIO pin.
     *
     * @param pin GPIO pin connected to the WS2812B data input line.
     */
    explicit POVDisplay(uint8_t pin);

    /**
     * @brief Waits for any pending RMT transmission to finish and releases RMT channel and encoder resources.
     */
    ~POVDisplay();

    /**
     * @brief Allocates and enables the ESP32 RMT TX channel and WS2812B bytes encoder, then clears all LEDs.
     *
     * Does nothing if RobotConfig::USE_LED_STRIP is false.
     */
    void init();

    /**
     * @brief Switches between static status patterns and spinning POV image rendering.
     *
     * Marks the display for angular integration and animation timer reset on change.
     *
     * @param mode Target POVDisplayMode.
     */
    void setMode(POVDisplayMode mode);

    /**
     * @brief Selects the active static pattern or spinning POV image.
     *
     * Marks the display for angular integration and animation timer reset on change.
     *
     * @param animation Target LEDStripAnimation identifier.
     */
    void setAnimation(LEDStripAnimation animation);

    /**
     * @brief Updates the signed angular velocity used for angle integration in Spinning mode.
     *
     * @param radiansPerSecond Robot rotation rate in radians per second.
     */
    void setAngularVelocity(float radiansPerSecond);

    /**
     * @brief Advances angle integration, renders the current frame, applies brightness, and transmits changed pixels.
     *
     * Enforces RobotConfig::LED_STRIP_REFRESH_HZ and skips transmission when no pixel changed.
     * Must be called cyclically from the LED task.
     */
    void update();

  private:
    uint8_t _pin; ///< GPIO pin connected to the WS2812B strip.

    POVDisplayMode _mode;            ///< Active rendering mode (Static or Spinning).
    LEDStripAnimation _animation;    ///< Active animation or POV image selection.
    float _angularVelocityRadPerSec; ///< Latest supplied angular velocity in rad/s.
    bool _modeChanged;               ///< Flag set when _mode changes, triggering state reset.
    bool _animationChanged;          ///< Flag set when _animation changes, triggering state reset.

    float _angleRadians;        ///< Integrated heading angle in radians [0, 2*pi).
    uint32_t _lastIntegrationUs; ///< Timestamp (us) of the last angle integration update.
    uint32_t _lastRefreshUs;    ///< Timestamp (us) of the last transmitted LED frame.
    uint32_t _animationStartMs; ///< Timestamp (ms) when the current static animation started.
    bool _frameSent;            ///< True once the first rendered frame has been transmitted.

    uint32_t _pixels[RobotConfig::LED_STRIP_LED_COUNT];     ///< Working 24-bit 0xRRGGBB pixel buffer.
    uint32_t _lastPixels[RobotConfig::LED_STRIP_LED_COUNT]; ///< Previously transmitted 0xRRGGBB pixel buffer.

    rmt_channel_handle_t _tx = nullptr;                    ///< ESP32 RMT TX channel handle.
    rmt_encoder_handle_t _encoder = nullptr;               ///< ESP32 RMT bytes encoder for WS2812B timing.
    uint8_t _txBytes[RobotConfig::LED_STRIP_LED_COUNT * 3]{}; ///< Packed GRB byte buffer transmitted via RMT.
    portMUX_TYPE _stateLock = portMUX_INITIALIZER_UNLOCKED;   ///< Reserved spinlock for display state synchronization.

    /**
     * @brief Fills the pixel buffer with a uniform time-based static status color or blink pattern.
     *
     * @param animation Static status animation to render.
     * @param elapsedMs Milliseconds elapsed since the animation started.
     */
    void renderStaticStrip(LEDStripAnimation animation, uint32_t elapsedMs);

    /**
     * @brief Fills the pixel buffer with the generated polar image row matching the current angular sector.
     *
     * @param animation Spinning POV image identifier.
     */
    void renderSpinningStrip(LEDStripAnimation animation);

    /**
     * @brief Scales all pixels in _pixels by RobotConfig::LED_STRIP_BRIGHTNESS.
     */
    void applyBrightness();

    /**
     * @brief Copies the first pixelCount entries from _pixels into _lastPixels for delta detection.
     *
     * @param pixelCount Number of leading pixels that were transmitted.
     */
    void rememberPixels(uint16_t pixelCount);

    /**
     * @brief Converts the leading pixelCount RGB pixels to GRB bytes and queues an RMT transfer.
     *
     * @param pixelCount Number of leading pixels to transmit.
     * @return true if the previous transfer completed within 5 ms and the new transfer was queued, false otherwise.
     */
    bool transmitFrame(uint16_t pixelCount);
};

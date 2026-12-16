/**
 * @file IndicatorLED.cpp
 * @brief Implementation of the IndicatorLED status and flash controller.
 */

#include "IndicatorLED.h"

#include <Arduino.h>

namespace {
/**
 * @brief Checks whether a wrap-safe 32-bit microsecond timestamp has reached a deadline.
 *
 * @param currentUs Current micros() timestamp.
 * @param deadlineUs Target deadline timestamp.
 * @return true if currentUs is at or past deadlineUs.
 */
bool hasReached(uint32_t currentUs, uint32_t deadlineUs) {
    return static_cast<int32_t>(currentUs - deadlineUs) >= 0;
}

/**
 * @brief Performs wrap-safe comparison to check if one microsecond timestamp precedes another.
 *
 * @param firstUs First timestamp.
 * @param secondUs Second timestamp.
 * @return true if firstUs is earlier than secondUs.
 */
bool isEarlier(uint32_t firstUs, uint32_t secondUs) {
    return static_cast<int32_t>(firstUs - secondUs) < 0;
}

/**
 * @brief Validates flash timing parameters against 32-bit signed wrap-around limits.
 *
 * @param startTimeFromNowUs Delay before flash start in microseconds.
 * @param flashDurationUs Flash duration in microseconds.
 * @param minimumTimeBetweenFlashesUs Minimum gap between flashes in microseconds.
 * @return true if all parameters are valid and safe for signed wrap arithmetic.
 */
bool isFlashValid(uint32_t startTimeFromNowUs, uint32_t flashDurationUs, uint32_t minimumTimeBetweenFlashesUs) {
    if(flashDurationUs == 0) return false;
    if(startTimeFromNowUs > INT32_MAX) return false;
    if(flashDurationUs > INT32_MAX) return false;

    const uint32_t maximumGapUs = static_cast<uint32_t>(INT32_MAX) - flashDurationUs;
    return minimumTimeBetweenFlashesUs <= maximumGapUs;
}
} // namespace

IndicatorLED::IndicatorLED(uint8_t pin)
    : _pin(pin), _currentIndication(LEDIndication::Off), _currentAnimation(LEDAnimation::None),
      _animationActive(false), _animationStartMs(0), _animationDurationMs(0), _lastToggleMs(0), _ledState(false),
      _stepCounter(0), _flashRunning(false), _flashEndUs(0), _flashPending(false), _pendingFlashStartUs(0),
      _pendingFlashDurationUs(0), _pendingMinimumGapUs(0), _hasLastFlashEnd(false), _lastFlashEndUs(0) {}

void IndicatorLED::init() {
    pinMode(_pin, OUTPUT);
    digitalWrite(_pin, LOW);
}

void IndicatorLED::setIndication(LEDIndication mode) {
    if(_currentIndication == mode) return;

    _currentIndication = mode;

    portENTER_CRITICAL(&_flashStateLock);
    _flashRunning = false;
    _flashPending = false;
    _hasLastFlashEnd = false;
    portEXIT_CRITICAL(&_flashStateLock);
}

void IndicatorLED::playAnimation(LEDAnimation mode) {
    _currentAnimation = mode;
    _animationActive = true;
    _animationStartMs = millis();

    switch(mode) {
        case LEDAnimation::Bootup:
            _animationDurationMs = 2000;
            break;
        case LEDAnimation::ModeChanged:
            _animationDurationMs = 500;
            break;
        case LEDAnimation::ErrorAlert:
            _animationDurationMs = 3000;
            break;
        case LEDAnimation::TelemetrySent:
            _animationDurationMs = 100;
            break;
        default:
            _animationDurationMs = 1000;
            break;
    }
}

void IndicatorLED::scheduleFlash(uint32_t startTimeFromNowUs, uint32_t flashDurationUs,
                                 uint32_t minimumTimeBetweenFlashesUs) {
    if(!isFlashValid(startTimeFromNowUs, flashDurationUs, minimumTimeBetweenFlashesUs)) return;

    const uint32_t currentUs = micros();
    const uint32_t flashStartUs = currentUs + startTimeFromNowUs;
    bool shouldSchedule = true;

    portENTER_CRITICAL(&_flashStateLock);
    if(_flashRunning) {
        const uint32_t earliestStartUs = _flashEndUs + minimumTimeBetweenFlashesUs;
        shouldSchedule = !isEarlier(flashStartUs, earliestStartUs);
    } else if(_hasLastFlashEnd) {
        const uint32_t earliestStartUs = _lastFlashEndUs + minimumTimeBetweenFlashesUs;
        if(!hasReached(currentUs, earliestStartUs) && isEarlier(flashStartUs, earliestStartUs)) {
            shouldSchedule = false;
        }
    }

    if(shouldSchedule && _flashPending && !isEarlier(flashStartUs, _pendingFlashStartUs)) {
        shouldSchedule = false;
    }

    if(shouldSchedule) {
        _pendingFlashStartUs = flashStartUs;
        _pendingFlashDurationUs = flashDurationUs;
        _pendingMinimumGapUs = minimumTimeBetweenFlashesUs;
        _flashPending = true;
    }
    portEXIT_CRITICAL(&_flashStateLock);
}

void IndicatorLED::cancelScheduledFlash() {
    portENTER_CRITICAL(&_flashStateLock);
    _flashPending = false;
    portEXIT_CRITICAL(&_flashStateLock);
}

void IndicatorLED::update() {
    uint32_t currentMs = millis();
    uint32_t currentUs = micros();
    bool shouldLight = false;

    portENTER_CRITICAL(&_flashStateLock);
    if(_flashRunning && hasReached(currentUs, _flashEndUs)) {
        _flashRunning = false;
        _hasLastFlashEnd = true;
        _lastFlashEndUs = currentUs;
    }

    if(!_flashRunning && _flashPending) {
        uint32_t earliestStartUs = _pendingFlashStartUs;

        if(_hasLastFlashEnd) {
            const uint32_t endOfMinimumGapUs = _lastFlashEndUs + _pendingMinimumGapUs;
            if(!hasReached(currentUs, endOfMinimumGapUs) && isEarlier(earliestStartUs, endOfMinimumGapUs)) {
                earliestStartUs = endOfMinimumGapUs;
            }
        }

        if(hasReached(currentUs, earliestStartUs)) {
            _flashPending = false;
            _flashRunning = true;
            _flashEndUs = currentUs + _pendingFlashDurationUs;
        }
    }
    const bool flashRunning = _flashRunning;
    portEXIT_CRITICAL(&_flashStateLock);

    if(_animationActive) {
        if(currentMs - _animationStartMs >= _animationDurationMs) {
            _animationActive = false;
            _currentAnimation = LEDAnimation::None;
        }
    }

    if(_animationActive) {
        uint32_t elapsed = currentMs - _animationStartMs;
        switch(_currentAnimation) {
            case LEDAnimation::Bootup:
                // Steady flash: 125ms ON, 125ms OFF (4 Hz)
                shouldLight = (elapsed % 250) < 125;
                break;
            case LEDAnimation::ModeChanged:
                // Fast flash: 50ms ON, 50ms OFF (10 Hz)
                shouldLight = (elapsed % 100) < 50;
                break;
            case LEDAnimation::ErrorAlert:
                // Medium steady flash: 100ms ON, 100ms OFF (5 Hz)
                shouldLight = (elapsed % 200) < 100;
                break;
            case LEDAnimation::TelemetrySent:
                // Single quick pulse: 50ms ON, then OFF
                shouldLight = (elapsed < 50);
                break;
            default:
                // Solid ON
                shouldLight = true;
                break;
        }
    } else {
        switch(_currentIndication) {
            case LEDIndication::Off:
                // Completely OFF
                shouldLight = false;
                break;
            case LEDIndication::Idle: {
                // Heartbeat: 2 quick blinks every 2 seconds (100ms ON, 100ms OFF, 100ms ON)
                uint32_t cycle = currentMs % 2000;
                shouldLight = (cycle < 100) || (cycle > 200 && cycle < 300);
                break;
            }
            case LEDIndication::Forward:
                // Solid ON
                shouldLight = true;
                break;
            case LEDIndication::Spin:
                // Externally triggered dynamic flash (heading based)
                shouldLight = flashRunning;
                break;
            case LEDIndication::Failsafe:
                // Slow steady flash: 250ms ON, 250ms OFF (2 Hz)
                shouldLight = (currentMs % 500) < 250;
                break;
            case LEDIndication::HardwareError:
                // Very fast strobe: 30ms ON, 30ms OFF (~16 Hz)
                shouldLight = (currentMs % 60) < 30;
                break;
            case LEDIndication::LowBattery: {
                // 2 quick blinks every 1 second
                uint32_t cycle = currentMs % 1000;
                shouldLight = (cycle < 100) || (cycle > 200 && cycle < 300);
                break;
            }
            case LEDIndication::OTA_Waiting: {
                // OTA Prefix: 3 quick blinks every 2 seconds
                uint32_t cycle = currentMs % 2000;
                shouldLight = (cycle < 100) || (cycle > 200 && cycle < 300) || (cycle > 400 && cycle < 500);
                break;
            }
            case LEDIndication::OTA_Connected: {
                // OTA Prefix + Long confirmation pulse in the second half
                uint32_t cycle = currentMs % 2000;
                shouldLight = (cycle < 100) || (cycle > 200 && cycle < 300) || (cycle > 400 && cycle < 500) || (cycle > 1000 && cycle < 1800);
                break;
            }
            case LEDIndication::OTA_Updating:
                // Fast strobe to mask processor jitter during flash write (10 Hz)
                shouldLight = (currentMs % 100) < 50;
                break;
            default:
                break;
        }
    }

    if(_ledState != shouldLight) {
        _ledState = shouldLight;
        digitalWrite(_pin, _ledState ? HIGH : LOW);
    }
}

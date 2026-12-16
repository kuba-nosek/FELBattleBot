/**
 * @file LEDStripMath.h
 * @brief Pure math helpers for POV angular integration, sector mapping, refresh timing, and delta transmission.
 */

#pragma once

#include <cmath>
#include <stdint.h>

/**
 * @namespace LEDStripMath
 * @brief Stateless arithmetic utilities supporting the rotating POV LED strip renderer.
 */
namespace LEDStripMath {

constexpr float TWO_PI_RADIANS = 6.28318530718f;      ///< Full circle angle in radians (2*pi).
constexpr float MICROSECONDS_TO_SECONDS = 0.000001f;  ///< Conversion factor from microseconds to seconds.

/**
 * @struct IntegrationState
 * @brief Result of a single angular integration step.
 */
struct IntegrationState {
    float angleRadians;    ///< Updated wrapped heading angle in radians [0, 2*pi).
    uint32_t lastUpdateUs; ///< Timestamp of this integration step in microseconds.
};

/**
 * @brief Wraps an arbitrary angle in radians into the half-open interval [0, 2*pi).
 *
 * @param angleRadians Input angle in radians.
 * @return Equivalent angle normalized to [0, 2*pi).
 */
inline float wrapRadians(float angleRadians) {
    const float wrapped = std::fmod(angleRadians, TWO_PI_RADIANS);
    return wrapped < 0.0f ? wrapped + TWO_PI_RADIANS : wrapped;
}

/**
 * @brief Integrates angular velocity over an elapsed microsecond interval and wraps the result.
 *
 * @param angleRadians Current angle in radians.
 * @param radiansPerSecond Signed angular velocity in rad/s (non-finite values leave the angle unchanged).
 * @param elapsedUs Elapsed time since the previous update in microseconds.
 * @return Updated wrapped angle in radians [0, 2*pi).
 */
inline float integrateAngle(float angleRadians, float radiansPerSecond, uint32_t elapsedUs) {
    if(!std::isfinite(radiansPerSecond)) return angleRadians;

    const float elapsedSeconds = static_cast<float>(elapsedUs) * MICROSECONDS_TO_SECONDS;
    return wrapRadians(angleRadians + radiansPerSecond * elapsedSeconds);
}

/**
 * @brief Advances or resets the POV angular integration state.
 *
 * @param angleRadians Previous integrated angle in radians.
 * @param lastUpdateUs Timestamp of the previous integration step in microseconds.
 * @param currentUs Current micros() timestamp in microseconds.
 * @param radiansPerSecond Signed angular velocity in rad/s.
 * @param reset If true, resets the angle to 0.0 rad at currentUs.
 * @return Updated IntegrationState containing the new angle and timestamp.
 */
inline IntegrationState updateIntegration(float angleRadians, uint32_t lastUpdateUs, uint32_t currentUs,
                                          float radiansPerSecond, bool reset) {
    if(reset) return {0.0f, currentUs};

    return {integrateAngle(angleRadians, radiansPerSecond, currentUs - lastUpdateUs), currentUs};
}

/**
 * @brief Maps an angle in radians to a discrete angular sector index.
 *
 * @param angleRadians Current angle in radians.
 * @param sectorCount Total number of angular sectors per revolution.
 * @return Sector index in [0, sectorCount - 1], or 0 if sectorCount is 0 or angleRadians is non-finite.
 */
inline uint16_t angleToSector(float angleRadians, uint16_t sectorCount) {
    if(sectorCount == 0 || !std::isfinite(angleRadians)) return 0;

    const float wrappedAngle = wrapRadians(angleRadians);
    const float sector = wrappedAngle * static_cast<float>(sectorCount) / TWO_PI_RADIANS;
    const uint16_t sectorIndex = static_cast<uint16_t>(sector);
    return sectorIndex < sectorCount ? sectorIndex : 0;
}

/**
 * @brief Determines whether enough time has elapsed to transmit a new LED strip frame.
 *
 * @param currentUs Current micros() timestamp in microseconds.
 * @param lastRefreshUs Timestamp of the previous transmitted frame in microseconds.
 * @param intervalUs Minimum interval between frames in microseconds.
 * @param frameSent True if at least one frame has already been transmitted.
 * @return true if no frame has been sent yet or the refresh interval has elapsed.
 */
inline bool shouldRefresh(uint32_t currentUs, uint32_t lastRefreshUs, uint32_t intervalUs, bool frameSent) {
    return !frameSent || currentUs - lastRefreshUs >= intervalUs;
}

/**
 * @brief Computes the shortest prefix length containing all pixels that changed since the last transmission.
 *
 * Allows WS2812B transfers to stop immediately after the last modified pixel from index 0.
 *
 * @param pixels Pointer to the newly rendered RGB pixel buffer.
 * @param transmittedPixels Pointer to the previously transmitted RGB pixel buffer.
 * @param pixelCount Total number of pixels in both buffers.
 * @return Number of leading pixels to transmit (0 if both buffers are identical).
 */
inline uint16_t changedPrefixLength(const uint32_t* pixels, const uint32_t* transmittedPixels,
                                    uint16_t pixelCount) {
    while(pixelCount > 0) {
        const uint16_t pixelIndex = pixelCount - 1;
        if(pixels[pixelIndex] != transmittedPixels[pixelIndex]) break;
        --pixelCount;
    }
    return pixelCount;
}

} // namespace LEDStripMath

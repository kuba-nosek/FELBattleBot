/**
 * @file IAccel.h
 * @brief Abstract hardware interface and data container for 3-axis accelerometers.
 */

#pragma once

/**
 * @struct AccelData
 * @brief Calibrated 3-axis linear acceleration sample in meters per second squared (m/s²).
 */
struct AccelData {
    float xMps2 = 0.0f; ///< X-axis acceleration in m/s².
    float yMps2 = 0.0f; ///< Y-axis acceleration in m/s².
    float zMps2 = 0.0f; ///< Z-axis acceleration in m/s².
};

/**
 * @class IAccel
 * @brief Abstract interface for 3-axis accelerometer drivers.
 */
class IAccel {
  public:
    virtual ~IAccel() = default;

    /**
     * @brief Initializes and verifies communication with the accelerometer.
     *
     * @return true if initialization succeeded and the sensor responded as expected, false otherwise.
     */
    virtual bool init() = 0;

    /**
     * @brief Reports whether the accelerometer is initialized and available for reads.
     *
     * @return true if the sensor is available, false otherwise.
     */
    virtual bool isAvailable() const = 0;

    /**
     * @brief Reads the latest 3-axis acceleration measurement from the sensor.
     *
     * @param[out] dataOut Structure populated with calibrated acceleration in m/s².
     * @return true if a valid sample was read, false otherwise.
     */
    virtual bool readData(AccelData& dataOut) = 0;
};

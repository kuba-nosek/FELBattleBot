/**
 * @file H3LIS331DL.h
 * @brief SPI driver for the STMicroelectronics H3LIS331DL high-g 3-axis accelerometer.
 */

#pragma once

#include "IAccel.h"
#include <stdint.h>

/**
 * @class H3LIS331DL
 * @brief Hardware driver implementing IAccel for the H3LIS331DL SPI accelerometer.
 */
class H3LIS331DL : public IAccel {
  public:
    /**
     * @brief Constructs an H3LIS331DL accelerometer driver instance.
     *
     * @param csPin GPIO pin connected to the sensor SPI chip select (CS) line.
     * @param offsetXG Static calibration offset for the X axis in g.
     * @param offsetYG Static calibration offset for the Y axis in g.
     * @param offsetZG Static calibration offset for the Z axis in g.
     */
    H3LIS331DL(uint8_t csPin, float offsetXG, float offsetYG, float offsetZG);

    /**
     * @brief Verifies sensor identity over SPI and applies the default configuration.
     *
     * Configures 1000 Hz output data rate, normal power mode with X/Y/Z axes enabled,
     * data-ready interrupt routing on INT1, Block Data Update (BDU), and ±400 g scale.
     *
     * @return true if the sensor responded with the expected WHO_AM_I ID (0x32), false otherwise.
     */
    bool init() override;

    /**
     * @brief Checks whether the sensor was successfully initialized.
     *
     * @return true if the sensor is available, false otherwise.
     */
    bool isAvailable() const override;

    /**
     * @brief Reads a 3-axis acceleration sample and converts it to m/s².
     *
     * Reads all 6 output registers in a single multi-byte SPI transaction, applies
     * the current full-scale sensitivity and static offsets, and scales to m/s².
     *
     * @param[out] dataOut Output structure populated with calibrated acceleration in m/s².
     * @return true if the sample was read successfully, false if the sensor is unavailable.
     */
    bool readData(AccelData& dataOut) override;

    /**
     * @brief Writes a single configuration byte to an H3LIS331DL register.
     *
     * Automatically updates the cached full-scale sensitivity when writing to CTRL_REG4.
     *
     * @param reg 6-bit register address.
     * @param value Byte value to write to the register.
     */
    void writeConfig(uint8_t reg, uint8_t value);

  private:
    uint8_t _csPin;             ///< SPI chip select GPIO pin.
    float _offsetXG;            ///< X-axis calibration offset in g.
    float _offsetYG;            ///< Y-axis calibration offset in g.
    float _offsetZG;            ///< Z-axis calibration offset in g.
    float _sensitivityGPerLsb;  ///< Current scale factor in g per 12-bit LSB.
    bool _isAvailable;          ///< True after a successful init() handshake.

    /**
     * @brief Reads a single byte from a sensor register over SPI.
     *
     * @param reg 6-bit register address.
     * @return Register value read from the sensor.
     */
    uint8_t readRegister(uint8_t reg);

    /**
     * @brief Reads consecutive registers in a single auto-incrementing SPI transaction.
     *
     * @param reg Starting 6-bit register address.
     * @param[out] buffer Destination buffer for received bytes.
     * @param len Number of consecutive bytes to read.
     */
    void readMultipleRegisters(uint8_t reg, uint8_t* buffer, uint8_t len);

    /**
     * @brief Decodes the sensitivity factor from a CTRL_REG4 register value.
     *
     * @param ctrlReg4 Raw CTRL_REG4 register byte containing FS[1:0] scale bits.
     * @return Sensitivity in g per 12-bit LSB (0.049 for ±100 g, 0.098 for ±200 g, 0.195 for ±400 g).
     */
    float getSensitivityGPerLsb(uint8_t ctrlReg4);
};

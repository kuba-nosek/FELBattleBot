/**
 * @file AM32Motor.h
 * @brief Bidirectional DShot600 and Extended DShot Telemetry (EDT) driver for AM32 ESCs.
 */

#pragma once

#include "IEscFeedback.h"
#include "IMotor.h"

#include <Arduino.h>
#include <driver/rmt_rx.h>
#include <driver/rmt_tx.h>

// --- DShot Protocol Constants ---
constexpr uint16_t DSHOT_CMD_MOTOR_STOP = 0;   ///< DShot command value for zero throttle / disarmed stop.
constexpr uint16_t DSHOT_CMD_3D_MODE_ON = 10;  ///< DShot special command to enable bidirectional 3D mode.
constexpr uint16_t DSHOT_CMD_EDT_ENABLE = 13;  ///< DShot special command to enable Extended DShot Telemetry.
constexpr uint16_t DSHOT_REVERSE_MIN = 48;     ///< Minimum DShot throttle value for reverse rotation in 3D mode.
constexpr uint16_t DSHOT_FORWARD_MIN = 1048;   ///< Minimum DShot throttle value for forward rotation in 3D mode.
constexpr int16_t SPEED_SCALE = 1000;          ///< Maximum normalized speed magnitude (range: -1000..1000).

/**
 * @enum DShotRxStatus
 * @brief Decode status of the most recent Bidirectional DShot telemetry reply.
 */
enum DShotRxStatus : uint8_t {
    DSHOT_RX_OK,       ///< Valid GCR and CRC telemetry frame decoded.
    DSHOT_RX_IDLE,     ///< No telemetry transaction has completed yet.
    DSHOT_RX_NO_REPLY, ///< Timeout or no telemetry pulses detected after the TX frame.
    DSHOT_RX_FRAMING,  ///< Unexpected initial edge polarity in the telemetry reply.
    DSHOT_RX_BAD_GCR,  ///< Invalid 5-bit GCR symbol encountered during decoding.
    DSHOT_RX_BAD_CRC   ///< Decoded 16-bit telemetry payload failed 4-bit inverted CRC check.
};

/**
 * @class AM32Motor
 * @brief Controls an AM32 ESC via Bidirectional DShot600 using ESP32 RMT TX/RX channels.
 *
 * Implements IMotor for speed control (with a zero-hold direction change guard) and
 * IEscFeedback for eRPM, voltage, current, and temperature telemetry via EDT.
 */
class AM32Motor : public IMotor, public IEscFeedback {
  public:
    /**
     * @brief Constructs an AM32Motor driver instance.
     *
     * @param gpioPin Signal GPIO pin connected to the ESC (open-drain bidirectional line).
     * @param reversed If true, inverts the sign of commanded motor speeds.
     * @param polePairs Number of motor magnetic pole pairs used to convert eRPM to mechanical RPM (clamped to >= 1).
     */
    AM32Motor(uint8_t gpioPin, bool reversed = false, uint8_t polePairs = 7);

    /**
     * @brief Disables and releases allocated ESP32 RMT TX/RX channels and encoder resources.
     */
    ~AM32Motor() override;

    // --- IMotor Interface ---

    /**
     * @brief Configures open-drain GPIO pull-up and allocates/enables RMT TX and RX channels.
     *
     * @return true if all RMT channels, callbacks, and encoders initialized successfully, false otherwise.
     */
    bool init() override;

    /**
     * @brief Sets whether motor speed commands are logically inverted.
     *
     * @param reversed True to invert rotation direction, false for normal direction.
     */
    void setReversed(bool reversed) override;

    /**
     * @brief Commands an immediate motor stop (speed 0) using the current millisecond timestamp.
     */
    void stop() override;

    /**
     * @brief Sets the normalized bidirectional motor speed and transmits a DShot600 frame.
     *
     * Enforces a 150 ms zero-hold guard before switching between forward and reverse directions
     * and clamps the speed to [-SPEED_SCALE, SPEED_SCALE].
     *
     * @param speed Target normalized speed in the range [-1000, 1000].
     * @param currentMs Current system timestamp in milliseconds used for the direction change guard.
     */
    void setSpeed(int16_t speed, uint32_t currentMs) override;

    // --- AM32 Specific Methods ---

    /**
     * @brief Queues a special DShot command to be transmitted over subsequent frames.
     *
     * @param cmd DShot command code (1..47).
     * @param repeat Number of consecutive frames to repeat the command (defaults to 10; 0 is treated as 1).
     */
    void sendCommand(uint16_t cmd, uint8_t repeat = 10);

    /**
     * @brief Returns the last applied normalized motor speed.
     *
     * @return Current normalized speed in the range [-1000, 1000].
     */
    int16_t getSpeed() const;

    // --- IEscFeedback (telemetry) Interface ---

    /**
     * @brief Indicates whether the last Bidirectional DShot reply was decoded without errors.
     *
     * @return true if the last RX status is DSHOT_RX_OK, false otherwise.
     */
    bool isFeedbackValid() const override { return _status == DSHOT_RX_OK; }

    /**
     * @brief Returns the latest mechanical motor speed computed from eRPM and pole pairs.
     *
     * @return Mechanical RPM.
     */
    int32_t getRpm() const override { return _erpm / _polePairs; }

    /**
     * @brief Returns the latest battery voltage reported via Extended DShot Telemetry (frame 0x04).
     *
     * @return Voltage in volts, or NAN if no voltage frame has been received yet.
     */
    float getVoltage() const override { return _edtVolts; }

    /**
     * @brief Returns the latest current draw reported via Extended DShot Telemetry (frame 0x06).
     *
     * @return Current in amperes, or NAN if no current frame has been received yet.
     */
    float getCurrent() const override { return _edtAmps; }

    /**
     * @brief Returns the latest ESC temperature reported via Extended DShot Telemetry (frame 0x02).
     *
     * @return Temperature in degrees Celsius, or NAN if no temperature frame has been received yet.
     */
    float getTemperature() const { return _edtTemp; }

    /**
     * @brief Checks whether at least one valid Extended DShot Telemetry (EDT) frame has been received.
     *
     * @return true if an EDT frame has been observed, false otherwise.
     */
    bool isEdtSeen() const { return _edtSeen; }

    /**
     * @brief Returns the 4-bit type code of the most recently received EDT frame.
     *
     * @return Last EDT frame type (e.g., 0x02 temperature, 0x04 voltage, 0x06 current, 0x0E status), or 0 if none.
     */
    uint8_t getLastEdtType() const { return _lastEdtType; }

  private:
    uint8_t _gpioPin;     ///< Bidirectional DShot signal GPIO pin.
    bool _reversed;       ///< Direction inversion flag.
    uint8_t _polePairs;   ///< Motor magnetic pole pair count.
    bool _initialized;    ///< True after successful init().

    bool _edtEnabled = false; ///< Reserved EDT enable state flag.

    int8_t _lastDirection;  ///< Last active rotation sign (-1, 0, or +1).
    bool _atZero;           ///< True while holding zero throttle for direction change guard.
    uint32_t _zeroSinceMs;  ///< Timestamp (ms) when zero throttle started.
    int16_t _currentSpeed;  ///< Last accepted normalized speed command.

    rmt_channel_handle_t _tx = nullptr;  ///< ESP32 RMT TX channel handle.
    rmt_channel_handle_t _rx = nullptr;  ///< ESP32 RMT RX channel handle.
    rmt_encoder_handle_t _enc = nullptr; ///< ESP32 RMT copy encoder handle.

    uint16_t _tbit = 0;         ///< DShot600 bit period in RMT ticks.
    uint16_t _t0h = 0;          ///< Logic-0 active pulse width in RMT ticks.
    uint16_t _t1h = 0;          ///< Logic-1 active pulse width in RMT ticks.
    uint32_t _telemQ8 = 0;      ///< Telemetry GCR bit period in Q8 fixed-point RMT ticks.
    uint16_t _gapMin = 0;       ///< Minimum HIGH turnaround gap separating TX echo from RX reply.
    uint32_t _rxIdleNs = 60000; ///< RMT RX idle threshold in nanoseconds.

    rmt_symbol_word_t _txSym[16];  ///< Encoded 16-bit DShot TX symbol buffer.
    rmt_symbol_word_t _rxBuf[64];  ///< RMT RX symbol buffer capturing TX echo and telemetry reply.
    volatile size_t _rxCount = 0;  ///< Symbol count written by the RMT RX ISR callback.
    volatile bool _rxDone = false; ///< Completion flag set by onRxDone().
    bool _rxArmed = false;         ///< True when an RMT RX capture is currently armed.

    uint16_t _frame = 0;      ///< Most recently assembled 16-bit DShot frame.
    uint16_t _cmd = 0;        ///< Active queued DShot command value.
    uint8_t _cmdRepeat = 0;   ///< Remaining repetitions for the queued DShot command.
    uint16_t _echoPulses = 0; ///< Number of RX pulses belonging to the TX echo.
    int64_t _beginUs = 0;     ///< Timestamp (us) of the first sendRaw() call used for arming hold.
    bool _escArmed = false;   ///< True once the initial 2 s zero-throttle arming hold has elapsed.

    DShotRxStatus _status = DSHOT_RX_IDLE; ///< Status of the last telemetry decode.
    uint32_t _erpm = 0;                    ///< Latest decoded electrical RPM.
    uint32_t _periodUs = 0;                ///< Latest decoded commutation period in microseconds.
    int64_t _lastOkUs = 0;                 ///< Timestamp (us) of the last valid eRPM frame.

    bool _edtSeen = false;      ///< True once any EDT frame has been decoded.
    float _edtTemp = NAN;       ///< Latest EDT temperature (°C).
    float _edtVolts = NAN;      ///< Latest EDT battery voltage (V).
    float _edtAmps = NAN;       ///< Latest EDT current (A).

    bool _mode3dSent = false;   ///< True after DSHOT_CMD_3D_MODE_ON has been queued.
    int64_t _lastCmdUs = 0;     ///< Timestamp (us) of the last EDT retry attempt.
    uint8_t _lastEdtType = 0;   ///< Type nibble of the last received EDT frame.

    /**
     * @brief Completes the previous RX telemetry capture, manages arming/EDT commands, and transmits a DShot frame.
     *
     * @param value Raw 11-bit DShot value (0 for stop, 1..47 for commands, 48..2047 for throttle).
     * @return true if a fresh telemetry frame from the prior transmission decoded with DSHOT_RX_OK.
     */
    bool sendRaw(uint16_t value);

    /**
     * @brief Encodes an 11-bit DShot value with telemetry bit and inverted CRC into RMT TX symbols.
     *
     * @param value Raw 11-bit DShot value.
     */
    void buildFrame(uint16_t value);

    /**
     * @brief Arms the RMT RX channel to capture the TX loopback echo and subsequent ESC reply.
     */
    void armRx();

    /**
     * @brief Extracts and validates a 21-bit GCR-encoded telemetry reply from the RMT RX buffer.
     *
     * @param nsym Number of RMT symbol words captured in _rxBuf.
     * @return DSHOT_RX_OK on success, or an error status describing the decode failure.
     */
    DShotRxStatus decode(size_t nsym);

    /**
     * @brief Applies a validated 12-bit Bidirectional DShot payload to either EDT fields or eRPM state.
     *
     * @param data12 Validated 12-bit payload (upper 12 bits of the 16-bit GCR-decoded word).
     */
    void apply(uint16_t data12);

    /**
     * @brief RMT RX completion ISR callback recording the received symbol count.
     *
     * @param ch RMT RX channel handle.
     * @param ev Pointer to RX completion event data.
     * @param ctx Pointer to the owning AM32Motor instance.
     * @return false (does not request a context switch from ISR).
     */
    static bool IRAM_ATTR onRxDone(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t* ev, void* ctx);
};

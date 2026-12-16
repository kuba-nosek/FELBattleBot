/**
 * @file CRSFReceiver.h
 * @brief ExpressLRS / Crossfire (CRSF) serial receiver parser implementing IReceiver.
 */

#pragma once

#include "IReceiver.h"
#include <HardwareSerial.h>
#include <freertos/FreeRTOS.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @struct ReceiverStats
 * @brief Radio link quality metrics decoded from CRSF Link Statistics frames (0x14).
 */
struct ReceiverStats {
    uint8_t linkQuality = 0;  ///< Uplink quality percentage (0..100).
    int16_t activeRssiDbm = 0; ///< Active antenna RSSI in dBm (negative value).
};

/**
 * @class CRSFReceiver
 * @brief Parses CRSF RC channel and link statistics frames over a HardwareSerial UART.
 */
class CRSFReceiver : public IReceiver {
  public:
    /**
     * @brief Constructs a CRSFReceiver bound to a HardwareSerial port.
     *
     * @param serial Reference to the UART instance used for CRSF communication.
     * @param rxPin GPIO pin used for UART RX.
     * @param txPin GPIO pin used for UART TX.
     */
    CRSFReceiver(HardwareSerial& serial, uint8_t rxPin, uint8_t txPin);

    /**
     * @brief Initializes the UART peripheral at 420000 baud (8N1) on the configured pins.
     */
    void connect() override;

    /**
     * @brief Drains incoming UART bytes, parses CRSF frames, and checks for link timeout.
     *
     * Processes up to 256 bytes per invocation and fires the disconnect callback if no valid
     * RC channels frame arrives within 500 ms.
     */
    void update() override;

    /**
     * @brief Checks whether valid RC channel frames are currently being received.
     *
     * @return true if the radio link is active, false if timed out or not yet connected.
     */
    bool isConnected() const override;

    /**
     * @brief Registers a callback executed immediately upon radio link timeout.
     *
     * @param callback Function pointer invoked when the connection transitions to disconnected.
     */
    void onDisconnect(DisconnectCallback callback) override;

    /**
     * @brief Returns a coherent, spinlock-protected snapshot of all decoded RC channels.
     *
     * @return ReceiverChannels structure containing pulse widths in microseconds (988..2012 us).
     */
    ReceiverChannels getChannelsSnapshot() const override;

    /**
     * @brief Returns the latest decoded CRSF radio link statistics.
     *
     * @return ReceiverStats containing link quality and active RSSI.
     */
    ReceiverStats getStatistics() const;

  private:
    HardwareSerial& _serial; ///< Shared UART port reference.
    uint8_t _rxPin;          ///< UART RX GPIO pin.
    uint8_t _txPin;          ///< UART TX GPIO pin.

    uint32_t _lastValidFrameMs; ///< Timestamp (ms) of the last valid RC channels frame.
    ReceiverStats _stats;       ///< Latest decoded link statistics.

    bool _connected;                        ///< Current radio link connection state.
    DisconnectCallback _disconnectCallback; ///< Optional failsafe callback on link loss.

    uint8_t _frame[64]{};                                       ///< Working buffer for the frame being assembled.
    size_t _position;                                           ///< Current write index within _frame.
    size_t _expectedSize;                                       ///< Total expected frame size in bytes.
    uint16_t _channels[ReceiverChannels::COUNT];                ///< Latest decoded channel pulse widths (us).
    mutable portMUX_TYPE _channelsMux = portMUX_INITIALIZER_UNLOCKED; ///< Spinlock protecting _channels snapshots.

    /**
     * @brief Feeds one received byte into the CRSF frame parser state machine.
     *
     * Validates sync address, frame length, and CRC8-DVB-S2 before decoding packed
     * 11-bit RC channels or link statistics payloads.
     *
     * @param byte Next byte read from the UART RX buffer.
     */
    void processByte(uint8_t byte);
};

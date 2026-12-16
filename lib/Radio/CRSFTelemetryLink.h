/**
 * @file CRSFTelemetryLink.h
 * @brief Private CRSF telemetry frame serializer and UART transmitter.
 */

#pragma once

#include "ITelemetryLink.h"
#include <HardwareSerial.h>

/**
 * @class CRSFTelemetryLink
 * @brief Serializes TelemetryData into private CRSF frames (type 0x80, subtype 0xF3) over UART.
 */
class CRSFTelemetryLink : public ITelemetryLink {
  public:
    /**
     * @brief Constructs a CRSFTelemetryLink bound to an existing HardwareSerial port.
     *
     * @param serial Reference to the UART port (typically shared with CRSFReceiver).
     */
    explicit CRSFTelemetryLink(HardwareSerial& serial);

    /**
     * @brief Initializes the telemetry link.
     *
     * No-op when sharing a UART already configured by CRSFReceiver.
     */
    void connect() override;

    /**
     * @brief Reports whether the local UART interface is ready to transmit telemetry.
     *
     * @return Always true for a unidirectional UART TX interface without hardware handshake.
     */
    bool isConnected() const override;

    /**
     * @brief Registers an optional disconnect notification callback.
     *
     * @param callback Function pointer stored for link disconnect events.
     */
    void onDisconnect(TelemetryDisconnectCallback callback) override;

    /**
     * @brief Encodes TelemetryData according to TELEMETRY_FIELD_MAP and writes the CRSF frame to UART.
     *
     * Builds the 32-bit validity bitmask, serializes all configured fields in big-endian byte
     * order (zero-filling unset optionals), appends CRC8-DVB-S2, and increments the sequence
     * counter upon transmission.
     *
     * @param data Telemetry payload populated by the active robot mode.
     * @return true if the UART TX buffer had enough space and the frame was written, false otherwise.
     */
    bool sendTelemetry(const TelemetryData& data) override;

  private:
    /**
     * @brief Computes an 8-bit CRC using the DVB-S2 polynomial (0xD5).
     *
     * @param data Pointer to the CRSF frame bytes starting at the frame type field.
     * @param length Number of bytes to include in the checksum.
     * @return Computed CRC8 value.
     */
    static uint8_t crc8DvbS2(const uint8_t* data, size_t length);

    HardwareSerial& serial_;                                  ///< Shared UART port reference.
    uint8_t sequence_ = 0;                                    ///< Rolling 8-bit packet sequence number.
    TelemetryDisconnectCallback disconnectCallback_ = nullptr; ///< Optional disconnect callback.
};

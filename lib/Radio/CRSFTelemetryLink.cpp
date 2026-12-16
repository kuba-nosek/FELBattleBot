/**
 * @file CRSFTelemetryLink.cpp
 * @brief Implementation of the CRSFTelemetryLink private CRSF packet encoder.
 */

#include "CRSFTelemetryLink.h"
#include <cstring>
#include <limits>

namespace {
constexpr uint8_t CRSF_ADDRESS_FLIGHT_CONTROLLER = 0xC8; ///< CRSF flight controller sync address.
constexpr uint8_t CRSF_FRAME_TYPE_ARDUPILOT = 0x80;      ///< CRSF passthrough frame type used for custom telemetry.
constexpr uint8_t PRIVATE_SUBTYPE = 0xF3;                ///< Private BattleBot telemetry subtype identifier.
constexpr uint8_t PROTOCOL_VERSION = 2;                  ///< Wire format version matching EdgeTX Lua decoder.
constexpr size_t MAX_FRAME_SIZE = 64;                    ///< Maximum permitted CRSF frame size in bytes.

/**
 * @brief Writes an 8-bit unsigned integer to the destination buffer.
 * @param[out] dest Destination byte pointer.
 * @param value Value to serialize.
 */
void writeValue(uint8_t* dest, uint8_t value) { dest[0] = value; }

/**
 * @brief Writes a 16-bit signed integer in big-endian byte order.
 * @param[out] dest Destination buffer (at least 2 bytes).
 * @param value Value to serialize.
 */
void writeValue(uint8_t* dest, int16_t value) {
    dest[0] = static_cast<uint8_t>(value >> 8);
    dest[1] = static_cast<uint8_t>(value);
}

/**
 * @brief Writes a 16-bit unsigned integer in big-endian byte order.
 * @param[out] dest Destination buffer (at least 2 bytes).
 * @param value Value to serialize.
 */
void writeValue(uint8_t* dest, uint16_t value) {
    dest[0] = static_cast<uint8_t>(value >> 8);
    dest[1] = static_cast<uint8_t>(value);
}

/**
 * @brief Writes a 32-bit signed integer in big-endian byte order.
 * @param[out] dest Destination buffer (at least 4 bytes).
 * @param value Value to serialize.
 */
void writeValue(uint8_t* dest, int32_t value) {
    dest[0] = static_cast<uint8_t>(value >> 24);
    dest[1] = static_cast<uint8_t>(value >> 16);
    dest[2] = static_cast<uint8_t>(value >> 8);
    dest[3] = static_cast<uint8_t>(value);
}

/**
 * @brief Writes an IEEE-754 32-bit floating-point value in big-endian byte order.
 * @param[out] dest Destination buffer (at least 4 bytes).
 * @param value Floating-point value to serialize.
 */
void writeValue(uint8_t* dest, float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    writeValue(dest, static_cast<int32_t>(bits));
}
} // namespace

CRSFTelemetryLink::CRSFTelemetryLink(HardwareSerial& serial) : serial_(serial) {}

void CRSFTelemetryLink::connect() {
    // When sharing UART with CRSFReceiver, the bus is already initialized by the receiver.
    // For standalone usage, initialize with: serial_.begin(420000, SERIAL_8N1, rx, tx);
}

bool CRSFTelemetryLink::isConnected() const {
    // UART without handshake cannot detect peer presence; local TX port is always ready.
    return true;
}

void CRSFTelemetryLink::onDisconnect(TelemetryDisconnectCallback callback) {
    disconnectCallback_ = callback;
}

bool CRSFTelemetryLink::sendTelemetry(const TelemetryData& data) {
    uint8_t frame[MAX_FRAME_SIZE];

    frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[2] = CRSF_FRAME_TYPE_ARDUPILOT;
    frame[3] = PRIVATE_SUBTYPE;
    frame[4] = PROTOCOL_VERSION;
    frame[5] = sequence_;

    uint32_t validFields = 0;
    size_t fieldIndex = 0;

    // 1. Walk the field map to populate the validity bitmask.
#define TELEMETRY_SET_VALID_BIT(name, type) \
    if(data.name.has_value()) { validFields |= (1U << fieldIndex); } \
    ++fieldIndex;

    TELEMETRY_FIELD_MAP(TELEMETRY_SET_VALID_BIT)
#undef TELEMETRY_SET_VALID_BIT

    writeValue(&frame[6], static_cast<int32_t>(validFields));

    // 2. Serialize payload fields (unset fields are written as zeroes).
    size_t offset = 10;

#define TELEMETRY_WRITE_FIELD(name, type) \
    writeValue(&frame[offset], data.name.has_value() ? data.name.value() : type{}); \
    offset += sizeof(type);

    TELEMETRY_FIELD_MAP(TELEMETRY_WRITE_FIELD)
#undef TELEMETRY_WRITE_FIELD

    const size_t frameLength = offset + 1; // Include CRC byte
    frame[1] = frameLength - 2;            // CRSF length = Type + Payload + CRC

    // 3. Compute and append CRC8-DVB-S2.
    frame[offset] = crc8DvbS2(&frame[2], frameLength - 3);

    // 4. Transmit frame if UART TX buffer has sufficient space.
    if (serial_.availableForWrite() >= static_cast<int>(frameLength)) {
        serial_.write(frame, frameLength);
        ++sequence_;
        return true;
    }

    return false;
}

uint8_t CRSFTelemetryLink::crc8DvbS2(const uint8_t* data, size_t length) {
    uint8_t crc = 0;
    for(size_t index = 0; index < length; ++index) {
        crc ^= data[index];
        for(uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80U) != 0 ? static_cast<uint8_t>((crc << 1) ^ 0xD5U) : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

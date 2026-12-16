/**
 * @file ITelemetryLink.h
 * @brief Telemetry payload definition and abstract telemetry link interface.
 */

#pragma once

#include "config.h"
#include <optional>
#include <stdint.h>

/**
 * @typedef TelemetryDisconnectCallback
 * @brief Function pointer type invoked if the telemetry link reports disconnection.
 */
typedef void (*TelemetryDisconnectCallback)();

/**
 * @def DECLARE_TELEMETRY_FIELD(name, type)
 * @brief Helper macro expanding each TELEMETRY_FIELD_MAP entry into an std::optional member.
 */
#define DECLARE_TELEMETRY_FIELD(name, type) std::optional<type> name;

/**
 * @struct TelemetryData
 * @brief Outgoing telemetry payload whose fields are generated from TELEMETRY_FIELD_MAP in config.h.
 *
 * Each field is wrapped in std::optional so modes can omit irrelevant fields, which are then
 * marked invalid in the wire validity bitmask.
 */
struct TelemetryData {
    TELEMETRY_FIELD_MAP(DECLARE_TELEMETRY_FIELD)
};

/**
 * @class ITelemetryLink
 * @brief Abstract interface for transmitting TelemetryData frames to a remote ground station or transmitter.
 */
class ITelemetryLink {
  public:
    virtual ~ITelemetryLink() = default;

    /**
     * @brief Initializes the underlying telemetry transport interface.
     */
    virtual void connect() = 0;

    /**
     * @brief Checks whether the telemetry transport is ready to send packets.
     *
     * @return true if the link can accept outgoing telemetry frames, false otherwise.
     */
    virtual bool isConnected() const = 0;

    /**
     * @brief Registers a callback invoked on telemetry link disconnection.
     *
     * @param callback Function pointer for disconnect notifications.
     */
    virtual void onDisconnect(TelemetryDisconnectCallback callback) = 0;

    /**
     * @brief Serializes and transmits a TelemetryData packet.
     *
     * @param data Populated telemetry structure to encode and send.
     * @return true if the frame was accepted for transmission, false otherwise.
     */
    virtual bool sendTelemetry(const TelemetryData& data) = 0;
};

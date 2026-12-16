/**
 * @file IReceiver.h
 * @brief Abstract hardware interface and channel container for RC receivers.
 */

#pragma once
#include <stddef.h>
#include <stdint.h>

/**
 * @typedef DisconnectCallback
 * @brief Function pointer type invoked when the RC receiver loses radio link.
 */
typedef void (*DisconnectCallback)();

/**
 * @struct ReceiverChannels
 * @brief Coherent snapshot of raw RC channel pulse widths in microseconds.
 */
struct ReceiverChannels {
    static constexpr size_t COUNT = 16; ///< Total number of supported RC channels.
    uint16_t channelsUs[COUNT]{};       ///< Channel pulse widths in microseconds (typically 988..2012 us).
};

/**
 * @class IReceiver
 * @brief Abstract interface for RC radio receiver drivers.
 */
class IReceiver {
  public:
    virtual ~IReceiver() = default;

    /**
     * @brief Initializes the communication interface used to receive RC frames.
     */
    virtual void connect() = 0;

    /**
     * @brief Polls incoming radio data, decodes frames, and evaluates failsafe timeouts.
     */
    virtual void update() = 0;

    /**
     * @brief Reports whether an active RC link is currently established.
     *
     * @return true if valid RC frames are being received within the timeout window, false otherwise.
     */
    virtual bool isConnected() const = 0;

    /**
     * @brief Registers a callback executed upon RC link loss.
     *
     * @param callback Function pointer called when the receiver transitions to disconnected.
     */
    virtual void onDisconnect(DisconnectCallback callback) = 0;

    /**
     * @brief Returns a thread-safe snapshot of all decoded RC channel values.
     *
     * @return ReceiverChannels structure containing pulse widths in microseconds.
     */
    virtual ReceiverChannels getChannelsSnapshot() const = 0;
};

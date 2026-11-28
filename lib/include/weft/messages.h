/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <variant>

#include "types.h"

/*
 * Typed messages: requests to the board, its replies, and what it sends on its own.
 *
 * Device timestamps (tDevUs, execAtUs) are microseconds since the board booted.
 * Session::deviceToHostUs() and Session::hostToDeviceUs() convert them to and from host time.
 */
namespace weft
{

static_assert(std::endian::native == std::endian::little, "the Weft wire format is little-endian, like all its hosts");

/*
 * Requests
 */

/// Ask the board who it is; answered with a BoardInfo.
struct CmdIdentify {};

/// Return the board to its power-on state and end the session.
struct CmdReset {};

/// Reboot into the USB bootloader, for flashing new firmware.
struct CmdRebootBootsel {};

/**
 * Configure a pin. Pending pulses and scheduled actions on it are cancelled.
 * Pins sampled by the running ADC stream can not be reconfigured.
 */
struct CmdSetPinMode {
    uint8_t pin{0};
    PinMode mode{PinMode::Unused};
    Edges edges{Edges::Both};  ///< inputs: edges to report
    bool reportInitial{false}; ///< inputs: report the level right after configuration
    uint32_t debounceUs{0};    ///< inputs: ignore edges this long after a reported one
    uint32_t pwmFreqHz{0};     ///< PWM: frequency, 0 = 1 kHz
};

/// Configure the ADC stream. The pins of all selected channels become analog inputs.
struct CmdSetAdc {
    uint16_t channelMask{0};
    uint32_t periodNs{0};     ///< per-channel sampling period
    uint16_t blockSamples{0}; ///< samples per block, 0 = about 10 ms worth
};

struct CmdWriteDigital {
    uint8_t pin{0};
    bool level{false};
    uint64_t execAtUs{0}; ///< device time to execute at, 0 = right away
};

struct CmdWritePwm {
    uint8_t pin{0};
    uint16_t duty{0};     ///< 0..65535
    uint32_t freqHz{0};   ///< new frequency for the pin's PWM slice, 0 = keep
    uint64_t execAtUs{0}; ///< device time to execute at, 0 = right away
};

/**
 * Set a digital output for durationUs, then restore its previous level.
 * Pulsing a pin that is already pulsing restarts the duration and keeps the level from
 * before the first pulse. CmdWriteDigital ends a running pulse.
 */
struct CmdPulseDigital {
    uint8_t pin{0};
    bool level{true}; ///< level during the pulse
    uint32_t durationUs{0};
    uint64_t execAtUs{0};
};

/// Like CmdPulseDigital, for the duty cycle of a PWM output.
struct CmdPulsePwm {
    uint8_t pin{0};
    uint16_t duty{0}; ///< duty during the pulse
    uint32_t durationUs{0};
    uint64_t execAtUs{0};
};

/// Read an ADC channel once. Answered with an AnalogValue.
struct CmdReadAnalog {
    uint8_t channel{0};
};

/// Read the level of a digital pin once. Answered with a DigitalValue.
struct CmdReadDigital {
    uint8_t pin{0};
};

/// Start data streams; this opens a session on the board.
struct CmdStartStreams {
    Streams streams{Streams::All};
};

/// Stop data streams. The session ends once no stream runs anymore.
struct CmdStopStreams {
    Streams streams{Streams::All};
};

using Command = std::variant<
    CmdIdentify,
    CmdReset,
    CmdRebootBootsel,
    CmdSetPinMode,
    CmdSetAdc,
    CmdWriteDigital,
    CmdWritePwm,
    CmdPulseDigital,
    CmdPulsePwm,
    CmdReadAnalog,
    CmdReadDigital,
    CmdStartStreams,
    CmdStopStreams>;

/** Name of a command with its pin or ADC channel, for messages, e.g. "SET_PIN_MODE on GPIO 5". */
std::string toString(const Command &command);

/*
 * Replies
 */

/// Identifies a request that is still waiting for its reply.
enum class RequestId : uint8_t {
};

struct Ack {};

struct AnalogValue {
    uint8_t channel{0};
    uint16_t value{0};
    uint64_t tDevUs{0};
};

struct DigitalValue {
    uint8_t pin{0};
    bool level{false};
    uint64_t tDevUs{0};
};

using ReplyValue = std::variant<Ack, BoardInfo, AnalogValue, DigitalValue>;

/**
 * The outcome of a request: its reply, or the reason it failed (e.g. a NACK or a timeout).
 */
struct Reply {
    RequestId id{};
    Command command{};
    uint64_t tag{0}; ///< as passed to Session::send()
    Result<ReplyValue> result{};
};

/*
 * Unsolicited messages
 */

struct DigitalEvent {
    uint8_t pin{0};
    bool level{false};
    bool snapshot{false};   ///< a level snapshot (e.g. the initial state), not an edge
    bool lostBefore{false}; ///< events were lost right before this one
    uint64_t tDevUs{0};
};

/**
 * A block of ADC samples, as a view into the received frame.
 *
 * Samples are stored row by row, each row holding one sample per channel in ascending
 * channel order. The view is only valid during SessionHandler::onAdcBlock().
 */
struct AdcBlock {
    uint16_t channelMask{0};
    unsigned channelCount{0};
    size_t rowCount{0};
    uint64_t tFirstUs{0};      ///< device time of the first row
    uint32_t periodNs{0};      ///< per-channel period as reported by the board
    uint64_t periodTicks{0};   ///< exact period, if the session configured the ADC itself (0 otherwise)
    uint16_t droppedBefore{0}; ///< blocks the board dropped since the previous one
    std::span<const std::byte> samples{};

    uint16_t sample(size_t row, unsigned column) const
    {
        uint16_t v;
        std::memcpy(&v, samples.data() + (row * channelCount + column) * sizeof(uint16_t), sizeof(v));
        return v;
    }

    /** Device time of a row. */
    uint64_t rowTimeUs(size_t row) const;

    /** ADC channel number of a column. */
    unsigned columnChannel(unsigned column) const;
};

} // namespace weft

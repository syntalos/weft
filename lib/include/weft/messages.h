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
#include <optional>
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

// we are lazy and copy wire structs and ADC samples verbatim
static_assert(std::endian::native == std::endian::little, "Weft only supports little-endian hosts");

/*
 * Requests
 */

/// Ask the board what it is. Answered with a BoardInfo.
struct CmdIdentify {};

/// Return all pins to the unused state, stop all streams, drop the ADC configuration and end the session.
struct CmdReset {};

/// Reboot into the USB bootloader, for flashing new firmware.
struct CmdRebootBootsel {};

/**
 * Configure a pin. Pending pulses and scheduled actions on it are cancelled.
 * Pins sampled by the running ADC stream can not be reconfigured.
 * Answered with the PwmTiming the board picked for a PWM output, with Ack otherwise.
 */
struct CmdSetPinMode {
    uint8_t pin{0};
    PinMode mode{PinMode::Unused};
    Edges edges{Edges::Both};  ///< inputs: edges to report
    bool reportInitial{false}; ///< inputs: report the level when the digital stream starts (right away if it runs)
    uint32_t debounceUs{0};    ///< inputs: ignore edges this long after a reported one, then report any change
    uint32_t pwmFreqHz{DEFAULT_PWM_FREQ_HZ}; ///< PWM: frequency, see pwmFrequencyRange()
};

/**
 * Configure the ADC stream. The pins of all selected channels become analog inputs.
 * Answered with the AdcTiming the board picked, which is as close to the requested period
 * as the board can sample.
 */
struct CmdSetAdc {
    uint16_t channelMask{0};
    uint32_t periodNs{0}; ///< requested per-channel sampling period, see maxAdcRateHz() for the limit

    /// Requested samples per block over all channels (unset = about 10 ms), rounded down to
    /// whole rows and clamped by the board. AdcBlock::rowCount() has the actual size.
    std::optional<uint16_t> blockSamples{};
};

struct CmdWriteDigital {
    uint8_t pin{0};
    bool level{false};
    std::optional<uint64_t> execAtUs{}; ///< device time to execute at, unset = right away
};

/**
 * Set the duty of a PWM output. Answered with the PwmTiming the board picked if a
 * frequency is given, with Ack otherwise.
 * While a scheduled frequency change is pending, no other pin on the same PWM slice can
 * become a PWM output (DeviceError::PwmSliceConflict).
 */
struct CmdWritePwm {
    uint8_t pin{0};
    uint16_t duty{0};                   ///< 0..65535, 65535 is always on
    std::optional<uint32_t> freqHz{};   ///< new frequency for the pin's PWM slice, unset = keep
    std::optional<uint64_t> execAtUs{}; ///< device time to execute at, unset = right away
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
    std::optional<uint64_t> execAtUs{}; ///< unset = right away
};

/// Like CmdPulseDigital, for the duty cycle of a PWM output.
struct CmdPulsePwm {
    uint8_t pin{0};
    uint16_t duty{0}; ///< duty during the pulse
    uint32_t durationUs{0};
    std::optional<uint64_t> execAtUs{}; ///< unset = right away
};

/// Read an ADC channel once. Answered with an AnalogValue.
struct CmdReadAnalog {
    uint8_t channel{0};
};

/// Read the level of a digital pin once. Answered with a DigitalValue.
struct CmdReadDigital {
    uint8_t pin{0};
};

/**
 * Start data streams, which opens a session on the board.
 * The ADC stream (Streams::Adc, and so Streams::All) needs an accepted CmdSetAdc whose pins are
 * still analog inputs. Otherwise the board rejects the whole request and starts nothing.
 */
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

/**
 * Check a request against what a board can do, before sending it.
 * The board's current pin modes are not known here, so the board may still reject it.
 * Session::send() runs this check itself once the board has identified itself.
 */
Result<void> validate(const Command &command, const BoardInfo &board);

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

using ReplyValue = std::variant<Ack, BoardInfo, AnalogValue, DigitalValue, AdcTiming, PwmTiming>;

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

/**
 * The report kind of a digital event.
 * All kinds carry the input's level at the event's time.
 */
enum class DigitalEventKind : uint8_t {
    Edge,     ///< the input changed to this level
    Snapshot, ///< the input's level without a change, e.g. its initial state
    Paused,   ///< the input had too many edges, its edges are not reported until Resumed
    Resumed,  ///< the paused input is reported again, from this level on
};

/// An edge or level of a digital input.
struct DigitalEvent {
    uint8_t pin{0};
    bool level{false};
    DigitalEventKind kind{DigitalEventKind::Edge};
    bool lostBefore{false}; ///< events of any input were lost right before this one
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
    uint64_t tFirstUs{0};              ///< device time of the first row
    uint32_t periodNs{0};              ///< actual per-channel period, rounded to whole ns
    std::optional<AdcTiming> timing{}; ///< exact timing from the CmdSetAdc reply, if this session configured the ADC
    uint16_t droppedBefore{0};         ///< blocks the board dropped since the previous one, saturates at 65535
    std::span<const std::byte> samples{};

    /** Channels per row, one per bit of channelMask. */
    unsigned channelCount() const
    {
        return static_cast<unsigned>(std::popcount(channelMask));
    }

    /** Sample rows in this block. */
    size_t rowCount() const
    {
        const unsigned n = channelCount();
        return n > 0 ? samples.size() / (n * sizeof(uint16_t)) : 0;
    }

    uint16_t sample(size_t row, unsigned column) const
    {
        uint16_t v;
        std::memcpy(&v, samples.data() + (row * channelCount() + column) * sizeof(uint16_t), sizeof(v));
        return v;
    }

    /** Device time of a row, which is the time of its first column. */
    uint64_t rowTimeUs(size_t row) const;

    /**
     * Device time of a single sample. The channels of a row are converted one after another,
     * see AdcTiming. If timing is unset, the samples of a row are assumed to be spread evenly
     * over periodNs, which holds for all but the slowest rates.
     */
    uint64_t sampleTimeUs(size_t row, unsigned column) const;

    /** ADC channel number of a column. */
    unsigned columnChannel(unsigned column) const;
};

} // namespace weft

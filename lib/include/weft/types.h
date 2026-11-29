/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <string_view>

/*
 * Basic types of the Weft host library.
 *
 * The values of DeviceError, PinMode, Edges, Streams, Chip and LogLevel are the wire values
 * from protocol/weft-protocol.h, so they convert with a cast. types.cpp checks that they match,
 * and for DeviceError, PinMode, Chip and LogLevel also that the protocol has no values they lack.
 */
namespace weft
{

/// Major protocol version spoken by this library. Boards with a different one are refused.
inline constexpr unsigned PROTOCOL_VERSION_MAJOR = 1;
inline constexpr unsigned PROTOCOL_VERSION_MINOR = 0;

/// USB identification of Weft boards.
inline constexpr uint16_t USB_VID = 0x2E8A;
inline constexpr uint16_t USB_PID = 0x000A;
inline constexpr std::string_view USB_PRODUCT = "Syntalos Weft";

/// ADC readings are 12 bit, from 0 to ADC_FULL_SCALE - 1.
inline constexpr unsigned ADC_FULL_SCALE = 4096;

/// PWM frequency of pins whose frequency is not given.
inline constexpr uint32_t DEFAULT_PWM_FREQ_HZ = 1000;

/**
 * Reason the board gave for rejecting a request (NACK).
 */
enum class DeviceError : uint8_t {
    BadPin = 1,
    BadMode = 2,
    PinNotOutput = 3,
    PinNotPwm = 4,
    PinNotAdc = 5,
    BadRate = 6,
    PwmSliceConflict = 7,
    NoAlarmSlot = 8,
    BadLength = 9,
    UnknownType = 10,
    NotSupported = 11,
    Busy = 12,
    BadValue = 13, ///< highest known code
};

enum class PinMode : uint8_t {
    Unused = 0, ///< input with the default pull-down, as after power-up
    DigitalIn = 1,
    DigitalInPullUp = 2,
    DigitalInPullDown = 3,
    DigitalOut = 4,
    AnalogIn = 5,
    Pwm = 6, ///< highest known mode
};

constexpr bool isDigitalInput(PinMode mode)
{
    return mode == PinMode::DigitalIn || mode == PinMode::DigitalInPullUp || mode == PinMode::DigitalInPullDown;
}

/// Which edges of a digital input are reported.
enum class Edges : uint8_t {
    None = 0,
    Rising = 1,
    Falling = 2,
    Both = 3,
};

/// Data streams, for CmdStartStreams and CmdStopStreams.
enum class Streams : uint8_t {
    Digital = 1,
    Adc = 2,
    All = 3,
};

enum class Chip : uint8_t {
    Unknown = 0,
    RP2040 = 1,
    RP2350A = 2,
    RP2350B = 3, ///< highest known chip
};

enum class LogLevel : uint8_t {
    Debug = 0,
    Info = 1,
    Warning = 2,
    Error = 3,
};

/**
 * What kind of failure an Error describes.
 */
enum class ErrorKind : uint8_t {
    Io,              ///< reading from or writing to the port failed
    Disconnected,    ///< the board went away
    Busy,            ///< another program has the port open, a later retry may work
    Timeout,         ///< the board did not answer or take data in time
    Rejected,        ///< the board answered with NACK, see Error::deviceError
    BadReply,        ///< the board sent a reply that does not fit the request
    Incompatible,    ///< the board speaks a different major protocol version
    QueueFull,       ///< too much output queued, or too many requests in flight
    InvalidArgument, ///< invalid request or argument, caught before anything was sent
};

struct Error {
    ErrorKind kind{ErrorKind::Io};
    std::optional<DeviceError> deviceError{}; ///< NACK reason, unset if kind is not Rejected or the code is unknown
    std::string message{};                    ///< human-readable, in English
};

template<typename T>
using Result = std::expected<T, Error>;

/**
 * What the board reported about itself in its IDENT reply.
 */
struct BoardInfo {
    uint8_t protoMajor{0};
    uint8_t protoMinor{0};
    uint8_t fwMajor{0};
    uint8_t fwMinor{0};
    uint8_t fwPatch{0};
    Chip chip{Chip::Unknown};
    std::string boardName{}; ///< e.g. "pico2"
    std::array<uint8_t, 8> uniqueId{};
    uint32_t sysClockHz{0}; ///< for information, the board reports the timings that depend on it

    unsigned gpioCount{0};
    uint64_t reservedPinMask{0}; ///< pins the board refuses to configure
    unsigned pwmSlices{0};
    unsigned maxPayload{0};

    /// GPIO of the on-board LED, which only accepts PinMode::Unused, DigitalOut and Pwm.
    /// Nothing if the board has no LED on a GPIO.
    std::optional<unsigned> ledPin{};

    unsigned adcBasePin{0};        ///< GPIO of ADC channel 0
    unsigned adcChannelCount{0};   ///< all channels, including internal ones like the temperature sensor
    uint16_t adcExtChannelMask{0}; ///< channels on GPIO pins, usable as analog inputs and for streaming
    /// ADC samples per second the board can stream without loss, summed over the streamed channels, see maxAdcRateHz().
    uint32_t adcMaxRate{0};

    uint32_t pwmMinFreqHz{0}; ///< lowest PWM frequency the board can generate, see pwmFrequencyRange()
    uint32_t pwmMaxFreqHz{0}; ///< highest PWM frequency the board can generate

    /** The unique ID as upper-case hex string, which is also the USB serial number. */
    std::string serialNumber() const;

    /** Firmware version as "major.minor.patch". */
    std::string firmwareVersion() const;

    /** True if this library can talk to the board. */
    bool isCompatible() const
    {
        return protoMajor == PROTOCOL_VERSION_MAJOR;
    }

    bool isReserved(unsigned gpio) const;

    /** ADC channel of a pin that can be an analog input, or nothing. */
    std::optional<unsigned> adcChannelOfPin(unsigned gpio) const;

    /** True if @p mode can be set on @p gpio: the pin exists, is not reserved, and supports the mode. */
    bool supportsMode(unsigned gpio, PinMode mode) const;
};

/**
 * Sampling timing the board uses for the ADC stream, sent in answer to CmdSetAdc.
 *
 * Times are in ticks of 1 / ticksPerUs µs, a unit the board chooses so that its periods are
 * exact. Within a row, the channels are converted one after another, so later columns are
 * sampled later.
 */
struct AdcTiming {
    uint64_t periodTicks{0}; ///< exact per-channel period
    uint32_t ticksPerUs{0};
    uint32_t columnTicks{0}; ///< time between the samples of two neighbouring columns of a row
    uint32_t periodNs{0};    ///< per-channel period, rounded to whole nanoseconds

    double rateHz() const;

    /** Time of a sample row relative to the first one, without accumulating rounding errors. */
    uint64_t rowOffsetUs(uint64_t row) const;

    /** Time of the sample in @p column of row @p row relative to the first row. */
    uint64_t sampleOffsetUs(uint64_t row, unsigned column) const;
};

/**
 * Highest per-channel sampling rate the channels in @p channelMask can be streamed at, which is
 * BoardInfo::adcMaxRate divided by the number of channels. 0 if @p channelMask is empty.
 */
double maxAdcRateHz(const BoardInfo &board, uint16_t channelMask);

/**
 * PWM timing the board uses for a requested frequency, sent in answer to CmdSetPinMode for a
 * PWM output and to CmdWritePwm with a frequency.
 *
 * The period is periodTicks / ticksPerS seconds, in a unit the board chooses so that it is
 * exact. High frequencies get rounded to whole ticks, and leave fewer duty steps.
 */
struct PwmTiming {
    uint64_t ticksPerS{0};
    uint32_t periodTicks{0}; ///< exact PWM period
    /// The output is high for duty × dutySteps / 65535 (rounded down) of the dutySteps steps of a period.
    uint32_t dutySteps{0};

    /** The frequency the board generates. */
    double frequencyHz() const;
};

/**
 * Range of PWM frequencies a board can generate, in Hz. Frequencies within the range are rounded
 * to what the board can generate, and the duty resolution drops at high frequencies (see
 * PwmTiming::dutySteps).
 */
struct PwmFrequencyRange {
    uint32_t minHz{0};
    uint32_t maxHz{0};

    bool contains(uint32_t freqHz) const
    {
        return freqHz >= minHz && freqHz <= maxHz;
    }
};

/** PWM frequencies the board can generate, as it reported them. */
PwmFrequencyRange pwmFrequencyRange(const BoardInfo &board);

/**
 * How well a serial port matches a Weft board. Higher values are better matches.
 */
enum class PortMatch : uint8_t {
    None = 0,
    UsbId = 1,   ///< USB vendor and product ID fit, which other Pico SDK projects share
    Product = 2, ///< the USB product string is USB_PRODUCT
};

/**
 * Check whether a serial port belongs to a Weft board.
 *
 * @param product The port's USB product string. The form udev reports, with underscores
 *                instead of spaces, matches as well.
 * @param vid USB vendor ID, 0 if unknown.
 * @param pid USB product ID, 0 if unknown.
 */
PortMatch matchPort(std::string_view product, uint16_t vid, uint16_t pid);

std::string_view toString(DeviceError error);
std::string_view toString(PinMode mode);
std::string_view toString(Chip chip);

} // namespace weft

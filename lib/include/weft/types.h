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
 * The values of all enums are the wire values from protocol/weft-protocol.h. The C header
 * is not included here, so its macros and packed structs stay out of programs that use
 * this library.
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

enum class MessageType : uint8_t {
    None = 0x00,

    // requests
    IdentReq = 0x01,
    Reset = 0x02,
    SetPinMode = 0x03,
    SetAdc = 0x04,
    WriteDigital = 0x05,
    WritePwm = 0x06,
    PulseDigital = 0x07,
    PulsePwm = 0x08,
    ReadAnalogOnce = 0x09,
    Ping = 0x0A,
    StreamStart = 0x0B,
    StreamStop = 0x0C,
    ReadDigitalOnce = 0x0D,
    RebootBootsel = 0x0E,

    // replies
    IdentReply = 0x80,
    Ack = 0x81,
    Nack = 0x82,
    AdcOnce = 0x85,
    Pong = 0x86,
    DigitalOnce = 0x89,

    // unsolicited
    DigitalEvent = 0x83,
    AdcBlock = 0x84,
    Log = 0x87,
    EventOverflow = 0x88,
};

/**
 * Reason the board gave for rejecting a request (NACK).
 */
enum class DeviceError : uint8_t {
    Ok = 0,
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
    BadValue = 13,
};

enum class PinMode : uint8_t {
    Unused = 0,
    DigitalIn = 1,
    DigitalInPullUp = 2,
    DigitalInPullDown = 3,
    DigitalOut = 4,
    AnalogIn = 5,
    Pwm = 6,
};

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

constexpr Streams operator|(Streams a, Streams b)
{
    return static_cast<Streams>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
}

enum class Chip : uint8_t {
    Unknown = 0,
    RP2040 = 1,
    RP2350A = 2,
    RP2350B = 3,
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
    Timeout,         ///< the board did not answer in time
    Rejected,        ///< the board answered with NACK, see Error::deviceError
    BadReply,        ///< the board sent a reply that does not fit the request
    Incompatible,    ///< the board speaks a different major protocol version
    QueueFull,       ///< too much output queued, or too many requests in flight
    InvalidArgument, ///< invalid request or argument, caught before anything was sent
};

struct Error {
    ErrorKind kind{ErrorKind::Io};
    DeviceError deviceError{DeviceError::Ok}; ///< only set if kind is Rejected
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
    uint32_t sysClockHz{0};

    unsigned gpioCount{0};
    uint64_t reservedPinMask{0}; ///< pins the board refuses to configure
    unsigned pwmSlices{0};
    unsigned maxPayload{0};

    unsigned adcBasePin{0};        ///< GPIO of ADC channel 0
    unsigned adcChannelCount{0};   ///< all channels, including internal ones like the temperature sensor
    uint16_t adcExtChannelMask{0}; ///< channels on configurable pins, usable as analog inputs and for streaming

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
};

/**
 * Sampling timing the board actually uses for a requested ADC rate.
 *
 * Host and firmware compute this with the same code (protocol/weft-adc.h), so both agree
 * exactly on the period the hardware produces.
 */
struct AdcTiming {
    uint32_t periodNs{0};    ///< per-channel period, rounded to whole nanoseconds
    uint64_t periodTicks{0}; ///< exact per-channel period in 1/12288 µs (1/256 ADC clock cycle)

    double rateHz() const;

    /** Time of a sample row relative to the first one, without accumulating rounding errors. */
    uint64_t rowOffsetUs(uint64_t row) const;
};

/**
 * Timing for a requested per-channel sampling period, or nothing if the ADC is too slow for it.
 */
std::optional<AdcTiming> adcTimingFor(uint32_t requestedPeriodNs, unsigned channelCount);

/** Highest per-channel sampling rate the ADC can do with this many channels. */
double maxAdcRateHz(unsigned channelCount);

/**
 * True if a serial port's USB product description belongs to a Weft board.
 *
 * Weft shares its USB product ID with other projects built on the Pico SDK, so the product
 * string decides. Accepts the forms udev produces too (spaces turned into underscores).
 */
bool isWeftPortDescription(std::string_view description);

std::string_view toString(DeviceError error);
std::string_view toString(PinMode mode);
std::string_view toString(Chip chip);

/** Name of a message type; unknown types are shown as hex value. */
std::string toString(MessageType type);

} // namespace weft

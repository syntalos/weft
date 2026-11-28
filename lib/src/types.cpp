/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/types.h"

#include <algorithm>
#include <bit>
#include <format>

#include "weft-protocol.h"

namespace weft
{

// the public constants and enums mirror weft-protocol.h, and the checks against the *_LAST
// values fail once the protocol gains a value an enum lacks
static_assert(PROTOCOL_VERSION_MAJOR == WEFT_PROTO_VERSION_MAJOR);
static_assert(PROTOCOL_VERSION_MINOR == WEFT_PROTO_VERSION_MINOR);
static_assert(USB_VID == WEFT_USB_VID && USB_PID == WEFT_USB_PID);
static_assert(USB_PRODUCT == std::string_view(WEFT_USB_PRODUCT));
static_assert(DEFAULT_PWM_FREQ_HZ == WEFT_PWM_DEFAULT_FREQ_HZ);
static_assert(WEFT_PIN_NONE == 0xFF);

template<typename E>
constexpr unsigned wire(E value)
{
    return static_cast<unsigned>(value);
}

static_assert(wire(DeviceError::Ok) == WEFT_ERROR_NONE);
static_assert(wire(DeviceError::BadPin) == WEFT_ERROR_BAD_PIN);
static_assert(wire(DeviceError::BadMode) == WEFT_ERROR_BAD_MODE);
static_assert(wire(DeviceError::PinNotOutput) == WEFT_ERROR_PIN_NOT_OUTPUT);
static_assert(wire(DeviceError::PinNotPwm) == WEFT_ERROR_PIN_NOT_PWM);
static_assert(wire(DeviceError::PinNotAdc) == WEFT_ERROR_PIN_NOT_ADC);
static_assert(wire(DeviceError::BadRate) == WEFT_ERROR_BAD_RATE);
static_assert(wire(DeviceError::PwmSliceConflict) == WEFT_ERROR_PWM_SLICE_CONFLICT);
static_assert(wire(DeviceError::NoAlarmSlot) == WEFT_ERROR_NO_ALARM_SLOT);
static_assert(wire(DeviceError::BadLength) == WEFT_ERROR_BAD_LENGTH);
static_assert(wire(DeviceError::UnknownType) == WEFT_ERROR_UNKNOWN_TYPE);
static_assert(wire(DeviceError::NotSupported) == WEFT_ERROR_NOT_SUPPORTED);
static_assert(wire(DeviceError::Busy) == WEFT_ERROR_BUSY);
static_assert(wire(DeviceError::BadValue) == WEFT_ERROR_BAD_VALUE);
static_assert(wire(DeviceError::BadValue) == WEFT_ERROR_LAST);

static_assert(wire(PinMode::Unused) == WEFT_PIN_UNUSED);
static_assert(wire(PinMode::DigitalIn) == WEFT_PIN_DIN);
static_assert(wire(PinMode::DigitalInPullUp) == WEFT_PIN_DIN_PULLUP);
static_assert(wire(PinMode::DigitalInPullDown) == WEFT_PIN_DIN_PULLDOWN);
static_assert(wire(PinMode::DigitalOut) == WEFT_PIN_DOUT);
static_assert(wire(PinMode::AnalogIn) == WEFT_PIN_AIN);
static_assert(wire(PinMode::Pwm) == WEFT_PIN_PWM);
static_assert(wire(PinMode::Pwm) == WEFT_PIN_MODE_LAST);

static_assert(wire(Edges::None) == 0);
static_assert(wire(Edges::Rising) == WEFT_PINF_REPORT_RISING);
static_assert(wire(Edges::Falling) == WEFT_PINF_REPORT_FALLING);
static_assert(wire(Edges::Both) == (WEFT_PINF_REPORT_RISING | WEFT_PINF_REPORT_FALLING));

static_assert(wire(Streams::Digital) == WEFT_STREAM_DIGITAL);
static_assert(wire(Streams::Adc) == WEFT_STREAM_ADC);
static_assert(wire(Streams::All) == WEFT_STREAM_ALL);

static_assert(wire(Chip::Unknown) == WEFT_CHIP_UNKNOWN);
static_assert(wire(Chip::RP2040) == WEFT_CHIP_RP2040);
static_assert(wire(Chip::RP2350A) == WEFT_CHIP_RP2350A);
static_assert(wire(Chip::RP2350B) == WEFT_CHIP_RP2350B);
static_assert(wire(Chip::RP2350B) == WEFT_CHIP_LAST);

static_assert(wire(LogLevel::Debug) == WEFT_LOG_DEBUG);
static_assert(wire(LogLevel::Info) == WEFT_LOG_INFO);
static_assert(wire(LogLevel::Warning) == WEFT_LOG_WARNING);
static_assert(wire(LogLevel::Error) == WEFT_LOG_ERROR);
static_assert(wire(LogLevel::Error) == WEFT_LOG_LAST);

std::string BoardInfo::serialNumber() const
{
    std::string result;
    result.reserve(uniqueId.size() * 2);
    for (const auto b : uniqueId)
        result += std::format("{:02X}", b);
    return result;
}

std::string BoardInfo::firmwareVersion() const
{
    return std::format("{}.{}.{}", fwMajor, fwMinor, fwPatch);
}

bool BoardInfo::isReserved(unsigned gpio) const
{
    return gpio < 64 && ((reservedPinMask >> gpio) & 1u);
}

std::optional<unsigned> BoardInfo::adcChannelOfPin(unsigned gpio) const
{
    if (gpio < adcBasePin)
        return std::nullopt;
    const unsigned channel = gpio - adcBasePin;
    if (channel >= 16 || !((adcExtChannelMask >> channel) & 1u))
        return std::nullopt;
    return channel;
}

double AdcTiming::rateHz() const
{
    if (periodTicks == 0)
        return 0;
    return 1e6 * ticksPerUs / static_cast<double>(periodTicks);
}

uint64_t AdcTiming::rowOffsetUs(uint64_t row) const
{
    return sampleOffsetUs(row, 0);
}

uint64_t AdcTiming::sampleOffsetUs(uint64_t row, unsigned column) const
{
    if (ticksPerUs == 0)
        return 0;
    // in ticks first, so the rounding error does not grow with the row
    const uint64_t ticks = row * periodTicks + static_cast<uint64_t>(column) * columnTicks;
    return (ticks + ticksPerUs / 2) / ticksPerUs;
}

double PwmTiming::frequencyHz() const
{
    if (periodTicks == 0)
        return 0;
    return static_cast<double>(ticksPerS) / periodTicks;
}

bool BoardInfo::supportsMode(unsigned gpio, PinMode mode) const
{
    if (gpio >= gpioCount || isReserved(gpio) || mode > PinMode::Pwm)
        return false;
    if (ledPin.has_value() && gpio == *ledPin)
        return mode == PinMode::Unused || mode == PinMode::DigitalOut || mode == PinMode::Pwm;
    if (mode == PinMode::AnalogIn)
        return adcChannelOfPin(gpio).has_value();
    return true;
}

double maxAdcRateHz(const BoardInfo &board, uint16_t channelMask)
{
    const auto nchan = std::popcount(channelMask);
    if (nchan == 0)
        return 0;
    return static_cast<double>(board.adcMaxRate) / nchan;
}

PwmFrequencyRange pwmFrequencyRange(const BoardInfo &board)
{
    return PwmFrequencyRange{.minHz = board.pwmMinFreqHz, .maxHz = board.pwmMaxFreqHz};
}

PortMatch matchPort(std::string_view product, uint16_t vid, uint16_t pid)
{
    const auto sameChar = [](char a, char b) {
        return a == b || (a == '_' && b == ' ');
    };
    if (std::ranges::equal(product, USB_PRODUCT, sameChar))
        return PortMatch::Product;
    if (vid == USB_VID && pid == USB_PID)
        return PortMatch::UsbId;
    return PortMatch::None;
}

std::string_view toString(DeviceError error)
{
    switch (error) {
    case DeviceError::Ok:
        return "no error";
    case DeviceError::BadPin:
        return "invalid or reserved pin";
    case DeviceError::BadMode:
        return "mode not supported on this pin";
    case DeviceError::PinNotOutput:
        return "pin is not a digital output";
    case DeviceError::PinNotPwm:
        return "pin is not a PWM output";
    case DeviceError::PinNotAdc:
        return "pin has no ADC channel, or is not configured as analog input";
    case DeviceError::BadRate:
        return "sampling rate out of range";
    case DeviceError::PwmSliceConflict:
        return "PWM frequency conflicts with another pin on the same slice";
    case DeviceError::NoAlarmSlot:
        return "too many concurrent pulses or scheduled actions";
    case DeviceError::BadLength:
        return "bad message length";
    case DeviceError::UnknownType:
        return "unknown message type";
    case DeviceError::NotSupported:
        return "not supported";
    case DeviceError::Busy:
        return "in use by a running stream";
    case DeviceError::BadValue:
        return "bad value";
    }
    return "unknown error";
}

std::string_view toString(PinMode mode)
{
    switch (mode) {
    case PinMode::Unused:
        return "unused";
    case PinMode::DigitalIn:
        return "digital input";
    case PinMode::DigitalInPullUp:
        return "digital input (pull-up)";
    case PinMode::DigitalInPullDown:
        return "digital input (pull-down)";
    case PinMode::DigitalOut:
        return "digital output";
    case PinMode::AnalogIn:
        return "analog input";
    case PinMode::Pwm:
        return "PWM output";
    }
    return "unknown mode";
}

std::string_view toString(Chip chip)
{
    switch (chip) {
    case Chip::Unknown:
        break;
    case Chip::RP2040:
        return "RP2040";
    case Chip::RP2350A:
        return "RP2350A";
    case Chip::RP2350B:
        return "RP2350B";
    }
    return "unknown chip";
}

} // namespace weft

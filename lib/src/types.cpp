/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/types.h"

#include <algorithm>
#include <cctype>
#include <format>

#include "weft-adc.h"
#include "weft-protocol.h"

namespace weft
{

// the public constants and enums mirror weft-protocol.h, and the checks against the *_LAST
// values fail once the protocol gains a value an enum lacks
static_assert(PROTOCOL_VERSION_MAJOR == WEFT_PROTO_VERSION_MAJOR);
static_assert(PROTOCOL_VERSION_MINOR == WEFT_PROTO_VERSION_MINOR);
static_assert(USB_VID == WEFT_USB_VID && USB_PID == WEFT_USB_PID);

static_assert(static_cast<uint8_t>(MessageType::IdentReq) == WEFT_MSG_IDENT_REQ);
static_assert(static_cast<uint8_t>(MessageType::Reset) == WEFT_MSG_RESET);
static_assert(static_cast<uint8_t>(MessageType::SetPinMode) == WEFT_MSG_SET_PIN_MODE);
static_assert(static_cast<uint8_t>(MessageType::SetAdc) == WEFT_MSG_SET_ADC);
static_assert(static_cast<uint8_t>(MessageType::WriteDigital) == WEFT_MSG_WRITE_DIGITAL);
static_assert(static_cast<uint8_t>(MessageType::WritePwm) == WEFT_MSG_WRITE_PWM);
static_assert(static_cast<uint8_t>(MessageType::PulseDigital) == WEFT_MSG_PULSE_DIGITAL);
static_assert(static_cast<uint8_t>(MessageType::PulsePwm) == WEFT_MSG_PULSE_PWM);
static_assert(static_cast<uint8_t>(MessageType::ReadAnalogOnce) == WEFT_MSG_READ_ANALOG_ONCE);
static_assert(static_cast<uint8_t>(MessageType::Ping) == WEFT_MSG_PING);
static_assert(static_cast<uint8_t>(MessageType::StreamStart) == WEFT_MSG_STREAM_START);
static_assert(static_cast<uint8_t>(MessageType::StreamStop) == WEFT_MSG_STREAM_STOP);
static_assert(static_cast<uint8_t>(MessageType::ReadDigitalOnce) == WEFT_MSG_READ_DIGITAL_ONCE);
static_assert(static_cast<uint8_t>(MessageType::RebootBootsel) == WEFT_MSG_REBOOT_BOOTSEL);
static_assert(static_cast<uint8_t>(MessageType::IdentReply) == WEFT_MSG_IDENT_REPLY);
static_assert(static_cast<uint8_t>(MessageType::Ack) == WEFT_MSG_ACK);
static_assert(static_cast<uint8_t>(MessageType::Nack) == WEFT_MSG_NACK);
static_assert(static_cast<uint8_t>(MessageType::AdcOnce) == WEFT_MSG_ADC_ONCE);
static_assert(static_cast<uint8_t>(MessageType::Pong) == WEFT_MSG_PONG);
static_assert(static_cast<uint8_t>(MessageType::DigitalOnce) == WEFT_MSG_DIGITAL_ONCE);
static_assert(static_cast<uint8_t>(MessageType::DigitalEvent) == WEFT_MSG_DIGITAL_EVENT);
static_assert(static_cast<uint8_t>(MessageType::AdcBlock) == WEFT_MSG_ADC_BLOCK);
static_assert(static_cast<uint8_t>(MessageType::Log) == WEFT_MSG_LOG);
static_assert(static_cast<uint8_t>(MessageType::EventOverflow) == WEFT_MSG_EVENT_OVERFLOW);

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
    return 1e6 * WEFT_ADC_TICKS_PER_US / static_cast<double>(periodTicks);
}

uint64_t AdcTiming::rowOffsetUs(uint64_t row) const
{
    WeftAdcTiming t{};
    t.period_ticks = periodTicks;
    return weft_adc_row_offset_us(&t, row);
}

std::optional<AdcTiming> adcTimingFor(uint32_t requestedPeriodNs, unsigned channelCount)
{
    const auto t = weft_adc_timing_for(requestedPeriodNs, channelCount);
    if (!t.valid)
        return std::nullopt;
    return AdcTiming{.periodNs = t.period_ns, .periodTicks = t.period_ticks};
}

double maxAdcRateHz(unsigned channelCount)
{
    if (channelCount == 0)
        return 0;
    // back-to-back conversions, round-robin over all channels
    return static_cast<double>(WEFT_ADC_CLOCK_HZ) / (WEFT_ADC_MIN_CYCLES * channelCount);
}

bool isWeftPortDescription(std::string_view description)
{
    // "Syntalos Weft", or "Syntalos_Weft" as udev reports it
    constexpr std::string_view needle = "weft";
    const auto it = std::ranges::search(description, needle, [](char a, char b) {
                        return std::tolower(static_cast<unsigned char>(a)) == b;
                    }).begin();
    return it != description.end();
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

std::string toString(MessageType type)
{
    switch (type) {
    case MessageType::None:
        return "NONE";
    case MessageType::IdentReq:
        return "IDENT_REQ";
    case MessageType::Reset:
        return "RESET";
    case MessageType::SetPinMode:
        return "SET_PIN_MODE";
    case MessageType::SetAdc:
        return "SET_ADC";
    case MessageType::WriteDigital:
        return "WRITE_DIGITAL";
    case MessageType::WritePwm:
        return "WRITE_PWM";
    case MessageType::PulseDigital:
        return "PULSE_DIGITAL";
    case MessageType::PulsePwm:
        return "PULSE_PWM";
    case MessageType::ReadAnalogOnce:
        return "READ_ANALOG_ONCE";
    case MessageType::Ping:
        return "PING";
    case MessageType::StreamStart:
        return "STREAM_START";
    case MessageType::StreamStop:
        return "STREAM_STOP";
    case MessageType::ReadDigitalOnce:
        return "READ_DIGITAL_ONCE";
    case MessageType::RebootBootsel:
        return "REBOOT_BOOTSEL";
    case MessageType::IdentReply:
        return "IDENT_REPLY";
    case MessageType::Ack:
        return "ACK";
    case MessageType::Nack:
        return "NACK";
    case MessageType::AdcOnce:
        return "ADC_ONCE";
    case MessageType::Pong:
        return "PONG";
    case MessageType::DigitalOnce:
        return "DIGITAL_ONCE";
    case MessageType::DigitalEvent:
        return "DIGITAL_EVENT";
    case MessageType::AdcBlock:
        return "ADC_BLOCK";
    case MessageType::Log:
        return "LOG";
    case MessageType::EventOverflow:
        return "EVENT_OVERFLOW";
    }
    return std::format("0x{:02x}", static_cast<unsigned>(type));
}

} // namespace weft

/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/messages.h"

#include <format>

#include "messages-private.h"
#include "weft-private.h"

namespace weft
{

namespace detail
{

WeftMsgType wireTypeOf(const Command &command)
{
    // a command without its type here does not compile
    return std::visit(
        Overloaded{
            [](const CmdIdentify &) {
                return WEFT_MSG_IDENT_REQ;
            },
            [](const CmdReset &) {
                return WEFT_MSG_RESET;
            },
            [](const CmdRebootBootsel &) {
                return WEFT_MSG_REBOOT_BOOTSEL;
            },
            [](const CmdSetPinMode &) {
                return WEFT_MSG_SET_PIN_MODE;
            },
            [](const CmdSetAdc &) {
                return WEFT_MSG_SET_ADC;
            },
            [](const CmdWriteDigital &) {
                return WEFT_MSG_WRITE_DIGITAL;
            },
            [](const CmdWritePwm &) {
                return WEFT_MSG_WRITE_PWM;
            },
            [](const CmdPulseDigital &) {
                return WEFT_MSG_PULSE_DIGITAL;
            },
            [](const CmdPulsePwm &) {
                return WEFT_MSG_PULSE_PWM;
            },
            [](const CmdReadAnalog &) {
                return WEFT_MSG_READ_ANALOG_ONCE;
            },
            [](const CmdReadDigital &) {
                return WEFT_MSG_READ_DIGITAL_ONCE;
            },
            [](const CmdStartStreams &) {
                return WEFT_MSG_STREAM_START;
            },
            [](const CmdStopStreams &) {
                return WEFT_MSG_STREAM_STOP;
            },
        },
        command);
}

std::string wireName(uint8_t type)
{
    switch (static_cast<WeftMsgType>(type)) {
    case WEFT_MSG_NONE:
        return "NONE";
    case WEFT_MSG_IDENT_REQ:
        return "IDENT_REQ";
    case WEFT_MSG_RESET:
        return "RESET";
    case WEFT_MSG_SET_PIN_MODE:
        return "SET_PIN_MODE";
    case WEFT_MSG_SET_ADC:
        return "SET_ADC";
    case WEFT_MSG_WRITE_DIGITAL:
        return "WRITE_DIGITAL";
    case WEFT_MSG_WRITE_PWM:
        return "WRITE_PWM";
    case WEFT_MSG_PULSE_DIGITAL:
        return "PULSE_DIGITAL";
    case WEFT_MSG_PULSE_PWM:
        return "PULSE_PWM";
    case WEFT_MSG_READ_ANALOG_ONCE:
        return "READ_ANALOG_ONCE";
    case WEFT_MSG_PING:
        return "PING";
    case WEFT_MSG_STREAM_START:
        return "STREAM_START";
    case WEFT_MSG_STREAM_STOP:
        return "STREAM_STOP";
    case WEFT_MSG_READ_DIGITAL_ONCE:
        return "READ_DIGITAL_ONCE";
    case WEFT_MSG_REBOOT_BOOTSEL:
        return "REBOOT_BOOTSEL";
    case WEFT_MSG_IDENT_REPLY:
        return "IDENT_REPLY";
    case WEFT_MSG_ACK:
        return "ACK";
    case WEFT_MSG_NACK:
        return "NACK";
    case WEFT_MSG_ADC_ONCE:
        return "ADC_ONCE";
    case WEFT_MSG_PONG:
        return "PONG";
    case WEFT_MSG_DIGITAL_ONCE:
        return "DIGITAL_ONCE";
    case WEFT_MSG_ADC_CONFIG:
        return "ADC_CONFIG";
    case WEFT_MSG_PWM_CONFIG:
        return "PWM_CONFIG";
    case WEFT_MSG_DIGITAL_EVENT:
        return "DIGITAL_EVENT";
    case WEFT_MSG_ADC_BLOCK:
        return "ADC_BLOCK";
    case WEFT_MSG_LOG:
        return "LOG";
    case WEFT_MSG_EVENT_OVERFLOW:
        return "EVENT_OVERFLOW";
    }
    return std::format("0x{:02x}", type);
}

} // namespace detail

std::string toString(const Command &command)
{
    const std::string name = detail::wireName(detail::wireTypeOf(command));
    const auto onPin = [&](uint8_t pin) {
        return std::format("{} on GPIO {}", name, pin);
    };
    return std::visit(
        detail::Overloaded{
            [&](const CmdReadAnalog &c) {
                return std::format("{} on ADC channel {}", name, c.channel);
            },
            [&](const auto &c) {
                if constexpr (requires { c.pin; })
                    return onPin(c.pin);
                else
                    return name;
            },
        },
        command);
}

uint64_t AdcBlock::rowTimeUs(size_t row) const
{
    if (timing.has_value())
        return tFirstUs + timing->rowOffsetUs(row);
    return tFirstUs + (static_cast<uint64_t>(row) * periodNs + 500u) / 1000u;
}

uint64_t AdcBlock::sampleTimeUs(size_t row, unsigned column) const
{
    if (timing.has_value())
        return tFirstUs + timing->sampleOffsetUs(row, column);
    // no exact timing, assume the channels are spread evenly over the period
    const uint64_t periodNs64 = periodNs;
    const uint64_t offsetNs = row * periodNs64 + (channelCount > 0 ? column * periodNs64 / channelCount : 0);
    return tFirstUs + (offsetNs + 500u) / 1000u;
}

unsigned AdcBlock::columnChannel(unsigned column) const
{
    unsigned seen = 0;
    for (unsigned ch = 0; ch < 16; ch++) {
        if (!((channelMask >> ch) & 1u))
            continue;
        if (seen == column)
            return ch;
        seen++;
    }
    return 0;
}

} // namespace weft

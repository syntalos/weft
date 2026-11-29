/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/messages.h"

#include <algorithm>
#include <bit>
#include <format>

#include "messages-private.h"
#include "weft-private.h"

namespace weft
{

using detail::makeError;

namespace
{

Result<void> invalid(std::string message)
{
    return std::unexpected(makeError(ErrorKind::InvalidArgument, std::move(message)));
}

Result<void> validatePin(unsigned pin, const BoardInfo &board)
{
    if (pin >= board.gpioCount)
        return invalid(std::format("GPIO {} does not exist on this board", pin));
    if (board.isReserved(pin))
        return invalid(std::format("GPIO {} is reserved by the board", pin));
    return {};
}

Result<void> validateStreams(Streams streams)
{
    const auto mask = static_cast<unsigned>(streams);
    if (mask == 0 || (mask & ~static_cast<unsigned>(Streams::All)) != 0)
        return invalid(std::format("Invalid stream selection 0x{:x}", mask));
    return {};
}

Result<void> validatePwmFrequency(unsigned pin, uint32_t freqHz, const BoardInfo &board)
{
    // 0 means "default" or "keep" on the wire, which the optionals already express
    if (freqHz == 0)
        return invalid(std::format("GPIO {}: the PWM frequency must not be 0 Hz", pin));

    // same check as the board, skipped if the board reported no range
    const auto range = pwmFrequencyRange(board);
    if (range.maxHz > 0 && !range.contains(freqHz))
        return invalid(
            std::format(
                "GPIO {}: a PWM frequency of {} Hz is not possible on this board (range: {} Hz to {} Hz)",
                pin,
                freqHz,
                range.minHz,
                range.maxHz));
    return {};
}

Result<void> validateDuration(unsigned pin, uint32_t durationUs)
{
    if (durationUs == 0)
        return invalid(std::format("GPIO {}: a pulse needs a duration", pin));
    return {};
}

} // namespace

Result<void> validate(const Command &command, const BoardInfo &board)
{
    return std::visit(
        detail::Overloaded{
            [&](const CmdSetPinMode &c) -> Result<void> {
                if (auto r = validatePin(c.pin, board); !r)
                    return r;
                if (c.mode > PinMode::Pwm)
                    return invalid(std::format("GPIO {}: unknown pin mode {}", c.pin, static_cast<unsigned>(c.mode)));
                if (c.mode == PinMode::AnalogIn && !board.adcChannelOfPin(c.pin).has_value())
                    return invalid(std::format("GPIO {} can not be an analog input", c.pin));
                if (!board.supportsMode(c.pin, c.mode))
                    return invalid(
                        std::format("GPIO {} drives the on-board LED and can not be {}", c.pin, toString(c.mode)));
                if (c.mode == PinMode::Pwm)
                    return validatePwmFrequency(c.pin, c.pwmFreqHz, board);
                return {};
            },
            [&](const CmdSetAdc &c) -> Result<void> {
                if (c.channelMask == 0)
                    return invalid("No analog channels are selected for streaming");
                if ((c.channelMask & ~board.adcExtChannelMask) != 0)
                    return invalid(
                        std::format(
                            "Analog channels 0x{:x} can not be streamed by this board (available: 0x{:x})",
                            c.channelMask & ~board.adcExtChannelMask,
                            board.adcExtChannelMask));
                if (c.periodNs == 0)
                    return invalid("The ADC sampling period must not be 0");
                // same check as the board (see WeftMsgSetAdc), the minimum period is rounded down
                // so a rate of exactly board.adcMaxRate passes
                const auto nchan = static_cast<uint64_t>(std::popcount(c.channelMask));
                if (board.adcMaxRate > 0 && c.periodNs < nchan * 1'000'000'000u / board.adcMaxRate)
                    return invalid(
                        std::format(
                            "Sampling {} analog channel(s) at {:.1f} Hz each is too fast, "
                            "at most {:.0f} Hz per channel can be streamed",
                            nchan,
                            1e9 / c.periodNs,
                            maxAdcRateHz(board, c.channelMask)));
                return {};
            },
            [&](const CmdWritePwm &c) -> Result<void> {
                if (auto r = validatePin(c.pin, board); !r)
                    return r;
                if (c.freqHz)
                    return validatePwmFrequency(c.pin, *c.freqHz, board);
                return {};
            },
            [&](const CmdReadAnalog &c) -> Result<void> {
                if (c.channel >= board.adcChannelCount)
                    return invalid(std::format("ADC channel {} does not exist on this board", c.channel));
                return {};
            },
            [&](const auto &c) -> Result<void> {
                if constexpr (requires { c.streams; })
                    return validateStreams(c.streams);
                if constexpr (requires { c.pin; }) {
                    if (auto r = validatePin(c.pin, board); !r)
                        return r;
                }
                if constexpr (requires { c.durationUs; })
                    return validateDuration(c.pin, c.durationUs);
                return {};
            },
        },
        command);
}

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
    const uint64_t offsetNs = row * periodNs64 + (channelCount() > 0 ? column * periodNs64 / channelCount() : 0);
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

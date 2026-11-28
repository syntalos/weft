/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/messages.h"

#include "weft-private.h"

namespace weft
{

MessageType messageTypeOf(const Command &command)
{
    return std::visit(
        detail::Overloaded{
            [](const CmdIdentify &) {
                return MessageType::IdentReq;
            },
            [](const CmdReset &) {
                return MessageType::Reset;
            },
            [](const CmdRebootBootsel &) {
                return MessageType::RebootBootsel;
            },
            [](const CmdSetPinMode &) {
                return MessageType::SetPinMode;
            },
            [](const CmdSetAdc &) {
                return MessageType::SetAdc;
            },
            [](const CmdWriteDigital &) {
                return MessageType::WriteDigital;
            },
            [](const CmdWritePwm &) {
                return MessageType::WritePwm;
            },
            [](const CmdPulseDigital &) {
                return MessageType::PulseDigital;
            },
            [](const CmdPulsePwm &) {
                return MessageType::PulsePwm;
            },
            [](const CmdReadAnalog &) {
                return MessageType::ReadAnalogOnce;
            },
            [](const CmdReadDigital &) {
                return MessageType::ReadDigitalOnce;
            },
            [](const CmdStartStreams &) {
                return MessageType::StreamStart;
            },
            [](const CmdStopStreams &) {
                return MessageType::StreamStop;
            },
        },
        command);
}

uint64_t AdcBlock::rowTimeUs(size_t row) const
{
    if (periodTicks > 0)
        return tFirstUs + AdcTiming{.periodNs = periodNs, .periodTicks = periodTicks}.rowOffsetUs(row);
    return tFirstUs + (static_cast<uint64_t>(row) * periodNs + 500u) / 1000u;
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

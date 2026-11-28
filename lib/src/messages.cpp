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
            [](const Identify &) {
                return MessageType::IdentReq;
            },
            [](const Reset &) {
                return MessageType::Reset;
            },
            [](const RebootBootsel &) {
                return MessageType::RebootBootsel;
            },
            [](const SetPinMode &) {
                return MessageType::SetPinMode;
            },
            [](const SetAdc &) {
                return MessageType::SetAdc;
            },
            [](const WriteDigital &) {
                return MessageType::WriteDigital;
            },
            [](const WritePwm &) {
                return MessageType::WritePwm;
            },
            [](const PulseDigital &) {
                return MessageType::PulseDigital;
            },
            [](const PulsePwm &) {
                return MessageType::PulsePwm;
            },
            [](const ReadAnalog &) {
                return MessageType::ReadAnalogOnce;
            },
            [](const ReadDigital &) {
                return MessageType::ReadDigitalOnce;
            },
            [](const StartStreams &) {
                return MessageType::StreamStart;
            },
            [](const StopStreams &) {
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

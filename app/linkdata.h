/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QList>
#include <QString>
#include <cstdint>
#include <expected>
#include <optional>

#include <weft/session.h>

/**
 * ADC samples from one or more blocks, ready for plotting.
 */
struct AnalogChunk {
    QList<int> channels{};          ///< ADC channel of each column
    QList<double> times{};          ///< device time of each row, in seconds
    QList<QList<quint16>> values{}; ///< one list per column
};

/**
 * The board's answer to a CmdSetAdc, with the channel mask and period that were requested.
 */
struct AdcAnswer {
    uint16_t channelMask{0};
    uint32_t requestedPeriodNs{0};
    std::expected<weft::AdcTiming, QString> timing{}; ///< timing the board picked, error message if the request failed

    /** True if this answers a CmdSetAdc with the channel mask and period of @p adc. */
    bool answers(const weft::CmdSetAdc &adc) const
    {
        return channelMask == adc.channelMask && requestedPeriodNs == adc.periodNs;
    }
};

/**
 * Link and session statistics, sent a few times per second while a board is connected.
 */
struct LinkStats {
    static constexpr int RTT_BIN_US = 50;
    static constexpr int RTT_BINS = 30; ///< the last bin also counts everything slower

    std::optional<uint64_t> boardUptimeUs{}; ///< current device time, unset until the clock offset is known
    weft::ClockStatus clock{};
    weft::SessionStats session{};
    QList<int> rttAccepted{}; ///< round-trip histogram of pings the clock filter accepted
    QList<int> rttRejected{};
    double adcRowRate{0}; ///< measured, in rows per second
};

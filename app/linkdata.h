/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QList>
#include <QString>
#include <cstdint>
#include <optional>

#include <weft/session.h>

/**
 * ADC samples from one or more blocks, ready for plotting.
 */
struct AnalogChunk {
    QList<int> channels{};          /// ADC channel of each column
    QList<double> times{};          /// device time of each row, in seconds
    QList<QList<quint16>> values{}; /// one list per column
};

/**
 * Link and session statistics, sent a few times per second while a board is connected.
 */
struct LinkStats {
    static constexpr int RTT_BIN_US = 50;
    static constexpr int RTT_BINS = 30; /// the last bin also counts everything slower

    std::optional<uint64_t> boardUptimeUs{}; /// the board's clock, once the offset to it is known
    std::optional<double> driftPpm{};        /// how much faster the board's clock runs than the host's
    std::optional<double> offsetJitterUs{};  /// scatter of single pings around the drift line
    int64_t bestRttUs{-1};
    size_t pingsAccepted{0};
    size_t pingsRejected{0};
    weft::SessionStats session{};
    QList<int> rttAccepted{}; /// round-trip histogram of pings the clock filter accepted
    QList<int> rttRejected{};
    double adcRowRate{0}; /// measured, in rows per second
};

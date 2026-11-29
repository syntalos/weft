/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "weft/session.h"

namespace weft::detail
{

/** Compute the ClockSample of one ping exchange from its host send/receive and device receive/transmit times. */
ClockSample clockSampleOf(int64_t t1HostUs, int64_t t4HostUs, int64_t tRxDevUs, int64_t tTxDevUs);

/**
 * NTP-style filter for ping exchanges, with a fit of the device clock.
 *
 * Exchanges with a round trip much longer than the best recent ones are rejected, as
 * asymmetric USB delays bias their midpoint. A line (offset and drift) is fitted to the
 * accepted exchanges of the window, ignoring outliers, and evaluated at the query time.
 * The drift is only fitted once the window spans DRIFT_MIN_SPAN_US (2 s), before that the fit
 * is a constant offset.
 */
class ClockFilter
{
public:
    explicit ClockFilter(size_t windowSize = 256);

    void reset();

    /** Add @p sample to the window and refit. Returns false if it was rejected (congested or impossible round trip). */
    bool add(const ClockSample &sample);

    /** True once SEED_SAMPLES exchanges were accepted, the conversions are only valid from then on. */
    bool hasEstimate() const;

    /** Device time minus host time, at host time @p hostUs. */
    int64_t offsetAt(int64_t hostUs) const;

    int64_t deviceToHostUs(int64_t devUs) const;
    int64_t hostToDeviceUs(int64_t hostUs) const;

    /** How much faster the device clock runs than the host clock. */
    double driftPpm() const;

    /** Scatter of the accepted exchanges around the fit (MAD, scaled to a standard deviation). */
    double jitterUs() const;

    /** Best recent round trip, the reference for rejecting exchanges. -1 before the first exchange. */
    int64_t bestRttUs() const;

    size_t acceptedCount() const;
    size_t rejectedCount() const;

private:
    void fit();

    size_t m_window;
    std::vector<ClockSample> m_samples;
    size_t m_next{0};
    std::vector<double> m_scratch;

    // the fit: offset = m_refOffsetUs + m_fitUs + m_driftPpm * (host - m_refHostUs) / 1e6
    int64_t m_refHostUs{0};
    int64_t m_refOffsetUs{0};
    double m_fitUs{0};
    double m_driftPpm{0};
    double m_jitterUs{0};

    int64_t m_bestRtt{-1};
    size_t m_accepted{0};
    size_t m_rejected{0};
};

} // namespace weft::detail

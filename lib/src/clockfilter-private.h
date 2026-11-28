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
 * NTP-style filter for ping/pong exchanges.
 *
 * Every exchange yields the host send time t1, the host receive time t4 and the device
 * receive/transmit times. The round-trip time (minus the device turnaround) tells how
 * congested the USB link was; exchanges that took much longer than the best ones seen
 * recently are rejected, since their midpoint estimate is biased by asymmetric delays.
 *
 * The median offset of the accepted exchanges is a robust estimate of the device clock
 * relative to the host clock. Host times are opaque, they only have to come from the
 * same clock.
 */
class ClockFilter
{
public:
    explicit ClockFilter(size_t windowSize = 64);

    void reset();

    /** Evaluate one exchange; false if it was rejected (congested or impossible round trip). */
    bool add(const ClockSample &sample);

    /** True once enough exchanges were accepted for offsetUs() to be meaningful. */
    bool hasEstimate() const;

    /** Median offset (device time minus host time) of the accepted window. */
    int64_t offsetUs() const;

    /** Best recent round trip, the reference for rejecting exchanges. -1 before the first exchange. */
    int64_t minRttUs() const;

    size_t acceptedCount() const;
    size_t rejectedCount() const;

private:
    size_t m_window;
    std::vector<int64_t> m_offsets;
    std::vector<int64_t> m_scratch;
    int64_t m_median{0};
    size_t m_next{0};
    int64_t m_minRtt{-1};
    size_t m_accepted{0};
    size_t m_rejected{0};
};

} // namespace weft::detail

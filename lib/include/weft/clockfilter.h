/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace weft
{

/**
 * One accepted ping/pong exchange.
 */
struct ClockSample {
    int64_t hostMidUs{0}; ///< (t1 + t4) / 2
    int64_t devMidUs{0};  ///< (t_rx + t_tx) / 2
    int64_t rttUs{0};     ///< round trip without the device turnaround
    int64_t offsetUs{0};  ///< devMidUs - hostMidUs
};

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
 *
 * Session runs every PONG through its own filter; this class is public so programs can
 * evaluate exchanges they made themselves, and for testing.
 */
class ClockFilter
{
public:
    explicit ClockFilter(size_t windowSize = 64);

    void reset();

    /**
     * Evaluate one exchange.
     * @return The sample if it passed the congestion filter, or nothing if it was rejected.
     */
    std::optional<ClockSample> addExchange(int64_t t1HostUs, int64_t t4HostUs, int64_t tRxDevUs, int64_t tTxDevUs);

    /** True once enough exchanges were accepted for offsetUs() to be meaningful. */
    bool hasEstimate() const;

    /** Median offset (device time minus host time) of the accepted window. */
    int64_t offsetUs() const;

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

} // namespace weft

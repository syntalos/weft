/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/clockfilter.h"

#include <algorithm>

namespace weft
{

// exchanges slower than this are always considered congested
static constexpr int64_t MAX_ACCEPTABLE_RTT_US = 5000;
// slack allowed above the best round trip seen
static constexpr int64_t RTT_SLACK_ABS_US = 150;
// the best-RTT reference is allowed to creep up by this much per exchange,
// so a permanent change of link conditions does not reject everything forever
static constexpr int64_t MIN_RTT_DECAY_US = 2;
// the first exchanges skip the slack check to seed the estimate, hasEstimate() needs this many
static constexpr size_t SEED_SAMPLES = 3;

ClockFilter::ClockFilter(size_t windowSize)
    : m_window(windowSize < 4 ? 4 : windowSize)
{
    m_offsets.reserve(m_window);
    m_scratch.reserve(m_window);
}

void ClockFilter::reset()
{
    m_offsets.clear();
    m_median = 0;
    m_next = 0;
    m_minRtt = -1;
    m_accepted = 0;
    m_rejected = 0;
}

std::optional<ClockSample> ClockFilter::addExchange(
    int64_t t1HostUs,
    int64_t t4HostUs,
    int64_t tRxDevUs,
    int64_t tTxDevUs)
{
    const int64_t turnaround = tTxDevUs - tRxDevUs;
    const int64_t rtt = (t4HostUs - t1HostUs) - turnaround;
    if (rtt < 0 || turnaround < 0 || rtt > MAX_ACCEPTABLE_RTT_US) {
        m_rejected++;
        return std::nullopt;
    }

    if (m_minRtt < 0)
        m_minRtt = rtt;
    else
        m_minRtt = std::min(rtt, m_minRtt + MIN_RTT_DECAY_US);

    if (m_accepted >= SEED_SAMPLES) {
        const int64_t limit = std::max(m_minRtt + m_minRtt / 2, m_minRtt + RTT_SLACK_ABS_US);
        if (rtt > limit) {
            m_rejected++;
            return std::nullopt;
        }
    }

    ClockSample s;
    s.hostMidUs = t1HostUs + (t4HostUs - t1HostUs) / 2;
    s.devMidUs = tRxDevUs + turnaround / 2;
    s.rttUs = rtt;
    s.offsetUs = s.devMidUs - s.hostMidUs;

    if (m_offsets.size() < m_window)
        m_offsets.push_back(s.offsetUs);
    else
        m_offsets[m_next] = s.offsetUs;
    m_next = (m_next + 1) % m_window;
    m_accepted++;

    // the median is read far more often (for every event) than it changes
    m_scratch.assign(m_offsets.begin(), m_offsets.end());
    const size_t mid = m_scratch.size() / 2;
    std::ranges::nth_element(m_scratch, m_scratch.begin() + static_cast<std::ptrdiff_t>(mid));
    m_median = m_scratch[mid];
    if (m_scratch.size() % 2 == 0) {
        const int64_t lower = *std::max_element(
            m_scratch.begin(),
            m_scratch.begin() + static_cast<std::ptrdiff_t>(mid));
        m_median = (lower + m_median) / 2;
    }

    return s;
}

bool ClockFilter::hasEstimate() const
{
    return m_accepted >= SEED_SAMPLES;
}

int64_t ClockFilter::offsetUs() const
{
    return m_median;
}

int64_t ClockFilter::minRttUs() const
{
    return m_minRtt;
}

size_t ClockFilter::acceptedCount() const
{
    return m_accepted;
}

size_t ClockFilter::rejectedCount() const
{
    return m_rejected;
}

} // namespace weft

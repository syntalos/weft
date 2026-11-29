/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "clockfilter-private.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace weft::detail
{

// exchanges slower than this are always considered congested
static constexpr int64_t MAX_ACCEPTABLE_RTT_US = 5000;
// slack allowed above the best round trip, relative and absolute (the larger one counts)
static constexpr int64_t RTT_SLACK_REL_PERCENT = 50;
static constexpr int64_t RTT_SLACK_ABS_US = 150;
// m_bestRtt creeps up by this much per exchange, so it follows lasting changes of the link
static constexpr int64_t BEST_RTT_DECAY_US = 2;
// the first exchanges skip the slack check to seed the estimate, hasEstimate() needs this many
static constexpr size_t SEED_SAMPLES = 3;
static constexpr size_t MIN_WINDOW = 8;
// a drift fitted over a shorter time is mostly noise
static constexpr int64_t DRIFT_MIN_SPAN_US = 2'000'000;
// exchanges more than OUTLIER_SIGMAS (at least OUTLIER_MIN_US) off the first fit are left out of the second one
static constexpr double OUTLIER_SIGMAS = 3.0;
static constexpr double OUTLIER_MIN_US = 2.0;
// scales a median absolute deviation to a standard deviation
static constexpr double MAD_TO_SIGMA = 1.4826;

ClockSample clockSampleOf(int64_t t1HostUs, int64_t t4HostUs, int64_t tRxDevUs, int64_t tTxDevUs)
{
    const int64_t turnaround = tTxDevUs - tRxDevUs;
    ClockSample s;
    s.hostMidUs = t1HostUs + (t4HostUs - t1HostUs) / 2;
    s.devMidUs = tRxDevUs + turnaround / 2;
    // a negative turnaround or round trip is impossible, so rttUs stays unset and add() rejects the sample
    const int64_t rtt = (t4HostUs - t1HostUs) - turnaround;
    if (turnaround >= 0 && rtt >= 0)
        s.rttUs = rtt;
    s.offsetUs = s.devMidUs - s.hostMidUs;
    return s;
}

ClockFilter::ClockFilter(size_t windowSize)
    : m_window(std::max(windowSize, MIN_WINDOW))
{
    m_samples.reserve(m_window);
    m_scratch.reserve(m_window);
}

void ClockFilter::reset()
{
    m_samples.clear();
    m_next = 0;
    m_refHostUs = 0;
    m_refOffsetUs = 0;
    m_fitUs = 0;
    m_driftPpm = 0;
    m_withDrift = false;
    m_jitterUs = 0;
    m_bestRtt.reset();
    m_accepted = 0;
    m_rejected = 0;
}

bool ClockFilter::add(const ClockSample &sample)
{
    if (!sample.rttUs || *sample.rttUs > MAX_ACCEPTABLE_RTT_US) {
        m_rejected++;
        return false;
    }

    const int64_t rtt = *sample.rttUs;
    const int64_t best = m_bestRtt ? std::min(rtt, *m_bestRtt + BEST_RTT_DECAY_US) : rtt;
    m_bestRtt = best;

    if (m_accepted >= SEED_SAMPLES) {
        const int64_t limit = best + std::max(best * RTT_SLACK_REL_PERCENT / 100, RTT_SLACK_ABS_US);
        if (rtt > limit) {
            m_rejected++;
            return false;
        }
    }

    if (m_samples.size() < m_window)
        m_samples.push_back(sample);
    else
        m_samples[m_next] = sample;
    m_next = (m_next + 1) % m_window;
    m_accepted++;

    // the newest sample is the reference, which keeps the numbers of the fit small
    m_refHostUs = sample.hostMidUs;
    m_refOffsetUs = sample.offsetUs;
    fit();
    return true;
}

void ClockFilter::fit()
{
    int64_t oldestUs = m_refHostUs;
    for (const auto &s : m_samples)
        oldestUs = std::min(oldestUs, s.hostMidUs);
    const bool withDrift = m_refHostUs - oldestUs >= DRIFT_MIN_SPAN_US;
    m_withDrift = withDrift;

    // x: host time in s, y: offset in µs, so the slope is in ppm
    const auto x = [this](const ClockSample &s) {
        return static_cast<double>(s.hostMidUs - m_refHostUs) / 1e6;
    };
    const auto residual = [&](const ClockSample &s) {
        return static_cast<double>(s.offsetUs - m_refOffsetUs) - (m_fitUs + m_driftPpm * x(s));
    };

    // least squares over the samples within @p limit of the current fit
    const auto fitLine = [&](double limit) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (const auto &s : m_samples) {
            if (std::abs(residual(s)) > limit)
                continue;
            const double xs = x(s);
            const double ys = static_cast<double>(s.offsetUs - m_refOffsetUs);
            n += 1;
            sx += xs;
            sy += ys;
            sxx += xs * xs;
            sxy += xs * ys;
        }
        const double denominator = n * sxx - sx * sx;
        const double slope = withDrift && denominator > 0 ? (n * sxy - sx * sy) / denominator : 0;
        m_fitUs = (sy - slope * sx) / n;
        m_driftPpm = slope;
    };

    const auto spread = [&] {
        m_scratch.clear();
        for (const auto &s : m_samples)
            m_scratch.push_back(std::abs(residual(s)));
        const auto mid = m_scratch.begin() + static_cast<std::ptrdiff_t>(m_scratch.size() / 2);
        std::nth_element(m_scratch.begin(), mid, m_scratch.end());
        return *mid * MAD_TO_SIGMA;
    };

    m_fitUs = 0;
    m_driftPpm = 0;
    fitLine(std::numeric_limits<double>::infinity());
    fitLine(std::max(spread() * OUTLIER_SIGMAS, OUTLIER_MIN_US));
    m_jitterUs = spread();
}

bool ClockFilter::hasEstimate() const
{
    return m_samples.size() >= SEED_SAMPLES;
}

int64_t ClockFilter::offsetAt(int64_t hostUs) const
{
    const double x = static_cast<double>(hostUs - m_refHostUs) / 1e6;
    return m_refOffsetUs + std::llround(m_fitUs + m_driftPpm * x);
}

int64_t ClockFilter::deviceToHostUs(int64_t devUs) const
{
    // solves host + offsetAt(host) = devUs
    const double u = (static_cast<double>(devUs - m_refOffsetUs - m_refHostUs) - m_fitUs) / (1.0 + m_driftPpm / 1e6);
    return m_refHostUs + std::llround(u);
}

int64_t ClockFilter::hostToDeviceUs(int64_t hostUs) const
{
    return hostUs + offsetAt(hostUs);
}

std::optional<double> ClockFilter::driftPpm() const
{
    if (!m_withDrift)
        return std::nullopt;
    return m_driftPpm;
}

double ClockFilter::jitterUs() const
{
    return m_jitterUs;
}

std::optional<int64_t> ClockFilter::bestRttUs() const
{
    return m_bestRtt;
}

size_t ClockFilter::acceptedCount() const
{
    return m_accepted;
}

size_t ClockFilter::rejectedCount() const
{
    return m_rejected;
}

} // namespace weft::detail

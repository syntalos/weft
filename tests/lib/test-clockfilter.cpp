/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

#include "clockfilter-private.h"

using weft::detail::ClockFilter;
using weft::detail::clockSampleOf;

namespace
{

/// a simulated link to a device clock with a fixed offset and drift, one-way delays are set per exchange
struct Link {
    int64_t offsetUs{123'456'789}; // device - host at host time 0
    double driftPpm{0};
    int64_t turnaroundUs{2};

    int64_t deviceAt(double hostUs) const
    {
        return offsetUs + std::llround(hostUs * (1.0 + driftPpm / 1e6));
    }

    weft::ClockSample exchange(int64_t t1, int64_t outUs, int64_t backUs) const
    {
        const int64_t tRx = deviceAt(static_cast<double>(t1 + outUs));
        const int64_t tTx = tRx + turnaroundUs;
        const int64_t t4 = t1 + outUs + turnaroundUs + backUs;
        return clockSampleOf(t1, t4, tRx, tTx);
    }
};

} // namespace

TEST_CASE("Clock samples are computed from the exchange times")
{
    const auto s = clockSampleOf(1000, 1160, 5000, 5010);
    CHECK(s.rttUs == 150);
    CHECK(s.hostMidUs == 1080);
    CHECK(s.devMidUs == 5005);
    CHECK(s.offsetUs == 3925);

    // a board that answers before it received the ping
    CHECK_FALSE(clockSampleOf(1000, 1160, 5010, 5000).rttUs);
}

TEST_CASE("The clock filter finds the offset despite jitter")
{
    ClockFilter filter(32);
    CHECK_FALSE(filter.hasEstimate());

    const Link link;
    std::mt19937 rng(7);
    std::normal_distribution<double> jitter(0.0, 20.0);
    int64_t host = 5'000'000;
    size_t accepted = 0;
    for (int i = 0; i < 200; i++) {
        const int64_t oneWay = 200 + static_cast<int64_t>(std::abs(jitter(rng)));
        if (filter.add(link.exchange(host, oneWay, oneWay)))
            accepted++;
        host += 100'000;
    }
    CHECK(filter.hasEstimate());
    CHECK(accepted > 150);
    CHECK(filter.acceptedCount() == accepted);
    CHECK(std::abs(filter.offsetAt(host) - link.offsetUs) <= 2);

    // a congested exchange (much longer RTT, asymmetric) is rejected
    const size_t rejectedBefore = filter.rejectedCount();
    CHECK_FALSE(filter.add(link.exchange(host, 200, 3000)));
    CHECK(filter.rejectedCount() == rejectedBefore + 1);

    // impossible round trips are rejected
    CHECK_FALSE(filter.add(clockSampleOf(1000, 900, 5, 6)));
    CHECK_FALSE(filter.add(clockSampleOf(1000, 1100, 6, 5)));

    filter.reset();
    CHECK_FALSE(filter.hasEstimate());
    CHECK(filter.acceptedCount() == 0);
    CHECK_FALSE(filter.bestRttUs());
}

TEST_CASE("The clock filter ignores outliers")
{
    ClockFilter filter(32);
    const Link link;
    // exchanges 5 and 12 have the usual round trip, but their asymmetric delays shift the offset by 80 µs
    for (int i = 0; i < 20; i++) {
        const bool outlier = i == 5 || i == 12;
        REQUIRE(filter.add(link.exchange(i * 10'000, outlier ? 20 : 100, outlier ? 180 : 100)));
    }
    CHECK(filter.offsetAt(200'000) == link.offsetUs);
    CHECK(filter.jitterUs() < 1);
}

TEST_CASE("The clock filter follows a drifting device clock")
{
    ClockFilter filter;
    Link link;
    link.driftPpm = 30;

    std::mt19937 rng(11);
    std::uniform_int_distribution<int64_t> oneWay(150, 170);
    int64_t host = 1'000'000;
    for (int i = 0; i < 600; i++) {
        const int64_t delay = oneWay(rng);
        filter.add(link.exchange(host, delay, delay));
        host += 100'000;
    }

    // at 30 ppm, the offset moves by 765 µs over the 25.5 s window
    REQUIRE(filter.driftPpm());
    CHECK(*filter.driftPpm() == Catch::Approx(30).margin(0.5));
    CHECK(std::abs(filter.offsetAt(host) - (link.deviceAt(static_cast<double>(host)) - host)) <= 2);

    const int64_t dev = link.deviceAt(static_cast<double>(host));
    CHECK(std::abs(filter.deviceToHostUs(dev) - host) <= 2);
    CHECK(filter.deviceToHostUs(filter.hostToDeviceUs(host)) == host);
}

TEST_CASE("A short burst of exchanges does not estimate a drift")
{
    ClockFilter filter;
    Link link;
    link.driftPpm = 30;
    for (int i = 0; i < 48; i++)
        REQUIRE(filter.add(link.exchange(i * 2000, 100 + i % 7, 100 + (i * 3) % 7)));
    CHECK(filter.hasEstimate());
    CHECK_FALSE(filter.driftPpm());
    CHECK(std::abs(filter.offsetAt(48 * 2000) - link.offsetUs) <= 4);
}

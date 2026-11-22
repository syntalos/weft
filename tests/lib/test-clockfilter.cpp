/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

#include <weft/clockfilter.h>

TEST_CASE("The clock filter finds the offset despite jitter")
{
    weft::ClockFilter filter(32);
    CHECK_FALSE(filter.hasEstimate());

    std::mt19937 rng(7);
    std::normal_distribution<double> jitter(0.0, 20.0);
    const int64_t trueOffset = 123456789; // device - host
    int64_t host = 5000000;
    int accepted = 0;
    for (int i = 0; i < 200; i++) {
        const int64_t oneWay = 200 + static_cast<int64_t>(std::abs(jitter(rng)));
        const int64_t t1 = host;
        const int64_t tRx = t1 + oneWay + trueOffset;
        const int64_t tTx = tRx + 2;
        const int64_t t4 = tTx - trueOffset + oneWay;
        if (filter.addExchange(t1, t4, tRx, tTx).has_value())
            accepted++;
        host += 100000;
    }
    CHECK(filter.hasEstimate());
    CHECK(accepted > 150);
    CHECK(std::abs(filter.offsetUs() - trueOffset) < 40);
    CHECK(filter.acceptedCount() == static_cast<size_t>(accepted));

    // a congested exchange (much longer RTT, asymmetric) is rejected
    const size_t rejectedBefore = filter.rejectedCount();
    const int64_t t1 = host;
    const int64_t tRx = t1 + 200 + trueOffset;
    const int64_t tTx = tRx + 2;
    const int64_t t4 = tTx - trueOffset + 3000; // 3 ms return path
    CHECK_FALSE(filter.addExchange(t1, t4, tRx, tTx).has_value());
    CHECK(filter.rejectedCount() == rejectedBefore + 1);

    // negative round trips are impossible and rejected
    CHECK_FALSE(filter.addExchange(1000, 900, 5, 6).has_value());

    filter.reset();
    CHECK_FALSE(filter.hasEstimate());
    CHECK(filter.acceptedCount() == 0);
}

TEST_CASE("The clock filter uses the median of its window")
{
    weft::ClockFilter filter(4);
    // offsets 10, 20, 30, 1000 with identical round trips
    for (const int64_t offset : {10, 20, 30, 1000})
        REQUIRE(filter.addExchange(0, 100, 50 + offset, 50 + offset).has_value());
    CHECK(filter.offsetUs() == 25);

    // the window is full: 40 replaces 10
    REQUIRE(filter.addExchange(0, 100, 90, 90).has_value());
    CHECK(filter.offsetUs() == 35);
}

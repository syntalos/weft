/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_test_macros.hpp>

#include <weft/weft.h>

#include "messages-private.h"
#include "weft-adc.h"

TEST_CASE("ADC timing agrees with the firmware's computation")
{
    struct Case {
        uint32_t periodNs;
        unsigned nchan;
    };
    for (const auto c : {Case{2000, 1}, Case{1000000, 1}, Case{1000000, 3}, Case{333333, 3}, Case{40000, 2}}) {
        const auto ours = weft::adcTimingFor(c.periodNs, c.nchan);
        const auto theirs = weft_adc_timing_for(c.periodNs, c.nchan);
        REQUIRE(ours.has_value() == theirs.valid);
        CHECK(ours->periodNs == theirs.period_ns);
        CHECK(ours->periodTicks == theirs.period_ticks);
        for (const uint64_t row : {0ull, 1ull, 7ull, 123456ull})
            CHECK(ours->rowOffsetUs(row) == weft_adc_row_offset_us(&theirs, row));
    }

    // two channels need 4 µs per row at least
    CHECK_FALSE(weft::adcTimingFor(1000, 2).has_value());
    CHECK(weft::maxAdcRateHz(1) == 500000.0);
    CHECK(weft::maxAdcRateHz(2) == 250000.0);
    CHECK(weft::maxAdcRateHz(0) == 0.0);
    CHECK(weft::adcTimingFor(1000000, 1)->rateHz() == 1000.0);
}

TEST_CASE("BoardInfo helpers")
{
    weft::BoardInfo info;
    info.protoMajor = weft::PROTOCOL_VERSION_MAJOR;
    info.fwMajor = 1;
    info.fwMinor = 2;
    info.fwPatch = 3;
    info.uniqueId = {0xE6, 0x61, 0x38, 0x52, 0x83, 0x2A, 0x9C, 0x0B};
    info.adcBasePin = 26;
    info.adcExtChannelMask = 0x7;
    info.reservedPinMask = (1ull << 23) | (1ull << 29);

    CHECK(info.isCompatible());
    CHECK(info.serialNumber() == "E6613852832A9C0B");
    CHECK(info.firmwareVersion() == "1.2.3");
    CHECK(info.isReserved(23));
    CHECK_FALSE(info.isReserved(22));
    CHECK_FALSE(info.isReserved(200));

    CHECK(info.adcChannelOfPin(26) == 0u);
    CHECK(info.adcChannelOfPin(28) == 2u);
    CHECK_FALSE(info.adcChannelOfPin(29).has_value()); // VSYS sensing, channel 3 is not in adcExtChannelMask
    CHECK_FALSE(info.adcChannelOfPin(25).has_value());

    info.protoMajor = weft::PROTOCOL_VERSION_MAJOR + 1;
    CHECK_FALSE(info.isCompatible());
}

TEST_CASE("Weft ports are recognized by their USB product name")
{
    CHECK(weft::isWeftPortDescription("Syntalos Weft"));
    CHECK(weft::isWeftPortDescription("Syntalos_Weft"));
    CHECK(weft::isWeftPortDescription("WEFT"));
    CHECK_FALSE(weft::isWeftPortDescription("Board CDC"));
    CHECK_FALSE(weft::isWeftPortDescription(""));
}

TEST_CASE("Names of enum values and commands")
{
    for (unsigned code = 0; code <= static_cast<unsigned>(weft::DeviceError::BadValue); code++)
        CHECK(weft::toString(static_cast<weft::DeviceError>(code)) != "unknown error");
    CHECK(weft::toString(weft::DeviceError::Busy) == "in use by a running stream");
    CHECK(weft::toString(weft::Chip::RP2350A) == "RP2350A");
    CHECK(weft::toString(weft::PinMode::Pwm) == "PWM output");

    CHECK(weft::toString(weft::Command{weft::CmdSetPinMode{.pin = 5}}) == "SET_PIN_MODE on GPIO 5");
    CHECK(weft::toString(weft::Command{weft::CmdReadAnalog{.channel = 4}}) == "READ_ANALOG_ONCE on ADC channel 4");
    CHECK(weft::toString(weft::Command{weft::CmdStartStreams{}}) == "STREAM_START");

    CHECK(weft::detail::wireName(WEFT_MSG_DIGITAL_ONCE) == "DIGITAL_ONCE");
    CHECK(weft::detail::wireName(0x7f) == "0x7f");
    CHECK(weft::detail::wireTypeOf(weft::CmdReadDigital{}) == WEFT_MSG_READ_DIGITAL_ONCE);
}

TEST_CASE("Digital input modes")
{
    CHECK(weft::isDigitalInput(weft::PinMode::DigitalIn));
    CHECK(weft::isDigitalInput(weft::PinMode::DigitalInPullUp));
    CHECK(weft::isDigitalInput(weft::PinMode::DigitalInPullDown));
    CHECK_FALSE(weft::isDigitalInput(weft::PinMode::Unused));
    CHECK_FALSE(weft::isDigitalInput(weft::PinMode::AnalogIn));
}

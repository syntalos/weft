/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <weft/weft.h>

#include "messages-private.h"

TEST_CASE("ADC timing in the board's ticks")
{
    // 2.5 µs per row, the second column 0.75 µs after the first
    const weft::AdcTiming timing{.periodTicks = 10, .ticksPerUs = 4, .columnTicks = 3, .periodNs = 2500};
    CHECK(timing.rateHz() == 400000.0);
    CHECK(timing.rowOffsetUs(0) == 0);
    CHECK(timing.rowOffsetUs(1) == 3); // 2.5 µs, rounded half up
    CHECK(timing.rowOffsetUs(2) == 5);
    CHECK(timing.rowOffsetUs(1000) == 2500);
    CHECK(timing.sampleOffsetUs(0, 1) == 1);
    CHECK(timing.sampleOffsetUs(0, 2) == 2);
    CHECK(timing.sampleOffsetUs(1, 1) == 3);
    CHECK(timing.sampleOffsetUs(1, 0) == timing.rowOffsetUs(1));

    // a Pico asked for 2023 ns gets 24859 ticks of 1/12288 µs (2023.031 ns) and reports periodNs = 2023,
    // so after about an hour, multiplying the rounded period is off by 55 ms
    const weft::AdcTiming pico{.periodTicks = 24859, .ticksPerUs = 12288, .columnTicks = 24859, .periodNs = 2023};
    const uint64_t rowsPerHour = 1'800'000'000;
    CHECK(pico.rowOffsetUs(rowsPerHour) == 3'641'455'078);
    CHECK(pico.rowOffsetUs(rowsPerHour) - rowsPerHour * pico.periodNs / 1000 > 55'000);

    // a default AdcTiming has no ticks, so rateHz() and all offsets are 0
    const weft::AdcTiming none;
    CHECK(none.rateHz() == 0.0);
    CHECK(none.sampleOffsetUs(5, 1) == 0);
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

TEST_CASE("Weft ports are recognized by their USB product string, then by their USB IDs")
{
    using weft::PortMatch;
    CHECK(weft::matchPort("Syntalos Weft", 0, 0) == PortMatch::Product);
    CHECK(weft::matchPort("Syntalos_Weft", weft::USB_VID, weft::USB_PID) == PortMatch::Product);
    CHECK(weft::matchPort("USB Serial Device", weft::USB_VID, weft::USB_PID) == PortMatch::UsbId);
    CHECK(weft::matchPort("Weft", 0, 0) == PortMatch::None);
    CHECK(weft::matchPort("Syntalos Weft 2", 0, 0) == PortMatch::None);
    CHECK(weft::matchPort("Board CDC", weft::USB_VID, 0x0009) == PortMatch::None);
    CHECK(weft::matchPort("", 0, 0) == PortMatch::None);
    CHECK(PortMatch::Product > PortMatch::UsbId);
}

TEST_CASE("Names of enum values and commands")
{
    for (unsigned code = 1; code <= static_cast<unsigned>(weft::DeviceError::BadValue); code++)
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

TEST_CASE("Times of single ADC samples")
{
    // 2 channels at 1 kHz as a Pico reports them, spread evenly over the period
    const weft::AdcTiming spread{
        .periodTicks = 12'288'000,
        .ticksPerUs = 12288,
        .columnTicks = 6'144'000,
        .periodNs = 1'000'000,
    };
    CHECK(spread.sampleOffsetUs(0, 0) == 0);
    CHECK(spread.sampleOffsetUs(0, 1) == 500);
    CHECK(spread.sampleOffsetUs(3, 1) == 3500);
    CHECK(spread.sampleOffsetUs(7, 0) == spread.rowOffsetUs(7));

    // 2 channels at 0.5 Hz, which a Pico converts back to back, 2 µs apart
    const weft::AdcTiming burst{
        .periodTicks = 2'000'000ull * 12288,
        .ticksPerUs = 12288,
        .columnTicks = 24576,
        .periodNs = 2'000'000'000,
    };
    CHECK(burst.sampleOffsetUs(0, 1) == 2);
    CHECK(burst.sampleOffsetUs(1, 1) == 2'000'002);

    // without timing, an AdcBlock spreads the channels evenly over periodNs
    weft::AdcBlock block;
    block.channelMask = 0x3;
    block.tFirstUs = 10'000;
    block.periodNs = 1'000'000;
    CHECK(block.sampleTimeUs(2, 1) == 12'500);
    block.timing = spread;
    CHECK(block.sampleTimeUs(2, 1) == 12'500);
    CHECK(block.rowTimeUs(2) == block.sampleTimeUs(2, 0));

    block.periodNs = burst.periodNs;
    block.timing = burst;
    CHECK(block.sampleTimeUs(1, 1) == 10'000 + 2'000'002);
}

namespace
{

weft::BoardInfo pico2Info()
{
    weft::BoardInfo info;
    info.protoMajor = weft::PROTOCOL_VERSION_MAJOR;
    info.protoMinor = weft::PROTOCOL_VERSION_MINOR;
    info.gpioCount = 30;
    info.adcBasePin = 26;
    info.adcChannelCount = 5;
    info.adcExtChannelMask = 0x7;
    info.reservedPinMask = (1ull << 23) | (1ull << 24) | (1ull << 29);
    info.ledPin = 25;
    info.sysClockHz = 150'000'000;
    info.adcMaxRate = 350'000;
    info.pwmMinFreqHz = 9;
    info.pwmMaxFreqHz = 75'000'000;
    return info;
}

} // namespace

TEST_CASE("ADC rate limit")
{
    const auto info = pico2Info();
    // the channels share adcMaxRate
    CHECK(weft::maxAdcRateHz(info, 0x1) == 350000.0);
    CHECK(weft::maxAdcRateHz(info, 0x5) == 175000.0);
    CHECK(weft::maxAdcRateHz(info, 0) == 0.0);

    // as on the board, the period of the highest rate passes when rounded down to whole nanoseconds
    CHECK(validate(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2857}, info).has_value());
    CHECK_FALSE(validate(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2856}, info).has_value());
    CHECK(validate(weft::CmdSetAdc{.channelMask = 0x3, .periodNs = 5714}, info).has_value());
    CHECK_FALSE(validate(weft::CmdSetAdc{.channelMask = 0x3, .periodNs = 5713}, info).has_value());
    CHECK_FALSE(validate(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 0}, info).has_value());
}

TEST_CASE("Pin modes a board supports")
{
    auto info = pico2Info();
    CHECK(info.supportsMode(2, weft::PinMode::DigitalIn));
    CHECK(info.supportsMode(26, weft::PinMode::AnalogIn));
    CHECK_FALSE(info.supportsMode(2, weft::PinMode::AnalogIn));
    CHECK_FALSE(info.supportsMode(23, weft::PinMode::DigitalOut)); // reserved
    CHECK_FALSE(info.supportsMode(30, weft::PinMode::DigitalOut)); // does not exist
    CHECK_FALSE(info.supportsMode(2, static_cast<weft::PinMode>(42)));

    // the LED pin is an output only
    CHECK(info.supportsMode(25, weft::PinMode::Unused));
    CHECK(info.supportsMode(25, weft::PinMode::DigitalOut));
    CHECK(info.supportsMode(25, weft::PinMode::Pwm));
    CHECK_FALSE(info.supportsMode(25, weft::PinMode::DigitalIn));
    CHECK_FALSE(info.supportsMode(25, weft::PinMode::DigitalInPullUp));
    CHECK_FALSE(validate(weft::CmdSetPinMode{.pin = 25, .mode = weft::PinMode::DigitalIn}, info).has_value());
    CHECK(validate(weft::CmdSetPinMode{.pin = 25, .mode = weft::PinMode::DigitalOut}, info).has_value());
    CHECK(validate(weft::CmdSetPinMode{.pin = 25, .mode = weft::PinMode::Pwm}, info).has_value());

    // without ledPin, GPIO 25 is like any other pin
    info.ledPin.reset();
    CHECK(info.supportsMode(25, weft::PinMode::DigitalIn));
}

TEST_CASE("PWM frequency range")
{
    auto info = pico2Info();
    const auto range = weft::pwmFrequencyRange(info);
    CHECK(range.minHz == 9);
    CHECK(range.maxHz == 75'000'000);
    CHECK(range.contains(weft::DEFAULT_PWM_FREQ_HZ));

    // validate() checks the range the board reported in pwmMinFreqHz and pwmMaxFreqHz
    const auto slow = validate(weft::CmdSetPinMode{.pin = 4, .mode = weft::PinMode::Pwm, .pwmFreqHz = 8}, info);
    REQUIRE_FALSE(slow.has_value());
    CHECK(slow.error().kind == weft::ErrorKind::InvalidArgument);
    CHECK(slow.error().message.find("8 Hz") != std::string::npos);
    CHECK(validate(weft::CmdSetPinMode{.pin = 4, .mode = weft::PinMode::Pwm, .pwmFreqHz = 9}, info).has_value());
    CHECK(validate(weft::CmdSetPinMode{.pin = 4, .mode = weft::PinMode::Pwm}, info).has_value()); // default 1 kHz
    CHECK(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 75'000'000}, info).has_value());
    CHECK_FALSE(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 75'000'001}, info).has_value());
    CHECK_FALSE(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 8}, info).has_value());
    CHECK(validate(weft::CmdWritePwm{.pin = 4, .duty = 1}, info).has_value()); // keeps the frequency
    CHECK_FALSE(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 0}, info).has_value());
    CHECK_FALSE(validate(weft::CmdSetPinMode{.pin = 4, .mode = weft::PinMode::Pwm, .pwmFreqHz = 0}, info).has_value());

    // without a reported range, only the board checks
    info.pwmMinFreqHz = 0;
    info.pwmMaxFreqHz = 0;
    CHECK(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 1}, info).has_value());
    CHECK_FALSE(validate(weft::CmdWritePwm{.pin = 4, .duty = 1, .freqHz = 0}, info).has_value());
}

TEST_CASE("PWM timing in the board's ticks")
{
    // 1 kHz at 150 MHz: divider 37/16, 64865 counts
    const weft::PwmTiming timing{.ticksPerS = 2'400'000'000, .periodTicks = 37 * 64865, .dutySteps = 64865};
    CHECK(timing.frequencyHz() == Catch::Approx(2.4e9 / (37.0 * 64865)));
    CHECK(timing.frequencyHz() == Catch::Approx(1000.0).epsilon(1e-5));
    CHECK(weft::PwmTiming{}.frequencyHz() == 0.0);
}

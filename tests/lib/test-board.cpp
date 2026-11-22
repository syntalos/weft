/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "fakeboard.h"

using Catch::Matchers::ContainsSubstring;
using namespace std::chrono_literals;

namespace
{

struct Fixture {
    FakeClock clock;
    FakeBoard fake{clock};
    FakeTransport transport{fake, clock};
    weft::Board board{transport, weft::SessionOptions{.hostClock = clock.hostClock()}};
    RecordingHandler handler;

    Fixture()
    {
        board.setHandler(&handler);
    }

    weft::BoardConfig validConfig() const
    {
        return weft::BoardConfig{
            .pins =
                {
                       weft::SetPinMode{.pin = 12, .mode = weft::PinMode::DigitalOut},
                       weft::SetPinMode{.pin = 8, .mode = weft::PinMode::DigitalInPullUp, .debounceUs = 2000},
                       weft::SetPinMode{.pin = 26, .mode = weft::PinMode::AnalogIn},
                       },
            .adc = weft::SetAdc{.channelMask = 0x3,                                                              .periodNs = 1000000                                                                                                             },
        };
    }
};

} // namespace

TEST_CASE_METHOD(Fixture, "connect() resets and identifies a compatible board")
{
    const auto info = board.connect();
    REQUIRE(info.has_value());
    CHECK(info->chip == weft::Chip::RP2350A);
    CHECK(info->serialNumber() == "E6613852832A9C2B");
    REQUIRE(fake.requests.size() == 2);
    CHECK(fake.requests[0].type == WEFT_MSG_RESET);
    CHECK(fake.requests[1].type == WEFT_MSG_IDENT_REQ);
    CHECK(board.session().boardInfo().has_value());
}

TEST_CASE_METHOD(Fixture, "connect() refuses boards with another protocol version")
{
    fake.ident.proto_major = WEFT_PROTO_VERSION_MAJOR + 1;
    const auto info = board.connect();
    REQUIRE_FALSE(info.has_value());
    CHECK(info.error().kind == weft::ErrorKind::Incompatible);
    CHECK_THAT(info.error().message, ContainsSubstring("update the firmware"));
}

TEST_CASE_METHOD(Fixture, "connect() gives up on a board that does not answer")
{
    fake.silent = true;
    const auto info = board.connect();
    REQUIRE_FALSE(info.has_value());
    CHECK(info.error().kind == weft::ErrorKind::Timeout);
    CHECK_THAT(info.error().message, ContainsSubstring("firmware installed"));
    CHECK(fake.requestsOfType(WEFT_MSG_RESET).size() == 4);
    CHECK(board.session().requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "Transport errors end blocking calls")
{
    transport.disconnected = true;
    const auto info = board.connect();
    REQUIRE_FALSE(info.has_value());
    CHECK(info.error().kind == weft::ErrorKind::Disconnected);
}

TEST_CASE_METHOD(Fixture, "configure() needs a connected board")
{
    const auto r = board.configure(validConfig());
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
    CHECK(fake.requests.empty());
}

TEST_CASE_METHOD(Fixture, "configure() applies pins first, then the ADC")
{
    REQUIRE(board.connect());
    fake.requests.clear();

    REQUIRE(board.configure(validConfig()));
    REQUIRE(fake.requests.size() == 4);
    CHECK(fake.requests[0].type == WEFT_MSG_SET_PIN_MODE);
    CHECK(fake.requests[2].type == WEFT_MSG_SET_PIN_MODE);
    CHECK(fake.requests[3].type == WEFT_MSG_SET_ADC);
}

TEST_CASE_METHOD(Fixture, "configure() reports the pin the board rejected")
{
    REQUIRE(board.connect());
    fake.rejectPins.insert(8);
    const auto r = board.configure(validConfig());
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Rejected);
    CHECK(r.error().deviceError == weft::DeviceError::BadPin);
    CHECK_THAT(r.error().message, ContainsSubstring("Unable to configure GPIO 8"));
    CHECK(fake.requestsOfType(WEFT_MSG_SET_ADC).empty());
}

TEST_CASE_METHOD(Fixture, "validate() catches configurations the board can not do")
{
    REQUIRE(board.connect());
    const auto &info = *board.session().boardInfo();
    const auto check = [&](const weft::BoardConfig &config, std::string_view expected) {
        const auto r = weft::validate(config, info);
        REQUIRE_FALSE(r.has_value());
        CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
        CHECK_THAT(r.error().message, ContainsSubstring(std::string(expected)));
    };

    CHECK(weft::validate(validConfig(), info).has_value());
    check({.pins = {{.pin = 30, .mode = weft::PinMode::DigitalOut}}}, "does not exist");
    check({.pins = {{.pin = 23, .mode = weft::PinMode::DigitalOut}}}, "reserved");
    check({.pins = {{.pin = 12, .mode = weft::PinMode::AnalogIn}}}, "can not be an analog input");
    check({.pins = {{.pin = 12, .mode = static_cast<weft::PinMode>(42)}}}, "unknown pin mode");
    check(
        {
            .adc = weft::SetAdc{.channelMask = 0, .periodNs = 1000000}
    },
        "No analog channels");
    check(
        {
            .adc = weft::SetAdc{.channelMask = 0x8, .periodNs = 1000000}
    },
        "can not be streamed");
    check(
        {
            .adc = weft::SetAdc{.channelMask = 0x3, .periodNs = 1000}
    },
        "too short");
    check(
        {
            .pins = {{.pin = 27, .mode = weft::PinMode::DigitalOut}},
            .adc = weft::SetAdc{.channelMask = 0x3, .periodNs = 1000000}
    },
        "GPIO 27 is streamed as analog input");
}

TEST_CASE_METHOD(Fixture, "calibrateClock() estimates the device clock offset")
{
    REQUIRE(board.connect());
    const auto accepted = board.calibrateClock(16);
    CHECK(accepted >= 13); // the first three seed the filter, everything else should pass
    const auto &filter = board.session().clockFilter();
    REQUIRE(filter.hasEstimate());
    CHECK(std::abs(filter.offsetUs() - 5'000'000) <= 2);
    CHECK(handler.clockSamples.size() == accepted);
    CHECK(board.session().requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "Stream data that arrives during a blocking call is not lost")
{
    REQUIRE(board.connect());
    fake.emitDigitalEvent(4, true, 1000);
    fake.emitLog(WEFT_LOG_INFO, "hello");
    const auto r = board.request(weft::WriteDigital{.pin = 12, .level = true});
    REQUIRE(r.has_value());
    CHECK(handler.events.size() == 1);
    CHECK(handler.logs.size() == 1);
    CHECK(handler.replies.empty()); // request() returns the awaited reply, the handler never sees it

    // replies to requests sent with session().send() go to the handler
    REQUIRE(board.session().send(weft::ReadDigital{.pin = 4}, 4));
    REQUIRE(board.processEvents(10ms));
    REQUIRE(handler.replies.size() == 1);
    CHECK(handler.replies[0].tag == 4);

    fake.emitDigitalEvent(4, false, 2000);
    REQUIRE(board.processEvents(10ms));
    CHECK(handler.events.size() == 2);
}

TEST_CASE_METHOD(Fixture, "A timed out request is cancelled")
{
    REQUIRE(board.connect());
    fake.silent = true;
    const auto r = board.request(weft::WriteDigital{.pin = 12}, 50ms);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Timeout);
    CHECK(board.session().requestsInFlight() == 0);

    fake.silent = false;
    REQUIRE(board.request(weft::WriteDigital{.pin = 12}));
}

TEST_CASE_METHOD(Fixture, "shutdown() stops streams and resets the board")
{
    REQUIRE(board.connect());
    fake.requests.clear();
    board.shutdown();
    REQUIRE(fake.requests.size() == 2);
    CHECK(fake.requests[0].type == WEFT_MSG_STREAM_STOP);
    CHECK(fake.requests[1].type == WEFT_MSG_RESET);
}

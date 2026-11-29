/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <algorithm>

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
    RecordingHandler handler;
    weft::Board board{transport, handler};

    static weft::BoardConfig validConfig()
    {
        weft::BoardConfig config;
        config.pins = {
            weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::DigitalOut},
            weft::CmdSetPinMode{.pin = 8, .mode = weft::PinMode::DigitalInPullUp, .debounceUs = 2000},
            weft::CmdSetPinMode{.pin = 26, .mode = weft::PinMode::AnalogIn},
        };
        config.adc = weft::CmdSetAdc{.channelMask = 0x3, .periodNs = 1000000};
        return config;
    }

    void checkInvalid(const weft::Result<void> &r, std::string_view expected)
    {
        REQUIRE_FALSE(r.has_value());
        CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
        CHECK_THAT(r.error().message, ContainsSubstring(std::string(expected)));
    }
};

} // namespace

TEST_CASE_METHOD(Fixture, "connect() identifies a compatible board, then resets it")
{
    const auto info = board.connect();
    REQUIRE(info.has_value());
    CHECK(info->chip == weft::Chip::RP2350A);
    CHECK(info->serialNumber() == "E6613852832A9C2B");
    REQUIRE(fake.requests.size() == 2);
    CHECK(fake.requests[0].type == WEFT_MSG_IDENT_REQ);
    CHECK(fake.requests[1].type == WEFT_MSG_RESET);
    CHECK(board.session().boardInfo().has_value());
}

TEST_CASE_METHOD(Fixture, "connect() refuses boards with another protocol version, without resetting them")
{
    fake.ident.proto_major = WEFT_PROTO_VERSION_MAJOR + 1;
    const auto info = board.connect();
    REQUIRE_FALSE(info.has_value());
    CHECK(info.error().kind == weft::ErrorKind::Incompatible);
    CHECK_THAT(info.error().message, ContainsSubstring("update the firmware"));
    CHECK(fake.requestsOfType(WEFT_MSG_RESET).empty());

    // only the version is known, so configure() can not check anything against it
    REQUIRE(board.session().boardInfo().has_value());
    CHECK_FALSE(board.session().boardInfo()->ledPin.has_value());
    weft::BoardConfig config;
    config.pins.push_back(weft::CmdSetPinMode{.pin = 2, .mode = weft::PinMode::DigitalOut});
    const auto configured = board.configure(config);
    REQUIRE_FALSE(configured.has_value());
    CHECK(configured.error().kind == weft::ErrorKind::Incompatible);
    CHECK(fake.requestsOfType(WEFT_MSG_SET_PIN_MODE).empty());
}

TEST_CASE_METHOD(Fixture, "connect() gives up on a board that does not answer")
{
    fake.silent = true;
    const auto info = board.connect();
    REQUIRE_FALSE(info.has_value());
    CHECK(info.error().kind == weft::ErrorKind::Timeout);
    CHECK_THAT(info.error().message, ContainsSubstring("firmware installed"));
    CHECK(fake.requestsOfType(WEFT_MSG_IDENT_REQ).size() == 4); // IDENT_ATTEMPTS in board.cpp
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
    CHECK(fake.modeOf(27) == WEFT_PIN_AIN);
}

TEST_CASE_METHOD(Fixture, "configure() reports the pin the board rejected")
{
    REQUIRE(board.connect());
    fake.rejectPins.insert(8);
    const auto r = board.configure(validConfig());
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Rejected);
    CHECK(r.error().deviceError == weft::DeviceError::BadPin);
    CHECK_THAT(r.error().message, ContainsSubstring("SET_PIN_MODE on GPIO 8 rejected"));
    CHECK(fake.requestsOfType(WEFT_MSG_SET_ADC).empty());
}

TEST_CASE_METHOD(Fixture, "validate() catches requests the board can not do")
{
    REQUIRE(board.connect());
    const auto &info = *board.session().boardInfo();
    const auto check = [&](const weft::Command &command, std::string_view expected) {
        checkInvalid(weft::validate(command, info), expected);
    };

    CHECK(weft::validate(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::Pwm}, info));
    CHECK(weft::validate(weft::CmdIdentify{}, info));
    CHECK(weft::validate(weft::CmdReadAnalog{.channel = 4}, info)); // the temperature sensor
    check(weft::CmdSetPinMode{.pin = 30, .mode = weft::PinMode::DigitalOut}, "does not exist");
    check(weft::CmdSetPinMode{.pin = 23, .mode = weft::PinMode::DigitalOut}, "reserved");
    check(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::AnalogIn}, "can not be an analog input");
    check(weft::CmdSetPinMode{.pin = 12, .mode = static_cast<weft::PinMode>(42)}, "unknown pin mode");
    check(weft::CmdWriteDigital{.pin = 24}, "reserved");
    check(weft::CmdPulseDigital{.pin = 12, .durationUs = 0}, "needs a duration");
    check(weft::CmdReadAnalog{.channel = 5}, "ADC channel 5 does not exist");
    check(weft::CmdStartStreams{.streams = static_cast<weft::Streams>(0)}, "Invalid stream selection");
    check(weft::CmdSetAdc{.channelMask = 0, .periodNs = 1000000}, "No analog channels");
    check(weft::CmdSetAdc{.channelMask = 0x8, .periodNs = 1000000}, "can not be streamed");
    check(weft::CmdSetAdc{.channelMask = 0x3, .periodNs = 1000}, "too fast");

    // the ADC could do these, USB can not carry them
    check(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2500}, "at most 350000 Hz per channel");
    check(weft::CmdSetAdc{.channelMask = 0x7, .periodNs = 8000}, "at most 116667 Hz per channel");
    // periods of the highest rate, rounded down to whole nanoseconds
    CHECK(weft::validate(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2857}, info));
    CHECK(weft::validate(weft::CmdSetAdc{.channelMask = 0x7, .periodNs = 8571}, info));
}

TEST_CASE_METHOD(Fixture, "validate() catches configurations the board can not do")
{
    REQUIRE(board.connect());
    const auto &info = *board.session().boardInfo();
    CHECK(weft::validate(validConfig(), info).has_value());

    weft::BoardConfig badPin;
    badPin.pins = {weft::CmdSetPinMode{.pin = 30, .mode = weft::PinMode::DigitalOut}};
    checkInvalid(weft::validate(badPin, info), "does not exist");

    weft::BoardConfig badRate;
    badRate.adc = weft::CmdSetAdc{.channelMask = 0x3, .periodNs = 1000};
    checkInvalid(weft::validate(badRate, info), "too fast");

    weft::BoardConfig conflict = validConfig();
    conflict.pins.push_back(weft::CmdSetPinMode{.pin = 27, .mode = weft::PinMode::DigitalOut});
    checkInvalid(weft::validate(conflict, info), "GPIO 27 is streamed as analog input");
}

namespace
{

/// passes one frame per read, and holds back all board output for delayUs after ping latePing (counting from 0)
class LatePongTransport : public weft::Transport
{
public:
    static constexpr int64_t LATENCY_US = 400;

    LatePongTransport(FakeBoard &board, FakeClock &clock, size_t latePing, int64_t delayUs)
        : m_board(board),
          m_clock(clock),
          m_latePing(latePing),
          m_delayUs(delayUs)
    {
    }

    weft::Result<size_t> write(std::span<const std::byte> data, std::chrono::milliseconds) override
    {
        m_clock.advance(LATENCY_US / 2);
        m_board.receive(data);
        if (m_holdUntilUs == 0 && m_board.requestsOfType(WEFT_MSG_PING).size() == m_latePing + 1)
            m_holdUntilUs = m_clock.now + m_delayUs;
        return data.size();
    }

    weft::Result<size_t> read(std::span<std::byte> buffer, std::chrono::milliseconds timeout) override
    {
        const size_t frameSize = m_board.firstFrameSize();
        if (m_clock.now < m_holdUntilUs || frameSize == 0) {
            m_clock.advance(std::chrono::duration_cast<std::chrono::microseconds>(timeout).count());
            return 0;
        }
        m_clock.advance(LATENCY_US / 2);
        return m_board.readOutput(buffer.first(std::min(frameSize, buffer.size())));
    }

private:
    FakeBoard &m_board;
    FakeClock &m_clock;
    size_t m_latePing;
    int64_t m_delayUs;
    int64_t m_holdUntilUs{0};
};

} // namespace

TEST_CASE("calibrateClock() keeps pings and pongs paired after a late pong")
{
    constexpr unsigned PINGS = 24;
    FakeClock clock;
    FakeBoard fake{clock};
    // the pong of ping 8 (counting from 0) comes after the ping timeout, together with the pong of ping 9
    LatePongTransport transport{fake, clock, 8, 150'000};
    RecordingHandler handler;
    weft::Board board{transport, handler};
    REQUIRE(board.connect());

    const auto accepted = board.calibrateClock(PINGS);
    REQUIRE(accepted.has_value());
    // the late pongs of pings 8 and 9, and the pong read after them, are rejected as congested
    CHECK(*accepted >= PINGS - 3);
    CHECK(board.session().requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "calibrateClock() estimates the device clock offset")
{
    REQUIRE(board.connect());
    const auto accepted = board.calibrateClock(16);
    REQUIRE(accepted.has_value());
    CHECK(*accepted == 16); // constant latency, nothing is congested

    const auto status = board.session().clockStatus();
    REQUIRE(status.estimate);
    CHECK(status.estimate->offsetUs == FakeBoard::DEVICE_OFFSET_US);
    CHECK(status.rejected == 0);
    CHECK(handler.pingExchanges.size() == 16);
    CHECK(board.session().requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "calibrateClock() fails without a clock estimate")
{
    REQUIRE(board.connect());
    fake.silent = true;
    const auto r = board.calibrateClock(4);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Timeout);

    transport.disconnected = true;
    CHECK(board.calibrateClock(4).error().kind == weft::ErrorKind::Disconnected);
}

TEST_CASE_METHOD(Fixture, "calibrateClock() refuses to run while requests are in flight")
{
    REQUIRE(board.connect());
    REQUIRE(board.session().send(weft::CmdReadDigital{.pin = 8}));
    const auto r = board.calibrateClock(4);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
    CHECK(fake.requestsOfType(WEFT_MSG_PING).empty());
}

TEST_CASE_METHOD(Fixture, "Stream data that arrives during a blocking call is not lost")
{
    REQUIRE(board.connect());
    REQUIRE(board.configure(validConfig()));
    fake.emitDigitalEvent(4, true, 1000);
    fake.emitLog(WEFT_LOG_INFO, "hello");
    const auto r = board.request(weft::CmdWriteDigital{.pin = 12, .level = true});
    REQUIRE(r.has_value());
    CHECK(handler.events.size() == 1);
    CHECK(handler.logs.size() == 1);
    CHECK(handler.replies.empty()); // request() returns the awaited reply, the handler never sees it

    // replies to requests sent with session().send() go to the handler
    REQUIRE(board.session().send(weft::CmdReadDigital{.pin = 8}, 4));
    REQUIRE(board.processEvents(10ms));
    REQUIRE(handler.replies.size() == 1);
    CHECK(handler.replies[0].tag == 4);
}

TEST_CASE_METHOD(Fixture, "processEvents() reads input even without a timeout")
{
    REQUIRE(board.connect());
    fake.emitDigitalEvent(4, false, 2000);
    REQUIRE(board.processEvents(0ms));
    CHECK(handler.events.size() == 1);
}

TEST_CASE_METHOD(Fixture, "processEvents() sends pings and expires requests")
{
    weft::Board pinging(transport, handler, {.pingInterval = 100ms, .requestTimeout = 200ms});
    REQUIRE(pinging.connect());
    REQUIRE(pinging.processEvents(0ms));
    CHECK(fake.requestsOfType(WEFT_MSG_PING).size() == 1);
    CHECK(handler.pingExchanges.size() == 1);

    fake.silent = true;
    REQUIRE(pinging.session().send(weft::CmdIdentify{}, 7));
    for (int i = 0; i < 10; i++)
        REQUIRE(pinging.processEvents(100ms));
    REQUIRE(handler.replies.size() == 1);
    CHECK(handler.replies[0].result.error().kind == weft::ErrorKind::Timeout);
}

TEST_CASE_METHOD(Fixture, "Partly written output is not sent again")
{
    REQUIRE(board.connect());
    REQUIRE(board.configure(validConfig()));
    fake.requests.clear();

    // the port takes the first request and part of the second, then stalls
    REQUIRE(board.session().send(weft::CmdWriteDigital{.pin = 12, .level = true}));
    const size_t firstSize = board.session().pendingOutput().size();
    transport.maxWriteSize = 3;
    transport.writeBudget = firstSize + 5;
    const auto r = board.request(weft::CmdWriteDigital{.pin = 12, .level = false});
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Timeout);
    CHECK(fake.requestsOfType(WEFT_MSG_WRITE_DIGITAL).size() == 1);

    // the rest goes out once the port takes data again, and nothing is sent twice
    transport.writeBudget = std::numeric_limits<size_t>::max();
    REQUIRE(board.processEvents(10ms));
    CHECK(fake.requestsOfType(WEFT_MSG_WRITE_DIGITAL).size() == 2);
    CHECK_FALSE(board.session().hasPendingOutput());
}

TEST_CASE_METHOD(Fixture, "A timed out request is cancelled")
{
    REQUIRE(board.connect());
    REQUIRE(board.configure(validConfig()));
    fake.silent = true;
    const auto r = board.request(weft::CmdWriteDigital{.pin = 12}, 50ms);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::Timeout);
    CHECK_THAT(r.error().message, ContainsSubstring("WRITE_DIGITAL on GPIO 12"));
    CHECK(board.session().requestsInFlight() == 0);

    fake.silent = false;
    REQUIRE(board.request(weft::CmdWriteDigital{.pin = 12}));
}

TEST_CASE_METHOD(Fixture, "request() does not send what the board can not do")
{
    REQUIRE(board.connect());
    fake.requests.clear();
    const auto r = board.request(weft::CmdWriteDigital{.pin = 24, .level = true});
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
    CHECK_THAT(r.error().message, ContainsSubstring("GPIO 24 is reserved"));
    CHECK(fake.requests.empty());
    CHECK(board.session().requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "shutdown() resets the board")
{
    REQUIRE(board.connect());
    fake.requests.clear();
    board.shutdown();
    REQUIRE(fake.requests.size() == 1);
    CHECK(fake.requests[0].type == WEFT_MSG_RESET);
}

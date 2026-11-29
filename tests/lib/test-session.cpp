/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <cstring>

#include "fakeboard.h"
#include "weft-private.h"
#include "weft-adc.h"

using Catch::Matchers::ContainsSubstring;
using namespace std::chrono_literals;

namespace
{

struct Fixture {
    FakeClock clock;
    FakeBoard board{clock};
    weft::Session session;
    RecordingHandler handler;

    void roundTrip()
    {
        exchange(session, board, handler);
    }

    /// pass the board's output to the session, without sending anything to the board
    void deliver()
    {
        const auto data = board.takeOutput();
        session.receive(data, handler);
    }

    const weft::Reply &lastReply() const
    {
        REQUIRE_FALSE(handler.replies.empty());
        return handler.replies.back();
    }
};

} // namespace

TEST_CASE_METHOD(Fixture, "Requests are framed and their replies matched")
{
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::DigitalOut}));
    const auto id = session.send(weft::CmdWriteDigital{.pin = 12, .level = true, .execAtUs = 777}, 42);
    REQUIRE(id.has_value());
    CHECK(session.hasPendingOutput());
    CHECK(session.requestsInFlight() == 2);

    roundTrip();

    const auto reqs = board.requestsOfType(WEFT_MSG_WRITE_DIGITAL);
    REQUIRE(reqs.size() == 1);
    CHECK(reqs[0].seq == static_cast<uint8_t>(*id));
    WeftMsgWriteDigital m{};
    REQUIRE(reqs[0].payload.size() == sizeof(m));
    std::memcpy(&m, reqs[0].payload.data(), sizeof(m));
    CHECK(m.pin == 12);
    CHECK(m.level == 1);
    CHECK(m.exec_at_us == 777);

    REQUIRE(handler.replies.size() == 2);
    const auto &reply = handler.replies[1];
    CHECK(reply.id == *id);
    CHECK(reply.tag == 42);
    REQUIRE(std::holds_alternative<weft::CmdWriteDigital>(reply.command));
    CHECK(std::get<weft::CmdWriteDigital>(reply.command).pin == 12);
    REQUIRE(reply.result.has_value());
    CHECK(std::holds_alternative<weft::Ack>(*reply.result));
    CHECK(session.requestsInFlight() == 0);
    CHECK_FALSE(session.hasPendingOutput());
}

TEST_CASE_METHOD(Fixture, "Pin modes are encoded as the firmware expects")
{
    REQUIRE(session.send(
        weft::CmdSetPinMode{
            .pin = 8,
            .mode = weft::PinMode::DigitalInPullUp,
            .edges = weft::Edges::Rising,
            .reportInitial = true,
            .debounceUs = 2000,
            .pwmFreqHz = 99}));
    REQUIRE(
        session.send(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::Pwm, .debounceUs = 5, .pwmFreqHz = 20000}));
    roundTrip();

    const auto reqs = board.requestsOfType(WEFT_MSG_SET_PIN_MODE);
    REQUIRE(reqs.size() == 2);
    WeftMsgSetPinMode in{}, pwm{};
    std::memcpy(&in, reqs[0].payload.data(), sizeof(in));
    std::memcpy(&pwm, reqs[1].payload.data(), sizeof(pwm));
    CHECK(in.mode == WEFT_PIN_DIN_PULLUP);
    CHECK(in.flags == (WEFT_PINF_REPORT_RISING | WEFT_PINF_REPORT_INITIAL));
    CHECK(in.param == 2000);
    CHECK(pwm.mode == WEFT_PIN_PWM);
    CHECK(pwm.flags == 0);
    CHECK(pwm.param == 20000);
    CHECK(handler.replies.at(1).result.has_value());
}

TEST_CASE_METHOD(Fixture, "Rejected requests carry the device's reason and name the pin")
{
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 23, .mode = weft::PinMode::DigitalOut}, 23));
    roundTrip();

    const auto &reply = lastReply();
    CHECK(reply.tag == 23);
    REQUIRE_FALSE(reply.result.has_value());
    CHECK(reply.result.error().kind == weft::ErrorKind::Rejected);
    CHECK(reply.result.error().deviceError == weft::DeviceError::BadPin);
    CHECK_THAT(reply.result.error().message, ContainsSubstring("SET_PIN_MODE on GPIO 23 rejected"));
}

TEST_CASE_METHOD(Fixture, "Rejections with an unknown reason have no device error")
{
    board.silent = true;
    const auto id = session.send(weft::CmdWriteDigital{.pin = 12});
    REQUIRE(id.has_value());
    transmit(session, board);
    const WeftMsgNack nack{WEFT_MSG_WRITE_DIGITAL, 42};
    board.emit(WEFT_MSG_NACK, static_cast<uint8_t>(*id), &nack, sizeof(nack));
    deliver();

    REQUIRE_FALSE(lastReply().result.has_value());
    CHECK(lastReply().result.error().kind == weft::ErrorKind::Rejected);
    CHECK_FALSE(lastReply().result.error().deviceError);
    CHECK_THAT(lastReply().result.error().message, ContainsSubstring("error 42"));
}

TEST_CASE_METHOD(Fixture, "Read requests return values")
{
    board.levels[8] = true;
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 8, .mode = weft::PinMode::DigitalIn}));
    REQUIRE(session.send(weft::CmdReadDigital{.pin = 8}, 1));
    REQUIRE(session.send(weft::CmdReadAnalog{.channel = 4}, 2));
    roundTrip();

    REQUIRE(handler.replies.size() == 3);
    const auto *digital = std::get_if<weft::DigitalValue>(&*handler.replies[1].result);
    REQUIRE(digital != nullptr);
    CHECK(digital->pin == 8);
    CHECK(digital->level);
    CHECK(digital->tDevUs == board.deviceNowUs());

    const auto *analog = std::get_if<weft::AnalogValue>(&*handler.replies[2].result);
    REQUIRE(analog != nullptr);
    CHECK(analog->channel == 4);
    CHECK(analog->value == 1234);
}

TEST_CASE_METHOD(Fixture, "A plain ACK for a request that needs data is a bad reply")
{
    board.silent = true;
    const auto id = session.send(weft::CmdReadDigital{.pin = 8});
    REQUIRE(id.has_value());
    transmit(session, board);
    const WeftMsgAck ack{WEFT_MSG_READ_DIGITAL_ONCE};
    board.emit(WEFT_MSG_ACK, static_cast<uint8_t>(*id), &ack, sizeof(ack));
    deliver();

    REQUIRE_FALSE(lastReply().result.has_value());
    CHECK(lastReply().result.error().kind == weft::ErrorKind::BadReply);
}

TEST_CASE_METHOD(Fixture, "Digital pulses restore the previous level")
{
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::DigitalOut}));
    REQUIRE(session.send(weft::CmdWriteDigital{.pin = 12, .level = true}));
    REQUIRE(session.send(weft::CmdPulseDigital{.pin = 12, .level = false, .durationUs = 1000}));
    roundTrip();
    CHECK_FALSE(board.level(12));

    // a second pulse restarts the first one and keeps the level from before it
    clock.advance(600);
    REQUIRE(session.send(weft::CmdPulseDigital{.pin = 12, .level = false, .durationUs = 1000}));
    roundTrip();
    clock.advance(600);
    CHECK_FALSE(board.level(12));
    clock.advance(400);
    CHECK(board.level(12));
    for (const auto &r : handler.replies)
        CHECK(r.result.has_value());
}

TEST_CASE_METHOD(Fixture, "Streaming the ADC needs its pins to stay analog inputs")
{
    REQUIRE(session.send(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 1000000}));
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 26, .mode = weft::PinMode::DigitalOut}));
    REQUIRE(session.send(weft::CmdStartStreams{.streams = weft::Streams::Adc}));
    roundTrip();
    REQUIRE_FALSE(lastReply().result.has_value());
    CHECK(lastReply().result.error().deviceError == weft::DeviceError::PinNotAdc);

    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 26, .mode = weft::PinMode::AnalogIn}));
    REQUIRE(session.send(weft::CmdStartStreams{.streams = weft::Streams::Adc}));
    roundTrip();
    CHECK(lastReply().result.has_value());
}

TEST_CASE_METHOD(Fixture, "IDENT replies are parsed and kept")
{
    CHECK_FALSE(session.boardInfo().has_value());
    REQUIRE(session.send(weft::CmdIdentify{}));
    roundTrip();

    REQUIRE(session.boardInfo().has_value());
    const auto &info = *session.boardInfo();
    CHECK(info.chip == weft::Chip::RP2350A);
    CHECK(info.boardName == "pico2");
    CHECK(info.serialNumber() == "E6613852832A9C2B");
    CHECK(info.gpioCount == 30);
    CHECK(info.adcExtChannelMask == 0x7);
    CHECK(info.adcMaxRate == 350000);
    CHECK(info.isReserved(29));
    CHECK(std::holds_alternative<weft::BoardInfo>(*lastReply().result));
}

TEST_CASE_METHOD(Fixture, "Requests are validated once the board has identified itself")
{
    // the session has no BoardInfo yet, so the board rejects GPIO 30
    const weft::CmdSetPinMode noSuchPin{.pin = 30, .mode = weft::PinMode::DigitalOut};
    REQUIRE(session.send(noSuchPin));
    REQUIRE(session.send(weft::CmdIdentify{}));
    roundTrip();
    REQUIRE(handler.replies.size() == 2);
    CHECK(handler.replies[0].result.error().kind == weft::ErrorKind::Rejected);

    const auto r = session.send(noSuchPin);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().kind == weft::ErrorKind::InvalidArgument);
    CHECK_THAT(r.error().message, ContainsSubstring("GPIO 30 does not exist"));
    CHECK_FALSE(session.send(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2000}).has_value());
    CHECK_FALSE(session.hasPendingOutput());
    CHECK(session.requestsInFlight() == 0);

    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::DigitalOut}));
    roundTrip();
    CHECK(lastReply().result.has_value());
}

TEST_CASE_METHOD(Fixture, "The protocol version is read from IDENT replies of other major versions")
{
    board.silent = true;
    const auto id = session.send(weft::CmdIdentify{});
    REQUIRE(id.has_value());
    transmit(session, board);
    const uint8_t future[3] = {WEFT_PROTO_VERSION_MAJOR + 1, 4, 0xff};
    board.emit(WEFT_MSG_IDENT_REPLY, static_cast<uint8_t>(*id), future, sizeof(future));
    deliver();

    REQUIRE(session.boardInfo().has_value());
    CHECK(session.boardInfo()->protoMajor == WEFT_PROTO_VERSION_MAJOR + 1);
    CHECK(session.boardInfo()->protoMinor == 4);
    CHECK_FALSE(session.boardInfo()->isCompatible());
}

TEST_CASE_METHOD(Fixture, "Stream data reaches the handler")
{
    board.emitDigitalEvent(3, true, 1000, WEFT_EVF_SNAPSHOT);
    board.emitDigitalEvent(3, false, 2000, WEFT_EVF_OVERFLOW_BEFORE);
    board.emitOverflow(5);
    board.emitLog(WEFT_LOG_WARNING, "watch out");
    board.emitLog(42, "from the future");
    deliver();

    REQUIRE(handler.events.size() == 2);
    CHECK(handler.events[0].pin == 3);
    CHECK(handler.events[0].level);
    CHECK(handler.events[0].kind == weft::DigitalEventKind::Snapshot);
    CHECK_FALSE(handler.events[0].lostBefore);
    CHECK(handler.events[1].tDevUs == 2000);
    CHECK(handler.events[1].kind == weft::DigitalEventKind::Edge);
    CHECK(handler.events[1].lostBefore);

    CHECK(handler.overflows == std::vector<uint32_t>{5});
    REQUIRE(handler.logs.size() == 2);
    CHECK(handler.logs[0] == std::pair{weft::LogLevel::Warning, std::string("watch out")});
    CHECK(handler.logs[1].first == weft::LogLevel::Error);

    const auto &stats = session.stats();
    CHECK(stats.framesReceived == 5);
    CHECK(stats.digitalEvents == 2);
    CHECK(stats.lostDigitalEvents == 5);
    CHECK(stats.malformedMessages == 0);
}

TEST_CASE_METHOD(Fixture, "Paused and resumed inputs are marked")
{
    // lost events can come before any kind of event
    board.emitDigitalEvent(21, true, 1000, WEFT_EVF_PAUSED | WEFT_EVF_OVERFLOW_BEFORE);
    board.emitDigitalEvent(21, false, 101000, WEFT_EVF_SNAPSHOT | WEFT_EVF_RESUMED);
    deliver();

    REQUIRE(handler.events.size() == 2);
    CHECK(handler.events[0].kind == weft::DigitalEventKind::Paused);
    CHECK(handler.events[0].lostBefore);
    CHECK(handler.events[0].level);
    CHECK(handler.events[1].kind == weft::DigitalEventKind::Resumed);
    CHECK(handler.events[1].tDevUs == 101000);
}

TEST_CASE_METHOD(Fixture, "ADC blocks are unpacked with exact row times")
{
    // 3 channels at 3 kHz, the per-channel period is not a whole number of nanoseconds
    const uint32_t requestedNs = 333333;
    WeftAdcTiming expected;
    REQUIRE(weft_adc_timing_for(requestedNs, 3, &expected));

    const std::vector<uint16_t> samples = {1, 2, 3, 4, 5, 6};

    SECTION("before SET_ADC, the reported period is used")
    {
        board.emitAdcBlock(0x7, expected.period_ns, 1000, samples, 2);
        deliver();
        REQUIRE(handler.blocks.size() == 1);
        CHECK_FALSE(handler.blocks[0].info.timing.has_value());
        CHECK(handler.blocks[0].rowTimes[1] == 1000 + (expected.period_ns + 500) / 1000);
    }

    SECTION("after SET_ADC, the period from the board's answer is used")
    {
        REQUIRE(session.send(weft::CmdSetAdc{.channelMask = 0x7, .periodNs = requestedNs}));
        roundTrip();
        REQUIRE(lastReply().result.has_value());
        const auto &timing = std::get<weft::AdcTiming>(*lastReply().result);
        CHECK(timing.periodTicks == expected.period_ticks);
        CHECK(timing.ticksPerUs == WEFT_ADC_TICKS_PER_US);
        CHECK(timing.columnTicks == expected.column_ticks);
        CHECK(timing.periodNs == expected.period_ns);

        const uint64_t tFirst = 123456789;
        board.emitAdcBlock(0x7, expected.period_ns, tFirst, samples, 2);
        deliver();
        REQUIRE(handler.blocks.size() == 1);
        const auto &b = handler.blocks[0];
        REQUIRE(b.info.timing.has_value());
        CHECK(b.info.timing->periodTicks == expected.period_ticks);
        for (size_t r = 0; r < b.rows.size(); r++)
            CHECK(b.rowTimes[r] == tFirst + timing.rowOffsetUs(r));

        // blocks with another channel mask get no timing
        board.emitAdcBlock(0x3, expected.period_ns, tFirst, {1, 2});
        deliver();
        CHECK_FALSE(handler.blocks.at(1).info.timing.has_value());

        // a RESET clears the ADC configuration
        REQUIRE(session.send(weft::CmdReset{}));
        roundTrip();
        board.emitAdcBlock(0x7, expected.period_ns, tFirst, samples);
        deliver();
        CHECK_FALSE(handler.blocks.at(2).info.timing.has_value());
    }

    const auto &b = handler.blocks.at(0);
    CHECK(b.info.channelCount() == 3);
    CHECK(b.rows.size() == 2);
    CHECK(b.info.droppedBefore == 2);
    CHECK(b.rows[0] == std::vector<uint16_t>{1, 2, 3});
    CHECK(b.rows[1] == std::vector<uint16_t>{4, 5, 6});
    CHECK(b.info.columnChannel(0) == 0);
    CHECK(b.info.columnChannel(2) == 2);
    CHECK(session.stats().droppedAdcBlocks == 2);
}

TEST_CASE("Columns map to channels for sparse channel masks")
{
    weft::AdcBlock block;
    block.channelMask = 0x5;
    CHECK(block.columnChannel(0) == 0);
    CHECK(block.columnChannel(1) == 2);
}

TEST_CASE_METHOD(Fixture, "Odd ADC block layouts are rejected")
{
    board.emitAdcBlock(0x3, 1000000, 0, {1, 2, 3}); // not a whole number of rows
    board.emitAdcBlock(0x0, 1000000, 0, {1, 2});    // no channels
    deliver();
    CHECK(handler.blocks.empty());
    CHECK(session.stats().malformedMessages == 2);
}

TEST_CASE_METHOD(Fixture, "Broken and unknown frames are counted, not delivered")
{
    const uint8_t shortEvent[3] = {1, 1, 0};
    board.emit(WEFT_MSG_DIGITAL_EVENT, 0, shortEvent, sizeof(shortEvent));
    board.emit(0x7e, 0, nullptr, 0);
    auto data = board.takeOutput();

    // line noise, then the short event and the unknown type, then a frame with one flipped bit
    const std::vector<std::byte> junk = {std::byte{'A'}, std::byte{'T'}, std::byte{'\r'}, std::byte{'\n'}};
    session.receive(junk, handler);
    session.receive(data, handler);
    board.emitDigitalEvent(1, true, 10);
    auto corrupt = board.takeOutput();
    corrupt[corrupt.size() - 3] ^= std::byte{0x10};
    session.receive(corrupt, handler);

    CHECK(handler.events.empty());
    CHECK(session.stats().malformedMessages == 2);
    // the flipped bit may break the COBS framing instead of the CRC
    CHECK(session.stats().crcErrors + session.stats().framingErrors >= 1);

    // the link recovers right away
    board.emitDigitalEvent(1, true, 10);
    deliver();
    CHECK(handler.events.size() == 1);
}

TEST_CASE_METHOD(Fixture, "Frames split at any byte decode the same")
{
    board.emitDigitalEvent(7, true, 99);
    board.emitAdcBlock(0x1, 1000000, 0, {10, 20, 30});
    for (const auto b : board.takeOutput())
        session.receive(std::span(&b, 1), handler);
    CHECK(handler.events.size() == 1);
    CHECK(handler.blocks.size() == 1);
}

TEST_CASE_METHOD(Fixture, "Replies nobody waits for are counted")
{
    const WeftMsgAck ack{WEFT_MSG_WRITE_DIGITAL};
    board.emit(WEFT_MSG_ACK, 200, &ack, sizeof(ack));
    deliver();
    CHECK(session.stats().unmatchedReplies == 1);

    // a cancelled request's reply is not delivered
    const auto id = session.send(weft::CmdWriteDigital{.pin = 1});
    REQUIRE(id.has_value());
    session.cancel(*id);
    CHECK(session.requestsInFlight() == 0);
    roundTrip();
    CHECK(handler.replies.empty());
    CHECK(session.stats().unmatchedReplies == 2);

    // an ACK for a different request type does not complete the request
    const auto id2 = session.send(weft::CmdWriteDigital{.pin = 1});
    REQUIRE(id2.has_value());
    session.consumeOutput(session.pendingOutput().size());
    const WeftMsgAck wrong{WEFT_MSG_WRITE_PWM};
    board.emit(WEFT_MSG_ACK, static_cast<uint8_t>(*id2), &wrong, sizeof(wrong));
    deliver();
    CHECK(handler.replies.empty());
    CHECK(session.requestsInFlight() == 1);
}

TEST_CASE_METHOD(Fixture, "Ping exchanges estimate the clock offset")
{
    CHECK_FALSE(session.deviceToHostUs(0).has_value());
    CHECK_FALSE(session.clockStatus().estimate);
    for (int i = 0; i < 10; i++) {
        // 75 µs on the way to the board, 75 µs back
        REQUIRE(session.sendPing());
        clock.advance(75);
        transmit(session, board);
        clock.advance(75);
        deliver();
        clock.advance(10000);
    }
    REQUIRE(handler.pingExchanges.size() == 10);
    const auto &first = handler.pingExchanges[0];
    CHECK(first.accepted);
    CHECK(first.sample.rttUs == 150);
    CHECK(first.sample.offsetUs == FakeBoard::DEVICE_OFFSET_US);
    // PONGs are only reported via onPingExchange()
    CHECK(handler.replies.empty());
    CHECK(session.requestsInFlight() == 0);

    const auto status = session.clockStatus();
    REQUIRE(status.estimate);
    CHECK(status.estimate->offsetUs == FakeBoard::DEVICE_OFFSET_US);
    CHECK_FALSE(status.estimate->driftPpm); // span too short to fit a drift
    CHECK(status.bestRttUs == 150);
    CHECK(status.accepted == 10);
    CHECK(status.rejected == 0);
    CHECK(session.deviceToHostUs(board.deviceNowUs()) == clock.now);
    CHECK(session.hostToDeviceUs(clock.now) == board.deviceNowUs());
}

TEST_CASE("service() sends pings spread over the USB frame")
{
    FakeClock clock;
    weft::Session session({.pingInterval = 100ms});
    RecordingHandler handler;

    std::vector<int64_t> sent;
    for (int i = 0; i < 100 && sent.size() < 20; i++) {
        const auto wait = session.service(handler);
        if (session.hasPendingOutput()) {
            sent.push_back(clock.now);
            session.consumeOutput(session.pendingOutput().size());
        }
        clock.advance(wait.count());
    }
    REQUIRE(sent.size() == 20);
    CHECK(sent[0] == 1'000'000); // the first one right away

    std::vector<int64_t> phases;
    for (size_t i = 0; i < sent.size(); i++) {
        if (i > 0) {
            CHECK(sent[i] - sent[i - 1] > 99'000);
            CHECK(sent[i] - sent[i - 1] < 101'000);
        }
        phases.push_back((sent[i] - sent[0]) % 1000);
        CHECK(phases.back() == weft::detail::pingPhase(i).count());
    }
    std::ranges::sort(phases);
    for (size_t i = 1; i < phases.size(); i++)
        CHECK(phases[i] - phases[i - 1] < 100);

    // unanswered pings expire silently, the ones of the last second still wait
    CHECK(handler.replies.empty());
    CHECK(session.requestsInFlight() == 10);
}

TEST_CASE("service() waits for the request timeout without pings, and pings after setPingInterval()")
{
    FakeClock clock;
    weft::Session session;
    RecordingHandler handler;
    CHECK(session.service(handler) == 1s);
    CHECK_FALSE(session.hasPendingOutput());

    // one ping goes out right away, the next one after the interval plus its phase in the USB frame
    session.setPingInterval(2ms);
    CHECK(session.service(handler) == 2ms + weft::detail::pingPhase(1));
    CHECK(session.hasPendingOutput());
}

TEST_CASE_METHOD(Fixture, "Unanswered requests time out")
{
    board.silent = true;
    REQUIRE(session.send(weft::CmdIdentify{}, 9));
    REQUIRE(session.sendPing());
    roundTrip();
    CHECK(session.requestsInFlight() == 2);
    CHECK(session.service(handler) == 1s);

    clock.advance(500'000);
    CHECK(session.service(handler) == 500ms);
    CHECK(handler.replies.empty());

    clock.advance(500'000);
    session.service(handler);
    REQUIRE(handler.replies.size() == 1); // the ping expires silently
    CHECK(handler.replies[0].tag == 9);
    CHECK(handler.replies[0].result.error().kind == weft::ErrorKind::Timeout);
    CHECK_THAT(handler.replies[0].result.error().message, ContainsSubstring("No reply to IDENT_REQ after 1000 ms"));
    CHECK(session.requestsInFlight() == 0);
}

TEST_CASE_METHOD(Fixture, "A late reply is not taken for the reply to a newer request")
{
    board.silent = true;
    const auto old = session.send(weft::CmdWriteDigital{.pin = 1}, 1);
    REQUIRE(old.has_value());
    roundTrip();
    clock.advance(1'000'000);
    session.service(handler);
    REQUIRE(handler.replies.size() == 1);

    // once around all sequence numbers
    board.silent = false;
    for (int i = 0; i < 255; i++)
        REQUIRE(session.send(weft::CmdIdentify{}));
    roundTrip();
    REQUIRE(handler.replies.size() == 256);

    const auto fresh = session.send(weft::CmdWriteDigital{.pin = 1}, 2);
    REQUIRE(fresh.has_value());
    CHECK(*fresh != *old);
    const WeftMsgAck ack{WEFT_MSG_WRITE_DIGITAL};
    board.emit(WEFT_MSG_ACK, static_cast<uint8_t>(*old), &ack, sizeof(ack));
    deliver();
    CHECK(session.stats().unmatchedReplies == 1);
    CHECK(handler.replies.size() == 256);
    CHECK(session.requestsInFlight() == 1);
}

TEST_CASE_METHOD(Fixture, "Output never ends on a full USB packet")
{
    // 14 + 2 * 22 + 6 = 64 bytes would wait on the board until the next write, so the session appends a flush byte
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 1, .mode = weft::PinMode::DigitalOut}));
    REQUIRE(session.send(weft::CmdPulseDigital{.pin = 1, .durationUs = 10}));
    REQUIRE(session.send(weft::CmdPulseDigital{.pin = 1, .durationUs = 10}));
    REQUIRE(session.send(weft::CmdIdentify{}));
    CHECK(session.pendingOutput().size() == 65);
    CHECK(session.pendingOutput().back() == std::byte{0});

    roundTrip();
    REQUIRE(handler.replies.size() == 4);

    // also when the port takes only part of it
    for (int i = 0; i < 200; i++) {
        REQUIRE(session.send(weft::CmdWriteDigital{.pin = 1, .level = i % 2 == 0}));
        CHECK(session.pendingOutput().size() % 64 != 0);
        const auto taken = session.pendingOutput().first(session.pendingOutput().size() / 2);
        board.receive(taken);
        session.consumeOutput(taken.size());
    }
    roundTrip();
    CHECK(handler.replies.size() == 204);
    CHECK(board.requestsOfType(WEFT_MSG_WRITE_DIGITAL).size() == 200);
}

TEST_CASE("The output queue and requests in flight are limited")
{
    FakeClock clock;
    weft::Session small(weft::SessionOptions{.maxPendingOutput = 64});
    int sent = 0;
    while (small.send(weft::CmdWriteDigital{.pin = 1}))
        sent++;
    CHECK(sent > 0);
    CHECK(sent < 10);
    const auto full = small.send(weft::CmdWriteDigital{.pin = 1});
    CHECK(full.error().kind == weft::ErrorKind::QueueFull);

    weft::Session session;
    for (int i = 0; i < 256; i++)
        REQUIRE(session.send(weft::CmdWriteDigital{.pin = 1}));
    const auto tooMany = session.send(weft::CmdWriteDigital{.pin = 1});
    CHECK(tooMany.error().kind == weft::ErrorKind::QueueFull);
    CHECK(session.requestsInFlight() == 256);

    // answering frees the slots
    FakeBoard board(clock);
    RecordingHandler handler;
    exchange(session, board, handler);
    CHECK(handler.replies.size() == 256);
    CHECK(session.send(weft::CmdWriteDigital{.pin = 1}).has_value());
}

TEST_CASE_METHOD(Fixture, "Handlers may send requests from their callbacks")
{
    struct ChainHandler : RecordingHandler {
        weft::Session *session{nullptr};

        void onReply(const weft::Reply &reply) override
        {
            RecordingHandler::onReply(reply);
            if (reply.tag == 1)
                CHECK(session->send(weft::CmdIdentify{}, 2).has_value());
        }
    } chain;
    chain.session = &session;

    REQUIRE(session.send(weft::CmdIdentify{}, 1));
    exchange(session, board, chain);
    CHECK(session.hasPendingOutput());
    exchange(session, board, chain);
    REQUIRE(chain.replies.size() == 2);
    CHECK(chain.replies[1].tag == 2);
}

TEST_CASE_METHOD(Fixture, "reset() forgets everything")
{
    REQUIRE(session.send(weft::CmdIdentify{}));
    roundTrip();
    REQUIRE(session.send(weft::CmdWriteDigital{.pin = 1}));
    session.reset();
    CHECK_FALSE(session.hasPendingOutput());
    CHECK(session.requestsInFlight() == 0);
    CHECK_FALSE(session.boardInfo().has_value());
    CHECK(session.stats().framesReceived == 0);
}

TEST_CASE("The host clock can be replaced per session")
{
    FakeClock clock;
    FakeBoard board{clock};
    RecordingHandler handler;
    // e.g. a program clock that started 7 s after FakeClock
    constexpr int64_t SHIFT_US = -7'000'000;
    weft::Session session({.hostClock = [&] {
        return clock.now + SHIFT_US;
    }});
    CHECK(session.hostNowUs() == clock.now + SHIFT_US);

    for (int i = 0; i < 10; i++) {
        REQUIRE(session.sendPing());
        clock.advance(75);
        transmit(session, board);
        clock.advance(75);
        session.receive(board.takeOutput(), handler);
        clock.advance(10000);
    }

    // pings carry the time of SessionOptions::hostClock, and the conversions use it as host time
    const auto pings = board.requestsOfType(WEFT_MSG_PING);
    REQUIRE(pings.size() == 10);
    WeftMsgPing first;
    std::memcpy(&first, pings[0].payload.data(), sizeof(first));
    CHECK(static_cast<int64_t>(first.t1_host_us) == 1'000'000 + SHIFT_US);
    REQUIRE(handler.pingExchanges.size() == 10);
    CHECK(handler.pingExchanges[0].sample.offsetUs == FakeBoard::DEVICE_OFFSET_US - SHIFT_US);
    CHECK(session.deviceToHostUs(board.deviceNowUs()) == clock.now + SHIFT_US);
}

TEST_CASE_METHOD(Fixture, "Lost unsolicited messages are counted from gaps in their sequence")
{
    SECTION("no gaps, no losses")
    {
        for (int i = 0; i < 300; i++)
            board.emitDigitalEvent(3, i % 2 == 0, 1000 + i);
        deliver();
        CHECK(session.stats().lostFrames == 0);
    }

    SECTION("gaps in all kinds of unsolicited messages, across the wraparound")
    {
        board.skipStreamSeq(250);
        board.emitDigitalEvent(3, true, 1000); // seq 250, the first one only sets the start
        board.skipStreamSeq(2);
        board.emitOverflow(1);              // 253
        board.emitLog(WEFT_LOG_INFO, "hi"); // 254
        board.skipStreamSeq(3);
        board.emitAdcBlock(0x1, 1000000, 2000, {1, 2}); // 2, after 255, 0 and 1 got lost
        deliver();
        CHECK(session.stats().lostFrames == 5);

        // after a reset, the next message only sets the start again
        session.reset();
        board.skipStreamSeq(10);
        board.emitDigitalEvent(3, false, 3000);
        deliver();
        CHECK(session.stats().lostFrames == 0);
    }
}

TEST_CASE_METHOD(Fixture, "The LED pin is read from IDENT replies")
{
    SECTION("a board with an LED")
    {
        REQUIRE(session.send(weft::CmdIdentify{}));
        roundTrip();
        REQUIRE(session.boardInfo().has_value());
        CHECK(session.boardInfo()->ledPin == 25u);
    }

    SECTION("a board without an LED")
    {
        board.ident.led_pin = WEFT_PIN_NONE;
        REQUIRE(session.send(weft::CmdIdentify{}));
        roundTrip();
        REQUIRE(session.boardInfo().has_value());
        CHECK_FALSE(session.boardInfo()->ledPin.has_value());
        CHECK(session.send(weft::CmdSetPinMode{.pin = 25, .mode = weft::PinMode::DigitalIn}).has_value());
    }
}

TEST_CASE_METHOD(Fixture, "SET_ADC is answered with the board's timing")
{
    SECTION("the board rejects streams faster than it can carry")
    {
        // not validated by the session, which has not seen the IDENT reply
        REQUIRE(session.send(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 2000}));
        roundTrip();
        REQUIRE_FALSE(lastReply().result.has_value());
        CHECK(lastReply().result.error().deviceError == weft::DeviceError::BadRate);
    }

    SECTION("an ACK without the timing is a bad reply")
    {
        board.silent = true;
        const auto id = session.send(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 1000000});
        REQUIRE(id.has_value());
        transmit(session, board);
        const WeftMsgAck ack{WEFT_MSG_SET_ADC};
        board.emit(WEFT_MSG_ACK, static_cast<uint8_t>(*id), &ack, sizeof(ack));
        deliver();
        REQUIRE_FALSE(lastReply().result.has_value());
        CHECK(lastReply().result.error().kind == weft::ErrorKind::BadReply);
    }

    SECTION("a timing without a tick unit is malformed")
    {
        board.silent = true;
        const auto id = session.send(weft::CmdSetAdc{.channelMask = 0x1, .periodNs = 1000000});
        REQUIRE(id.has_value());
        transmit(session, board);
        WeftMsgAdcConfig config{};
        config.period_ticks = 12288000;
        config.period_ns = 1000000;
        board.emit(WEFT_MSG_ADC_CONFIG, static_cast<uint8_t>(*id), &config, sizeof(config));
        deliver();
        CHECK(handler.replies.empty());
        CHECK(session.stats().malformedMessages == 1);
        CHECK(session.requestsInFlight() == 1);
    }
}

TEST_CASE_METHOD(Fixture, "PWM frequency changes are answered with the board's timing")
{
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 12, .mode = weft::PinMode::Pwm}));
    REQUIRE(session.send(weft::CmdWritePwm{.pin = 12, .duty = 100, .freqHz = 100'000}));
    REQUIRE(session.send(weft::CmdWritePwm{.pin = 12, .duty = 200}));
    REQUIRE(session.send(weft::CmdSetPinMode{.pin = 13, .mode = weft::PinMode::DigitalOut, .pwmFreqHz = 5000}));
    roundTrip();
    REQUIRE(handler.replies.size() == 4);

    // the default 1 kHz: divider 37/16 and 64865 counts at 150 MHz
    const auto *initial = std::get_if<weft::PwmTiming>(&*handler.replies[0].result);
    REQUIRE(initial != nullptr);
    CHECK(initial->ticksPerS == 2'400'000'000);
    CHECK(initial->periodTicks == 37u * 64865u);
    CHECK(initial->dutySteps == 64865);

    const auto *changed = std::get_if<weft::PwmTiming>(&*handler.replies[1].result);
    REQUIRE(changed != nullptr);
    CHECK(changed->frequencyHz() == 100'000.0);
    CHECK(changed->dutySteps == 1500);

    // no new frequency, and no PWM output
    CHECK(std::holds_alternative<weft::Ack>(*handler.replies[2].result));
    CHECK(std::holds_alternative<weft::Ack>(*handler.replies[3].result));

    SECTION("the board rejects frequencies it can not generate")
    {
        // not validated by the session, which has not seen the IDENT reply
        REQUIRE(session.send(weft::CmdWritePwm{.pin = 12, .duty = 1, .freqHz = 75'000'001}));
        roundTrip();
        REQUIRE_FALSE(lastReply().result.has_value());
        CHECK(lastReply().result.error().deviceError == weft::DeviceError::BadValue);
    }

    SECTION("an ACK without the timing is a bad reply")
    {
        board.silent = true;
        const auto id = session.send(weft::CmdWritePwm{.pin = 12, .duty = 1, .freqHz = 2000});
        REQUIRE(id.has_value());
        transmit(session, board);
        const WeftMsgAck ack{WEFT_MSG_WRITE_PWM};
        board.emit(WEFT_MSG_ACK, static_cast<uint8_t>(*id), &ack, sizeof(ack));
        deliver();
        REQUIRE_FALSE(lastReply().result.has_value());
        CHECK(lastReply().result.error().kind == weft::ErrorKind::BadReply);
    }

    SECTION("a frequency of 0 keeps the frequency, as on the wire")
    {
        // not validated by the session, which has not seen the IDENT reply
        REQUIRE(session.send(weft::CmdWritePwm{.pin = 12, .duty = 1, .freqHz = 0}));
        roundTrip();
        REQUIRE(lastReply().result.has_value());
        CHECK(std::holds_alternative<weft::Ack>(*lastReply().result));
    }

    SECTION("a timing for a request that changes no frequency is not taken")
    {
        board.silent = true;
        const auto id = session.send(weft::CmdWritePwm{.pin = 12, .duty = 1});
        REQUIRE(id.has_value());
        transmit(session, board);
        const WeftMsgPwmConfig config{.ticks_per_s = 2'400'000'000, .period_ticks = 24000, .duty_steps = 1500};
        board.emit(WEFT_MSG_PWM_CONFIG, static_cast<uint8_t>(*id), &config, sizeof(config));
        deliver();
        CHECK(handler.replies.size() == 4);
        CHECK(session.stats().unmatchedReplies == 1);
        CHECK(session.requestsInFlight() == 1);
    }
}

TEST_CASE_METHOD(Fixture, "Starting the ADC stream without CmdSetAdc names the reason")
{
    REQUIRE(session.send(weft::CmdStartStreams{.streams = weft::Streams::All}));
    roundTrip();
    const auto &r = lastReply();
    REQUIRE_FALSE(r.result.has_value());
    CHECK(r.result.error().kind == weft::ErrorKind::Rejected);
    CHECK(r.result.error().deviceError == weft::DeviceError::NotSupported);
    CHECK_THAT(r.result.error().message, ContainsSubstring("CmdSetAdc"));

    // the digital stream alone works
    REQUIRE(session.send(weft::CmdStartStreams{.streams = weft::Streams::Digital}));
    roundTrip();
    CHECK(lastReply().result.has_value());
}

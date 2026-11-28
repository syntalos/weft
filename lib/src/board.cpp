/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/board.h"

#include <algorithm>
#include <array>
#include <bit>
#include <format>
#include <thread>

#include "weft-private.h"

namespace weft
{

using namespace std::chrono_literals;
using detail::makeError;

namespace
{

// a board that is still streaming, or stale bytes in the link, can swallow the first IDENT request
constexpr int IDENT_ATTEMPTS = 4;
constexpr auto IDENT_TIMEOUT = 300ms;
constexpr auto RESET_TIMEOUT = 500ms;
constexpr auto WRITE_TIMEOUT = 1000ms;
constexpr auto PING_TIMEOUT = 100ms;
constexpr auto PING_SPACING_MIN = 1000us;
constexpr auto SHUTDOWN_TIMEOUT = 200ms;

/// passes everything on, except the reply to the one request a blocking call waits for
class ReplyWaiter : public SessionHandler
{
public:
    ReplyWaiter(SessionHandler &next, RequestId awaited)
        : m_next(next),
          m_awaited(awaited)
    {
    }

    std::optional<Reply> reply;

    void onDigitalEvent(const DigitalEvent &event) override
    {
        m_next.onDigitalEvent(event);
    }

    void onAdcBlock(const AdcBlock &block) override
    {
        m_next.onAdcBlock(block);
    }

    void onEventOverflow(uint32_t lostCount) override
    {
        m_next.onEventOverflow(lostCount);
    }

    void onReply(const Reply &r) override
    {
        if (r.id == m_awaited && !reply.has_value())
            reply = r;
        else
            m_next.onReply(r);
    }

    void onClockSample(const ClockSample &sample) override
    {
        m_next.onClockSample(sample);
    }

    void onPingExchange(int64_t rttUs, bool accepted) override
    {
        m_next.onPingExchange(rttUs, accepted);
    }

    void onDeviceLog(LogLevel level, std::string_view text) override
    {
        m_next.onDeviceLog(level, text);
    }

private:
    SessionHandler &m_next;
    RequestId m_awaited;
};

Error withContext(Error error, std::string_view context)
{
    error.message = std::format("{}: {}", context, error.message);
    return error;
}

bool isAnalogOrUnused(PinMode mode)
{
    return mode == PinMode::Unused || mode == PinMode::AnalogIn;
}

} // namespace

Result<void> validate(const BoardConfig &config, const BoardInfo &board)
{
    const auto invalid = [](std::string message) -> Result<void> {
        return std::unexpected(makeError(ErrorKind::InvalidArgument, std::move(message)));
    };

    for (const auto &p : config.pins) {
        if (p.pin >= board.gpioCount)
            return invalid(std::format("GPIO {} does not exist on this board", p.pin));
        if (board.isReserved(p.pin))
            return invalid(std::format("GPIO {} is reserved by the board", p.pin));
        if (p.mode > PinMode::Pwm)
            return invalid(std::format("GPIO {}: unknown pin mode {}", p.pin, static_cast<unsigned>(p.mode)));
        if (p.mode == PinMode::AnalogIn && !board.adcChannelOfPin(p.pin).has_value())
            return invalid(std::format("GPIO {} can not be an analog input", p.pin));
    }

    if (!config.adc.has_value())
        return {};

    const auto &adc = *config.adc;
    if (adc.channelMask == 0)
        return invalid("No analog channels are selected for streaming");
    if ((adc.channelMask & ~board.adcExtChannelMask) != 0)
        return invalid(
            std::format(
                "Analog channels 0x{:x} can not be streamed by this board (available: 0x{:x})",
                adc.channelMask & ~board.adcExtChannelMask,
                board.adcExtChannelMask));

    const auto nchan = static_cast<unsigned>(std::popcount(adc.channelMask));
    if (!adcTimingFor(adc.periodNs, nchan).has_value())
        return invalid(
            std::format(
                "A sampling period of {} ns is too short for {} analog channel(s); the ADC can do at most {:.0f} Hz "
                "per "
                "channel",
                adc.periodNs,
                nchan,
                maxAdcRateHz(nchan)));

    // SET_ADC claims the pins of all streamed channels
    for (const auto &p : config.pins) {
        const auto channel = board.adcChannelOfPin(p.pin);
        if (channel.has_value() && ((adc.channelMask >> *channel) & 1u) && !isAnalogOrUnused(p.mode))
            return invalid(
                std::format("GPIO {} is streamed as analog input, but configured as {}", p.pin, toString(p.mode)));
    }
    return {};
}

class Board::Private
{
public:
    Private(Transport &t, SessionHandler &h, SessionOptions options)
        : transport(t),
          handler(h),
          session(options),
          requestTimeout(std::chrono::duration_cast<std::chrono::milliseconds>(options.requestTimeout))
    {
    }

    Transport &transport;
    SessionHandler &handler;
    Session session;
    std::chrono::milliseconds requestTimeout;
    std::array<std::byte, 4096> buffer{};

    int64_t deadlineIn(std::chrono::microseconds timeout) const
    {
        return session.hostNowUs() + timeout.count();
    }

    std::chrono::milliseconds remainingMs(int64_t deadlineUs) const
    {
        const auto remaining = std::chrono::microseconds(std::max<int64_t>(deadlineUs - session.hostNowUs(), 0));
        return std::chrono::ceil<std::chrono::milliseconds>(remaining);
    }

    Result<void> flush()
    {
        const int64_t deadline = deadlineIn(WRITE_TIMEOUT);
        while (session.hasPendingOutput()) {
            if (session.hostNowUs() >= deadline)
                return std::unexpected(makeError(ErrorKind::Timeout, "The board does not take any data"));
            const auto n = transport.write(session.pendingOutput(), remainingMs(deadline));
            if (!n)
                return std::unexpected(n.error());
            session.consumeOutput(*n);
        }
        return {};
    }

    /// write pending output, then wait for input until @p deadlineUs at most and dispatch it
    Result<void> pump(SessionHandler &h, int64_t deadlineUs)
    {
        if (auto r = flush(); !r)
            return r;
        const auto n = transport.read(buffer, remainingMs(deadlineUs));
        if (!n)
            return std::unexpected(n.error());
        if (*n > 0)
            session.receive(std::span(buffer).first(*n), h);
        return {};
    }

    /// pump() until @p done returns true, returns false if @p deadlineUs passes first
    template<typename F>
    Result<bool> pumpUntil(SessionHandler &h, int64_t deadlineUs, F done)
    {
        while (!done()) {
            if (session.hostNowUs() >= deadlineUs)
                return false;
            if (auto r = pump(h, deadlineUs); !r)
                return std::unexpected(r.error());
        }
        return true;
    }

    Result<ReplyValue> request(const Command &command, std::chrono::milliseconds timeout)
    {
        const auto id = session.send(command);
        if (!id)
            return std::unexpected(id.error());

        ReplyWaiter waiter(handler, *id);
        const auto done = pumpUntil(waiter, deadlineIn(timeout), [&] {
            return waiter.reply.has_value();
        });
        session.cancel(*id);
        if (!done)
            return std::unexpected(done.error());
        if (!*done)
            return std::unexpected(makeError(
                ErrorKind::Timeout,
                std::format("No reply to {} within {} ms", toString(command), timeout.count())));
        return waiter.reply->result;
    }
};

Board::Board(Transport &transport, SessionHandler &handler, SessionOptions options)
    : d(std::make_unique<Private>(transport, handler, options))
{
}

Board::~Board() = default;

Session &Board::session()
{
    return d->session;
}

Transport &Board::transport()
{
    return d->transport;
}

Result<BoardInfo> Board::identify()
{
    auto ident = d->request(CmdIdentify{}, IDENT_TIMEOUT);
    for (int attempt = 1; attempt < IDENT_ATTEMPTS && !ident && ident.error().kind == ErrorKind::Timeout; attempt++)
        ident = d->request(CmdIdentify{}, IDENT_TIMEOUT);
    if (!ident) {
        if (ident.error().kind == ErrorKind::Timeout)
            return std::unexpected(
                makeError(ErrorKind::Timeout, "The board does not answer. Is the Weft firmware installed?"));
        return std::unexpected(withContext(ident.error(), "The board did not identify itself"));
    }

    const auto &info = std::get<BoardInfo>(*ident);
    if (!info.isCompatible())
        return std::unexpected(makeError(
            ErrorKind::Incompatible,
            std::format(
                "The board speaks Weft protocol version {}.{}, but this program needs version {}.x. "
                "Please update the firmware or this program.",
                info.protoMajor,
                info.protoMinor,
                PROTOCOL_VERSION_MAJOR)));
    return info;
}

Result<BoardInfo> Board::connect()
{
    d->session.reset();
    const auto info = identify();
    if (!info)
        return info;
    if (auto reset = d->request(CmdReset{}, RESET_TIMEOUT); !reset)
        return std::unexpected(withContext(reset.error(), "Unable to reset the board"));
    return info;
}

Result<ReplyValue> Board::request(const Command &command)
{
    return d->request(command, d->requestTimeout);
}

Result<ReplyValue> Board::request(const Command &command, std::chrono::milliseconds timeout)
{
    return d->request(command, timeout);
}

Result<void> Board::configure(const BoardConfig &config)
{
    const auto &info = d->session.boardInfo();
    if (!info.has_value())
        return std::unexpected(
            makeError(ErrorKind::InvalidArgument, "The board has to be connected before it can be configured"));
    if (auto r = validate(config, *info); !r)
        return r;

    // the errors name the pin or the request already
    for (const auto &pin : config.pins) {
        if (auto r = request(pin); !r)
            return std::unexpected(withContext(r.error(), "Unable to configure the board"));
    }
    if (config.adc.has_value()) {
        if (auto r = request(*config.adc); !r)
            return std::unexpected(withContext(r.error(), "Unable to configure the board"));
    }
    return {};
}

Result<unsigned> Board::calibrateClock(unsigned exchanges)
{
    const auto &filter = d->session.clockFilter();
    unsigned accepted = 0;
    for (unsigned i = 0; i < exchanges; i++) {
        const size_t acceptedBefore = filter.acceptedCount();
        const auto id = d->session.sendPing();
        if (!id)
            return std::unexpected(id.error());

        // wait for the PONG to this ping, which lowers requestsInFlight() (a late PONG to a cancelled ping does not)
        const size_t inFlight = d->session.requestsInFlight();
        const auto done = d->pumpUntil(d->handler, d->deadlineIn(PING_TIMEOUT), [&] {
            return d->session.requestsInFlight() < inFlight;
        });
        d->session.cancel(*id);
        if (!done)
            return std::unexpected(done.error());
        if (filter.acceptedCount() > acceptedBefore)
            accepted++;

        // sleep to spread the pings over the 1 ms USB frame, whole-millisecond read() timeouts are too coarse for that
        std::this_thread::sleep_for(PING_SPACING_MIN + detail::pingPhase(i));
    }

    if (!filter.hasEstimate())
        return std::unexpected(makeError(
            ErrorKind::Timeout,
            std::format("Unable to estimate the board's clock: {} of {} pings passed", accepted, exchanges)));
    return accepted;
}

Result<void> Board::processEvents(std::chrono::milliseconds timeout)
{
    const auto serviceIn = d->session.service(d->handler);
    return d->pump(d->handler, d->deadlineIn(std::min<std::chrono::microseconds>(timeout, serviceIn)));
}

void Board::shutdown()
{
    (void)d->request(CmdReset{}, SHUTDOWN_TIMEOUT);
}

} // namespace weft

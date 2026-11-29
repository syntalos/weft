/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "weft/session.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <format>
#include <limits>
#include <type_traits>
#include <utility>

#include "clockfilter-private.h"
#include "messages-private.h"
#include "weft-private.h"
#include "weft-frame.h"
#include "weft-protocol.h"

namespace weft
{

using detail::makeError;
using detail::Overloaded;
using std::chrono::microseconds;

namespace detail
{

namespace
{
std::function<int64_t()> g_hostClock;
}

int64_t hostNowUs()
{
    if (g_hostClock)
        return g_hostClock();
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

void setHostClock(std::function<int64_t()> clock)
{
    g_hostClock = std::move(clock);
}

std::chrono::microseconds pingPhase(uint64_t index)
{
    constexpr double GOLDEN_RATIO_FRACTION = 0.6180339887498949;
    constexpr double USB_FRAME_US = 1000.0;
    const double phase = std::fmod(static_cast<double>(index) * GOLDEN_RATIO_FRACTION, 1.0);
    return std::chrono::microseconds(std::lround(phase * USB_FRAME_US));
}

} // namespace detail

void SessionHandler::onDigitalEvent(const DigitalEvent &) {}

void SessionHandler::onAdcBlock(const AdcBlock &) {}

void SessionHandler::onEventOverflow(uint32_t) {}

void SessionHandler::onReply(const Reply &) {}

void SessionHandler::onPingExchange(const ClockSample &, bool) {}

void SessionHandler::onDeviceLog(LogLevel, std::string_view) {}

namespace
{

// consumed output is only dropped from the front of the queue once it is this large
constexpr size_t OUTPUT_COMPACT_THRESHOLD = 4096;

// The board's USB controller ends an OUT transfer only on a short packet, and Linux sends no
// zero-length packet after a full one. Output that ends on a packet boundary would wait on the
// board until the next write, so it gets a flush byte appended.
constexpr size_t USB_PACKET_SIZE = 64;

/// a request payload, ready for framing
struct EncodedRequest {
    WeftMsgType type{WEFT_MSG_NONE};
    std::array<uint8_t, 16> payload{};
    uint16_t len{0};

    template<typename T>
    void set(const T &msg)
    {
        static_assert(sizeof(T) <= sizeof(payload));
        std::memcpy(payload.data(), &msg, sizeof(T));
        len = sizeof(T);
    }
};

EncodedRequest encode(const Command &command)
{
    EncodedRequest e;
    e.type = detail::wireTypeOf(command);
    std::visit(
        Overloaded{
            [&](const CmdSetPinMode &c) {
                WeftMsgSetPinMode m{};
                m.pin = c.pin;
                m.mode = static_cast<uint8_t>(c.mode);
                if (isDigitalInput(c.mode)) {
                    m.flags = static_cast<uint8_t>(c.edges);
                    if (c.reportInitial)
                        m.flags |= WEFT_PINF_REPORT_INITIAL;
                    m.param = c.debounceUs;
                } else if (c.mode == PinMode::Pwm) {
                    m.param = c.pwmFreqHz;
                }
                e.set(m);
            },
            [&](const CmdSetAdc &c) {
                WeftMsgSetAdc m{};
                m.channel_mask = c.channelMask;
                m.block_samples = c.blockSamples.value_or(0); // 0 = the board picks
                m.period_ns = c.periodNs;
                e.set(m);
            },
            [&](const CmdWriteDigital &c) {
                WeftMsgWriteDigital m{};
                m.pin = c.pin;
                m.level = c.level ? 1 : 0;
                m.exec_at_us = c.execAtUs.value_or(0); // 0 = right away
                e.set(m);
            },
            [&](const CmdWritePwm &c) {
                WeftMsgWritePwm m{};
                m.pin = c.pin;
                m.duty = c.duty;
                m.freq_hz = c.freqHz.value_or(0);      // 0 = keep
                m.exec_at_us = c.execAtUs.value_or(0); // 0 = right away
                e.set(m);
            },
            [&](const CmdPulseDigital &c) {
                WeftMsgPulseDigital m{};
                m.pin = c.pin;
                m.level = c.level ? 1 : 0;
                m.duration_us = c.durationUs;
                m.exec_at_us = c.execAtUs.value_or(0); // 0 = right away
                e.set(m);
            },
            [&](const CmdPulsePwm &c) {
                WeftMsgPulsePwm m{};
                m.pin = c.pin;
                m.duty = c.duty;
                m.duration_us = c.durationUs;
                m.exec_at_us = c.execAtUs.value_or(0); // 0 = right away
                e.set(m);
            },
            [&](const CmdReadAnalog &c) {
                e.set(WeftMsgReadAnalogOnce{c.channel});
            },
            [&](const CmdReadDigital &c) {
                e.set(WeftMsgReadDigitalOnce{c.pin});
            },
            [&](const auto &c) {
                using T = std::remove_cvref_t<decltype(c)>;
                if constexpr (requires { c.streams; })
                    e.set(WeftMsgStream{static_cast<uint8_t>(c.streams)});
                else if constexpr (std::is_same_v<T, CmdReset> || std::is_same_v<T, CmdRebootBootsel>)
                    e.set(WeftMsgReset{WEFT_RESET_MAGIC});
                else
                    static_assert(std::is_same_v<T, CmdIdentify>, "every command needs an encoding");
            },
        },
        command);
    return e;
}

/// copy a fixed-layout payload, which may be followed by data a newer firmware added
template<typename T>
bool readPayload(const uint8_t *payload, uint16_t len, T &out)
{
    if (len < sizeof(T))
        return false;
    std::memcpy(&out, payload, sizeof(T));
    return true;
}

BoardInfo boardInfoFrom(const WeftMsgIdentReply &r)
{
    BoardInfo info;
    info.protoMajor = r.proto_major;
    info.protoMinor = r.proto_minor;
    info.fwMajor = r.fw_major;
    info.fwMinor = r.fw_minor;
    info.fwPatch = r.fw_patch;
    info.chip = r.chip <= WEFT_CHIP_LAST ? static_cast<Chip>(r.chip) : Chip::Unknown;
    const char *nameEnd = std::find(r.board, r.board + sizeof(r.board), '\0');
    info.boardName.assign(r.board, nameEnd);
    std::memcpy(info.uniqueId.data(), r.unique_id, info.uniqueId.size());
    info.sysClockHz = r.sys_clock_hz;
    info.gpioCount = r.gpio_count;
    info.reservedPinMask = r.reserved_pin_mask;
    info.pwmSlices = r.pwm_slices;
    info.maxPayload = r.max_payload;
    info.adcBasePin = r.adc_base_pin;
    info.adcChannelCount = r.adc_channel_count;
    info.adcExtChannelMask = r.adc_ext_channel_mask;
    info.adcMaxRate = r.adc_max_rate;
    info.pwmMinFreqHz = r.pwm_min_freq_hz;
    info.pwmMaxFreqHz = r.pwm_max_freq_hz;
    if (r.led_pin != WEFT_PIN_NONE)
        info.ledPin = r.led_pin;
    return info;
}

DigitalEventKind digitalEventKindOf(uint8_t flags)
{
    // RESUMED is always set together with SNAPSHOT, so we test it before SNAPSHOT
    if (flags & WEFT_EVF_PAUSED)
        return DigitalEventKind::Paused;
    if (flags & WEFT_EVF_RESUMED)
        return DigitalEventKind::Resumed;
    if (flags & WEFT_EVF_SNAPSHOT)
        return DigitalEventKind::Snapshot;
    return DigitalEventKind::Edge;
}

/// map a NACK code to DeviceError, nullopt for NONE and codes newer than this library
std::optional<DeviceError> deviceErrorOf(uint8_t code)
{
    if (code == WEFT_ERROR_NONE || code > WEFT_ERROR_LAST)
        return std::nullopt;
    return static_cast<DeviceError>(code);
}

std::string rejectionReason(uint8_t code)
{
    const auto error = deviceErrorOf(code);
    return error ? std::string(toString(*error)) : std::format("error {}", code);
}

/// requests that the board answers with PWM_CONFIG
bool repliesWithPwmTiming(const Command &command)
{
    if (const auto *c = std::get_if<CmdSetPinMode>(&command))
        return c->mode == PinMode::Pwm;
    // freq_hz 0 means "keep" on the wire, which the board answers with ACK
    if (const auto *c = std::get_if<CmdWritePwm>(&command))
        return c->freqHz.value_or(0) != 0;
    return false;
}

/// requests that are answered with data, never with a plain ACK
bool repliesWithData(const Command &command)
{
    const auto type = detail::wireTypeOf(command);
    return type == WEFT_MSG_IDENT_REQ || type == WEFT_MSG_READ_ANALOG_ONCE || type == WEFT_MSG_READ_DIGITAL_ONCE
           || type == WEFT_MSG_SET_ADC || repliesWithPwmTiming(command);
}

/// ADC configuration the board accepted
struct AdcConfig {
    AdcTiming timing;
    uint16_t mask{0};
};

struct PendingRequest {
    bool active{false};
    WeftMsgType type{WEFT_MSG_NONE};
    Command command{}; // unused for pings
    uint64_t tag{0};
    int64_t sentUs{0};

    std::string describe() const
    {
        return type == WEFT_MSG_PING ? detail::wireName(type) : toString(command);
    }
};

} // namespace

class Session::Private
{
public:
    explicit Private(SessionOptions options)
        : opts(std::move(options)),
          clock(opts.clockWindow)
    {
        weft_decoder_init(&dec);
        reusableFromUs.fill(NEVER_QUARANTINED);
    }

    int64_t now() const
    {
        return opts.hostClock ? opts.hostClock() : detail::hostNowUs();
    }

    SessionOptions opts;
    detail::ClockFilter clock;
    WeftDecoder dec;

    std::vector<std::byte> out;
    size_t outOff{0};

    std::array<PendingRequest, 256> pending{};
    uint8_t lastSeq{0};
    size_t inFlight{0};
    // host time from which the seq of a cancelled or expired request may be used again,
    // so a late reply to it is not taken for the reply to a newer request
    std::array<int64_t, 256> reusableFromUs{};
    // below any host time, as a host clock may start at 0 or below
    static constexpr int64_t NEVER_QUARANTINED = std::numeric_limits<int64_t>::min();

    // automatic pings: the next one is due at pingGridUs plus pingPhase(pingIndex)
    std::optional<int64_t> pingGridUs;
    uint64_t pingIndex{0};

    std::optional<BoardInfo> board;
    SessionStats stats;

    // sequence number of the last unsolicited message, which the board counts without gaps
    std::optional<uint8_t> lastStreamSeq;

    // ADC configuration the board accepted last
    std::optional<AdcConfig> adc;

    size_t pendingBytes() const
    {
        return out.size() - outOff;
    }

    int64_t nextPingUs() const
    {
        return *pingGridUs + detail::pingPhase(pingIndex).count();
    }

    void release(uint8_t seq)
    {
        if (!pending[seq].active)
            return;
        pending[seq] = PendingRequest{};
        inFlight--;
    }

    /// block @p seq for SessionOptions::requestTimeout, as a late reply to it may still arrive
    void quarantine(uint8_t seq, int64_t nowUs)
    {
        reusableFromUs[seq] = nowUs + opts.requestTimeout.count();
    }

    std::optional<uint8_t> nextFreeSeq() const
    {
        const int64_t nowUs = now();
        for (size_t i = 1; i <= pending.size(); i++) {
            const auto seq = static_cast<uint8_t>(lastSeq + i);
            if (!pending[seq].active && reusableFromUs[seq] <= nowUs)
                return seq;
        }
        return std::nullopt;
    }

    Result<uint8_t> queue(const EncodedRequest &req)
    {
        const size_t maxSize = WEFT_ENCODED_MAX(req.len);
        if (pendingBytes() + maxSize + 1 > opts.maxPendingOutput)
            return std::unexpected(
                makeError(ErrorKind::QueueFull, "The board does not take data fast enough (output queue is full)"));
        const auto free = nextFreeSeq();
        if (!free.has_value())
            return std::unexpected(makeError(ErrorKind::QueueFull, "Too many requests are waiting for a reply"));
        const uint8_t seq = *free;
        lastSeq = seq;

        if (outOff > OUTPUT_COMPACT_THRESHOLD) {
            out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(outOff));
            outOff = 0;
        }
        const size_t oldSize = out.size();
        out.resize(oldSize + maxSize);
        const size_t n = weft_frame_encode(
            reinterpret_cast<uint8_t *>(out.data() + oldSize),
            maxSize,
            static_cast<uint8_t>(req.type),
            seq,
            req.payload.data(),
            req.len);
        out.resize(oldSize + n);
        // append a no-op zero byte, so the output never ends on a full USB packet
        if (pendingBytes() % USB_PACKET_SIZE == 0)
            out.push_back(std::byte{0});

        pending[seq] = PendingRequest{.active = true, .type = req.type, .sentUs = now()};
        inFlight++;
        return seq;
    }

    Result<RequestId> queuePing()
    {
        EncodedRequest req;
        req.type = WEFT_MSG_PING;
        req.set(WeftMsgPing{static_cast<uint64_t>(now())});
        const auto seq = queue(req);
        if (!seq)
            return std::unexpected(seq.error());
        return static_cast<RequestId>(*seq);
    }

    /// the waiting request @p seq of type @p request, nullptr if none (the reply then counts as unmatched)
    PendingRequest *takePending(uint8_t seq, WeftMsgType request)
    {
        auto &req = pending[seq];
        if (!req.active || req.type != request) {
            stats.unmatchedReplies++;
            return nullptr;
        }
        return &req;
    }

    void finish(uint8_t seq, SessionHandler &handler, Result<ReplyValue> result)
    {
        PendingRequest req = std::exchange(pending[seq], PendingRequest{});
        inFlight--;

        if (result.has_value() && req.type == WEFT_MSG_SET_ADC)
            adc = AdcConfig{
                .timing = std::get<AdcTiming>(*result),
                .mask = std::get<CmdSetAdc>(req.command).channelMask,
            };
        else if (result.has_value() && req.type == WEFT_MSG_RESET)
            adc.reset();
        if (req.type == WEFT_MSG_PING)
            return;

        handler.onReply(
            Reply{
                .id = static_cast<RequestId>(seq),
                .command = std::move(req.command),
                .tag = req.tag,
                .result = std::move(result),
            });
    }

    void expireRequests(int64_t nowUs, SessionHandler &handler)
    {
        for (size_t i = 0; i < pending.size(); i++) {
            const auto &req = pending[i];
            if (!req.active || nowUs - req.sentUs < opts.requestTimeout.count())
                continue;
            const auto message = std::format("No reply to {} after {} ms", req.describe(), (nowUs - req.sentUs) / 1000);
            const auto seq = static_cast<uint8_t>(i);
            // quarantine before finish(), as the handler may send a new request right away
            quarantine(seq, nowUs);
            finish(seq, handler, std::unexpected(makeError(ErrorKind::Timeout, message)));
        }
    }

    void dispatch(SessionHandler &handler, int64_t rxHostUs);

    /// count unsolicited messages that got lost on the way, from gaps in their sequence numbers
    void trackStreamSeq(uint8_t seq)
    {
        if (lastStreamSeq.has_value())
            stats.lostFrames += static_cast<uint8_t>(seq - *lastStreamSeq - 1);
        lastStreamSeq = seq;
    }
};

void Session::Private::dispatch(SessionHandler &handler, int64_t rxHostUs)
{
    stats.framesReceived++;
    const auto type = static_cast<WeftMsgType>(dec.type);
    const uint8_t seq = dec.seq;
    const uint8_t *payload = dec.payload;
    const uint16_t len = dec.len;

    // cases return once the message is handled, a break means it was malformed
    switch (type) {
    case WEFT_MSG_PONG: {
        WeftMsgPong m;
        if (!readPayload(payload, len, m))
            break;
        if (takePending(seq, WEFT_MSG_PING))
            release(seq);
        // PONG echoes the host send time, so even a late one (cancelled or timed out) is a valid exchange
        const auto sample = detail::clockSampleOf(
            static_cast<int64_t>(m.t1_host_us),
            rxHostUs,
            static_cast<int64_t>(m.t_rx_us),
            static_cast<int64_t>(m.t_tx_us));
        const bool accepted = clock.add(sample);
        handler.onPingExchange(sample, accepted);
        return;
    }

    case WEFT_MSG_DIGITAL_EVENT: {
        WeftMsgDigitalEvent m;
        if (!readPayload(payload, len, m))
            break;
        trackStreamSeq(seq);
        stats.digitalEvents++;
        handler.onDigitalEvent(
            DigitalEvent{
                .pin = m.pin,
                .level = m.level != 0,
                .kind = digitalEventKindOf(m.flags),
                .lostBefore = (m.flags & WEFT_EVF_OVERFLOW_BEFORE) != 0,
                .tDevUs = m.t_us,
            });
        return;
    }

    case WEFT_MSG_ADC_BLOCK: {
        WeftMsgAdcBlockHdr h;
        if (!readPayload(payload, len, h))
            break;
        const unsigned nchan = static_cast<unsigned>(std::popcount(h.channel_mask));
        const size_t dataSize = static_cast<size_t>(h.sample_count) * sizeof(uint16_t);
        if (nchan == 0 || h.sample_count == 0 || h.sample_count % nchan != 0 || len < sizeof(h) + dataSize)
            break;
        trackStreamSeq(seq);

        AdcBlock block;
        block.channelMask = h.channel_mask;
        block.tFirstUs = h.t_first_us;
        block.periodNs = h.period_ns;
        if (adc.has_value() && h.channel_mask == adc->mask && h.period_ns == adc->timing.periodNs)
            block.timing = adc->timing;
        block.droppedBefore = h.dropped_blocks;
        block.samples = std::span(reinterpret_cast<const std::byte *>(payload + sizeof(h)), dataSize);

        stats.adcBlocks++;
        stats.droppedAdcBlocks += h.dropped_blocks;
        handler.onAdcBlock(block);
        return;
    }

    case WEFT_MSG_EVENT_OVERFLOW: {
        WeftMsgEventOverflow m;
        if (!readPayload(payload, len, m))
            break;
        trackStreamSeq(seq);
        stats.lostDigitalEvents += m.lost_count;
        handler.onEventOverflow(m.lost_count);
        return;
    }

    case WEFT_MSG_LOG: {
        WeftMsgLogHdr h;
        if (!readPayload(payload, len, h))
            break;
        trackStreamSeq(seq);
        const auto level = static_cast<LogLevel>(std::min<uint8_t>(h.level, WEFT_LOG_LAST));
        const std::string_view text(reinterpret_cast<const char *>(payload + sizeof(h)), len - sizeof(h));
        handler.onDeviceLog(level, text);
        return;
    }

    case WEFT_MSG_ACK: {
        WeftMsgAck m;
        if (!readPayload(payload, len, m))
            break;
        const auto request = static_cast<WeftMsgType>(m.req_type);
        const auto *req = takePending(seq, request);
        if (req == nullptr)
            return;
        if (repliesWithData(req->command))
            finish(
                seq,
                handler,
                std::unexpected(makeError(
                    ErrorKind::BadReply,
                    std::format("The board answered {} without data", detail::wireName(request)))));
        else
            finish(seq, handler, Ack{});
        return;
    }

    case WEFT_MSG_NACK: {
        WeftMsgNack m;
        if (!readPayload(payload, len, m))
            break;
        auto *req = takePending(seq, static_cast<WeftMsgType>(m.req_type));
        if (req == nullptr)
            return;
        auto message = std::format("{} rejected: {}", req->describe(), rejectionReason(m.error));
        if (req->type == WEFT_MSG_STREAM_START && m.error == WEFT_ERROR_NOT_SUPPORTED)
            message = std::format(
                "{} rejected: the ADC stream was not configured (send CmdSetAdc first, or start only Streams::Digital)",
                req->describe());
        finish(
            seq,
            handler,
            std::unexpected(
                Error{
                    .kind = ErrorKind::Rejected,
                    .deviceError = deviceErrorOf(m.error),
                    .message = std::move(message),
                }));
        return;
    }

    case WEFT_MSG_IDENT_REPLY: {
        // only the protocol version is readable if the board speaks another major version
        if (len < 2)
            break;
        WeftMsgIdentReply m{};
        if (payload[0] != PROTOCOL_VERSION_MAJOR) {
            m.proto_major = payload[0];
            m.proto_minor = payload[1];
            m.led_pin = WEFT_PIN_NONE;
        } else if (!readPayload(payload, len, m)) {
            break;
        }
        if (takePending(seq, WEFT_MSG_IDENT_REQ)) {
            board = boardInfoFrom(m);
            finish(seq, handler, *board);
        }
        return;
    }

    case WEFT_MSG_ADC_ONCE: {
        WeftMsgAdcOnce m;
        if (!readPayload(payload, len, m))
            break;
        if (takePending(seq, WEFT_MSG_READ_ANALOG_ONCE))
            finish(seq, handler, AnalogValue{.channel = m.channel, .value = m.value, .tDevUs = m.t_us});
        return;
    }

    case WEFT_MSG_DIGITAL_ONCE: {
        WeftMsgDigitalOnce m;
        if (!readPayload(payload, len, m))
            break;
        if (takePending(seq, WEFT_MSG_READ_DIGITAL_ONCE))
            finish(seq, handler, DigitalValue{.pin = m.pin, .level = m.level != 0, .tDevUs = m.t_us});
        return;
    }

    case WEFT_MSG_ADC_CONFIG: {
        WeftMsgAdcConfig m;
        if (!readPayload(payload, len, m) || m.ticks_per_us == 0 || m.period_ticks == 0)
            break;
        if (takePending(seq, WEFT_MSG_SET_ADC))
            finish(
                seq,
                handler,
                AdcTiming{
                    .periodTicks = m.period_ticks,
                    .ticksPerUs = m.ticks_per_us,
                    .columnTicks = m.column_ticks,
                    .periodNs = m.period_ns,
                });
        return;
    }

    case WEFT_MSG_PWM_CONFIG: {
        WeftMsgPwmConfig m;
        if (!readPayload(payload, len, m) || m.ticks_per_s == 0 || m.period_ticks == 0 || m.duty_steps == 0)
            break;
        // answers SET_PIN_MODE for a PWM output, or WRITE_PWM with freqHz
        const auto &req = pending[seq];
        if (!req.active || !repliesWithPwmTiming(req.command)) {
            stats.unmatchedReplies++;
            return;
        }
        finish(
            seq,
            handler,
            PwmTiming{
                .ticksPerS = m.ticks_per_s,
                .periodTicks = m.period_ticks,
                .dutySteps = m.duty_steps,
            });
        return;
    }

    default:
        break;
    }

    stats.malformedMessages++;
}

Session::Session(SessionOptions options)
    : d(std::make_unique<Private>(options))
{
}

Session::~Session() = default;

void Session::reset()
{
    weft_decoder_init(&d->dec);
    d->out.clear();
    d->outOff = 0;
    d->pending.fill(PendingRequest{});
    d->lastSeq = 0;
    d->inFlight = 0;
    d->reusableFromUs.fill(Private::NEVER_QUARANTINED);
    d->pingGridUs.reset();
    d->pingIndex = 0;
    d->clock.reset();
    d->board.reset();
    d->stats = SessionStats{};
    d->lastStreamSeq.reset();
    d->adc.reset();
}

Result<RequestId> Session::send(const Command &command, uint64_t tag)
{
    if (d->board.has_value()) {
        if (auto r = validate(command, *d->board); !r)
            return std::unexpected(r.error());
    }

    const auto seq = d->queue(encode(command));
    if (!seq)
        return std::unexpected(seq.error());

    auto &req = d->pending[*seq];
    req.command = command;
    req.tag = tag;
    return static_cast<RequestId>(*seq);
}

Result<RequestId> Session::sendPing()
{
    return d->queuePing();
}

microseconds Session::service(SessionHandler &handler)
{
    const int64_t now = d->now();
    const int64_t interval = d->opts.pingInterval.count();
    int64_t nextUs = now + d->opts.requestTimeout.count();

    if (interval > 0) {
        if (!d->pingGridUs.has_value())
            d->pingGridUs = now;
        if (now >= d->nextPingUs()) {
            // a failed ping is no loss, the next one follows soon
            (void)d->queuePing();
            d->pingIndex++;
            // after a stall, continue from now instead of catching up with a burst of pings
            if (*d->pingGridUs + interval <= now)
                d->pingGridUs = now;
            *d->pingGridUs += interval;
        }
        nextUs = std::min(nextUs, d->nextPingUs());
    }

    d->expireRequests(now, handler);
    for (const auto &req : d->pending) {
        if (req.active)
            nextUs = std::min(nextUs, req.sentUs + d->opts.requestTimeout.count());
    }
    return microseconds(std::max<int64_t>(nextUs - now, 0));
}

void Session::setPingInterval(microseconds interval)
{
    d->opts.pingInterval = interval;
    d->pingGridUs.reset();
}

void Session::cancel(RequestId id)
{
    const auto seq = static_cast<uint8_t>(id);
    if (!d->pending[seq].active)
        return;
    d->release(seq);
    d->quarantine(seq, d->now());
}

std::span<const std::byte> Session::pendingOutput() const
{
    return std::span(d->out).subspan(d->outOff);
}

void Session::consumeOutput(size_t count)
{
    d->outOff += std::min(count, d->pendingBytes());
    if (d->outOff == d->out.size()) {
        d->out.clear();
        d->outOff = 0;
    }
}

bool Session::hasPendingOutput() const
{
    return d->pendingBytes() > 0;
}

void Session::receive(std::span<const std::byte> data, SessionHandler &handler, std::optional<int64_t> rxHostUs)
{
    const int64_t rxTime = rxHostUs.has_value() ? *rxHostUs : d->now();
    for (const auto b : data) {
        if (weft_decoder_push(&d->dec, static_cast<uint8_t>(b)))
            d->dispatch(handler, rxTime);
    }
    d->stats.crcErrors = d->dec.crc_errors;
    d->stats.framingErrors = d->dec.framing_errors;
}

size_t Session::requestsInFlight() const
{
    return d->inFlight;
}

int64_t Session::hostNowUs() const
{
    return d->now();
}

ClockStatus Session::clockStatus() const
{
    const auto &c = d->clock;
    ClockStatus status;
    if (c.hasEstimate())
        status.estimate = ClockEstimate{
            .offsetUs = c.offsetAt(d->now()),
            .driftPpm = c.driftPpm(),
            .jitterUs = c.jitterUs(),
        };
    status.bestRttUs = c.bestRttUs();
    status.accepted = c.acceptedCount();
    status.rejected = c.rejectedCount();
    return status;
}

std::optional<int64_t> Session::deviceToHostUs(uint64_t tDevUs) const
{
    if (!d->clock.hasEstimate())
        return std::nullopt;
    return d->clock.deviceToHostUs(static_cast<int64_t>(tDevUs));
}

std::optional<uint64_t> Session::hostToDeviceUs(int64_t hostUs) const
{
    if (!d->clock.hasEstimate())
        return std::nullopt;
    const int64_t dev = d->clock.hostToDeviceUs(hostUs);
    if (dev < 0)
        return std::nullopt;
    return static_cast<uint64_t>(dev);
}

const std::optional<BoardInfo> &Session::boardInfo() const
{
    return d->board;
}

const SessionStats &Session::stats() const
{
    return d->stats;
}

} // namespace weft

/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "boardworker.h"

#include <QSerialPort>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace
{

constexpr int PING_INTERVAL_MS = 100;
constexpr int STATS_INTERVAL_MS = 250;
// tags of loopback pulses; tags below this are pin table requests (see pinTag())
constexpr uint64_t LOOPBACK_TAG = 1ull << 32;
// loopback pulses are scheduled this far ahead, so the input edge can be compared with the output switching
constexpr int64_t LOOPBACK_LEAD_US = 5000;
// clock drift is fitted over the accepted pings of this long a time
constexpr int64_t DRIFT_WINDOW_US = 10 * 60 * 1000000ll;
// below this, a drift estimate is mostly noise
constexpr int64_t DRIFT_MIN_SPAN_US = 10 * 1000000ll;
constexpr size_t FIT_MIN_SAMPLES = 8;

QString qstr(std::string_view s)
{
    return QString::fromUtf8(s.data(), static_cast<qsizetype>(s.size()));
}

struct OffsetFit {
    double driftPpm{0};
    double jitterUs{0};
    int64_t spanUs{0};
};

/**
 * Fit a line through the clock offsets of the accepted pings: its slope is the drift of the
 * board's clock, the scatter around it how precisely a single ping finds the offset.
 */
std::optional<OffsetFit> fitOffsets(const std::deque<weft::ClockSample> &samples)
{
    if (samples.size() < FIT_MIN_SAMPLES)
        return std::nullopt;

    // relative to the first sample, in seconds and µs, so the sums stay precise
    const auto &first = samples.front();
    const auto n = static_cast<double>(samples.size());
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (const auto &s : samples) {
        const double x = static_cast<double>(s.hostMidUs - first.hostMidUs) / 1e6;
        const double y = static_cast<double>(s.offsetUs - first.offsetUs);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    const double denominator = n * sxx - sx * sx;
    // µs of offset change per second of host time are ppm
    const double slope = denominator > 0 ? (n * sxy - sx * sy) / denominator : 0;
    const double intercept = (sy - slope * sx) / n;

    // median absolute deviation, scaled to match a standard deviation; not thrown off by outliers
    std::vector<double> residuals;
    residuals.reserve(samples.size());
    for (const auto &s : samples) {
        const double x = static_cast<double>(s.hostMidUs - first.hostMidUs) / 1e6;
        const double y = static_cast<double>(s.offsetUs - first.offsetUs);
        residuals.push_back(std::abs(y - (intercept + slope * x)));
    }
    const auto mid = residuals.begin() + static_cast<std::ptrdiff_t>(residuals.size() / 2);
    std::nth_element(residuals.begin(), mid, residuals.end());

    return OffsetFit{
        .driftPpm = slope,
        .jitterUs = *mid * 1.4826,
        .spanUs = samples.back().hostMidUs - first.hostMidUs,
    };
}

QString describe(QList<int64_t> values)
{
    if (values.isEmpty())
        return QStringLiteral("–");
    std::ranges::sort(values);
    return QStringLiteral("min %1, median %2, max %3 µs")
        .arg(values.front())
        .arg(values[values.size() / 2])
        .arg(values.back());
}

} // namespace

BoardWorker::BoardWorker(QObject *parent)
    : QObject(parent),
      m_port(new QSerialPort(this)),
      m_transport(m_port),
      m_pingTimer(new QTimer(this)),
      m_statsTimer(new QTimer(this)),
      m_loopbackTimer(new QTimer(this))
{
    m_pingTimer->setTimerType(Qt::PreciseTimer);
    m_pingTimer->setInterval(PING_INTERVAL_MS);
    m_statsTimer->setInterval(STATS_INTERVAL_MS);
    m_loopbackTimer->setSingleShot(true);

    connect(m_port, &QSerialPort::readyRead, this, &BoardWorker::readIncoming);
    connect(m_port, &QSerialPort::errorOccurred, this, &BoardWorker::portErrorOccurred);
    connect(m_pingTimer, &QTimer::timeout, this, &BoardWorker::sendPing);
    connect(m_statsTimer, &QTimer::timeout, this, &BoardWorker::publishStats);
    connect(m_loopbackTimer, &QTimer::timeout, this, &BoardWorker::finishLoopbackPulse);
    resetStats();
}

BoardWorker::~BoardWorker() = default;

void BoardWorker::open(const QString &portName)
{
    closeQuietly({});
    m_portProblem.clear();
    m_port->setPortName(portName);
    if (!m_port->open(QIODevice::ReadWrite)) {
        emit message(tr("Unable to open %1: %2").arg(portName, m_port->errorString()), true);
        emit closed({});
        return;
    }
    // the board only talks to a host that has set DTR, and QSerialPort does not on Windows
    m_port->setDataTerminalReady(true);

    m_board = std::make_unique<weft::Board>(m_transport);
    m_board->setHandler(this);
    resetStats();

    const auto info = blocking([this] {
        return m_board->connect();
    });
    if (!m_board)
        return;
    if (!info) {
        fail(tr("Unable to connect to %1: %2").arg(portName, qstr(info.error().message)));
        return;
    }
    emit message(
        tr("Connected to %1 at %2 (%3, firmware %4, serial number %5)")
            .arg(qstr(info->boardName), portName, qstr(weft::toString(info->chip)))
            .arg(qstr(info->firmwareVersion()), qstr(info->serialNumber())),
        false);

    const unsigned accepted = blocking([this] {
        return m_board->calibrateClock();
    });
    if (!m_board)
        return;
    emit message(
        tr("Clock calibrated: %1 of 48 pings accepted, best round trip %2 µs")
            .arg(accepted)
            .arg(m_board->session().clockFilter().minRttUs()),
        false);

    m_pingTimer->start();
    m_statsTimer->start();
    m_rateClock.start();
    emit opened(*info);
    readIncoming();
}

void BoardWorker::close()
{
    if (m_board) {
        // return the board to its safe state
        blocking([this] {
            m_board->shutdown();
            return 0;
        });
    }
    closeQuietly({});
}

void BoardWorker::closeQuietly(const QString &note)
{
    const bool wasOpen = m_port->isOpen();
    m_pingTimer->stop();
    m_statsTimer->stop();
    m_loopbackTimer->stop();
    m_loopback.reset();
    m_board.reset();
    m_port->close();
    if (m_streaming) {
        m_streaming = false;
        emit streamingChanged(false);
    }
    if (wasOpen)
        emit closed(note);
}

void BoardWorker::fail(const QString &problem)
{
    emit message(problem, true);
    closeQuietly({});
}

void BoardWorker::portErrorOccurred()
{
    const auto error = m_port->error();
    if (error == QSerialPort::NoError || error == QSerialPort::TimeoutError)
        return;
    const QString problem = error == QSerialPort::ResourceError
                                ? tr("The board was disconnected.")
                                : tr("Serial port error: %1").arg(m_port->errorString());
    // a blocking call is still using the board; fail once it returns
    if (m_blocking)
        m_portProblem = problem;
    else if (m_port->isOpen())
        fail(problem);
}

void BoardWorker::send(const weft::Command &command, uint64_t tag)
{
    if (!m_board)
        return;
    if (const auto r = m_board->session().send(command, tag); !r)
        emit message(
            tr("Unable to send %1: %2")
                .arg(qstr(weft::toString(weft::messageTypeOf(command))), qstr(r.error().message)),
            true);
    writePending();
}

void BoardWorker::startStreams(uint16_t adcChannelMask, uint32_t adcPeriodNs)
{
    if (!m_board || m_streaming) {
        emit streamingChanged(m_streaming);
        return;
    }
    if (adcChannelMask != 0) {
        const auto r = blocking([&] {
            return m_board->request(weft::SetAdc{.channelMask = adcChannelMask, .periodNs = adcPeriodNs});
        });
        if (!m_board)
            return;
        if (!r) {
            emit message(tr("Unable to configure the analog inputs: %1").arg(qstr(r.error().message)), true);
            emit streamingChanged(false);
            return;
        }
    }

    const auto streams = adcChannelMask != 0 ? weft::Streams::Digital | weft::Streams::Adc : weft::Streams::Digital;
    const auto r = blocking([&] {
        return m_board->request(weft::StartStreams{.streams = streams});
    });
    if (!m_board)
        return;
    if (!r) {
        emit message(tr("Unable to start streaming: %1").arg(qstr(r.error().message)), true);
        emit streamingChanged(false);
        return;
    }
    m_streaming = true;
    emit streamingChanged(true);
}

void BoardWorker::stopStreams()
{
    if (!m_board || !m_streaming) {
        emit streamingChanged(m_streaming);
        return;
    }
    const auto r = blocking([this] {
        return m_board->request(weft::StopStreams{});
    });
    if (!m_board)
        return;
    if (!r)
        emit message(tr("Unable to stop streaming: %1").arg(qstr(r.error().message)), true);
    m_streaming = false;
    emit streamingChanged(false);
}

void BoardWorker::rebootToBootsel()
{
    if (!m_board)
        return;
    const auto r = blocking([this] {
        return m_board->request(weft::RebootBootsel{});
    });
    if (!m_board)
        return;
    if (!r) {
        emit message(tr("Unable to reboot the board: %1").arg(qstr(r.error().message)), true);
        return;
    }
    closeQuietly(tr("The board rebooted into its USB bootloader."));
}

void BoardWorker::readIncoming()
{
    if (m_blocking || !m_board)
        return;
    // take the time first, it dates the replies to pings
    const int64_t rxTime = m_board->session().hostNowUs();
    const QByteArray data = m_port->readAll();
    if (data.isEmpty())
        return;
    m_board->session().receive(
        std::as_bytes(std::span(data.constData(), static_cast<size_t>(data.size()))),
        *this,
        rxTime);
    flushBatches();
    writePending();
}

void BoardWorker::writePending()
{
    if (!m_board)
        return;
    auto &session = m_board->session();
    while (session.hasPendingOutput()) {
        const auto out = session.pendingOutput();
        const qint64 n = m_port->write(reinterpret_cast<const char *>(out.data()), static_cast<qint64>(out.size()));
        if (n <= 0) {
            emit message(tr("Unable to write to the board: %1").arg(m_port->errorString()), true);
            return;
        }
        session.consumeOutput(static_cast<size_t>(n));
    }
}

void BoardWorker::sendPing()
{
    if (!m_board || m_blocking)
        return;
    // spread the pings over the 1 ms USB frame, see weft::Session::sendPing()
    m_pingPhase = std::fmod(m_pingPhase + 0.6180339887498949, 1.0);
    std::this_thread::sleep_for(std::chrono::microseconds(std::lround(m_pingPhase * 1000)));
    if (const auto r = m_board->session().sendPing(); !r)
        emit message(tr("Unable to send a ping: %1").arg(qstr(r.error().message)), true);
    writePending();
}

void BoardWorker::publishStats()
{
    if (!m_board)
        return;
    auto &session = m_board->session();
    session.expireRequests(2s, *this);

    const auto &filter = session.clockFilter();
    LinkStats stats;
    stats.boardUptimeUs = session.hostToDeviceUs(session.hostNowUs());
    if (const auto fit = fitOffsets(m_clockSamples)) {
        stats.offsetJitterUs = fit->jitterUs;
        if (fit->spanUs >= DRIFT_MIN_SPAN_US)
            stats.driftPpm = fit->driftPpm;
    }
    stats.bestRttUs = filter.minRttUs();
    stats.pingsAccepted = filter.acceptedCount();
    stats.pingsRejected = filter.rejectedCount();
    stats.session = session.stats();
    stats.rttAccepted = m_rttAccepted;
    stats.rttRejected = m_rttRejected;
    const qint64 elapsedMs = m_rateClock.restart();
    stats.adcRowRate = elapsedMs > 0 ? static_cast<double>(m_rowsSinceStats) * 1000.0 / elapsedMs : 0;
    m_rowsSinceStats = 0;

    flushBatches();
    emit linkStats(stats);
}

void BoardWorker::flushBatches()
{
    if (!m_events.isEmpty()) {
        emit digitalEvents(m_events);
        m_events.clear();
    }
    if (!m_chunk.times.isEmpty()) {
        emit analogData(m_chunk);
        m_chunk = AnalogChunk{};
    }
}

void BoardWorker::resetStats()
{
    m_rttAccepted = QList<int>(LinkStats::RTT_BINS, 0);
    m_rttRejected = QList<int>(LinkStats::RTT_BINS, 0);
    m_rowsSinceStats = 0;
    m_clockSamples.clear();
    m_events.clear();
    m_chunk = AnalogChunk{};
}

void BoardWorker::onDigitalEvent(const weft::DigitalEvent &event)
{
    m_events.append(event);

    if (!m_loopback || event.pin != m_loopback->params.inPin || event.snapshot)
        return;
    auto &lb = *m_loopback;
    if (event.level && !lb.riseUs.has_value())
        lb.riseUs = event.tDevUs;
    else if (!event.level && lb.riseUs.has_value() && !lb.fallUs.has_value())
        lb.fallUs = event.tDevUs;
}

void BoardWorker::onAdcBlock(const weft::AdcBlock &block)
{
    QList<int> channels;
    for (unsigned c = 0; c < block.channelCount; c++)
        channels.append(static_cast<int>(block.columnChannel(c)));
    if (!m_chunk.times.isEmpty() && m_chunk.channels != channels)
        flushBatches();
    if (m_chunk.times.isEmpty()) {
        m_chunk.channels = channels;
        m_chunk.values = QList<QList<quint16>>(channels.size());
    }

    for (size_t r = 0; r < block.rowCount; r++) {
        m_chunk.times.append(static_cast<double>(block.rowTimeUs(r)) / 1e6);
        for (unsigned c = 0; c < block.channelCount; c++)
            m_chunk.values[c].append(block.sample(r, c));
    }
    m_rowsSinceStats += block.rowCount;

    if (block.droppedBefore > 0)
        emit message(tr("The board dropped %1 block(s) of analog data.").arg(block.droppedBefore), true);
}

void BoardWorker::onEventOverflow(uint32_t lostCount)
{
    emit message(
        tr("The board lost %1 digital event(s): the inputs change faster than USB can carry.").arg(lostCount),
        true);
}

void BoardWorker::onReply(const weft::Reply &reply)
{
    if (m_loopback && reply.tag == LOOPBACK_TAG + static_cast<uint64_t>(m_loopback->index))
        m_loopback->ackUs.append(m_board->session().hostNowUs() - m_loopback->sentUs);

    if (!reply.result) {
        QString text = qstr(reply.result.error().message);
        if ((reply.tag & ~0xFFull) == pinTag(0))
            text = tr("GPIO %1: %2").arg(reply.tag & 0xFF).arg(text);
        emit message(text, true);
        return;
    }
    if (const auto *v = std::get_if<weft::DigitalValue>(&*reply.result))
        emit digitalValue(v->pin, v->level);
    else if (const auto *a = std::get_if<weft::AnalogValue>(&*reply.result))
        emit analogValue(a->channel, a->value);
}

void BoardWorker::onClockSample(const weft::ClockSample &sample)
{
    m_clockSamples.push_back(sample);
    while (sample.hostMidUs - m_clockSamples.front().hostMidUs > DRIFT_WINDOW_US)
        m_clockSamples.pop_front();
}

void BoardWorker::onPingExchange(int64_t rttUs, bool accepted)
{
    const auto bin = std::clamp<int64_t>(rttUs / LinkStats::RTT_BIN_US, 0, LinkStats::RTT_BINS - 1);
    (accepted ? m_rttAccepted : m_rttRejected)[bin]++;
}

void BoardWorker::onDeviceLog(weft::LogLevel level, std::string_view text)
{
    emit message(tr("Board: %1").arg(qstr(text)), level >= weft::LogLevel::Warning);
}

void BoardWorker::runLoopback(const LoopbackParams &params)
{
    if (!m_board || m_loopback) {
        emit loopbackProgress(LoopbackReport{.summary = tr("The test could not start."), .finished = true});
        return;
    }
    m_loopback = LoopbackRun{.params = params};

    // the edges come in as digital events
    if (!m_streaming) {
        const auto r = blocking([this] {
            return m_board->request(weft::StartStreams{.streams = weft::Streams::Digital});
        });
        if (!m_board)
            return;
        if (!r) {
            emit message(tr("Unable to start streaming: %1").arg(qstr(r.error().message)), true);
            m_loopback.reset();
            emit loopbackProgress(LoopbackReport{.summary = tr("The test could not start."), .finished = true});
            return;
        }
        m_loopback->startedStreams = true;
        m_streaming = true;
        emit streamingChanged(true);
    }
    startLoopbackPulse();
}

void BoardWorker::startLoopbackPulse()
{
    auto &lb = *m_loopback;
    auto &session = m_board->session();
    lb.riseUs.reset();
    lb.fallUs.reset();
    lb.sentUs = session.hostNowUs();
    lb.scheduledUs = session.hostToDeviceUs(lb.sentUs + LOOPBACK_LEAD_US);
    send(
        weft::PulseDigital{
            .pin = static_cast<uint8_t>(lb.params.outPin),
            .level = true,
            .durationUs = lb.params.pulseUs,
            .execAtUs = lb.scheduledUs.value_or(0),
        },
        LOOPBACK_TAG + static_cast<uint64_t>(lb.index));

    // wait intervalMs, but at least until the pulse has ended plus 20 ms slack for USB
    const int pulseWindowMs = static_cast<int>(LOOPBACK_LEAD_US / 1000 + lb.params.pulseUs / 1000) + 20;
    m_loopbackTimer->start(std::max(lb.params.intervalMs, pulseWindowMs));
}

void BoardWorker::finishLoopbackPulse()
{
    if (!m_loopback || !m_board)
        return;
    auto &lb = *m_loopback;
    if (lb.riseUs.has_value() && lb.fallUs.has_value()) {
        lb.captured++;
        if (lb.scheduledUs.has_value())
            lb.delayUs.append(static_cast<int64_t>(*lb.riseUs) - static_cast<int64_t>(*lb.scheduledUs));
        lb.widthErrorUs.append(static_cast<int64_t>(*lb.fallUs - *lb.riseUs) - lb.params.pulseUs);
    }
    lb.index++;

    const bool finished = lb.index >= lb.params.count;
    emit loopbackProgress(loopbackReport(finished));
    if (!finished) {
        startLoopbackPulse();
        return;
    }

    const bool stopStreaming = lb.startedStreams;
    m_loopback.reset();
    if (stopStreaming)
        stopStreams();
}

LoopbackReport BoardWorker::loopbackReport(bool finished) const
{
    const auto &lb = *m_loopback;
    LoopbackReport report;
    report.done = lb.index;
    report.total = lb.params.count;
    report.captured = lb.captured;
    report.finished = finished;
    report.summary = tr("Command → ACK round trip: %1\n"
                        "Input edge after the scheduled output time: %2\n"
                        "Pulse width error (measured − requested): %3\n"
                        "Captured %4 of %5 pulses.")
                         .arg(describe(lb.ackUs), describe(lb.delayUs), describe(lb.widthErrorUs))
                         .arg(lb.captured)
                         .arg(lb.index);
    if (finished && lb.captured == 0)
        report.summary += tr("\nNo edges came in. Is the jumper between GPIO %1 and GPIO %2 in place?")
                              .arg(lb.params.outPin)
                              .arg(lb.params.inPin);
    return report;
}

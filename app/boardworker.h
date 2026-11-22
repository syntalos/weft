/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QString>
#include <deque>
#include <memory>
#include <optional>
#include <utility>

#include <weft/weft.h>

#include "qserialtransport.h"

class QSerialPort;
class QTimer;

/// Tag of requests sent for a pin from the pin table, so replies can name the pin.
constexpr uint64_t pinTag(int gpio)
{
    return 0x10000u | static_cast<unsigned>(gpio);
}

/**
 * ADC samples from one or more blocks, ready for plotting.
 */
struct AnalogChunk {
    QList<int> channels{};          /// ADC channel of each column
    QList<double> times{};          /// device time of each row, in seconds
    QList<QList<quint16>> values{}; /// one list per column
};

/**
 * Link and session statistics, sent a few times per second while a board is connected.
 */
struct LinkStats {
    static constexpr int RTT_BIN_US = 50;
    static constexpr int RTT_BINS = 30; /// the last bin also counts everything slower

    std::optional<uint64_t> boardUptimeUs{}; /// the board's clock, once the offset to it is known
    std::optional<double> driftPpm{};        /// how much faster the board's clock runs than the host's
    std::optional<double> offsetJitterUs{};  /// scatter of single pings around the drift line
    int64_t bestRttUs{-1};
    size_t pingsAccepted{0};
    size_t pingsRejected{0};
    weft::SessionStats session{};
    QList<int> rttAccepted{}; /// round-trip histogram of pings the clock filter accepted
    QList<int> rttRejected{};
    double adcRowRate{0}; /// measured, in rows per second
};

struct LoopbackParams {
    int outPin{2};
    int inPin{3};
    int count{50};
    int intervalMs{20};
    uint32_t pulseUs{1000};
};

struct LoopbackReport {
    int done{0};
    int total{0};
    int captured{0};
    QString summary{};
    bool finished{false};
};

/**
 * Talks to a board in a thread of its own, so GUI load can not delay reading from the port
 * (which would spoil the clock synchronization).
 *
 * All public methods must run in the worker's thread, so call them via QMetaObject::invokeMethod().
 * Results come back as signals.
 */
class BoardWorker : public QObject, private weft::SessionHandler
{
    Q_OBJECT

public:
    explicit BoardWorker(QObject *parent = nullptr);
    ~BoardWorker() override;

    void open(const QString &portName);
    void close();
    void send(const weft::Command &command, uint64_t tag);
    void startStreams(uint16_t adcChannelMask, uint32_t adcPeriodNs);
    void stopStreams();
    void runLoopback(const LoopbackParams &params);
    void rebootToBootsel();

signals:
    void opened(const weft::BoardInfo &info);
    void closed(const QString &note);
    void message(const QString &text, bool problem);
    void streamingChanged(bool streaming);
    void digitalEvents(const QList<weft::DigitalEvent> &events);
    void analogData(const AnalogChunk &chunk);
    void digitalValue(int gpio, bool level);
    void analogValue(int channel, int value);
    void linkStats(const LinkStats &stats);
    void loopbackProgress(const LoopbackReport &report);

private:
    struct LoopbackRun {
        LoopbackParams params{};
        int index{0};
        bool startedStreams{false};
        int64_t sentUs{0};
        std::optional<uint64_t> scheduledUs{};
        std::optional<uint64_t> riseUs{};
        std::optional<uint64_t> fallUs{};
        QList<int64_t> ackUs{};
        QList<int64_t> delayUs{};
        QList<int64_t> widthErrorUs{};
        int captured{0};
    };

    /// run a blocking weft::Board call, keeping readIncoming() from competing for the data
    template<typename F>
    auto blocking(F &&call)
    {
        m_blocking = true;
        auto result = call();
        m_blocking = false;
        flushBatches();
        if (!m_portProblem.isEmpty())
            fail(std::exchange(m_portProblem, QString()));
        return result;
    }

    void readIncoming();
    void writePending();
    void sendPing();
    void publishStats();
    void portErrorOccurred();
    void flushBatches();
    void resetStats();
    void fail(const QString &problem);
    void closeQuietly(const QString &note);

    void startLoopbackPulse();
    void finishLoopbackPulse();
    LoopbackReport loopbackReport(bool finished) const;

    // weft::SessionHandler
    void onDigitalEvent(const weft::DigitalEvent &event) override;
    void onAdcBlock(const weft::AdcBlock &block) override;
    void onEventOverflow(uint32_t lostCount) override;
    void onReply(const weft::Reply &reply) override;
    void onClockSample(const weft::ClockSample &sample) override;
    void onPingExchange(int64_t rttUs, bool accepted) override;
    void onDeviceLog(weft::LogLevel level, std::string_view text) override;

    QSerialPort *m_port;
    QSerialTransport m_transport;
    std::unique_ptr<weft::Board> m_board;
    QTimer *m_pingTimer;
    QTimer *m_statsTimer;
    QTimer *m_loopbackTimer;

    bool m_blocking{false};
    bool m_streaming{false};
    QString m_portProblem;
    double m_pingPhase{0};

    QList<weft::DigitalEvent> m_events;
    AnalogChunk m_chunk;
    QList<int> m_rttAccepted;
    QList<int> m_rttRejected;
    QElapsedTimer m_rateClock;
    size_t m_rowsSinceStats{0};
    std::deque<weft::ClockSample> m_clockSamples; /// accepted pings of the drift window

    std::optional<LoopbackRun> m_loopback;
};

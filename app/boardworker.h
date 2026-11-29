/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QElapsedTimer>
#include <QList>
#include <QObject>
#include <QSerialPort>
#include <QString>
#include <memory>
#include <optional>
#include <string_view>

#include <weft/weft.h>

#include "linkdata.h"
#include "qserialtransport.h"

class QTimer;

struct LoopbackParams {
    int outPin{2};
    int inPin{3};
    int count{50};
    int intervalMs{20};
    uint32_t pulseUs{1000};
};

struct LoopbackReport {
    int done{0};
    QString summary{};
    bool finished{false};
};

/**
 * Talks to a board in its own thread, so GUI load does not delay reading from the port
 * (which would skew the clock sync).
 *
 * weft::Board is only used to connect, calibrate the clock and reset the board in close().
 * Otherwise, requests go through weft::Session::send() and their outcome arrives in onReply().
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
    void send(const weft::Command &command);
    /// send a CmdSetAdc to get the board's AdcTiming, answered with adcAnswered()
    void configureAdc(uint16_t channelMask, uint32_t periodNs);
    void startStreams(uint16_t adcChannelMask, uint32_t adcPeriodNs);
    void stopStreams();
    void runLoopback(const LoopbackParams &params);
    void rebootToBootsel();

signals:
    void opened(const weft::BoardInfo &info);
    void closed(const QString &note);
    void message(const QString &text, bool problem);
    /// emitted for every startStreams() and stopStreams() call, also if nothing changed
    void streamingChanged(bool streaming);
    void digitalEvents(const QList<weft::DigitalEvent> &events);
    void analogData(const AnalogChunk &chunk);
    void digitalValue(int gpio, bool level);
    void analogValue(int channel, int value);
    /// the board's answer to a CmdSetPinMode or CmdWritePwm, with pwmTiming for a PWM mode or a new freqHz
    void commandAnswered(const weft::Command &command, bool accepted, const std::optional<weft::PwmTiming> &pwmTiming);
    /// the board's answer to a CmdSetAdc, from configureAdc() or startStreams()
    void adcAnswered(const AdcAnswer &answer);
    void linkStats(const LinkStats &stats);
    void loopbackProgress(const LoopbackReport &report);

private:
    struct LoopbackRun {
        LoopbackParams params{};
        int index{0};
        bool startedStreams{false}; ///< runLoopback() started the digital stream, finishLoopbackPulse() stops it
        bool waitingForStreams{false};
        int64_t sentUs{0};
        std::optional<uint64_t> scheduledUs{};
        std::optional<uint64_t> riseUs{};
        std::optional<uint64_t> fallUs{};
        QList<int64_t> ackUs{};
        QList<int64_t> delayUs{};
        QList<int64_t> widthErrorUs{};
        int captured{0};
    };

    bool queue(const weft::Command &command, uint64_t tag = 0);
    void handleReply(const weft::Command &command, uint64_t tag, const weft::Result<weft::ReplyValue> &result);
    void streamsStarted(bool started);

    void readIncoming();
    void writePending();
    void serviceSession();
    void publishStats();
    void portErrorOccurred(QSerialPort::SerialPortError error);
    void flushBatches();
    void resetCounters();
    void fail(const QString &problem);
    void closePort(const QString &note);

    void startLoopbackPulse();
    void finishLoopbackPulse();
    LoopbackReport loopbackReport(bool finished) const;

    // weft::SessionHandler
    void onDigitalEvent(const weft::DigitalEvent &event) override;
    void onAdcBlock(const weft::AdcBlock &block) override;
    void onReply(const weft::Reply &reply) override;
    void onPingExchange(const weft::ClockSample &sample, bool accepted) override;
    void onDeviceLog(weft::LogLevel level, std::string_view text) override;

    QSerialPort *m_port;
    QSerialTransport m_transport;
    std::unique_ptr<weft::Board> m_board;
    QTimer *m_serviceTimer;
    QTimer *m_statsTimer;
    QTimer *m_loopbackTimer;

    bool m_streaming{false};
    bool m_writing{false}; ///< writePending() is running

    QList<weft::DigitalEvent> m_events;
    AnalogChunk m_chunk;
    QList<int> m_rttAccepted = QList<int>(LinkStats::RTT_BINS, 0);
    QList<int> m_rttRejected = QList<int>(LinkStats::RTT_BINS, 0);
    QElapsedTimer m_rateClock;
    size_t m_rowsSinceStats{0};
    // losses reported to the user so far
    uint64_t m_reportedDroppedBlocks{0};
    uint64_t m_reportedLostEvents{0};
    bool m_droppedCountSaturated{false}; ///< an AdcBlock::droppedBefore hit its maximum since the last report

    std::optional<LoopbackRun> m_loopback;
};

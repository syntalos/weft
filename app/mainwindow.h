/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QElapsedTimer>
#include <QMainWindow>
#include <QThread>
#include <optional>

#include <weft/weft.h>

#include "boardworker.h"

class QAction;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTimer;
class PinTable;
class RttHistogram;
class ScopeView;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

    /** Connect to the board at a serial port, e.g. one given on the command line. */
    void connectToPort(const QString &portName);

private:
    QWidget *createPinsPage();
    QWidget *createAnalogPage();
    QWidget *createEventsPage();
    QWidget *createLinkPage();
    QWidget *createLoopbackPage();

    void refreshPorts();
    void toggleConnection();
    void toggleStreaming();
    void rebootToBootsel();
    void startLoopback();
    void updateActions();
    uint32_t adcPeriodNs() const;
    void updateAdcInfo();
    void adcSettingsChanged();
    void sendAdcConfig();
    void adcAnswered(const AdcAnswer &answer);

    void boardOpened(const weft::BoardInfo &info);
    void boardClosed(const QString &note);
    void streamingChanged(bool streaming);
    void showMessage(const QString &text, bool problem);
    void showDigitalEvents(const QList<weft::DigitalEvent> &events);
    void showAnalogData(const AnalogChunk &chunk);
    void showLinkStats(const LinkStats &stats);
    void showLoopbackProgress(const LoopbackReport &report);

    /// run a call in the worker's thread
    template<typename F>
    void inWorker(F &&call)
    {
        QMetaObject::invokeMethod(m_worker, std::forward<F>(call), Qt::QueuedConnection);
    }

    QThread m_workerThread;
    BoardWorker *m_worker;

    std::optional<weft::BoardInfo> m_board;
    bool m_busy{false};
    bool m_streaming{false};
    bool m_loopbackRunning{false};
    bool m_adcRateValid{true};
    /// the board's answer to the last CmdSetAdc, see updateAdcInfo()
    std::optional<AdcAnswer> m_adcAnswer;
    QTimer *m_adcConfigTimer;
    qint64 m_eventCount{0};
    QElapsedTimer m_pinValueClock;

    QComboBox *m_portCombo;
    QAction *m_refreshAction;
    QAction *m_connectAction;
    QDoubleSpinBox *m_rateSpin;
    QAction *m_streamAction;
    QAction *m_bootselAction;
    QLabel *m_boardLabel;
    QLabel *m_streamLabel;

    PinTable *m_pinTable;
    ScopeView *m_scope;
    QLabel *m_adcInfoLabel;
    QPlainTextEdit *m_eventLog;
    QLabel *m_eventCountLabel;

    QLabel *m_uptimeLabel;
    QLabel *m_driftLabel;
    QLabel *m_jitterLabel;
    QLabel *m_rttLabel;
    QLabel *m_pingsLabel;
    QLabel *m_framesLabel;
    QLabel *m_eventsLabel;
    QLabel *m_blocksLabel;
    RttHistogram *m_rttHistogram;

    QSpinBox *m_lbOutPin;
    QSpinBox *m_lbInPin;
    QSpinBox *m_lbCount;
    QSpinBox *m_lbInterval;
    QSpinBox *m_lbPulse;
    QPushButton *m_lbStart;
    QProgressBar *m_lbProgress;
    QPlainTextEdit *m_lbResult;

    QPlainTextEdit *m_messages;
};

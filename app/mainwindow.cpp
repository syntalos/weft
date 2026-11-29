/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "mainwindow.h"

#include <QAction>
#include <QComboBox>
#include <QDateTime>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>
#include <algorithm>
#include <bit>
#include <cmath>

#include "pintable.h"
#include "plotutils.h"
#include "rtthistogram.h"
#include "scopeview.h"

namespace
{

constexpr int MAX_LOG_LINES = 5000;
constexpr int PIN_VALUE_INTERVAL_MS = 250;
// sendAdcConfig() runs once the ADC rate and analog pins have not changed for this long
constexpr int ADC_CONFIG_DELAY_MS = 300;
// upper end of the ADC rate field until a board reports its limit
constexpr double ADC_RATE_FIELD_MAX = 1e6;
const QString NO_VALUE = QStringLiteral("–");

/// on Windows, the description is not the USB product string, so only the USB IDs can match
weft::PortMatch matchPort(const QSerialPortInfo &port)
{
    return weft::matchPort(port.description().toStdString(), port.vendorIdentifier(), port.productIdentifier());
}

/// e.g. "2 h 05 min 13 s"
QString formatDuration(uint64_t us)
{
    const uint64_t s = us / 1000000;
    if (s < 3600)
        return QObject::tr("%1 min %2 s").arg(s / 60).arg(s % 60, 2, 10, QLatin1Char('0'));
    return QObject::tr("%1 h %2 min %3 s")
        .arg(s / 3600)
        .arg(s / 60 % 60, 2, 10, QLatin1Char('0'))
        .arg(s % 60, 2, 10, QLatin1Char('0'));
}

QLabel *valueLabel()
{
    auto *label = new QLabel(NO_VALUE);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return label;
}

} // namespace

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent),
      m_worker(new BoardWorker),
      m_adcConfigTimer(new QTimer(this))
{
    setWindowTitle(tr("Weft Workbench"));
    resize(1150, 800);

    m_worker->moveToThread(&m_workerThread);
    connect(&m_workerThread, &QThread::finished, m_worker, &QObject::deleteLater);
    connect(m_worker, &BoardWorker::opened, this, &MainWindow::boardOpened);
    connect(m_worker, &BoardWorker::closed, this, &MainWindow::boardClosed);
    connect(m_worker, &BoardWorker::message, this, &MainWindow::showMessage);
    connect(m_worker, &BoardWorker::streamingChanged, this, &MainWindow::streamingChanged);
    connect(m_worker, &BoardWorker::digitalEvents, this, &MainWindow::showDigitalEvents);
    connect(m_worker, &BoardWorker::analogData, this, &MainWindow::showAnalogData);
    connect(m_worker, &BoardWorker::linkStats, this, &MainWindow::showLinkStats);
    connect(m_worker, &BoardWorker::loopbackProgress, this, &MainWindow::showLoopbackProgress);
    connect(m_worker, &BoardWorker::adcAnswered, this, &MainWindow::adcAnswered);
    m_workerThread.setObjectName(QStringLiteral("BoardWorker"));
    m_workerThread.start(QThread::HighPriority);

    auto *toolbar = addToolBar(tr("Board"));
    toolbar->setMovable(false);
    toolbar->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_portCombo = new QComboBox;
    m_portCombo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    m_portCombo->setMinimumContentsLength(32);
    toolbar->addWidget(new QLabel(tr("Port ")));
    toolbar->addWidget(m_portCombo);
    m_refreshAction = toolbar->addAction(
        QIcon::fromTheme(QStringLiteral("view-refresh")),
        tr("Refresh"),
        this,
        &MainWindow::refreshPorts);
    m_connectAction = toolbar->addAction(tr("Connect"), this, &MainWindow::toggleConnection);
    toolbar->addSeparator();
    toolbar->addWidget(new QLabel(tr("ADC rate ")));
    m_rateSpin = new QDoubleSpinBox;
    // lowest rate whose period still fits into 32 bit of nanoseconds
    m_rateSpin->setRange(0.3, ADC_RATE_FIELD_MAX);
    m_rateSpin->setDecimals(1);
    m_rateSpin->setValue(1000);
    m_rateSpin->setSuffix(tr(" Hz"));
    m_rateSpin->setToolTip(tr("Sampling rate of each streamed analog channel"));
    toolbar->addWidget(m_rateSpin);
    m_streamAction = toolbar->addAction(tr("Start streaming"), this, &MainWindow::toggleStreaming);
    toolbar->addSeparator();
    m_bootselAction = toolbar->addAction(
        QIcon::fromTheme(QStringLiteral("system-reboot")),
        tr("Reboot to bootloader"),
        this,
        &MainWindow::rebootToBootsel);
    m_bootselAction->setToolTip(tr("Reboot the board into its USB bootloader, to flash new firmware"));
    connect(m_rateSpin, &QDoubleSpinBox::valueChanged, this, &MainWindow::adcSettingsChanged);
    m_adcConfigTimer->setSingleShot(true);
    m_adcConfigTimer->setInterval(ADC_CONFIG_DELAY_MS);
    connect(m_adcConfigTimer, &QTimer::timeout, this, &MainWindow::sendAdcConfig);

    auto *tabs = new QTabWidget;
    tabs->addTab(createPinsPage(), tr("Pins"));
    tabs->addTab(createAnalogPage(), tr("Analog"));
    tabs->addTab(createEventsPage(), tr("Events"));
    tabs->addTab(createLinkPage(), tr("Link"));
    tabs->addTab(createLoopbackPage(), tr("Loopback test"));
    setCentralWidget(tabs);

    m_messages = new QPlainTextEdit;
    m_messages->setReadOnly(true);
    m_messages->setMaximumBlockCount(MAX_LOG_LINES);
    auto *dock = new QDockWidget(tr("Messages"));
    dock->setObjectName(QStringLiteral("messages"));
    dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    dock->setWidget(m_messages);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
    resizeDocks({dock}, {150}, Qt::Vertical);

    m_boardLabel = new QLabel(tr("Not connected"));
    m_streamLabel = new QLabel;
    statusBar()->addWidget(m_boardLabel, 1);
    statusBar()->addPermanentWidget(m_streamLabel);

    m_pinValueClock.start();
    refreshPorts();
    updateActions();
    updateAdcInfo();
}

MainWindow::~MainWindow()
{
    // reset the board and close the port before the worker goes away
    QMetaObject::invokeMethod(
        m_worker,
        [worker = m_worker] {
            worker->close();
        },
        Qt::BlockingQueuedConnection);
    m_workerThread.quit();
    m_workerThread.wait();
}

QWidget *MainWindow::createPinsPage()
{
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);

    auto *pulseRow = new QHBoxLayout;
    auto *pulseSpin = new QSpinBox;
    pulseSpin->setRange(1, 10000000);
    pulseSpin->setValue(10000);
    pulseSpin->setSuffix(tr(" µs"));
    pulseRow->addWidget(new QLabel(tr("Pulse length")));
    pulseRow->addWidget(pulseSpin);
    pulseRow->addStretch();
    layout->addLayout(pulseRow);

    m_pinTable = new PinTable;
    m_pinTable->setPulseLength(static_cast<uint32_t>(pulseSpin->value()));
    layout->addWidget(m_pinTable);

    connect(pulseSpin, &QSpinBox::valueChanged, this, [this](int us) {
        m_pinTable->setPulseLength(static_cast<uint32_t>(us));
    });
    connect(m_pinTable, &PinTable::commandRequested, this, [this](const weft::Command &command) {
        inWorker([worker = m_worker, command] {
            worker->send(command);
        });
    });
    connect(m_pinTable, &PinTable::analogPinsChanged, this, &MainWindow::adcSettingsChanged);
    connect(m_worker, &BoardWorker::digitalValue, m_pinTable, &PinTable::showDigitalValue);
    connect(m_worker, &BoardWorker::analogValue, m_pinTable, &PinTable::showAnalogValue);
    connect(m_worker, &BoardWorker::commandAnswered, m_pinTable, &PinTable::commandAnswered);
    return page;
}

QWidget *MainWindow::createAnalogPage()
{
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);

    auto *row = new QHBoxLayout;
    auto *windowSpin = new QDoubleSpinBox;
    windowSpin->setRange(0.1, 60);
    windowSpin->setValue(2);
    windowSpin->setSuffix(tr(" s"));
    m_adcInfoLabel = new QLabel;
    m_adcInfoLabel->setWordWrap(true);
    row->addWidget(new QLabel(tr("Time window")));
    row->addWidget(windowSpin);
    row->addSpacing(16);
    row->addWidget(m_adcInfoLabel, 1);
    layout->addLayout(row);

    m_scope = new ScopeView;
    layout->addWidget(m_scope, 1);

    connect(windowSpin, &QDoubleSpinBox::valueChanged, m_scope, &ScopeView::setWindow);
    return page;
}

QWidget *MainWindow::createEventsPage()
{
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);

    auto *row = new QHBoxLayout;
    m_eventCountLabel = new QLabel;
    auto *clearButton = new QPushButton(QIcon::fromTheme(QStringLiteral("edit-clear")), tr("Clear"));
    row->addWidget(m_eventCountLabel, 1);
    row->addWidget(clearButton);
    layout->addLayout(row);

    m_eventLog = new QPlainTextEdit;
    m_eventLog->setReadOnly(true);
    m_eventLog->setPlaceholderText(tr("Edges on digital inputs show up here while the board is streaming."));
    m_eventLog->setMaximumBlockCount(MAX_LOG_LINES);
    m_eventLog->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    layout->addWidget(m_eventLog);

    connect(clearButton, &QPushButton::clicked, this, [this] {
        m_eventLog->clear();
        m_eventCount = 0;
        m_eventCountLabel->clear();
    });
    return page;
}

QWidget *MainWindow::createLinkPage()
{
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);

    auto *form = new QFormLayout;
    m_uptimeLabel = valueLabel();
    m_driftLabel = valueLabel();
    m_jitterLabel = valueLabel();
    m_rttLabel = valueLabel();
    m_pingsLabel = valueLabel();
    m_framesLabel = valueLabel();
    m_eventsLabel = valueLabel();
    m_blocksLabel = valueLabel();
    form->addRow(tr("Board uptime"), m_uptimeLabel);
    form->addRow(tr("Clock drift"), m_driftLabel);
    form->addRow(tr("Offset jitter"), m_jitterLabel);
    form->addRow(tr("Best round trip"), m_rttLabel);
    form->addRow(tr("Pings"), m_pingsLabel);
    form->addRow(tr("Frames"), m_framesLabel);
    form->addRow(tr("Digital events"), m_eventsLabel);
    form->addRow(tr("Analog blocks"), m_blocksLabel);
    layout->addLayout(form);

    m_rttHistogram = new RttHistogram;
    layout->addWidget(m_rttHistogram, 1);
    return page;
}

QWidget *MainWindow::createLoopbackPage()
{
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);

    auto *intro = new QLabel(
        tr("Connect two pins with a jumper wire. The test pulses the output pin and measures the pulses on the "
           "input pin, using the board's own timestamps. The output pin is set up as digital output, the input pin "
           "as input with pull-down."));
    intro->setWordWrap(true);
    layout->addWidget(intro);

    const auto spin = [](int min, int max, int value, const QString &suffix = {}) {
        auto *s = new QSpinBox;
        s->setRange(min, max);
        s->setValue(value);
        s->setSuffix(suffix);
        return s;
    };
    const LoopbackParams defaults;
    m_lbOutPin = spin(0, 47, defaults.outPin);
    m_lbInPin = spin(0, 47, defaults.inPin);
    m_lbCount = spin(1, 10000, defaults.count);
    m_lbInterval = spin(1, 10000, defaults.intervalMs, tr(" ms"));
    m_lbPulse = spin(1, 1000000, static_cast<int>(defaults.pulseUs), tr(" µs"));

    auto *form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::FieldsStayAtSizeHint);
    form->addRow(tr("Output pin"), m_lbOutPin);
    form->addRow(tr("Input pin"), m_lbInPin);
    form->addRow(tr("Pulses"), m_lbCount);
    form->addRow(tr("Interval"), m_lbInterval);
    form->addRow(tr("Pulse length"), m_lbPulse);
    layout->addLayout(form);

    auto *row = new QHBoxLayout;
    m_lbStart = new QPushButton(QIcon::fromTheme(QStringLiteral("media-playback-start")), tr("Run test"));
    m_lbProgress = new QProgressBar;
    row->addWidget(m_lbStart);
    row->addWidget(m_lbProgress, 1);
    layout->addLayout(row);

    m_lbResult = new QPlainTextEdit;
    m_lbResult->setReadOnly(true);
    layout->addWidget(m_lbResult, 1);

    connect(m_lbStart, &QPushButton::clicked, this, &MainWindow::startLoopback);
    return page;
}

void MainWindow::refreshPorts()
{
    const QString current = m_portCombo->currentData().toString();
    auto ports = QSerialPortInfo::availablePorts();
    std::ranges::stable_sort(ports, [](const QSerialPortInfo &a, const QSerialPortInfo &b) {
        return matchPort(a) > matchPort(b);
    });

    m_portCombo->clear();
    for (const auto &port : ports) {
        QString label = port.portName();
        if (!port.description().isEmpty())
            label += QStringLiteral(" – ") + port.description();
        if (!port.serialNumber().isEmpty())
            label += QStringLiteral(" (%1)").arg(port.serialNumber());
        m_portCombo->addItem(label, port.portName());
    }
    m_portCombo->setPlaceholderText(tr("No serial ports found"));
    if (const int index = m_portCombo->findData(current); index >= 0)
        m_portCombo->setCurrentIndex(index);
}

void MainWindow::connectToPort(const QString &portName)
{
    if (m_board.has_value() || m_busy || portName.isEmpty())
        return;
    m_busy = true;
    updateActions();
    showMessage(tr("Connecting to %1…").arg(portName), false);
    inWorker([worker = m_worker, portName] {
        worker->open(portName);
    });
}

void MainWindow::toggleConnection()
{
    if (!m_board.has_value()) {
        connectToPort(m_portCombo->currentData().toString());
        return;
    }
    m_busy = true;
    updateActions();
    inWorker([worker = m_worker] {
        worker->close();
    });
}

void MainWindow::toggleStreaming()
{
    if (!m_board.has_value() || m_busy)
        return;
    if (m_streaming) {
        m_busy = true;
        updateActions();
        inWorker([worker = m_worker] {
            worker->stopStreams();
        });
        return;
    }

    const uint16_t mask = m_pinTable->analogChannelMask();
    const uint32_t periodNs = adcPeriodNs();
    QStringList names;
    for (unsigned channel = 0; (mask >> channel) != 0; channel++) {
        if ((mask >> channel) & 1u)
            names.append(tr("ADC %1 (GPIO %2)").arg(channel).arg(m_board->adcBasePin + channel));
    }
    m_scope->setChannels(names);
    m_scope->clear();

    m_busy = true;
    updateActions();
    inWorker([worker = m_worker, mask, periodNs] {
        worker->startStreams(mask, periodNs);
    });
}

void MainWindow::rebootToBootsel()
{
    const auto answer = QMessageBox::question(
        this,
        tr("Reboot to bootloader"),
        tr("Reboot the board into its USB bootloader? It then shows up as a USB drive (or for picotool) to "
           "flash new firmware, and is disconnected here."));
    if (answer != QMessageBox::Yes)
        return;
    inWorker([worker = m_worker] {
        worker->rebootToBootsel();
    });
}

void MainWindow::startLoopback()
{
    if (!m_board.has_value() || m_loopbackRunning)
        return;
    const LoopbackParams params{
        .outPin = m_lbOutPin->value(),
        .inPin = m_lbInPin->value(),
        .count = m_lbCount->value(),
        .intervalMs = m_lbInterval->value(),
        .pulseUs = static_cast<uint32_t>(m_lbPulse->value()),
    };
    if (params.outPin == params.inPin) {
        showMessage(tr("The output and input pin must be different."), true);
        return;
    }

    // m_pinTable shows the new modes and sends their CmdSetPinMode, queued ahead of runLoopback()
    if (!m_pinTable->setPinMode(params.outPin, weft::PinMode::DigitalOut)) {
        showMessage(tr("GPIO %1 can not be a digital output on this board.").arg(params.outPin), true);
        return;
    }
    if (!m_pinTable->setPinMode(params.inPin, weft::PinMode::DigitalInPullDown)) {
        showMessage(tr("GPIO %1 can not be a digital input on this board.").arg(params.inPin), true);
        return;
    }

    m_loopbackRunning = true;
    m_lbProgress->setRange(0, params.count);
    m_lbProgress->setValue(0);
    m_lbResult->clear();
    updateActions();
    inWorker([worker = m_worker, params] {
        worker->runLoopback(params);
    });
}

void MainWindow::updateActions()
{
    const bool connected = m_board.has_value();
    const bool idle = connected && !m_busy && !m_loopbackRunning;
    m_portCombo->setEnabled(!connected && !m_busy);
    m_refreshAction->setEnabled(!connected && !m_busy);
    m_connectAction->setEnabled(!m_busy);
    m_connectAction->setText(connected ? tr("Disconnect") : tr("Connect"));
    m_connectAction->setIcon(
        QIcon::fromTheme(connected ? QStringLiteral("network-disconnect") : QStringLiteral("network-connect")));
    m_streamAction->setEnabled(idle && (m_streaming || m_adcRateValid));
    m_streamAction->setText(m_streaming ? tr("Stop streaming") : tr("Start streaming"));
    m_streamAction->setIcon(
        QIcon::fromTheme(m_streaming ? QStringLiteral("media-playback-stop") : QStringLiteral("media-playback-start")));
    m_rateSpin->setEnabled(!m_streaming);
    m_bootselAction->setEnabled(idle);
    m_pinTable->setEnabled(connected && !m_busy);
    m_lbStart->setEnabled(idle);
    m_streamLabel->setText(m_streaming ? tr("Streaming") : (connected ? tr("Idle") : QString()));
}

uint32_t MainWindow::adcPeriodNs() const
{
    return static_cast<uint32_t>(std::lround(1e9 / m_rateSpin->value()));
}

void MainWindow::updateAdcInfo()
{
    const uint16_t mask = m_pinTable->analogChannelMask();
    const auto channelCount = std::popcount(mask);
    const weft::CmdSetAdc adc{.channelMask = mask, .periodNs = adcPeriodNs()};
    // analogChannelMask() is 0 without a board
    const auto valid = m_board.has_value() && channelCount > 0 ? weft::validate(adc, *m_board) : weft::Result<void>{};
    // m_adcAnswer only counts if it answers the current channel mask and period
    const bool answered = m_adcAnswer.has_value() && m_adcAnswer->channelMask == mask
                          && m_adcAnswer->requestedPeriodNs == adc.periodNs;
    m_adcRateValid = valid.has_value() && (!answered || m_adcAnswer->timing.has_value());
    updateActions();

    if (channelCount == 0) {
        m_adcInfoLabel->setText(
            tr("No pin is configured as analog input. Choose “analog input” as mode on the Pins page to stream it."));
        return;
    }
    if (!valid) {
        m_adcInfoLabel->setText(qstr(valid.error().message));
        return;
    }
    if (answered && !m_adcAnswer->timing.has_value()) {
        m_adcInfoLabel->setText(m_adcAnswer->timing.error());
        return;
    }
    QString text = tr("%1 channel(s), each sampled at %2 Hz.")
                       .arg(channelCount)
                       .arg(Plot::formatNumber(m_rateSpin->value(), m_rateSpin->decimals()));
    // not every rate is exact, the board samples at the closest one it can do
    if (answered) {
        const double exact = m_adcAnswer->timing->rateHz();
        if (std::abs(exact - m_rateSpin->value()) > exact * 1e-9)
            text += tr(" The board gets closest with %1 Hz.").arg(Plot::formatNumber(exact, 4));
    }
    m_adcInfoLabel->setText(text);
}

void MainWindow::adcSettingsChanged()
{
    updateAdcInfo();
    m_adcConfigTimer->start();
}

void MainWindow::sendAdcConfig()
{
    // skip while streams start or run, startStreams() sends its own CmdSetAdc
    const uint16_t mask = m_pinTable->analogChannelMask();
    if (!m_board.has_value() || m_busy || m_streaming || mask == 0)
        return;
    const weft::CmdSetAdc adc{.channelMask = mask, .periodNs = adcPeriodNs()};
    if (!weft::validate(adc, *m_board))
        return;
    if (m_adcAnswer.has_value() && m_adcAnswer->channelMask == mask && m_adcAnswer->requestedPeriodNs == adc.periodNs)
        return;
    inWorker([worker = m_worker, adc] {
        worker->configureAdc(adc.channelMask, adc.periodNs);
    });
}

void MainWindow::adcAnswered(const AdcAnswer &answer)
{
    m_adcAnswer = answer;
    updateAdcInfo();
}

void MainWindow::boardOpened(const weft::BoardInfo &info)
{
    m_busy = false;
    m_board = info;
    m_adcAnswer.reset();
    m_pinTable->setBoard(info);
    if (info.adcMaxRate > 0)
        m_rateSpin->setMaximum(info.adcMaxRate);
    const QString description = tr("%1 · %2 · firmware %3 · protocol %4.%5 · serial number %6")
                                    .arg(
                                        qstr(info.boardName),
                                        qstr(weft::toString(info.chip)),
                                        qstr(info.firmwareVersion()))
                                    .arg(info.protoMajor)
                                    .arg(info.protoMinor)
                                    .arg(qstr(info.serialNumber()));
    m_boardLabel->setText(description);
    showMessage(tr("Connected: %1").arg(description), false);
    m_lbOutPin->setMaximum(static_cast<int>(info.gpioCount) - 1);
    m_lbInPin->setMaximum(static_cast<int>(info.gpioCount) - 1);
    updateActions();
    updateAdcInfo();
}

void MainWindow::boardClosed(const QString &note)
{
    m_busy = false;
    m_board.reset();
    m_adcAnswer.reset();
    m_loopbackRunning = false;
    m_pinTable->setBoard(std::nullopt);
    m_rateSpin->setMaximum(ADC_RATE_FIELD_MAX);
    m_boardLabel->setText(tr("Not connected"));
    if (!note.isEmpty())
        showMessage(note, false);
    refreshPorts();
    updateActions();
    updateAdcInfo();
}

void MainWindow::streamingChanged(bool streaming)
{
    m_busy = false;
    m_streaming = streaming;
    updateActions();
    // send the ADC changes made while streaming, sendAdcConfig() skips answered ones
    if (!streaming)
        m_adcConfigTimer->start();
}

void MainWindow::showMessage(const QString &text, bool problem)
{
    const QString time = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss"));
    if (problem)
        m_messages->appendHtml(
            QStringLiteral("<span style=\"color:#da4453\">%1  %2</span>").arg(time, text.toHtmlEscaped()));
    else
        m_messages->appendPlainText(QStringLiteral("%1  %2").arg(time, text));
}

void MainWindow::showDigitalEvents(const QList<weft::DigitalEvent> &events)
{
    m_pinTable->showDigitalEvents(events);

    QStringList lines;
    lines.reserve(events.size());
    for (const auto &ev : events) {
        QString line = QStringLiteral("%1 s   GPIO %2   %3")
                           .arg(Plot::formatNumber(static_cast<double>(ev.tDevUs) / 1e6, 6), 14)
                           .arg(ev.pin, 2)
                           .arg(ev.level ? tr("↑ high") : tr("↓ low"));
        switch (ev.kind) {
        case weft::DigitalEventKind::Edge:
            break;
        case weft::DigitalEventKind::Snapshot:
            line += tr("   (current level)");
            break;
        case weft::DigitalEventKind::Paused:
            line += tr("   (too many edges: not reported for a moment)");
            break;
        case weft::DigitalEventKind::Resumed:
            line += tr("   (reported again)");
            break;
        }
        if (ev.lostBefore)
            line += tr("   (events were lost before this one)");
        lines.append(line);
    }
    m_eventLog->appendPlainText(lines.join(QLatin1Char('\n')));
    m_eventCount += events.size();
    m_eventCountLabel->setText(tr("%1 events, times are device time since the board started").arg(m_eventCount));
}

void MainWindow::showAnalogData(const AnalogChunk &chunk)
{
    m_scope->append(chunk);

    // update the pin table only a few times per second
    if (m_pinValueClock.elapsed() < PIN_VALUE_INTERVAL_MS)
        return;
    m_pinValueClock.restart();
    for (qsizetype c = 0; c < chunk.channels.size(); c++) {
        if (!chunk.values[c].isEmpty())
            m_pinTable->showAnalogValue(chunk.channels[c], chunk.values[c].last());
    }
}

void MainWindow::showLinkStats(const LinkStats &stats)
{
    const auto &s = stats.session;
    const auto &clock = stats.clock;
    m_uptimeLabel->setText(stats.boardUptimeUs ? formatDuration(*stats.boardUptimeUs) : NO_VALUE);
    // driftPpm is unset until the clock exchanges span 2 s
    const auto drift = clock.estimate ? clock.estimate->driftPpm : std::nullopt;
    if (drift) {
        m_driftLabel->setText(tr("%1 ppm: the board's clock runs %2 by %3 ms per hour")
                                  .arg(Plot::formatNumber(*drift, 2))
                                  .arg(*drift >= 0 ? tr("fast") : tr("slow"))
                                  .arg(Plot::formatNumber(std::abs(*drift) * 3.6, 2)));
    } else {
        m_driftLabel->setText(tr("measuring…"));
    }
    m_jitterLabel->setText(
        clock.estimate ? tr("± %1 µs between single pings").arg(Plot::formatNumber(clock.estimate->jitterUs, 1))
                       : NO_VALUE);
    m_rttLabel->setText(clock.bestRttUs ? tr("%1 µs").arg(*clock.bestRttUs) : NO_VALUE);
    m_pingsLabel->setText(tr("%1 accepted by the clock filter, %2 rejected").arg(clock.accepted).arg(clock.rejected));
    m_framesLabel->setText(tr("%1 received; %2 CRC errors, %3 framing errors, %4 malformed, %5 unmatched replies")
                               .arg(s.framesReceived)
                               .arg(s.crcErrors)
                               .arg(s.framingErrors)
                               .arg(s.malformedMessages)
                               .arg(s.unmatchedReplies));
    m_eventsLabel->setText(tr("%1 received, %2 lost").arg(s.digitalEvents).arg(s.lostDigitalEvents));
    m_blocksLabel->setText(tr("%1 received, %2 dropped; %3 rows/s")
                               .arg(s.adcBlocks)
                               .arg(s.droppedAdcBlocks)
                               .arg(Plot::formatNumber(stats.adcRowRate, 1)));
    m_rttHistogram->setCounts(stats.rttAccepted, stats.rttRejected);
}

void MainWindow::showLoopbackProgress(const LoopbackReport &report)
{
    m_lbProgress->setValue(report.done);
    m_lbResult->setPlainText(report.summary);
    if (report.finished) {
        m_loopbackRunning = false;
        updateActions();
    }
}

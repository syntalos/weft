/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "pintable.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <cmath>

#include "plotutils.h"

namespace
{

// the ADC reference is the 3.3 V supply
constexpr double ADC_REFERENCE_V = 3.3;

QString levelText(bool level)
{
    return level ? QStringLiteral("<b>high</b>") : QStringLiteral("low");
}

QString dutyText(uint16_t duty)
{
    return QStringLiteral("%1 %").arg(Plot::formatNumber(duty * 100.0 / 65535.0, 1));
}

} // namespace

PinTable::PinTable(QWidget *parent)
    : QTableWidget(parent)
{
    setColumnCount(ColCount);
    setHorizontalHeaderLabels(
        {tr("GPIO"), tr("Mode"), tr("Edges"), tr("Debounce"), tr("PWM frequency"), tr("State"), tr("Control")});
    verticalHeader()->hide();
    horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    horizontalHeader()->setSectionResizeMode(ColControl, QHeaderView::Stretch);
    setSelectionMode(QAbstractItemView::NoSelection);
    setEditTriggers(QAbstractItemView::NoEditTriggers);
    setFocusPolicy(Qt::NoFocus);
}

void PinTable::setBoard(const std::optional<weft::BoardInfo> &board)
{
    m_board = board;
    m_rows.clear();
    clearContents();
    setRowCount(board.has_value() ? static_cast<int>(board->gpioCount) : 0);
    if (!board.has_value())
        return;

    for (int gpio = 0; gpio < rowCount(); gpio++) {
        Row row;
        auto *gpioItem = new QTableWidgetItem(QString::number(gpio));
        gpioItem->setTextAlignment(Qt::AlignCenter);
        setItem(gpio, ColGpio, gpioItem);

        row.mode = new QComboBox;
        row.edges = new QComboBox;
        row.debounce = new QSpinBox;
        row.pwmFreq = new QSpinBox;
        row.state = new QLabel;
        row.state->setTextFormat(Qt::RichText);
        row.state->setContentsMargins(4, 0, 4, 0);

        if (board->isReserved(static_cast<unsigned>(gpio))) {
            row.mode->addItem(tr("reserved by the board"));
            row.mode->setEnabled(false);
        } else {
            for (const auto mode :
                 {weft::PinMode::Unused,
                  weft::PinMode::DigitalIn,
                  weft::PinMode::DigitalInPullUp,
                  weft::PinMode::DigitalInPullDown,
                  weft::PinMode::DigitalOut,
                  weft::PinMode::Pwm,
                  weft::PinMode::AnalogIn}) {
                // e.g. analog inputs only on ADC pins, only outputs on the LED pin
                if (!board->supportsMode(static_cast<unsigned>(gpio), mode))
                    continue;
                row.mode->addItem(qstr(weft::toString(mode)), static_cast<int>(mode));
            }
        }

        row.edges->addItem(tr("both"), static_cast<int>(weft::Edges::Both));
        row.edges->addItem(tr("rising"), static_cast<int>(weft::Edges::Rising));
        row.edges->addItem(tr("falling"), static_cast<int>(weft::Edges::Falling));
        row.debounce->setRange(0, 1000000);
        row.debounce->setSuffix(tr(" µs"));
        const auto pwmRange = weft::pwmFrequencyRange(*board);
        row.pwmFreq->setRange(static_cast<int>(pwmRange.minHz), static_cast<int>(pwmRange.maxHz));
        row.pwmFreq->setValue(1000);
        row.pwmFreq->setSuffix(tr(" Hz"));

        setCellWidget(gpio, ColMode, row.mode);
        setCellWidget(gpio, ColEdges, row.edges);
        setCellWidget(gpio, ColDebounce, row.debounce);
        setCellWidget(gpio, ColPwmFreq, row.pwmFreq);
        setCellWidget(gpio, ColState, row.state);
        m_rows.append(row);
        showMode(gpio);

        connect(row.mode, &QComboBox::currentIndexChanged, this, [this, gpio] {
            modeChanged(gpio);
        });
        connect(row.edges, &QComboBox::currentIndexChanged, this, [this, gpio] {
            sendPinMode(gpio);
        });
        connect(row.debounce, &QSpinBox::editingFinished, this, [this, gpio] {
            sendPinMode(gpio);
        });
        connect(row.pwmFreq, &QSpinBox::editingFinished, this, [this, gpio] {
            sendPwm(gpio);
        });
    }
}

void PinTable::setPulseLength(uint32_t us)
{
    m_pulseUs = us;
}

uint16_t PinTable::analogChannelMask() const
{
    uint16_t mask = 0;
    if (!m_board.has_value())
        return mask;
    for (int gpio = 0; gpio < m_rows.size(); gpio++) {
        if (modeOf(gpio) == weft::PinMode::AnalogIn)
            mask |= static_cast<uint16_t>(1u << *m_board->adcChannelOfPin(static_cast<unsigned>(gpio)));
    }
    return mask;
}

bool PinTable::setPinMode(int gpio, weft::PinMode mode)
{
    if (gpio < 0 || gpio >= m_rows.size())
        return false;
    auto &row = m_rows[gpio];
    const int index = row.mode->findData(static_cast<int>(mode));
    if (index < 0)
        return false;
    {
        const QSignalBlocker blockMode(row.mode);
        const QSignalBlocker blockEdges(row.edges);
        row.mode->setCurrentIndex(index);
        row.edges->setCurrentIndex(row.edges->findData(static_cast<int>(weft::Edges::Both)));
        row.debounce->setValue(0);
    }
    modeChanged(gpio);
    return true;
}

void PinTable::commandAnswered(
    const weft::Command &command,
    bool accepted,
    const std::optional<weft::PwmTiming> &pwmTiming)
{
    int gpio = -1;
    if (const auto *c = std::get_if<weft::CmdSetPinMode>(&command)) {
        pinModeAnswered(*c, accepted);
        gpio = c->pin;
    } else if (const auto *c = std::get_if<weft::CmdWritePwm>(&command)) {
        pwmAnswered(*c, accepted);
        gpio = c->pin;
    }
    if (gpio >= 0 && pwmTiming.has_value())
        showPwmTiming(gpio, *pwmTiming);
}

void PinTable::showPwmTiming(int gpio, const weft::PwmTiming &timing)
{
    if (gpio >= m_rows.size())
        return;
    auto &row = m_rows[gpio];
    if (row.controlMode != weft::PinMode::Pwm)
        return;
    row.pwmFreq->setToolTip(tr("The board generates %1 Hz, with %2 duty steps.")
                                .arg(QString::number(timing.frequencyHz(), 'f', 3))
                                .arg(timing.dutySteps));
}

void PinTable::pinModeAnswered(const weft::CmdSetPinMode &command, bool accepted)
{
    const int gpio = command.pin;
    if (gpio >= m_rows.size())
        return;
    auto &row = m_rows[gpio];
    const auto mode = command.mode;
    if (accepted) {
        row.confirmedMode = mode;
        row.confirmedSetup = command;
        row.confirmedPwmFreqHz = command.pwmFreqHz;
        row.confirmedDuty = 0;
        // the board starts the new mode with its outputs off
        if (mode != row.controlMode)
            row.confirmedOutput = {};
        return;
    }

    // stale reply, the row shows another mode by now
    if (mode != row.controlMode)
        return;
    if (mode == row.confirmedMode) {
        // only edges or debounce time changed, restore the confirmed ones
        const QSignalBlocker blockEdges(row.edges);
        const QSignalBlocker blockDebounce(row.debounce);
        row.edges->setCurrentIndex(row.edges->findData(static_cast<int>(row.confirmedSetup.edges)));
        row.debounce->setValue(static_cast<int>(row.confirmedSetup.debounceUs));
        return;
    }

    // restore the confirmed mode, which the board kept along with its output state
    {
        const QSignalBlocker blocker(row.mode);
        row.mode->setCurrentIndex(row.mode->findData(static_cast<int>(row.confirmedMode)));
    }
    row.output = row.confirmedOutput;
    showMode(gpio);
    if (weft::isDigitalInput(row.confirmedMode))
        request(weft::CmdReadDigital{.pin = static_cast<uint8_t>(gpio)});
    emit analogPinsChanged();
}

void PinTable::pwmAnswered(const weft::CmdWritePwm &command, bool accepted)
{
    const int gpio = command.pin;
    if (gpio >= m_rows.size())
        return;
    auto &row = m_rows[gpio];
    if (accepted) {
        row.confirmedDuty = command.duty;
        if (command.freqHz != 0)
            row.confirmedPwmFreqHz = command.freqHz;
        return;
    }

    if (row.controlMode != weft::PinMode::Pwm || row.confirmedMode != weft::PinMode::Pwm)
        return;
    {
        const QSignalBlocker blocker(row.pwmFreq);
        row.pwmFreq->setValue(static_cast<int>(row.confirmedPwmFreqHz));
    }
    row.output.duty = row.confirmedDuty;
    rebuildControl(gpio);
}

weft::PinMode PinTable::modeOf(int gpio) const
{
    const QVariant data = m_rows[gpio].mode->currentData();
    return data.isValid() ? static_cast<weft::PinMode>(data.toInt()) : weft::PinMode::Unused;
}

void PinTable::request(const weft::Command &command)
{
    emit commandRequested(command);
}

void PinTable::modeChanged(int gpio)
{
    auto &row = m_rows[gpio];
    if (row.controlMode == row.confirmedMode)
        row.confirmedOutput = row.output;
    row.output = {};

    sendPinMode(gpio);
    showMode(gpio);
    if (weft::isDigitalInput(modeOf(gpio)))
        request(weft::CmdReadDigital{.pin = static_cast<uint8_t>(gpio)});
    emit analogPinsChanged();
}

void PinTable::showMode(int gpio)
{
    auto &row = m_rows[gpio];
    const auto mode = modeOf(gpio);
    row.controlMode = mode;
    row.edges->setEnabled(weft::isDigitalInput(mode));
    row.debounce->setEnabled(weft::isDigitalInput(mode));
    row.pwmFreq->setEnabled(mode == weft::PinMode::Pwm);
    if (mode != weft::PinMode::Pwm)
        row.pwmFreq->setToolTip({});
    row.state->clear();
    rebuildControl(gpio);
}

void PinTable::sendPinMode(int gpio)
{
    const auto &row = m_rows[gpio];
    request(
        weft::CmdSetPinMode{
            .pin = static_cast<uint8_t>(gpio),
            .mode = modeOf(gpio),
            .edges = static_cast<weft::Edges>(row.edges->currentData().toInt()),
            .reportInitial = false,
            .debounceUs = static_cast<uint32_t>(row.debounce->value()),
            .pwmFreqHz = static_cast<uint32_t>(row.pwmFreq->value()),
        });
}

void PinTable::sendPwm(int gpio)
{
    const auto &row = m_rows[gpio];
    request(
        weft::CmdWritePwm{
            .pin = static_cast<uint8_t>(gpio),
            .duty = row.output.duty,
            .freqHz = static_cast<uint32_t>(row.pwmFreq->value()),
        });
}

void PinTable::rebuildControl(int gpio)
{
    auto &row = m_rows[gpio];
    const auto mode = modeOf(gpio);
    const auto pin = static_cast<uint8_t>(gpio);

    auto *box = new QWidget;
    auto *layout = new QHBoxLayout(box);
    layout->setContentsMargins(2, 0, 2, 0);

    if (mode == weft::PinMode::DigitalOut) {
        row.state->setText(levelText(row.output.high));
        auto *toggle = new QPushButton(row.output.high ? tr("Set low") : tr("Set high"));
        toggle->setCheckable(true);
        toggle->setChecked(row.output.high);
        auto *pulse = new QPushButton(tr("Pulse"));
        pulse->setToolTip(tr("Pulse to the opposite level for the pulse length set above"));
        layout->addWidget(toggle);
        layout->addWidget(pulse);
        connect(toggle, &QPushButton::toggled, this, [this, gpio, pin, toggle](bool high) {
            m_rows[gpio].output.high = high;
            m_rows[gpio].state->setText(levelText(high));
            toggle->setText(high ? tr("Set low") : tr("Set high"));
            request(weft::CmdWriteDigital{.pin = pin, .level = high});
        });
        connect(pulse, &QPushButton::clicked, this, [this, gpio, pin] {
            request(weft::CmdPulseDigital{.pin = pin, .level = !m_rows[gpio].output.high, .durationUs = m_pulseUs});
        });
    } else if (mode == weft::PinMode::Pwm) {
        row.state->setText(dutyText(row.output.duty));
        auto *slider = new QSlider(Qt::Horizontal);
        slider->setRange(0, 1000);
        slider->setValue(static_cast<int>(std::lround(row.output.duty * 1000.0 / 65535.0)));
        slider->setToolTip(tr("Duty cycle"));
        layout->addWidget(slider);
        connect(slider, &QSlider::valueChanged, this, [this, gpio](int permille) {
            auto &r = m_rows[gpio];
            r.output.duty = static_cast<uint16_t>(std::lround(permille * 65535.0 / 1000.0));
            r.state->setText(dutyText(r.output.duty));
            sendPwm(gpio);
        });
    } else if (weft::isDigitalInput(mode)) {
        auto *read = new QPushButton(tr("Read"));
        layout->addWidget(read);
        connect(read, &QPushButton::clicked, this, [this, pin] {
            request(weft::CmdReadDigital{.pin = pin});
        });
    } else if (mode == weft::PinMode::AnalogIn) {
        // only offered for pins with an ADC channel
        const auto channel = static_cast<uint8_t>(*m_board->adcChannelOfPin(static_cast<unsigned>(gpio)));
        auto *read = new QPushButton(tr("Read"));
        read->setToolTip(tr("ADC channel %1").arg(channel));
        layout->addWidget(read);
        connect(read, &QPushButton::clicked, this, [this, channel] {
            request(weft::CmdReadAnalog{.channel = channel});
        });
    }
    layout->addStretch();
    setCellWidget(gpio, ColControl, box);
}

void PinTable::showDigitalEvents(const QList<weft::DigitalEvent> &events)
{
    for (const auto &ev : events) {
        if (ev.pin < m_rows.size() && weft::isDigitalInput(modeOf(ev.pin)))
            m_rows[ev.pin].state->setText(levelText(ev.level));
    }
}

void PinTable::showDigitalValue(int gpio, bool level)
{
    if (gpio >= 0 && gpio < m_rows.size())
        m_rows[gpio].state->setText(levelText(level));
}

void PinTable::showAnalogValue(int channel, int value)
{
    if (!m_board.has_value())
        return;
    const int gpio = static_cast<int>(m_board->adcBasePin) + channel;
    if (gpio < 0 || gpio >= m_rows.size() || modeOf(gpio) != weft::PinMode::AnalogIn)
        return;
    m_rows[gpio].state->setText(
        tr("%1 (%2 V)").arg(value).arg(Plot::formatNumber(value * ADC_REFERENCE_V / weft::ADC_FULL_SCALE, 3)));
}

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
#include <QSlider>
#include <QSpinBox>

#include "boardworker.h"
#include "plotutils.h"

namespace
{

// the ADC is 12 bits wide, with the supply voltage as reference
constexpr double ADC_REFERENCE_V = 3.3;
constexpr int ADC_FULL_SCALE = 4096;

bool isInput(weft::PinMode mode)
{
    return mode == weft::PinMode::DigitalIn || mode == weft::PinMode::DigitalInPullUp
           || mode == weft::PinMode::DigitalInPullDown;
}

QString levelText(bool level)
{
    return level ? QStringLiteral("<b>high</b>") : QStringLiteral("low");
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
                if (mode == weft::PinMode::AnalogIn && !board->adcChannelOfPin(static_cast<unsigned>(gpio)))
                    continue;
                row.mode->addItem(QString::fromUtf8(weft::toString(mode)), static_cast<int>(mode));
            }
        }

        row.edges->addItem(tr("both"), static_cast<int>(weft::Edges::Both));
        row.edges->addItem(tr("rising"), static_cast<int>(weft::Edges::Rising));
        row.edges->addItem(tr("falling"), static_cast<int>(weft::Edges::Falling));
        row.debounce->setRange(0, 1000000);
        row.debounce->setSuffix(tr(" µs"));
        row.pwmFreq->setRange(1, 10000000);
        row.pwmFreq->setValue(1000);
        row.pwmFreq->setSuffix(tr(" Hz"));
        for (auto *w : std::initializer_list<QWidget *>{row.edges, row.debounce, row.pwmFreq})
            w->setEnabled(false);

        setCellWidget(gpio, ColMode, row.mode);
        setCellWidget(gpio, ColEdges, row.edges);
        setCellWidget(gpio, ColDebounce, row.debounce);
        setCellWidget(gpio, ColPwmFreq, row.pwmFreq);
        setCellWidget(gpio, ColState, row.state);
        m_rows.append(row);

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
            const auto &r = m_rows[gpio];
            request(
                weft::WritePwm{
                    .pin = static_cast<uint8_t>(gpio),
                    .duty = r.duty,
                    .freqHz = static_cast<uint32_t>(r.pwmFreq->value())},
                gpio);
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
        if (modeOf(gpio) != weft::PinMode::AnalogIn)
            continue;
        if (const auto channel = m_board->adcChannelOfPin(static_cast<unsigned>(gpio)))
            mask |= static_cast<uint16_t>(1u << *channel);
    }
    return mask;
}

void PinTable::setPinMode(int gpio, weft::PinMode mode)
{
    if (gpio < 0 || gpio >= m_rows.size())
        return;
    auto *combo = m_rows[gpio].mode;
    const int index = combo->findData(static_cast<int>(mode));
    if (index < 0)
        return;
    if (combo->currentIndex() == index)
        sendPinMode(gpio); // make sure the board agrees
    else
        combo->setCurrentIndex(index);
}

weft::PinMode PinTable::modeOf(int gpio) const
{
    const QVariant data = m_rows[gpio].mode->currentData();
    return data.isValid() ? static_cast<weft::PinMode>(data.toInt()) : weft::PinMode::Unused;
}

void PinTable::request(const weft::Command &command, int gpio)
{
    emit commandRequested(command, pinTag(gpio));
}

void PinTable::modeChanged(int gpio)
{
    auto &row = m_rows[gpio];
    const auto mode = modeOf(gpio);
    row.edges->setEnabled(isInput(mode));
    row.debounce->setEnabled(isInput(mode));
    row.pwmFreq->setEnabled(mode == weft::PinMode::Pwm);
    row.outputHigh = false;
    row.duty = 0;
    row.state->clear();

    sendPinMode(gpio);
    rebuildControl(gpio);
    if (isInput(mode))
        request(weft::ReadDigital{.pin = static_cast<uint8_t>(gpio)}, gpio);
    emit analogPinsChanged();
}

void PinTable::sendPinMode(int gpio)
{
    const auto &row = m_rows[gpio];
    request(
        weft::SetPinMode{
            .pin = static_cast<uint8_t>(gpio),
            .mode = modeOf(gpio),
            .edges = static_cast<weft::Edges>(row.edges->currentData().toInt()),
            .reportInitial = false,
            .debounceUs = static_cast<uint32_t>(row.debounce->value()),
            .pwmFreqHz = static_cast<uint32_t>(row.pwmFreq->value()),
        },
        gpio);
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
        row.state->setText(levelText(false));
        auto *toggle = new QPushButton(tr("Set high"));
        toggle->setCheckable(true);
        auto *pulse = new QPushButton(tr("Pulse"));
        pulse->setToolTip(tr("Pulse to the opposite level for the pulse length set above"));
        layout->addWidget(toggle);
        layout->addWidget(pulse);
        connect(toggle, &QPushButton::toggled, this, [this, gpio, pin, toggle](bool high) {
            m_rows[gpio].outputHigh = high;
            m_rows[gpio].state->setText(levelText(high));
            toggle->setText(high ? tr("Set low") : tr("Set high"));
            request(weft::WriteDigital{.pin = pin, .level = high}, gpio);
        });
        connect(pulse, &QPushButton::clicked, this, [this, gpio, pin] {
            request(weft::PulseDigital{.pin = pin, .level = !m_rows[gpio].outputHigh, .durationUs = m_pulseUs}, gpio);
        });
    } else if (mode == weft::PinMode::Pwm) {
        row.state->setText(tr("0.0 %"));
        auto *slider = new QSlider(Qt::Horizontal);
        slider->setRange(0, 1000);
        slider->setToolTip(tr("Duty cycle"));
        layout->addWidget(slider);
        connect(slider, &QSlider::valueChanged, this, [this, gpio, pin](int permille) {
            auto &r = m_rows[gpio];
            r.duty = static_cast<uint16_t>(std::lround(permille * 65535.0 / 1000.0));
            r.state->setText(tr("%1 %").arg(Plot::formatNumber(permille / 10.0, 1)));
            request(weft::WritePwm{.pin = pin, .duty = r.duty}, gpio);
        });
    } else if (isInput(mode)) {
        auto *read = new QPushButton(tr("Read"));
        layout->addWidget(read);
        connect(read, &QPushButton::clicked, this, [this, gpio, pin] {
            request(weft::ReadDigital{.pin = pin}, gpio);
        });
    } else if (mode == weft::PinMode::AnalogIn) {
        const auto channel = m_board->adcChannelOfPin(static_cast<unsigned>(gpio));
        auto *read = new QPushButton(tr("Read"));
        read->setToolTip(tr("ADC channel %1").arg(channel.value_or(0)));
        layout->addWidget(read);
        connect(read, &QPushButton::clicked, this, [this, gpio, channel] {
            request(weft::ReadAnalog{.channel = static_cast<uint8_t>(channel.value_or(0))}, gpio);
        });
    }
    layout->addStretch();
    setCellWidget(gpio, ColControl, box);
}

void PinTable::showDigitalEvents(const QList<weft::DigitalEvent> &events)
{
    for (const auto &ev : events) {
        if (ev.pin < m_rows.size() && isInput(modeOf(ev.pin)))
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
        tr("%1 (%2 V)").arg(value).arg(Plot::formatNumber(value * ADC_REFERENCE_V / ADC_FULL_SCALE, 3)));
}

/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QTableWidget>
#include <optional>

#include <weft/weft.h>

class QComboBox;
class QLabel;
class QSpinBox;

/**
 * One row per GPIO: its mode and parameters, its state, and controls to drive it.
 *
 * Changes are sent to the board right away, through commandRequested().
 */
class PinTable : public QTableWidget
{
    Q_OBJECT

public:
    explicit PinTable(QWidget *parent = nullptr);

    /** Show the pins of a board, or none. All pins start out unused, as after a reset. */
    void setBoard(const std::optional<weft::BoardInfo> &board);

    void setPulseLength(uint32_t us);

    /** Bit mask of the ADC channels of all pins set to analog input. */
    uint16_t analogChannelMask() const;

    /** Change a pin's mode from outside the table, e.g. for the loopback test. */
    void setPinMode(int gpio, weft::PinMode mode);

    void showDigitalEvents(const QList<weft::DigitalEvent> &events);
    void showDigitalValue(int gpio, bool level);
    void showAnalogValue(int channel, int value);

signals:
    void commandRequested(const weft::Command &command);
    void analogPinsChanged();

private:
    enum Column {
        ColGpio,
        ColMode,
        ColEdges,
        ColDebounce,
        ColPwmFreq,
        ColState,
        ColControl,
        ColCount
    };

    struct OutputState {
        bool high{false};
        uint16_t duty{0};
    };

    struct Row {
        QComboBox *mode{nullptr};
        QComboBox *edges{nullptr};
        QSpinBox *debounce{nullptr};
        QSpinBox *pwmFreq{nullptr};
        QLabel *state{nullptr};
        OutputState output{};
    };

    weft::PinMode modeOf(int gpio) const;
    void modeChanged(int gpio);
    void sendPinMode(int gpio);
    void sendPwm(int gpio);
    void rebuildControl(int gpio);
    void request(const weft::Command &command);

    std::optional<weft::BoardInfo> m_board;
    QList<Row> m_rows;
    uint32_t m_pulseUs{10000};
};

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

    /**
     * Set the mode of @p gpio and send it to the board, with both edges reported and no debounce.
     * Used by the loopback test. False if @p gpio does not exist or can not have @p mode.
     */
    bool setPinMode(int gpio, weft::PinMode mode);

    /**
     * Handle the board's reply to a CmdSetPinMode or CmdWritePwm, other commands are ignored.
     * A rejected change is undone in the table, as the board keeps its previous settings.
     * @p pwmTiming is the PWM timing the board picked, if it reported one.
     */
    void commandAnswered(const weft::Command &command, bool accepted, const std::optional<weft::PwmTiming> &pwmTiming);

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
        weft::PinMode controlMode{weft::PinMode::Unused};   ///< the mode the row's controls are made for
        weft::PinMode confirmedMode{weft::PinMode::Unused}; ///< the mode the board accepted last
        weft::CmdSetPinMode confirmedSetup{};                  ///< the CmdSetPinMode the board accepted last
        uint32_t confirmedPwmFreqHz{0};
        uint16_t confirmedDuty{0};
        OutputState output{};
        OutputState confirmedOutput{}; ///< output of confirmedSetup.mode, restored if a new mode is rejected
    };

    void pinModeAnswered(const weft::CmdSetPinMode &command, bool accepted);
    void pwmAnswered(const weft::CmdWritePwm &command, bool accepted);
    void showPwmTiming(int gpio, const weft::PwmTiming &timing);
    weft::PinMode modeOf(int gpio) const;
    void modeChanged(int gpio);
    void showMode(int gpio);
    void sendPinMode(int gpio);
    void sendPwm(int gpio);
    void rebuildControl(int gpio);
    void request(const weft::Command &command);

    std::optional<weft::BoardInfo> m_board;
    QList<Row> m_rows;
    uint32_t m_pulseUs{10000};
};

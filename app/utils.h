/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <QString>
#include <cstdint>
#include <string_view>

class QDoubleSpinBox;
class QSpinBox;

/** Shown in place of a value that is not known (yet). */
inline const QString NO_VALUE = QStringLiteral("–");

/** A QString from UTF-8 text, such as the strings libweft returns. */
inline QString qstr(std::string_view s)
{
    return QString::fromUtf8(s.data(), static_cast<qsizetype>(s.size()));
}

/** A number for display, in the user's locale but without group separators. */
QString formatNumber(double value, int decimals);

/** A duration of @p us microseconds for display, e.g. "2 h 05 min 13 s". */
QString formatDuration(uint64_t us);

/** A PWM duty (0 to 65535) as fraction of the period, from 0 to 1. */
double dutyToFraction(uint16_t duty);

/** The PWM duty closest to @p fraction of the period, clamped to 0 to 1. */
uint16_t dutyFromFraction(double fraction);

/** A spin box with range, value and unit suffix set. */
QSpinBox *createSpinBox(int min, int max, int value, const QString &suffix = {});

/** Like createSpinBox(), for floating-point values. */
QDoubleSpinBox *createDoubleSpinBox(double min, double max, double value, const QString &suffix = {});

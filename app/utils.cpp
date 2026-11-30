/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "utils.h"

#include <QDoubleSpinBox>
#include <QLocale>
#include <QObject>
#include <QSpinBox>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{

constexpr double DUTY_MAX = std::numeric_limits<uint16_t>::max();

} // namespace

QString formatNumber(double value, int decimals)
{
    QLocale locale;
    locale.setNumberOptions(QLocale::OmitGroupSeparator);
    return locale.toString(value, 'f', decimals);
}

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

double dutyToFraction(uint16_t duty)
{
    return duty / DUTY_MAX;
}

uint16_t dutyFromFraction(double fraction)
{
    return static_cast<uint16_t>(std::lround(std::clamp(fraction, 0.0, 1.0) * DUTY_MAX));
}

QSpinBox *createSpinBox(int min, int max, int value, const QString &suffix)
{
    auto *spin = new QSpinBox;
    spin->setRange(min, max);
    spin->setValue(value);
    spin->setSuffix(suffix);
    return spin;
}

QDoubleSpinBox *createDoubleSpinBox(double min, double max, double value, const QString &suffix)
{
    auto *spin = new QDoubleSpinBox;
    spin->setRange(min, max);
    spin->setValue(value);
    spin->setSuffix(suffix);
    return spin;
}

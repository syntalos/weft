/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>

#include "weft/types.h"

namespace weft::detail
{

/// visitor made of lambdas, for std::visit
template<class... Ts>
struct Overloaded : Ts... {
    using Ts::operator()...;
};

inline Error makeError(ErrorKind kind, std::string message)
{
    return Error{.kind = kind, .deviceError = DeviceError::Ok, .message = std::move(message)};
}

/**
 * Offset of ping @p index within the 1 ms USB frame. Golden-ratio steps spread pings evenly
 * over the frame, see Session::sendPing().
 */
std::chrono::microseconds pingPhase(uint64_t index);

} // namespace weft::detail

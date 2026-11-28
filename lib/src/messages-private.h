/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <cstdint>
#include <string>

#include "weft/messages.h"
#include "weft-protocol.h"

namespace weft::detail
{

/** The wire message type a command is sent as. */
WeftMsgType wireTypeOf(const Command &command);

/** Name of a wire message type as in weft-protocol.h, e.g. "SET_PIN_MODE", or hex for unknown types. */
std::string wireName(uint8_t type);

} // namespace weft::detail

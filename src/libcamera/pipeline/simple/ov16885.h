/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Full-resolution OV16885 phase detection pixel correction
 */

#pragma once

#include <span>
#include <stdint.h>
#include <string_view>

namespace libcamera {

struct StreamConfiguration;

bool ov16885PdafMode(std::string_view model, const StreamConfiguration &input);
int ov16885InterpolatePdaf(std::span<uint8_t> plane);

} /* namespace libcamera */

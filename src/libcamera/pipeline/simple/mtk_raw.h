/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * In-place corrections on private MT6763 unpacked GRBG10 inputs
 */

#pragma once

#include <span>
#include <vector>

#include "libcamera/internal/software_isp/debayer_params.h"

namespace libcamera {

class FrameBuffer;
struct StreamConfiguration;

class MtkRaw
{
public:
	int configure(const StreamConfiguration &input, bool pdaf);
	int process(FrameBuffer &buffer, const DebayerParams &params);
	int correct(std::span<uint8_t> plane, const DebayerParams &params);

private:
	void prepare(const DebayerParams::LscLookupTable &lut);

	unsigned int width_ = 0;
	unsigned int height_ = 0;
	unsigned int stride_ = 0;
	bool pdaf_ = false;
	DebayerParams::LscLookupTable lut_ = DebayerParams::identityLscLut;
	std::vector<uint8_t> rows_;
};

} /* namespace libcamera */

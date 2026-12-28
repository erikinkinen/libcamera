/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MT6763 DIP controls for the simple pipeline
 */

#pragma once

#include <array>
#include <stdint.h>

#include <linux/v4l2-controls.h>

#include <libcamera/controls.h>

namespace libcamera {

struct DebayerParams;
class V4L2M2MConverter;

class MtkDip
{
public:
	/* MT6763 DIP UAPI. No device addresses or command descriptors. */
	static constexpr uint32_t kGammaCurve = V4L2_CID_USER_BASE + 0x2000;
	static constexpr uint32_t kColourMatrix = V4L2_CID_USER_BASE + 0x2001;
	using Curve = std::array<uint16_t, 145>;
	using ColourMatrix = std::array<uint16_t, 9>;

	static bool supported(const V4L2M2MConverter &converter);
	static bool supportsMatrix(const V4L2M2MConverter &converter);
	static ControlList controls(const DebayerParams &params, bool withMatrix);

private:
	static ColourMatrix matrix(const DebayerParams &params);
	static Curve curve(double gamma, double contrast);
};

} /* namespace libcamera */

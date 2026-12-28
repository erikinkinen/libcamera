/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Map the software IPA's linear gains and transfer function onto MT6763 DIP.
 */

#include "mtk_dip.h"

#include <algorithm>
#include <cmath>
#include <span>

#include "libcamera/internal/converter/converter_v4l2_m2m.h"
#include "libcamera/internal/software_isp/debayer_params.h"

namespace libcamera {

bool MtkDip::supported(const V4L2M2MConverter &converter)
{
	auto scalar = [&](uint32_t id, int maximum) {
		const auto *info = converter.controlInfo(id);
		return info && info->type == V4L2_CTRL_TYPE_INTEGER &&
		       !(info->flags & V4L2_CTRL_FLAG_READ_ONLY) && info->elems == 1 &&
		       info->minimum == 0 && info->maximum == maximum && info->step == 1;
	};
	const auto *curve = converter.controlInfo(kGammaCurve);
	return scalar(V4L2_CID_RED_BALANCE, 1023) &&
	       scalar(V4L2_CID_BLUE_BALANCE, 1023) &&
	       scalar(V4L2_CID_BLACK_LEVEL, 255) &&
	       curve && curve->type == V4L2_CTRL_TYPE_U16 &&
	       !(curve->flags & V4L2_CTRL_FLAG_READ_ONLY) &&
	       curve->elems == Curve{}.size() && curve->minimum == 0 &&
	       curve->maximum == 1023 && curve->step == 1;
}

bool MtkDip::supportsMatrix(const V4L2M2MConverter &converter)
{
	const auto *info = converter.controlInfo(kColourMatrix);
	return info && info->type == V4L2_CTRL_TYPE_U16 &&
	       !(info->flags & V4L2_CTRL_FLAG_READ_ONLY) &&
	       info->elems == ColourMatrix{}.size() && info->minimum == 0 &&
	       info->maximum == 8191 && info->step == 1;
}

MtkDip::ColourMatrix MtkDip::matrix(const DebayerParams &params)
{
	/* Signed Q9 in an unsigned control. Derive each diagonal from the
	 * rounded off-diagonal entries so that neutral colours stay neutral.
	 */
	constexpr int bias = 4096;
	constexpr int unity = 512;
	constexpr ColourMatrix identity{
		bias + unity, bias, bias,
		bias, bias + unity, bias,
		bias, bias, bias + unity
	};
	ColourMatrix encoded{};
	for (unsigned int row = 0; row < 3; ++row) {
		int diagonal = unity;
		for (unsigned int col = 0; col < 3; ++col) {
			if (col == row)
				continue;
			float value = params.combinedMatrix[row][col] * unity;
			if (!std::isfinite(value) || value < -bias || value >= bias)
				return identity;
			int quantized = std::lround(value);
			if (quantized >= bias)
				return identity;
			encoded[3 * row + col] = bias + quantized;
			diagonal -= quantized;
		}
		if (diagonal < -bias || diagonal >= bias)
			return identity;
		encoded[4 * row] = bias + diagonal;
	}
	return encoded;
}

MtkDip::Curve MtkDip::curve(double gamma, double contrast)
{
	/* Same contrast curve and gamma exponent as the CPU debayer. */
	if (!std::isfinite(gamma) || gamma <= 0)
		gamma = 1;
	if (!std::isfinite(contrast) || contrast < 0)
		contrast = 1;

	Curve values{};
	values.back() = 1023;
	for (unsigned int i = 1; i < values.size() - 1; ++i) {
		/* Non-uniform sampling gives the shadows the finest resolution. */
		unsigned int x = i < 64 ? i * 2 :
				 i < 96 ? 128 + (i - 64) * 4 :
				 i < 128 ? 256 + (i - 96) * 8 :
					   512 + (i - 128) * 32;
		double y = x / 1023.0;
		y = y < 0.5 ? 0.5 * std::pow(2 * y, contrast)
			    : 1 - 0.5 * std::pow(2 * (1 - y), contrast);

		/* Each encoded slope is six bits. Leave headroom to reach white. */
		int remaining = values.size() - 1 - i;
		int low = std::max<int>(values[i - 1], 1023 - 63 * remaining);
		int high = std::min<int>(values[i - 1] + 63, 1023);
		values[i] = std::clamp<int>(std::lround(1023 * std::pow(y, gamma)), low, high);
	}
	return values;
}

ControlList MtkDip::controls(const DebayerParams &params, bool withMatrix)
{
	/* The camera's grey-world IPA uses unity green and one black level. */
	auto gain = [](double value) -> int32_t {
		if (!std::isfinite(value))
			return 256;
		return std::lround(std::clamp(value, 0.0, 1023.0 / 256) * 256);
	};
	double black = params.blackLevel.g();
	if (!std::isfinite(black))
		black = 0;
	const Curve gamma = curve(params.gamma, params.contrastExp);
	ControlList ctrls;
	ctrls.set(V4L2_CID_RED_BALANCE, gain(params.gains.r()));
	ctrls.set(V4L2_CID_BLUE_BALANCE, gain(params.gains.b()));
	ctrls.set(V4L2_CID_BLACK_LEVEL, static_cast<int32_t>(
			  std::lround(std::clamp(black, 0.0, 255.0 / 1023) * 1023)));
	ctrls.set(kGammaCurve, std::span<const uint16_t>(gamma));
	if (withMatrix) {
		const ColourMatrix ccm = matrix(params);
		ctrls.set(kColourMatrix, std::span<const uint16_t>(ccm));
	}
	return ctrls;
}

} /* namespace libcamera */

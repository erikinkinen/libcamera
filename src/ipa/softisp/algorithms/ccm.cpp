/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2024-2026, Red Hat Inc.
 *
 * Color correction matrix
 */

#include "ccm.h"

#include <cerrno>
#include <cmath>

#include "libcamera/internal/matrix.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspCcm)

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	/* Informs the 'adjust' component that CCM is available to apply Saturation */
	context.ccmEnabled = true;

	if (tuningData.contains("gainMatrices")) {
		/*
		 * Some sensors are characterised by RGB gains at each reference
		 * light, including lights with similar colour temperatures.
		 * Gains and matrix coefficients share the green gain's scale.
		 */
		for (const ValueNode &entry : tuningData["gainMatrices"].asList()) {
			auto gains = entry["gains"].get<RGB<double>>();
			auto ccm = entry["ccm"].get<Matrix<float, 3, 3>>();
			if (!gains || !ccm)
				return -EINVAL;

			for (unsigned int i = 0; i < 3; ++i) {
				if (!std::isfinite((*gains)[i]) || (*gains)[i] <= 0)
					return -EINVAL;
				auto row = (*ccm)[i];
				double sum = row[0] + row[1] + row[2];
				if (!std::isfinite(sum) || std::abs(sum / gains->g() - 1) > 0.0001)
					return -EINVAL;
			}
			gainMatrices_.push_back({ gains->r() / gains->g(),
						  gains->b() / gains->g(),
						  *ccm * (1.0 / gains->g()) });
		}
		return gainMatrices_.empty() ? -EINVAL : 0;
	}

	return ccmAlgo_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	if (!gainMatrices_.empty())
		return 0;
	return ccmAlgo_.configure(context.activeState.ccm,
				  context.activeState.awb.automatic.colourTemperature);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Ccm::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	/* Nothing to do here, the ccm will be calculated in prepare() */
	if (frameContext.awb.autoEnabled || !gainMatrices_.empty())
		return;

	ccmAlgo_.queueRequest(context.activeState.ccm, frameContext.ccm, controls);
}

Matrix<float, 3, 3> Ccm::interpolate(const RGB<double> &gains) const
{
	/* Inverse-distance weighting in red/green and blue/green gain space.
	 * Use an exact match directly and avoid extrapolating beyond the
	 * measured coefficients for highly coloured scenes.
	 */
	Matrix<float, 3, 3> result;
	double total = 0;
	for (const auto &point : gainMatrices_) {
		double dr = gains.r() - point.red * gains.g();
		double db = gains.b() - point.blue * gains.g();
		double distance2 = dr * dr + db * db;
		if (distance2 < 1e-12)
			return point.matrix;
		double weight = 1.0 / distance2;
		result = result + point.matrix * weight;
		total += weight;
	}
	return result * (1.0 / total);
}

void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] DebayerParams *params)
{
	if (!gainMatrices_.empty())
		frameContext.ccm.ccm = interpolate(frameContext.awb.gains);
	else if (frameContext.awb.autoEnabled)
		ccmAlgo_.prepare(context.activeState.ccm, frameContext.ccm,
				 frame, frameContext.awb.colourTemperature);

	/*
	 * \todo: Split out combined matrix into individual parameters in
	 * DebayerParams and perform any pre-multiplication combination in the
	 * SoftISP component directly.
	 */
	context.activeState.combinedMatrix =
		frameContext.ccm.ccm * context.activeState.combinedMatrix;
}

void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const SwIspStats *stats,
		  ControlList &metadata)
{
	ccmAlgo_.process(frameContext.ccm, metadata);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */

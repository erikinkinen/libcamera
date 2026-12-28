/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas On Board
 *
 * Table-based Lsc implementation
 */
#pragma once

#include <vector>

#include <libcamera/base/log.h>

#include <libcamera/geometry.h>

#include "libcamera/internal/value_node.h"

#include "lsc_base.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(LscTable)

namespace ipa {

class LscTable : public LscImplementation
{
public:
	int parseLscData(const ValueNode &sets,
			 const LscDescriptor &descriptor) override;

	LscImplementation::ComponentsMap
	sampleForCrop(const Rectangle &cropRectangle,
		      std::span<const double> xPos,
		      std::span<const double> yPos) override;

private:
	int parseLscComponent(const ValueNode &yamlSet,
			      unsigned int ct, const LscDescriptor &descriptor);
	std::vector<float> parseTable(const ValueNode &tuningData,
					 const char *prop,
					 unsigned int numHSamples,
					 unsigned int numVSamples);

	LscImplementation::ComponentsMap lscData_;
	Size sensorSize_;
	Size grid_;
};

} /* namespace ipa */

} /* namespace libcamera */

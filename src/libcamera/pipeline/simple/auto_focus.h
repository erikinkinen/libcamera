/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Simple pipeline contrast autofocus
 */

#pragma once

#include <optional>
#include <stdint.h>

#include <libcamera/geometry.h>

#include "contrast_af.h"

namespace libcamera {

class CameraLens;
class ControlInfoMap;
class ControlList;
class FrameBuffer;
class Request;
struct StreamConfiguration;

namespace ipa::softisp {
struct PipelineConfig;
}

class SimpleAutoFocus
{
public:
	void init(CameraLens *lens, const ipa::softisp::PipelineConfig &config,
		  ControlInfoMap &controls);
	void configure(const StreamConfiguration *input, ControlInfoMap &controls);
	void start(const ControlList *controls);
	void process(FrameBuffer *buffer, Request *request, std::optional<int32_t> focusScore);
	void stop();

private:
	void updateControls(bool enable, ControlInfoMap &controls);
	void applyControls(const ControlList &controls);

	CameraLens *lens_ = nullptr;
	int infinity_ = 0;
	int macro_ = 0;
	uint16_t step_ = 0;
	Size size_;
	unsigned int stride_ = 0;
	bool raw10_ = false;
	FocusMetric metric_;
	std::optional<ContrastAf> focus_;
};

} /* namespace libcamera */

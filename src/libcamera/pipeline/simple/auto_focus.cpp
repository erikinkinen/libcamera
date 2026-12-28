/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Simple pipeline contrast autofocus
 */

#include "auto_focus.h"

#include <algorithm>
#include <chrono>
#include <thread>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/softisp_ipa_interface.h>

#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/request.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

void SimpleAutoFocus::init(CameraLens *lens, const ipa::softisp::PipelineConfig &config,
			   ControlInfoMap &controls)
{
	if (!lens || config.focusLens.empty() || lens->model() != config.focusLens ||
	    !config.focusStep || config.focusStep > config.focusMax)
		return;

	/* Only operate within a calibrated, non-zero range from the driver. */
	const auto &range = lens->controls().at(V4L2_CID_FOCUS_ABSOLUTE);
	infinity_ = range.min().get<int32_t>();
	macro_ = range.max().get<int32_t>();
	if (infinity_ <= 0 || infinity_ >= macro_ || macro_ > config.focusMax)
		return;

	lens_ = lens;
	step_ = config.focusStep;
	updateControls(true, controls);
}

void SimpleAutoFocus::configure(const StreamConfiguration *input, ControlInfoMap &controls)
{
	if (!lens_)
		return;

	stride_ = 0;
	raw10_ = input && input->pixelFormat == formats::SGRBG10;
	if (input && (input->pixelFormat == formats::SGRBG8 || raw10_)) {
		size_ = input->size;
		stride_ = input->stride;
	}
	updateControls(stride_ != 0, controls);
}

void SimpleAutoFocus::updateControls(bool enable, ControlInfoMap &controlInfo)
{
	/* SoftISP replaces the map on configure, except for raw-only streams. */
	ControlInfoMap::Map info(controlInfo.begin(), controlInfo.end());
	if (enable) {
		const ControlValue modes[] = { controls::AfModeContinuous };
		info.emplace(&controls::AfMode, ControlInfo(modes));
		info.emplace(&controls::AfPause,
			     ControlInfo(controls::AfPauseValues, controls::AfPauseResume));
	} else {
		info.erase(&controls::AfMode);
		info.erase(&controls::AfPause);
	}
	controlInfo = { std::move(info), controls::controls };
}

void SimpleAutoFocus::applyControls(const ControlList &ctrls)
{
	auto pause = ctrls.get(controls::AfPause);
	if (!pause)
		return;

	switch (*pause) {
	case controls::AfPauseImmediate:
		focus_->pause(false);
		break;
	case controls::AfPauseDeferred:
		focus_->pause(true);
		break;
	case controls::AfPauseResume:
		focus_->resume();
		break;
	}
}

void SimpleAutoFocus::start(const ControlList *ctrls)
{
	if (!stride_)
		return;

	int current = lens_->focusPosition();
	if (current < infinity_ || current > macro_)
		return;

	metric_ = {};
	focus_.emplace(infinity_, macro_, current, step_);
	if (ctrls)
		applyControls(*ctrls);
	LOG(SimplePipeline, Debug) << "Starting centre contrast scan";
}

void SimpleAutoFocus::process(FrameBuffer *buffer, Request *request,
			      std::optional<int32_t> focusScore)
{
	if (!focus_)
		return;

	bool scanning = focus_->scanning();
	applyControls(request->controls());
	if (raw10_)
		focus_->frameStart(buffer->metadata().timestamp);

	double score = -1;
	using Action = FocusMetric::Action;
	Action action = Action::Software;
	if (focus_->needsSample())
		action = metric_.select(focusScore.has_value());

	if (action == Action::Hardware) {
		score = *focusScore;
	} else if (action == Action::Restart) {
		int current = focus_->position();
		bool pausing = focus_->pausing();
		focus_.emplace(infinity_, macro_, current, step_);
		if (pausing)
			focus_->pause(true);
		LOG(SimplePipeline, Debug) << "Restarting focus with software gradients";
	} else if (action == Action::Software && focus_->needsSample() &&
	    buffer->planes().size() == 1 &&
	    buffer->metadata().planes().size() == 1) {
		DmaSyncer sync(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
		MappedFrameBuffer mapped(buffer, MappedFrameBuffer::MapFlag::Read);
		unsigned int used = buffer->metadata().planes()[0].bytesused;
		if (mapped.isValid() && used <= mapped.planes()[0].size())
			score = ContrastAf::contrast(mapped.planes()[0].first(used),
						     size_.width, size_.height,
						     stride_, raw10_);
	}

	/* Check the cached control even while paused or monitoring a scene. */
	int previous = focus_->position();
	int next = action == Action::Wait ? previous : focus_->advance(score);
	if (lens_->focusPosition() != previous ||
	    (previous != next && lens_->setFocusPosition(next))) {
		LOG(SimplePipeline, Warning) << "Stopping centre contrast scan";
		focus_.reset();
		request->_d()->metadata().set(controls::AfState, controls::AfStateFailed);
		return;
	}
	if (raw10_ && previous != next) {
		using namespace std::chrono;
		focus_->lensMoved(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
	}

	if (scanning && !focus_->scanning()) {
		LOG(SimplePipeline, Debug)
			<< "Centre contrast scan ended at step " << next - focus_->infinity();
	} else if (!scanning && focus_->scanning()) {
		LOG(SimplePipeline, Debug) << "Restarting centre contrast scan";
	}

	ControlList &metadata = request->_d()->metadata();
	metadata.set(controls::AfMode, controls::AfModeContinuous);
	metadata.set(controls::AfState,
		     focus_->scanning() ? controls::AfStateScanning :
		     focus_->focused() ? controls::AfStateFocused : controls::AfStateFailed);
	metadata.set(controls::AfPauseState,
		     focus_->paused() ? controls::AfPauseStatePaused :
		     focus_->pausing() ? controls::AfPauseStatePausing : controls::AfPauseStateRunning);
}

void SimpleAutoFocus::stop()
{
	if (!focus_)
		return;

	int position = focus_->position();
	int infinity = focus_->infinity();
	focus_.reset();

	/* Park only while the control still matches our last request. */
	while (position > infinity && lens_->focusPosition() == position) {
		position = std::max(infinity, position - step_);
		if (lens_->setFocusPosition(position))
			break;
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
}

} /* namespace libcamera */

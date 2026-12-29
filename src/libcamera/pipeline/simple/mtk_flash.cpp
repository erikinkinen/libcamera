/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Frame-synchronous OV16885 flash
 */

#include "mtk_flash.h"

#include <algorithm>
#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <sys/ioctl.h>
#include <utility>

#include <linux/videodev2.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/media_device.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/sysfs.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

namespace {

uint64_t monotonicNs()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		       std::chrono::steady_clock::now().time_since_epoch())
		.count();
}

} /* namespace */

MtkFlash::MtkFlash()
{
	start_.timeout.connect(this, &MtkFlash::fire);
	cutoff_.timeout.connect(this, &MtkFlash::extinguish);
}

MtkFlash::~MtkFlash()
{
	stop();
}

void MtkFlash::init(const MediaEntity *sensor, ControlInfoMap &controls)
{
	for (const MediaEntity *entity : sensor->ancillaryEntities()) {
		if (entity->function() == MEDIA_ENT_F_FLASH && !entity->deviceNode().empty()) {
			node_ = entity->deviceNode();
			led_ = sysfs::charDevPath(node_) + "/device/leds/" + entity->name();
			configure({ 2304, 1728 }, controls);
			return;
		}
	}
}

void MtkFlash::configure(const Size &sensor, ControlInfoMap &controlInfo)
{
	if (node_.empty())
		return;

	sensor_ = sensor;
	enabled_ = MtkFlashTiming::forMode(sensor).period != 0;
	ControlInfoMap::Map info(controlInfo.begin(), controlInfo.end());
	if (enabled_)
		info.emplace(&controls::draft::FlashTrigger, ControlInfo(false, true, false));
	else
		info.erase(&controls::draft::FlashTrigger);
	controlInfo = { std::move(info), controls::controls };
}

bool MtkFlash::get(uint32_t id, int value)
{
	struct v4l2_control ctrl{};
	ctrl.id = id;
	return !ioctl(fd_.get(), VIDIOC_G_CTRL, &ctrl) && ctrl.value == value;
}

bool MtkFlash::set(uint32_t id, int value)
{
	struct v4l2_control ctrl{};
	ctrl.id = id;
	ctrl.value = value;
	return !ioctl(fd_.get(), VIDIOC_S_CTRL, &ctrl) && ctrl.value == value;
}

bool MtkFlash::prepare()
{
	/*
	 * Opening the V4L2 subdevice detaches the sysfs trigger, and the
	 * cached mode control does not track a separate sysfs torch user.
	 * Check the LED belonging to this subdevice before opening it.
	 */
	std::string value;
	if (!(std::ifstream(led_ + "/brightness") >> value) || value != "0" ||
	    !(std::ifstream(led_ + "/flash_strobe") >> value) || value != "0" ||
	    !(std::ifstream(led_ + "/trigger") >> value) || value != "[none]")
		return false;

	fd_.reset(open(node_.c_str(), O_RDWR | O_CLOEXEC));
	if (!fd_.isValid() ||
	    !get(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_NONE) ||
	    !get(V4L2_CID_FLASH_STROBE_STATUS, 0)) {
		fd_.reset();
		return false;
	}

	return set(V4L2_CID_FLASH_TIMEOUT, 64000) &&
	       set(V4L2_CID_FLASH_INTENSITY, 50000) &&
	       set(V4L2_CID_FLASH_STROBE_SOURCE, V4L2_FLASH_STROBE_SOURCE_SOFTWARE) &&
	       set(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_FLASH) &&
	       get(V4L2_CID_FLASH_TIMEOUT, 64000) && get(V4L2_CID_FLASH_INTENSITY, 50000) &&
	       get(V4L2_CID_FLASH_STROBE_SOURCE, V4L2_FLASH_STROBE_SOURCE_SOFTWARE);
}

void MtkFlash::frameStart(Request *request, uint32_t sequence, uint64_t timestamp)
{
	if (!enabled_ || failed_)
		return;

	uint64_t previous = std::exchange(lastTime_, timestamp);
	if (target_) {
		if (*target_ == sequence) {
			targetTime_ = timestamp;
			/* A late timer must never illuminate the following frame. */
			if (start_.isRunning()) {
				extinguish();
				failed_ = true;
			}
		}
		return;
	}

	if (!timestamp || !request->controls().get(controls::draft::FlashTrigger).value_or(false))
		return;

	if (timestamp < nextAllowed_ || cutoff_.isRunning()) {
		failed_ = true;
		return;
	}

	/*
	 * Full-resolution DIP conversion can take several sensor periods.
	 * Recycle internal frames while it catches up. Only arm after two
	 * consecutive starts one sensor period apart, so a stopped capture
	 * queue cannot consume the one pulse.
	 */
	uint64_t interval = timestamp - previous;
	if (sensor_ == Size(4608, 3456) && (interval < 65000000 || interval > 68000000))
		return;

	if (!fd_.isValid() && !prepare()) {
		extinguish();
		failed_ = true;
		return;
	}

	uint64_t now = monotonicNs();
	if (now < timestamp || now - timestamp > 5000000)
		return;

	waiting_ = 0;
	target_ = sequence + 1;
	targetTime_ = 0;
	pulseStart_ = 0;
	pulseEnd_ = 0;
	timing_ = MtkFlashTiming::forMode(sensor_, interval);
	deadline_ = timestamp + timing_.period;
	if (timing_.delay)
		start_.start(std::chrono::steady_clock::time_point(
			std::chrono::nanoseconds(timestamp + timing_.delay)));
	else
		fire();
}

void MtkFlash::fire()
{
	uint64_t now = monotonicNs();
	if (!target_ || !fd_.isValid() || now >= deadline_) {
		extinguish();
		failed_ = true;
		return;
	}

	nextAllowed_ = now + 1000000000;
	if (!set(V4L2_CID_FLASH_STROBE) || !get(V4L2_CID_FLASH_STROBE_STATUS, 1)) {
		extinguish();
		failed_ = true;
		return;
	}

	/* Bound the confirmed interval conservatively on both sides of the ioctl. */
	pulseStart_ = monotonicNs();
	pulseEnd_ = now + timing_.duration;
	cutoff_.start(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(pulseEnd_)));
}

bool MtkFlash::accept(Request *request, uint32_t sequence)
{
	if (!enabled_)
		return true;

	bool trigger = request->controls().get(controls::draft::FlashTrigger).value_or(false);
	bool fired = trigger && target_ && *target_ == sequence &&
		     MtkFlashTiming::covers(pulseStart_, pulseEnd_, targetTime_);
	if (trigger && target_ && *target_ == sequence)
		LOG(SimplePipeline, Debug) << "Flash timing " << pulseStart_ << " "
					   << targetTime_ << " " << pulseEnd_;

	/* Recycle early internal frames, with a bound if events stop arriving. */
	if (trigger && !failed_ && !fired && ++waiting_ <= (sensor_ == Size(4608, 3456) ? 8U : 3U) &&
	    (!target_ || static_cast<int32_t>(*target_ - sequence) > 0))
		return false;

	request->_d()->metadata().set(controls::draft::FlashFired, fired);
	if (trigger && !fired && !cutoff_.isRunning())
		extinguish();
	target_.reset();
	failed_ = false;
	waiting_ = 0;
	return true;
}

void MtkFlash::extinguish()
{
	start_.stop();
	cutoff_.stop();
	if (!fd_.isValid())
		return;

	pulseEnd_ = std::min(pulseEnd_, monotonicNs());
	set(V4L2_CID_FLASH_STROBE_STOP);
	if (!set(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_NONE) ||
	    !get(V4L2_CID_FLASH_STROBE_STATUS, 0))
		LOG(SimplePipeline, Error) << "Failed to confirm flash shutdown";
	fd_.reset();
}

void MtkFlash::stop()
{
	extinguish();
	lastTime_ = 0;
	target_.reset();
	failed_ = false;
	waiting_ = 0;
}

} /* namespace libcamera */

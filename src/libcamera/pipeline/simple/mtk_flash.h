/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Frame-synchronous OV16885 flash
 */

#pragma once

#include <optional>
#include <stdint.h>
#include <string>

#include <libcamera/base/timer.h>
#include <libcamera/base/unique_fd.h>

#include "mtk_flash_timing.h"

namespace libcamera {

class ControlInfoMap;
class MediaEntity;
class Request;

class MtkFlash
{
public:
	MtkFlash();
	~MtkFlash();

	void init(const MediaEntity *sensor, ControlInfoMap &controls);
	void configure(const Size &sensor, ControlInfoMap &controls);
	void frameStart(Request *request, uint32_t sequence, uint64_t timestamp);
	bool accept(Request *request, uint32_t sequence);
	void stop();

private:
	bool get(uint32_t id, int value);
	bool set(uint32_t id, int value = 0);
	bool prepare();
	void fire();
	void extinguish();

	std::string node_;
	std::string led_;
	Size sensor_;
	uint64_t lastTime_ = 0;
	MtkFlashTiming timing_{};
	Timer start_;
	uint64_t deadline_ = 0;
	uint64_t pulseStart_ = 0;
	uint64_t pulseEnd_ = 0;
	uint64_t targetTime_ = 0;
	UniqueFD fd_;
	Timer cutoff_;
	uint64_t nextAllowed_ = 0;
	std::optional<uint32_t> target_;
	bool enabled_ = false;
	bool failed_ = false;
	unsigned int waiting_ = 0;
};

} /* namespace libcamera */

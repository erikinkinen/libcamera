/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * OV16885 rolling shutter timing in monotonic nanoseconds.
 */

#pragma once

#include <stdint.h>

#include <libcamera/geometry.h>

namespace libcamera {

struct MtkFlashTiming {
	uint64_t delay;
	uint64_t duration;
	uint64_t period;

	static MtkFlashTiming forMode(const Size &sensor, uint64_t interval = 0)
	{
		/*
		 * Allow for the MT6370's 5–6 ms ramp. The OV16885 binned
		 * and cropped modes vary between 15 and 30 fps. For a steady
		 * 30 fps stream fire immediately. Otherwise leave enough of
		 * the 64 ms budget for a slow exposure. The full-resolution
		 * sensor has a fixed 66.64 ms period and a 60.48 ms readout.
		 */
		if (sensor == Size(2304, 1728) || sensor == Size(1920, 1080)) {
			if (interval >= 32000000 && interval <= 34000000)
				return { 0, 50000000, 33320000 };
			return { 22000000, 61000000, 33320000 };
		}
		if (sensor == Size(4608, 3456))
			return { 56000000, 63000000, 66640000 };
		return {};
	}

	/* Confirm illumination at the actual SOF. This does not certify uniformity. */
	static bool covers(uint64_t start, uint64_t end, uint64_t sof)
	{
		return start && sof >= start && sof < end;
	}
};

} /* namespace libcamera */

/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the simple pipeline's stream defaults and capture mode ranking.
 */

#include <algorithm>
#include <array>
#include <iostream>

#include <libcamera/stream.h>

#include "../../src/libcamera/pipeline/simple/mtk_flash_timing.h"
#include "../../src/libcamera/pipeline/simple/stream_preferences.h"

#include "test.h"

using namespace libcamera;

class SimpleStreamsTest : public Test
{
protected:
	int run() override
	{
		const Size preview{ 640, 480 };
		const SizeRange range({ 2, 2 }, { 1280, 960 }, 2, 2);
		if (simpleDefaultSize(StreamRole::Viewfinder, range, preview) != preview ||
		    simpleDefaultSize(StreamRole::VideoRecording, range, preview) != preview ||
		    simpleDefaultSize(StreamRole::StillCapture, range, preview) != range.max ||
		    simpleDefaultSize(StreamRole::Raw, range, preview) != range.max ||
		    simpleDefaultSize(StreamRole::Viewfinder, range, {}) != range.max ||
		    simpleDefaultSize(StreamRole::Viewfinder, range, { 641, 480 }) != range.max) {
			std::cerr << "Unexpected default stream size" << std::endl;
			return TestFail;
		}

		const Size wide{ 1920, 1080 };
		const Size binned{ 2304, 1728 };
		const Size front{ 2328, 1752 };
		const Size hd{ 1280, 720 };
		const Size preview43{ 1280, 960 };
		const Size full{ 4608, 3456 };
		for (Size mode : { wide, binned, full }) {
			for (uint64_t interval : { 0, 33320000, 66640000 }) {
				const auto timing = MtkFlashTiming::forMode(mode, interval);
				uint64_t start = timing.delay + 7000000;
				uint64_t end = timing.delay + timing.duration;
				if (timing.duration >= 64000000 ||
				    !timing.covers(start, end, timing.period) ||
				    (timing.delay && !timing.covers(start, end, 66640000)) ||
				    timing.covers(start, end, 2 * timing.period + 66640000) ||
				    timing.covers(start, end, 0) ||
				    timing.covers(0, end, timing.period) ||
				    timing.covers(start, timing.period, timing.period))
					return TestFail;
			}
		}
		if (MtkFlashTiming::forMode(front).period)
			return TestFail;

		if (simpleMtkDefault(StreamRole::Viewfinder, { wide, hd, preview43 }) != preview43 ||
		    simpleMtkDefault(StreamRole::VideoRecording, { front, preview43 }) != preview43 ||
		    simpleMtkDefault(StreamRole::StillCapture, { wide, full, binned }) != full ||
		    !simpleMtkDefault(StreamRole::Raw, { binned, preview43 }).isNull() ||
		    !simpleMtkDefault(StreamRole::Viewfinder, { wide, range }).isNull() ||
		    !simpleMtkDefault(StreamRole::VideoRecording, {}).isNull())
			return TestFail;
		if (!simpleMtkScaledCapture(wide, { wide, binned }).isNull() ||
		    !simpleMtkScaledCapture(wide, { wide, preview43 }).isNull() ||
		    !simpleMtkScaledCapture(front, { front, hd }).isNull() ||
		    !simpleMtkScaledCapture(wide, { range }).isNull() ||
		    !simpleMtkScaledCapture({ 4608, 3456 }, { preview43 }).isNull() ||
		    simpleMtkScaledCapture(wide, { wide, hd }) != hd ||
		    simpleMtkScaledCapture(binned, { binned, preview43 }) != preview43 ||
		    simpleMtkScaledCapture(front, { front, preview43 }) != preview43)
			return TestFail;
		StreamConfiguration output;
		output.size = wide;
		output.pixelFormat = formats::YUYV;
		if (!simpleRawConversion(output, 1, formats::SGRBG10, wide) ||
		    simpleRawConversion(output, 2, formats::SGRBG10, wide) ||
		    simpleRawConversion(output, 1, formats::SGRBG8, wide) ||
		    simpleRawConversion(output, 1, formats::SGRBG10_CSI2P, wide) ||
		    simpleRawConversion(output, 1, formats::SGRBG10, binned)) {
			std::cerr << "Unexpected RAW converter mode" << std::endl;
			return TestFail;
		}
		output.pixelFormat = formats::BGR888;
		if (simpleRawConversion(output, 1, formats::SGRBG10, wide))
			return TestFail;

		std::array<Size, 3> sizes{ wide, binned, Size{ 4608, 3456 } };
		auto pick = [&sizes](const Size &out, bool scale) {
			Size best = sizes.front();
			for (const Size &size : sizes)
				if (simplePreferCapture(size, best, out, scale, false))
					best = size;
			return best;
		};

		do {
			if (pick(preview, true) != binned || pick(range.max, true) != binned ||
			    pick(preview, false) != wide || pick({ 640, 360 }, true) != wide ||
			    pick({ 640, 400 }, true) != wide || pick({}, true) != wide ||
			    !simplePreferCapture(wide, wide, preview, true, true) ||
			    simplePreferCapture(wide, binned, preview, true, true)) {
				std::cerr << "Unexpected sensor mode preference" << std::endl;
				return TestFail;
			}
		} while (std::next_permutation(sizes.begin(), sizes.end()));

		return TestPass;
	}
};

TEST_REGISTER(SimpleStreamsTest)

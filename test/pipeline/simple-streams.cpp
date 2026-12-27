/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the simple pipeline's stream defaults and capture mode ranking.
 */

#include <algorithm>
#include <array>
#include <iostream>

#include <libcamera/stream.h>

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

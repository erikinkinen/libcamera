/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the simple pipeline's exposure statistics without the debayer.
 */

#include <iostream>
#include <unistd.h>

#include <libcamera/camera_manager.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/software_isp/swstats_cpu.h"

#include "test.h"

using namespace libcamera;

class RawStatsTest : public Test
{
protected:
	int run() override
	{
		CameraManager manager;
		SwStatsCpu meter(manager);
		StreamConfiguration cfg;
		cfg.pixelFormat = formats::SGRBG10;
		cfg.size = { 640, 480 };
		cfg.stride = cfg.size.width * 2 + 8;
		cfg.frameSize = cfg.stride * cfg.size.height;
		if (!meter.isValid() || meter.configure(cfg))
			return TestFail;
		meter.setWindow(Rectangle(cfg.size));

		SharedMem pixels("raw10-test", cfg.frameSize);
		if (!pixels)
			return TestFail;
		FrameBuffer::Plane planes[] = { { pixels.fd(), 0, cfg.frameSize } };
		FrameBuffer input(planes);
		MappedFrameBuffer mapped(&input, MappedFrameBuffer::MapFlag::Read);
		if (!mapped.isValid())
			return TestFail;

		for (unsigned int frame = 0; frame < 16; frame++) {
			/* Repeat with partial edge groups in the bounded sensor grid. */
			if (frame == 8) {
				if (meter.configure(cfg, 1, { 37, 22 }))
					return TestFail;
				meter.setWindow(Rectangle(cfg.size));
			}
			/* The second measured frame clips red and sets unused bits. */
			const unsigned int r = frame % 8 < 4 ? 180 : 255;
			const unsigned int padding = frame % 8 < 4 ? 0 : 0xfc00;
			const unsigned int g = 96;
			const unsigned int b = 50;
			for (unsigned int y = 0; y < cfg.size.height; y++) {
				auto row = reinterpret_cast<uint16_t *>(pixels.mem().data() + y * cfg.stride);
				for (unsigned int x = 0; x < cfg.size.width; x += 2) {
					row[x] = padding | ((y % 2 ? b : g) << 2);
					row[x + 1] = padding | ((y % 2 ? g : r) << 2);
				}
			}

			meter.processFrame(frame, 0, mapped);
			SwIspStats stats{};
			if (pread(meter.getStatsFD().get(), &stats, sizeof(stats), 0) != sizeof(stats) ||
			    stats.valid != (frame % 4 == 0))
				return TestFail;
			if (!stats.valid)
				continue;

			/* One sample per 4x4 block, including clipping in the AE histogram. */
			const unsigned int samples = cfg.size.width * cfg.size.height / 16;
			const unsigned int unclipped = frame % 8 == 0 ? samples : 0;
			SwIspStats::Histogram expected{};
			expected[(r * 77 + g * 150 + b * 29) / 1024] = samples;
			if (stats.yHistogram != expected || stats.numPixels_ != unclipped ||
			    stats.sum_.r() != unclipped * r || stats.sum_.g() != unclipped * g ||
			    stats.sum_.b() != unclipped * b) {
				std::cerr << "Unexpected GRBG10 statistics for frame " << frame << std::endl;
				return TestFail;
			}
		}

		return TestPass;
	}
};

TEST_REGISTER(RawStatsTest)

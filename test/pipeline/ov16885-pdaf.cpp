/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the full-array OV16885 blue phase sites and geometry guards.
 */

#include <errno.h>
#include <iostream>

#include <libcamera/formats.h>
#include <libcamera/stream.h>

#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/shared_mem_object.h"

#include "../../src/libcamera/pipeline/simple/mtk_raw.h"
#include "../../src/libcamera/pipeline/simple/ov16885.h"

#include "test.h"

using namespace libcamera;

class Ov16885PdafTest : public Test
{
	static bool phase(unsigned int x, unsigned int y)
	{
		return (x % 16 == 10 && (y % 16 == 1 || y % 16 == 5)) ||
		       (x % 16 == 2 && (y % 16 == 9 || y % 16 == 13));
	}

	static unsigned int sample(unsigned int x, unsigned int y)
	{
		return phase(x, y) ? 0 : (x * 3 + x / 4 + y * 17) % 1024;
	}

protected:
	int run() override
	{
		StreamConfiguration cfg;
		cfg.pixelFormat = formats::SGRBG10;
		cfg.size = { 4608, 3456 };
		cfg.stride = 9216;
		if (!ov16885PdafMode("ov16885", cfg) || ov16885PdafMode("s5k3p9", cfg))
			return TestFail;
		cfg.pixelFormat = formats::SGRBG10_CSI2P;
		if (ov16885PdafMode("ov16885", cfg))
			return TestFail;
		cfg.pixelFormat = formats::SGRBG10;
		cfg.stride += 2;
		if (ov16885PdafMode("ov16885", cfg))
			return TestFail;
		cfg.stride -= 2;
		cfg.size = { 2304, 1728 };
		if (ov16885PdafMode("ov16885", cfg))
			return TestFail;

		constexpr unsigned int bytes = 4608 * 3456 * 2;
		SharedMem pixels("pdaf-test", bytes + 1);
		if (!pixels)
			return TestFail;
		pixels.mem().back() = 0x5a;
		auto plane = pixels.mem().first(bytes);
		for (unsigned int i = 0; i < bytes / 2; i++) {
			unsigned int value = sample(i % 4608, i / 4608);
			plane[i * 2] = value & 0xff;
			plane[i * 2 + 1] = value >> 8;
		}

		/* A memfd maps but has no DMA-BUF sync. It must remain unchanged. */
		FrameBuffer::Plane planes[] = { { pixels.fd(), 0, bytes } };
		FrameBuffer input(planes);
		input._d()->metadata().planes()[0].bytesused = bytes;
		MtkRaw corrections;
		cfg.size = { 4608, 3456 };
		if (corrections.configure(cfg, true) || corrections.process(input, {}) != -ENOTTY ||
		    ov16885InterpolatePdaf(plane.first(bytes - 1)) != -EINVAL ||
		    plane[2 * (4608 + 10)] || ov16885InterpolatePdaf(plane) ||
		    pixels.mem().back() != 0x5a)
			return TestFail;

		for (unsigned int i = 0; i < bytes / 2; i++) {
			unsigned int x = i % 4608;
			unsigned int y = i / 4608;
			unsigned int value = plane[i * 2] | (plane[i * 2 + 1] << 8);
			unsigned int expected = sample(x, y);
			if (phase(x, y))
				expected = (sample(x - 2, y) + sample(x + 2, y) + 1) / 2;
			if (value != expected) {
				std::cerr << "Unexpected sample at " << x << "," << y << std::endl;
				return TestFail;
			}
		}

		return TestPass;
	}
};

TEST_REGISTER(Ov16885PdafTest)

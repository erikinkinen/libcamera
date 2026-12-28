/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Full-resolution OV16885 phase detection pixel correction
 */

#include "ov16885.h"

#include <errno.h>

#include <libcamera/formats.h>
#include <libcamera/stream.h>

namespace libcamera {

static constexpr Size fullSize{ 4608, 3456 };
static constexpr unsigned int stride = fullSize.width * 2;
static constexpr unsigned int frameBytes = stride * fullSize.height;

bool ov16885PdafMode(std::string_view model, const StreamConfiguration &input)
{
	return model == "ov16885" && input.pixelFormat == formats::SGRBG10 &&
	       input.size == fullSize && input.stride == stride;
}

int ov16885InterpolatePdaf(std::span<uint8_t> plane)
{
	if (plane.size() < frameBytes)
		return -EINVAL;

	/*
	 * In the stock sensor's full-array imgsensor_pd_info map, pairs occupy
	 * blue sites at (10,1), (10,5), (2,9), (2,13) per 16x16 GRBG block.
	 * The nearest blue sites two pixels away are never phase pixels.
	 */
	auto sample = [](const uint8_t *p) {
		return p[0] | ((p[1] & 3) << 8);
	};
	for (unsigned int y = 1; y < fullSize.height; y += 4) {
		uint8_t *row = plane.data() + y * stride;
		for (unsigned int x = (y & 8) ? 2 : 10; x < fullSize.width; x += 16) {
			uint8_t *p = row + x * 2;
			unsigned int blue = (sample(p - 4) + sample(p + 4) + 1) / 2;
			p[0] = blue & 0xff;
			p[1] = blue >> 8;
		}
	}

	return 0;
}

} /* namespace libcamera */

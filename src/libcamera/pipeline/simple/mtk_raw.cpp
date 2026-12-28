/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * In-place corrections on private MT6763 unpacked GRBG10 inputs
 */

#include "mtk_raw.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <sys/ioctl.h>

#if defined(__aarch64__) && defined(__ARM_NEON) && defined(__AARCH64EL__)
#include <arm_neon.h>
#endif

#include <linux/dma-buf.h>

#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>

#include "libcamera/internal/mapped_framebuffer.h"

#include "ov16885.h"

namespace libcamera {

int MtkRaw::configure(const StreamConfiguration &input, bool pdaf)
{
	if (input.pixelFormat != formats::SGRBG10 || !input.size.width || !input.size.height ||
	    input.size.width > input.stride / 2 || input.size.width > 4608 ||
	    input.size.height > 3456 || input.stride % 2 ||
	    (pdaf && !ov16885PdafMode("ov16885", input)))
		return -EINVAL;

	width_ = input.size.width;
	height_ = input.size.height;
	stride_ = input.stride;
	pdaf_ = pdaf;
	lut_ = DebayerParams::identityLscLut;
	rows_.clear();
	return 0;
}

static constexpr unsigned int grid = DebayerParams::kLscGridSize;

/* Sample at pixel centres, keeping seven fractional bits per coordinate. */
static unsigned int coordinate(unsigned int p, unsigned int length)
{
	return (2 * p + 1) * (grid - 1) * 64 / length;
}

void MtkRaw::prepare(const DebayerParams::LscLookupTable &lut)
{
	lut_ = lut;
	if (lut == DebayerParams::identityLscLut) {
		rows_.clear();
		return;
	}

	/* Cache only two Bayer phases per horizontal grid line. A complete
	 * gain image would consume another 16 MiB in full-resolution mode.
	 */
	rows_.resize(grid * 2 * width_);
	constexpr unsigned int channels[2][2] = { { 1, 0 }, { 2, 1 } };
	for (unsigned int row = 0; row < grid; ++row) {
		for (unsigned int parity = 0; parity < 2; ++parity) {
			uint8_t *dst = rows_.data() + (row * 2 + parity) * width_;
			for (unsigned int x = 0; x < width_; ++x) {
				unsigned int u = coordinate(x, width_);
				unsigned int f = u % 128;
				unsigned int i = (row * grid + u / 128) * 4 + channels[parity][x % 2];
				dst[x] = ((128 - f) * lut[i] + f * lut[i + 4] + 64) / 128;
			}
		}
	}
}

int MtkRaw::correct(std::span<uint8_t> plane, const DebayerParams &params)
{
	if (!stride_ || plane.size() / stride_ < height_)
		return -EINVAL;
	if (pdaf_) {
		int ret = ov16885InterpolatePdaf(plane);
		if (ret)
			return ret;
	}

	if (params.lscLut != lut_)
		prepare(params.lscLut);
	if (rows_.empty())
		return 0;

	/* Match the DIP pedestal. DIP will subtract it after this operation. */
	double level = params.blackLevel.g();
	unsigned int black = std::isfinite(level)
				     ? std::lround(std::clamp(level, 0.0, 255.0 / 1023) * 1023)
				     : 0;
	for (unsigned int y = 0; y < height_; ++y) {
		uint8_t *p = plane.data() + size_t(y) * stride_;
		unsigned int v = coordinate(y, height_);
		unsigned int f = v % 128;
		const uint8_t *top = rows_.data() + (v / 128 * 2 + y % 2) * width_;
		const uint8_t *bottom = top + 2 * width_;
		unsigned int x = 0;
#if defined(__aarch64__) && defined(__ARM_NEON) && defined(__AARCH64EL__)
		uint16x8_t base = vdupq_n_u16(black);
		uint16x8_t mask = vdupq_n_u16(1023);
		for (; x + 8 <= width_; x += 8, p += 16) {
			uint16x8_t raw = vandq_u16(vreinterpretq_u16_u8(vld1q_u8(p)), mask);
			uint16x8_t gain = vmull_u8(vld1_u8(top + x), vdup_n_u8(128 - f));
			gain = vmlal_u8(gain, vld1_u8(bottom + x), vdup_n_u8(f));
			/* Q13 gain fits a signed lane. Round the Q15 product. */
			int16x8_t value = vreinterpretq_s16_u16(vshlq_n_u16(vqsubq_u16(raw, base), 2));
			value = vqrdmulhq_s16(value, vreinterpretq_s16_u16(gain));
			raw = vminq_u16(mask, vaddq_u16(base, vreinterpretq_u16_s16(value)));
			vst1q_u8(p, vreinterpretq_u8_u16(raw));
		}
#endif
		for (; x < width_; ++x, p += 2) {
			unsigned int raw = (p[0] | p[1] << 8) & 1023;
			unsigned int gain = (128 - f) * top[x] + f * bottom[x];
			unsigned int signal = std::max(black, raw) - black;
			unsigned int value = std::min(1023U, black + ((signal * gain + 4096) >> 13));
			p[0] = value & 255;
			p[1] = value >> 8;
		}
	}
	return 0;
}

int MtkRaw::process(FrameBuffer &buffer, const DebayerParams &params)
{
	if (!pdaf_ && params.lscLut == DebayerParams::identityLscLut)
		return 0;
	if (!stride_ || buffer.request() || buffer.planes().size() != 1 ||
	    buffer.metadata().planes().size() != 1 ||
	    buffer.metadata().planes()[0].bytesused != size_t(stride_) * height_)
		return -EINVAL;
	MappedFrameBuffer mapped(&buffer, MappedFrameBuffer::MapFlag::ReadWrite);
	if (!mapped.isValid())
		return mapped.error();

	/* A failed CPU write handoff must prevent the next device queue. */
	auto sync = [fd = buffer.planes()[0].fd.get()](uint64_t step) {
		struct dma_buf_sync access = { .flags = step | DMA_BUF_SYNC_RW };
		int ret;
		do {
			ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &access);
		} while (ret && (errno == EINTR || errno == EAGAIN));
		return ret ? -errno : 0;
	};
	int ret = sync(DMA_BUF_SYNC_START);
	if (ret)
		return ret;

	ret = correct(mapped.planes().front(), params);
	int end = sync(DMA_BUF_SYNC_END);
	return ret ? ret : end;
}

} /* namespace libcamera */

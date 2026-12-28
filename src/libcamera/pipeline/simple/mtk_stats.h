/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Optional CAM_A statistics for MT6763 Bayer conversion
 */

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <span>
#include <stdint.h>
#include <vector>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

class MediaEntity;

class MtkStats
{
public:
	~MtkStats() { stop(); }

	struct Result {
		SwIspStats stats;
		std::optional<int32_t> focus;
	};
	static constexpr size_t kBytes = 16 * 16 * (5 + 16);
	static bool matches(const FrameMetadata &image, const FrameMetadata &metadata);
	static std::optional<Result> decode(std::span<const uint8_t> data,
					    std::span<const uint8_t> raw, const Size &size,
					    unsigned int stride, Size sensor = {});

	void configure(const Size &size, unsigned int stride, const Size &sensor);
	void start(const MediaEntity *image, unsigned int count);
	void stop();
	std::optional<Result> read(const FrameBuffer &image);

private:
	int prepare(unsigned int count);
	void ready(FrameBuffer *buffer);
	std::optional<Result> parse(FrameBuffer *buffer, const FrameBuffer &image);

	Size size_;
	Size sensor_;
	unsigned int stride_ = 0;
	std::unique_ptr<V4L2VideoDevice> device_;
	std::vector<std::unique_ptr<FrameBuffer>> buffers_;
	std::map<FrameBuffer *, MappedFrameBuffer> maps_;
	std::queue<FrameBuffer *> ready_;
	unsigned int accepted_ = 0;
	unsigned int missed_ = 0;
};

} /* namespace libcamera */

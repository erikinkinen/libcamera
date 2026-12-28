/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Optional CAM_A statistics for MT6763 Bayer conversion
 */

#include "mtk_stats.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdlib>

#include <libcamera/base/log.h>

#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/media_device.h"

#include "stream_preferences.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

bool MtkStats::matches(const FrameMetadata &image, const FrameMetadata &metadata)
{
	return image.status == FrameMetadata::FrameSuccess &&
	       metadata.status == FrameMetadata::FrameSuccess && image.timestamp &&
	       image.timestamp == metadata.timestamp && image.sequence == metadata.sequence;
}

namespace {

/* AF covers a centred 1280x1024 area. Sum the central 8x8 cells and
 * normalise the V and H0 responses by the green sum.
 */
std::optional<int32_t> focusScore(std::span<const uint8_t> cells)
{
	auto word = [](const uint8_t *p) {
		return uint32_t(p[0]) | uint32_t(p[1]) << 8 |
		       uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
	};
	uint64_t energy = 0, green = 0;
	for (unsigned int row = 4; row < 12; ++row) {
		for (unsigned int col = 4; col < 12; ++col) {
			const uint8_t *cell = cells.data() + (row * 16 + col) * 16;
			energy += word(cell) & 0x7fffff;
			energy += word(cell + 4) & 0x3fffffff;
			green += word(cell + 12) & 0x3fffff;
		}
	}
	if (!green)
		return std::nullopt;
	return std::min<uint64_t>(INT32_MAX, energy * 1024 / green);
}

} /* namespace */

std::optional<MtkStats::Result> MtkStats::decode(std::span<const uint8_t> data,
						std::span<const uint8_t> raw,
						const Size &size, unsigned int stride, Size sensor)
{
	if (sensor.isNull())
		sensor = size;
	if (data.size() != kBytes || sensor.width < 1280 || sensor.height < 1024 ||
	    (size != sensor && (size.isNull() || size != simpleMtkResize(sensor))) ||
	    size.width > stride / 2 || size.height > raw.size() / stride)
		return std::nullopt;

	const auto aao = data.first(1280);
	const auto afo = data.subspan(1280);
	auto invalid = [](auto bytes) {
		const uint8_t first = bytes.front();
		return (first == 0xa5 || first == 0 || first == 255) &&
		       std::all_of(bytes.begin(), bytes.end(), [first](uint8_t v) { return v == first; });
	};
	if (invalid(aao) || invalid(afo))
		return std::nullopt;

	/*
	 * AAO rows contain 16 RGB/class words followed by 16 luma bytes.
	 * The sensor bars establish the RGB order and 5:9:2 luma weighting.
	 * Check against the same raw frame to catch wrong grid or gain setup.
	 */
	const unsigned int cw = (sensor.width / 16) & ~1U;
	const unsigned int ch = (sensor.height / 16) & ~1U;
	const unsigned int x0 = ((sensor.width - 16 * cw) / 2) & ~1U;
	const unsigned int y0 = ((sensor.height - 16 * ch) / 2) & ~1U;

	auto sample = [](const uint8_t *p) { return ((p[0] | p[1] << 8) >> 2) & 255; };
	std::array<int, 3> bias{};
	unsigned int green = 0;
	unsigned int absoluteError = 0;
	unsigned int lumaError = 0;
	Result result{};
	for (unsigned int row = 0; row < 16; ++row) {
		const uint8_t *line = aao.data() + row * 80;
		for (unsigned int col = 0; col < 16; ++col) {
			/* Four Bayer quads within each even-aligned AAO window. */
			int r = 0, g = 0, b = 0;
			for (unsigned int i = 0; i < 4; ++i) {
				unsigned int x = x0 + cw * col + ((cw * (1 + 2 * (i % 2)) / 4) & ~1U);
				unsigned int y = y0 + ch * row + ((ch * (1 + 2 * (i / 2)) / 4) & ~1U);
				/* AAO precedes RRZO. Preserve Bayer phase in the output grid. */
				if (size != sensor) {
					x = (x * size.width / sensor.width) & ~1U;
					y = (y * size.height / sensor.height) & ~1U;
				}
				const uint8_t *p = raw.data() + size_t(y) * stride + x * 2;
				g += sample(p) + sample(p + stride + 2);
				r += sample(p + 2);
				b += sample(p + stride);
			}
			r = (r + 2) / 4;
			g = (g + 4) / 8;
			b = (b + 2) / 4;
			const uint8_t *cell = line + col * 4;
			if (row >= 6 && row < 10 && col >= 6 && col < 10)
				green += cell[1];
			std::array<int, 3> error{ r - cell[0], g - cell[1], b - cell[2] };
			for (unsigned int c = 0; c < error.size(); ++c) {
				bias[c] += error[c];
				absoluteError += std::abs(error[c]);
			}
			int luma = line[64 + col];
			int expected = (5 * cell[0] + 9 * cell[1] + 2 * cell[2] + 8) / 16;
			lumaError += std::abs(expected - luma);
			result.stats.yHistogram[luma * SwIspStats::kYHistogramSize / 256]++;

			if (std::max({ cell[0], cell[1], cell[2] }) >= 243)
				continue;
			result.stats.sum_ += RGB<uint64_t>({ cell[0], cell[1], cell[2] });
			result.stats.numPixels_++;
		}
	}

	/*
	 * Allow local variation from using four samples in each window while
	 * rejecting a mean channel bias above 12 levels. Never infer a new
	 * channel assignment from the content of an image.
	 */
	if (lumaError > 8 * 256 || absoluteError > 30 * 256 * 3)
		return std::nullopt;
	for (int error : bias)
		if (std::abs(error) > 12 * 256)
			return std::nullopt;

	result.stats.valid = true;
	/* Apply the same dark/overexposed scene guard as the GRBG estimator. */
	if (green >= 16 * 20 && green <= 16 * 232)
		result.focus = focusScore(afo);
	return result;
}

void MtkStats::configure(const Size &size, unsigned int stride, const Size &sensor)
{
	size_ = size;
	stride_ = stride;
	sensor_ = sensor;
}

void MtkStats::start(const MediaEntity *image, unsigned int count)
{
	const char *name;
	if (image->name() == "mt6763-camsv0")
		name = "mt6763-isp-stats0";
	else if (image->name() == "mt6763-camsv0-csi1")
		name = "mt6763-isp-stats1";
	else
		return;

	const MediaEntity *entity = image->device()->getEntityByName(name);
	if (!entity)
		return;

	accepted_ = 0;
	missed_ = 0;
	device_ = std::make_unique<V4L2VideoDevice>(entity);
	int ret = prepare(count);
	if (ret) {
		LOG(SimplePipeline, Debug) << "CAM_A statistics unavailable: " << ret;
		stop();
		return;
	}

	device_->bufferReady.connect(this, &MtkStats::ready);
	LOG(SimplePipeline, Info) << "Streaming CAM_A statistics from " << name;
}

int MtkStats::prepare(unsigned int count)
{
	int ret = device_->open();
	if (ret)
		return ret;

	V4L2DeviceFormat format;
	if (!device_->caps().isMetaCapture() || device_->getFormat(&format) ||
	    format.fourcc != V4L2PixelFormat(v4l2_fourcc('M', '6', 'S', 'T')) ||
	    format.planesCount != 1 || format.planes[0].size != kBytes)
		return -EINVAL;

	ret = device_->allocateBuffers(count, &buffers_);
	if (ret < 0)
		return ret;

	for (const auto &buffer : buffers_) {
		if (buffer->planes().size() != 1)
			return -EINVAL;
		auto it = maps_.try_emplace(buffer.get(), buffer.get(),
					    MappedFrameBuffer::MapFlag::Read).first;
		if (!it->second.isValid() || it->second.planes()[0].size() < kBytes)
			return -EINVAL;
		ret = device_->queueBuffer(buffer.get());
		if (ret)
			return ret;
	}

	return device_->streamOn();
}

void MtkStats::stop()
{
	if (!device_)
		return;

	device_->bufferReady.disconnect(this);
	if (!buffers_.empty())
		device_->streamOff();

	ready_ = {};
	maps_.clear();
	buffers_.clear();
	device_.reset();

	if (accepted_ || missed_)
		LOG(SimplePipeline, Info)
			<< "CAM_A statistics: " << accepted_ << " valid, " << missed_ << " skipped";
}

void MtkStats::ready(FrameBuffer *buffer)
{
	ready_.push(buffer);
}

std::optional<MtkStats::Result> MtkStats::parse(FrameBuffer *buffer, const FrameBuffer &image)
{
	auto it = maps_.find(buffer);
	if (it == maps_.end() || buffer->metadata().planes().size() != 1 ||
	    buffer->metadata().planes()[0].bytesused != kBytes ||
	    image.planes().size() != 1 || image.metadata().planes().size() != 1)
		return std::nullopt;

	DmaSyncer sync(buffer->planes()[0].fd, DmaSyncer::SyncType::Read);
	DmaSyncer rawSync(image.planes()[0].fd, DmaSyncer::SyncType::Read);
	MappedFrameBuffer raw(&image, MappedFrameBuffer::MapFlag::Read);
	unsigned int used = image.metadata().planes()[0].bytesused;
	if (!raw.isValid() || used > raw.planes()[0].size())
		return std::nullopt;
	return decode(it->second.planes()[0].first(kBytes), raw.planes()[0].first(used),
		      size_, stride_, sensor_);
}

std::optional<MtkStats::Result> MtkStats::read(const FrameBuffer &image)
{
	if (!device_)
		return std::nullopt;

	/*
	 * CAM_A completes metadata before the image. Either event notifier
	 * may run first, so drain any ready metadata without waiting. Retain
	 * future frames and never substitute an older packet for a lost one.
	 */
	std::optional<Result> stats;
	for (unsigned int i = 0; i < buffers_.size(); ++i) {
		if (ready_.empty()) {
			auto *next = device_->dequeueBuffer();
			if (!next)
				break;
			ready_.push(next);
		}

		FrameBuffer *buffer = ready_.front();
		const auto &md = buffer->metadata();
		if (md.status == FrameMetadata::FrameSuccess &&
		    md.timestamp > image.metadata().timestamp &&
		    md.sequence - image.metadata().sequence <= buffers_.size() &&
		    md.sequence != image.metadata().sequence)
			break;

		ready_.pop();
		bool current = matches(image.metadata(), md);
		if (current)
			stats = parse(buffer, image);
		if (device_->queueBuffer(buffer)) {
			stop();
			return std::nullopt;
		}
		if (current)
			break;
	}

	if (stats)
		++accepted_;
	else
		++missed_;
	return stats;
}

} /* namespace libcamera */

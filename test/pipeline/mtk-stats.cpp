/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Validate M6ST grid parsing, frame pairing and software-meter fallback.
 */

#include <algorithm>
#include <array>
#include <iostream>
#include <vector>

#include "../../src/libcamera/pipeline/simple/mtk_stats.h"
#include "test.h"

using namespace libcamera;

namespace {

bool testPairing()
{
	FrameMetadata image{}, stats{};
	if (MtkStats::matches(image, stats))
		return false;
	image.sequence = stats.sequence = 23;
	image.timestamp = stats.timestamp = 1234567000;
	if (!MtkStats::matches(image, stats))
		return false;
	stats.sequence--;
	if (MtkStats::matches(image, stats))
		return false;
	stats.sequence++;
	stats.timestamp--;
	if (MtkStats::matches(image, stats))
		return false;
	stats.timestamp++;
	stats.status = FrameMetadata::FrameError;
	return !MtkStats::matches(image, stats);
}

bool testGrid(Size size, Size sensor = {})
{
	const unsigned int stride = size.width * 2 + 8;
	std::vector<uint8_t> raw(size.height * stride);
	constexpr unsigned int codes[]{ 78, 123, 51 };
	constexpr unsigned int y = (codes[0] * 77 + codes[1] * 150 + codes[2] * 29) >> 8;
	std::array<uint8_t, MtkStats::kBytes> packet{};

	for (unsigned int row = 0; row < size.height; ++row) {
		for (unsigned int col = 0; col < size.width; ++col) {
			int index = (col & 1) == (row & 1) ? 1 : (row & 1) ? 2 : 0;
			uint8_t *p = raw.data() + row * stride + col * 2;
			p[0] = (codes[index] << 2) | 3;
			p[1] = (codes[index] >> 6) | 0xfc;
		}
	}

	/*
	 * The front sensor centres its 32x32 AAO grid at (12,12) with
	 * 72x54 cells. Leave only the projected Bayer quads populated.
	 * Using a 1280x960 grid directly would sample different sites.
	 */
	if (sensor == Size(2328, 1752)) {
		std::vector<uint8_t> projected(raw.size());
		for (unsigned int row = 0; row < 32; ++row) {
			unsigned int sampleY = ((12 + 26 + row * 54) * 960 / 1752) & ~1U;
			for (unsigned int col = 0; col < 32; ++col) {
				unsigned int sampleX = ((12 + 36 + col * 72) * 1280 / 2328) & ~1U;
				unsigned int offset = sampleY * stride + sampleX * 2;
				for (unsigned int i : { offset, offset + stride })
					std::copy_n(raw.data() + i, 4, projected.data() + i);
			}
		}
		raw.swap(projected);
	}

	std::array<unsigned int, 3> order{ 0, 1, 2 };
	auto valid = packet;
	do {
		for (unsigned int i = 0; i < 256; ++i) {
			auto *line = packet.data() + i / 16 * 80;
			auto *word = line + i % 16 * 4;
			for (unsigned int c = 0; c < 3; ++c)
				word[order[c]] = codes[c];
			word[3] = 0;
			line[64 + i % 16] = y;
			/* Set SCnt high bits to verify the V/H0/GSum masks. */
			auto *afo = packet.data() + 1280 + i * 16;
			afo[0] = 16;
			afo[3] = 0x80;
			afo[4] = 32;
			afo[7] = 0xc0;
			afo[12] = 96;
			afo[15] = 0x1c;
		}

		auto result = MtkStats::decode(packet, raw, size, stride, sensor);
		/* Preserve the hardware's RGB order, even when two lanes look similar. */
		if (order != std::array<unsigned int, 3>{ 0, 1, 2 }) {
			if (result)
				return false;
			continue;
		}
		valid = packet;
		if (!result || !result->stats.valid || result->stats.numPixels_ != 256 ||
		    result->stats.yHistogram[y / 4] != 256 || result->focus != 512 ||
		    result->stats.sum_.r() != 256 * codes[0] ||
		    result->stats.sum_.g() != 256 * codes[1] ||
		    result->stats.sum_.b() != 256 * codes[2])
			return false;
	} while (std::next_permutation(order.begin(), order.end()));

	packet = valid;
	auto stats = std::span(packet);
	auto pixels = std::span(raw);
	if (MtkStats::decode(stats.first(stats.size() - 1), pixels, size, stride, sensor) ||
	    MtkStats::decode(stats, pixels.first(pixels.size() - 1), size, stride, sensor) ||
	    MtkStats::decode(stats, pixels, size, 0, sensor) ||
	    MtkStats::decode(stats, pixels, size, size.width * 2 - 1, sensor))
		return false;
	if (!sensor.isNull() && (MtkStats::decode(stats, pixels, size, stride) ||
				 MtkStats::decode(stats, pixels, size, stride, { 4608, 3456 })))
		return false;
	if (sensor == Size(2328, 1752) &&
	    MtkStats::decode(stats, pixels, size, stride, { 2304, 1728 }))
		return false;

	/* A bad luma table or a different sensor scene invalidates the packet. */
	for (unsigned int i = 0; i < 16; ++i)
		std::fill_n(packet.data() + i * 80 + 64, 16, 0);
	if (MtkStats::decode(packet, raw, size, stride, sensor))
		return false;
	packet = valid;
	std::fill(packet.begin() + 1280, packet.end(), 0xa5);
	if (MtkStats::decode(packet, raw, size, stride, sensor))
		return false;
	std::fill(raw.begin(), raw.end(), 0);
	if (MtkStats::decode(valid, raw, size, stride, sensor))
		return false;

	/* A dark neutral scene can drive exposure, but must not drive focus. */
	packet = valid;
	for (unsigned int i = 0; i < 256; ++i) {
		auto *line = packet.data() + i / 16 * 80;
		auto *word = line + i % 16 * 4;
		word[0] = word[1] = word[2] = line[64 + i % 16] = 3;
	}
	auto dark = MtkStats::decode(packet, raw, size, stride, sensor);
	return dark && dark->stats.valid && !dark->focus;
}

} /* namespace */

class MtkStatsTest : public Test
{
protected:
	int run() override
	{
		if (!testPairing())
			return TestFail;
		if (!testGrid({ 1280, 720 }, { 1920, 1080 }) ||
		    !testGrid({ 1280, 960 }, { 2304, 1728 }) ||
		    !testGrid({ 1280, 960 }, { 2328, 1752 }))
			return TestFail;
		const Size sizes[]{ { 1920, 1080 }, { 2304, 1728 }, { 2328, 1752 }, { 4608, 3456 } };
		for (const auto &size : sizes) {
			if (!testGrid(size)) {
				std::cerr << "M6ST grid failed for " << size << std::endl;
				return TestFail;
			}
		}

		return TestPass;
	}
};

TEST_REGISTER(MtkStatsTest)

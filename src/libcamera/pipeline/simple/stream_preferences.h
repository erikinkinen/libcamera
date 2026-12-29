/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Stream preferences for the simple pipeline
 */

#pragma once

#include <algorithm>
#include <stdint.h>
#include <vector>

#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/stream.h>

namespace libcamera {

/* DIP always demosaics at the size supplied by the capture node. */
inline bool simpleRawConversion(const StreamConfiguration &output, unsigned int streams,
				const PixelFormat &input, const Size &size)
{
	return streams == 1 && input == formats::SGRBG10 &&
	       output.pixelFormat == formats::YUYV && output.size == size;
}

/* RRZO operates between the full-size sensor bus and the capture node. */
inline Size simpleMtkResize(const Size &sensor)
{
	if (sensor == Size(1920, 1080))
		return { 1280, 720 };
	if (sensor == Size(2304, 1728) || sensor == Size(2328, 1752))
		return { 1280, 960 };
	return {};
}

inline Size simpleMtkScaledCapture(const Size &sensor, const std::vector<SizeRange> &sizes)
{
	const Size scaled = simpleMtkResize(sensor);
	if (std::any_of(sizes.begin(), sizes.end(), [&](const SizeRange &range) {
		    return range.min == scaled && range.max == scaled;
	    }))
		return scaled;
	return {};
}

inline Size simpleDefaultSize(StreamRole role, const SizeRange &range, const Size &preview)
{
	if ((role == StreamRole::Viewfinder || role == StreamRole::VideoRecording) &&
	    preview.width && preview.height && range.contains(preview))
		return preview;

	return range.max;
}

/* Preserve the binned field of view for live streams. Never infer a DIP
 * mode from a continuous range advertised by the software converter. */
inline Size simpleMtkDefault(StreamRole role, const std::vector<SizeRange> &modes)
{
	Size still;
	for (const SizeRange &mode : modes) {
		if (mode.min != mode.max)
			continue;
		if (role == StreamRole::StillCapture && still < mode.max)
			still = mode.max;
		if ((role == StreamRole::Viewfinder || role == StreamRole::VideoRecording) &&
		    mode.max == Size(1280, 960))
			return mode.max;
	}
	return still;
}

/* Compare only candidates already known to accommodate every stream. */
inline bool simplePreferCapture(const Size &candidate, const Size &current,
				const Size &output, bool matchAspect, bool preferPacked)
{
	if (matchAspect && output.width && output.height) {
		auto matches = [&output](const Size &size) {
			return static_cast<uint64_t>(size.width) * output.height ==
			       static_cast<uint64_t>(size.height) * output.width;
		};

		if (matches(candidate) != matches(current))
			return matches(candidate);
	}

	return candidate < current || (candidate <= current && preferPacked);
}

} /* namespace libcamera */

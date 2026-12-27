/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Stream preferences for the simple pipeline
 */

#pragma once

#include <stdint.h>

#include <libcamera/geometry.h>
#include <libcamera/stream.h>

namespace libcamera {

inline Size simpleDefaultSize(StreamRole role, const SizeRange &range, const Size &preview)
{
	if ((role == StreamRole::Viewfinder || role == StreamRole::VideoRecording) &&
	    preview.width && preview.height && range.contains(preview))
		return preview;

	return range.max;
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

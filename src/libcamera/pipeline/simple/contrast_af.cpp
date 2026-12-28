/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Frame-driven contrast autofocus for calibrated lenses
 */

#include "contrast_af.h"

#include <algorithm>
#include <cstddef>
#include <random>

namespace libcamera {

FocusMetric::Action FocusMetric::select(bool available)
{
	if (source_ == Source::Undecided)
		source_ = available ? Source::Hardware : Source::Software;
	if (source_ == Source::Software)
		return Action::Software;
	if (available) {
		misses_ = 0;
		return Action::Hardware;
	}

	/* Hold position over transient losses, then restart once in software. */
	if (++misses_ < 3)
		return Action::Wait;

	source_ = Source::Software;
	return Action::Restart;
}

/*
 * Positions are calibrated driver units, not dioptres. Move at most one
 * step per frame and sample every second step, starting at infinity.
 * The current position may be anywhere in the range after a client exits.
 */
ContrastAf::ContrastAf(int nearInfinity, int macro, int current, uint16_t step)
	: infinity_(nearInfinity), step_(step), spacing_(2 * step), macro_(macro),
	  position_(current), target_(nearInfinity), origin_(nearInfinity),
	  best_(nearInfinity)
{
}

void ContrastAf::pause(bool deferred)
{
	if (!paused_)
		paused_ = !(deferred && scanning());
	pausing_ = !paused_;
}

void ContrastAf::resume()
{
	paused_ = false;
	pausing_ = false;
}

/* RAW10 capture can run much slower than the 30 Hz preview. Bound the
 * initial wait in time while allowing at least one full metering period.
 * The lens may settle between two slow captures. Drop at least the first
 * frame after a move and require the next SOF to postdate the move by two
 * preview periods. With no matching clock, keep the frame-count delays.
 */
void ContrastAf::frameStart(uint64_t timestamp)
{
	if (paused_ || !timestamp || position_ != target_)
		return;

	constexpr uint64_t period = 1000000000 / 30;
	if (startup_ && !invalid_) {
		if (!firstFrame_)
			firstFrame_ = timestamp;
		if (settle_ <= 16 && timestamp >= firstFrame_ + 20 * period)
			settle_ = 0;
	} else if (settle_ == 1 && moveTime_ && timestamp >= moveTime_ + 2 * period) {
		settle_ = 0;
	}
	if (!settle_)
		moveTime_ = 0;
}

bool ContrastAf::needsSample() const
{
	return !paused_ && !settle_ && position_ == target_ &&
	       phase_ != Phase::Return;
}

/* Normalise central GRBG green gradients for changing exposure. */
double ContrastAf::contrast(std::span<const uint8_t> plane, unsigned int width,
			    unsigned int height, unsigned int stride, bool raw10)
{
	const unsigned int bytes = raw10 ? 2 : 1;
	if (width < 32 || height < 32 || stride / bytes < width ||
	    plane.size() / stride < height)
		return -1;

	/* Unpacked V4L2 RAW10 is little-endian. Keep the RAW8 score scale. */
	auto sample = [raw10](const uint8_t *p) -> int {
		return raw10 ? ((p[0] | p[1] << 8) >> 2) & 0xff : p[0];
	};
	uint64_t energy = 0;
	uint64_t sum = 0;
	uint64_t count = 0;
	const unsigned int x0 = (width / 2 - width / 8) & ~1U;
	const unsigned int y0 = (height / 2 - height / 8) & ~1U;
	const unsigned int x1 = width / 2 + width / 8;
	const unsigned int y1 = height / 2 + height / 8;
	/* Keep the RAW10 sample budget bounded even at full resolution.
	 * Stagger the green sites to avoid bias towards repeating patterns.
	 * Reset the seed for repeatable measurements at each lens position.
	 */
	const unsigned int cols = (x1 - x0 + 1) / 2;
	const unsigned int rows = (y1 - y0 + 1) / 2;
	const unsigned int groupX = raw10 ? (cols + 127) / 128 : 1;
	const unsigned int groupY = raw10 ? (rows + 95) / 96 : 1;
	std::minstd_rand sequence;
	for (unsigned int j = 0; j < rows; j += groupY) {
		unsigned int y = y0 + j * 2;
		if (groupY > 1)
			y += 2 * (sequence() % std::min(groupY, rows - j));
		auto row = plane.subspan(static_cast<size_t>(y) * stride);
		for (unsigned int i = 0; i < cols; i += groupX) {
			unsigned int x = x0 + i * 2;
			if (groupX > 1)
				x += 2 * (sequence() % std::min(groupX, cols - i));
			const uint8_t *p = row.data() + x * bytes;
			int green = sample(p);
			int dx = green - sample(p + 2 * bytes);
			int dy = green - sample(p + 2 * static_cast<size_t>(stride));
			energy += dx * dx + dy * dy;
			sum += green;
			count++;
		}
	}

	/* Avoid hunting in darkness or clipping. */
	if (sum < count * 20 || sum > count * 232)
		return -1;

	return static_cast<double>(energy) * count / (static_cast<double>(sum) * sum);
}

/* Called once per successful frame. Never wait for the motor here. */
int ContrastAf::advance(double score)
{
	if (paused_)
		return position_;

	if (position_ == target_) {
		if (settle_) {
			--settle_;
			return position_;
		}
		if (phase_ == Phase::Return) {
			phase_ = Phase::Monitor;
			if (pausing_)
				pause(false);
			settle_ = 12;
		} else if (phase_ == Phase::Monitor) {
			settle_ = 3;
			monitor(score);
		} else {
			sample(score);
		}
	}

	if (position_ != target_) {
		position_ += std::clamp(target_ - position_, -step_, step_);
		if (position_ == target_)
			settle_ = std::max(settle_, 2U);
	}
	return position_;
}

/* Ignore short disturbances and let a moving scene settle first. */
void ContrastAf::monitor(double score)
{
	if (score < kMinContrast ||
	    (score >= reference_ * 0.72 && score <= reference_ * 1.6)) {
		changed_ = 0;
		return;
	}

	if (score < candidate_ * 0.8 || score > candidate_ * 1.25)
		changed_ = 0;
	candidate_ = score;
	if (++changed_ < 3)
		return;

	changed_ = 0;
	origin_ = best_ = position_;
	worstScore_ = originScore_ = bestScore_ = score;
	direction_ = position_ < macro_ ? spacing_ : -spacing_;
	phase_ = Phase::Probe;
	target_ = std::clamp(position_ + direction_, infinity_, macro_);
}

void ContrastAf::finish(bool valid)
{
	focused_ = valid && bestScore_ >= kMinContrast &&
		   bestScore_ > worstScore_ * 1.12;
	target_ = valid ? best_ : origin_;
	reference_ = valid ? bestScore_ : 0;
	phase_ = Phase::Return;
	settle_ = 2;
}

/* Walk up the local peak. Reverse once if the first probe got worse. */
void ContrastAf::probe(double score)
{
	if (score > bestScore_ * 1.08) {
		bestScore_ = score;
		best_ = position_;
		target_ = std::clamp(position_ + direction_, infinity_, macro_);
		if (target_ == position_)
			finish(true);
		return;
	}
	if (best_ == origin_) {
		if (direction_ > 0 && origin_ > infinity_) {
			direction_ = -spacing_;
			target_ = std::max(origin_ + direction_, infinity_);
			return;
		}

		/* A large focus jump can leave both neighbours equally blurred. */
		if (reference_ < kMinContrast || originScore_ < reference_ * 0.5) {
			/* Start at the nearer end to limit travel. */
			phase_ = Phase::Sweep;
			if (position_ - infinity_ < macro_ - position_) {
				target_ = infinity_;
				direction_ = spacing_;
			} else {
				target_ = macro_;
				direction_ = -spacing_;
			}
			return;
		}
	}
	finish(true);
}

void ContrastAf::sample(double score)
{
	if (score < 0) {
		first_ = -1;
		if (startup_ && position_ == infinity_ && invalid_++ < 10) {
			settle_ = 2;
			return;
		}
		startup_ = false;
		finish(false);
		return;
	}
	if (first_ < 0) {
		first_ = score;
		return;
	}

	/* Two frames per position reject isolated sharpness spikes. */
	score = std::min(score, first_);
	first_ = -1;
	worstScore_ = startup_ ? score : std::min(worstScore_, score);
	if (phase_ == Phase::Probe) {
		probe(score);
		return;
	}

	if (startup_) {
		startup_ = false;
		bestScore_ = score;
		if (score < kMinContrast) {
			finish(false);
			return;
		}
	} else if (score > bestScore_ * (best_ == origin_ ? 1.15 : 1.0)) {
		best_ = position_;
		bestScore_ = score;
	}

	target_ = std::clamp(position_ + direction_, infinity_, macro_);
	if (target_ == position_)
		finish(true);
}

} /* namespace libcamera */

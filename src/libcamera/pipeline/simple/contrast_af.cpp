/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Frame-driven contrast autofocus for calibrated lenses
 */

#include "contrast_af.h"

#include <algorithm>
#include <cstddef>

namespace libcamera {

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

bool ContrastAf::needsSample() const
{
	return !paused_ && !settle_ && position_ == target_ &&
	       phase_ != Phase::Return;
}

/* Normalise central GRBG8 green gradients for changing exposure. */
double ContrastAf::contrast(std::span<const uint8_t> plane, unsigned int width,
			    unsigned int height, unsigned int stride)
{
	if (width < 32 || height < 32 || stride < width ||
	    plane.size() / stride < height)
		return -1;

	uint64_t energy = 0;
	uint64_t sum = 0;
	uint64_t count = 0;
	const unsigned int x0 = (width / 2 - width / 8) & ~1U;
	const unsigned int y0 = (height / 2 - height / 8) & ~1U;
	for (unsigned int y = y0; y < height / 2 + height / 8; y += 2) {
		auto row = plane.subspan(static_cast<size_t>(y) * stride);
		for (unsigned int x = x0; x < width / 2 + width / 8; x += 2) {
			int dx = row[x] - row[x + 2];
			int dy = row[x] - row[x + 2 * static_cast<size_t>(stride)];
			energy += dx * dx + dy * dy;
			sum += row[x];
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

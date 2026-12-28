/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Frame-driven contrast autofocus for calibrated lenses
 */

#pragma once

#include <span>
#include <stdint.h>

namespace libcamera {

/* Never compare a hardware focus score to a software gradient. */
class FocusMetric
{
public:
	enum class Action { Hardware, Software, Wait, Restart };
	Action select(bool available);

private:
	enum class Source { Undecided, Hardware, Software };
	Source source_ = Source::Undecided;
	unsigned int misses_ = 0;
};

class ContrastAf
{
public:
	ContrastAf(int nearInfinity, int macro, int current, uint16_t step);

	bool scanning() const { return phase_ != Phase::Monitor; }
	bool focused() const { return !scanning() && focused_; }
	int position() const { return position_; }
	int infinity() const { return infinity_; }

	void pause(bool deferred);
	void resume();
	bool paused() const { return paused_; }
	bool pausing() const { return pausing_; }

	void frameStart(uint64_t timestamp);
	void lensMoved(uint64_t timestamp) { moveTime_ = timestamp; }
	bool needsSample() const;
	static double contrast(std::span<const uint8_t> plane, unsigned int width,
			       unsigned int height, unsigned int stride, bool raw10 = false);
	int advance(double score);

private:
	enum class Phase { Sweep, Probe, Return, Monitor };
	static constexpr double kMinContrast = 0.0001;

	void monitor(double score);
	void finish(bool valid);
	void probe(double score);
	void sample(double score);

	const int infinity_;
	const int step_;
	const int spacing_;
	const int macro_;
	int position_;
	int target_;
	int origin_;
	int best_;
	int direction_ = spacing_;
	Phase phase_ = Phase::Sweep;
	double first_ = -1;
	double originScore_ = 0;
	double bestScore_ = 0;
	double worstScore_ = 0;
	double reference_ = 0;
	double candidate_ = 0;
	unsigned int invalid_ = 0;
	unsigned int changed_ = 0;
	uint64_t firstFrame_ = 0;
	uint64_t moveTime_ = 0;
	unsigned int settle_ = 20; /* Let exposure settle before the first sample. */
	bool startup_ = true;
	bool focused_ = false;
	bool paused_ = false;
	bool pausing_ = false;
};

} /* namespace libcamera */

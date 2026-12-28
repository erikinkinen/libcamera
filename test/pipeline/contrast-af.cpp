/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Continuous focus using a synthetic target and delayed lens response
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "contrast_af.h"

/* Keep checks active in release builds too. */
#define CHECK(condition)                                                    \
	do {                                                               \
		if (!(condition)) {                                        \
			std::cerr << __FILE__ << ":" << __LINE__           \
				  << ": " #condition << std::endl;         \
			std::exit(EXIT_FAILURE);                           \
		}                                                          \
	} while (0)

using namespace libcamera;

static void testHardwareFallback()
{
	using Action = FocusMetric::Action;
	FocusMetric software;
	CHECK(software.select(false) == Action::Software);
	CHECK(software.select(true) == Action::Software);

	FocusMetric hardware;
	for (int i = 0; i < 10; ++i) {
		CHECK(hardware.select(true) == Action::Hardware);
		CHECK(hardware.select(false) == Action::Wait);
		CHECK(hardware.select(false) == Action::Wait);
	}
	CHECK(hardware.select(false) == Action::Restart);
	CHECK(hardware.select(true) == Action::Software);
	CHECK(hardware.select(false) == Action::Software);
}

/* A generated GRBG8 bar target. Model two frames of lens lag, blur and
 * changing illumination so the monitor sees actual scores, not just peaks.
 */
static void testTarget()
{
	ContrastAf af(287, 607, 287, 16);
	int active = af.position();
	int pending = active;
	std::vector<uint8_t> frame(192 * 128);
	for (int peak : { 415, 479, 543, 319, 415 }) {
		int restarts = 0;
		for (int i = 0; i < 180; ++i) {
			double score = -1;
			if (af.needsSample()) {
				double blur = (peak - active) / 32.0;
				double level = i < 110 ? 100 : 150;
				double amplitude = level * (0.03 + 0.3 / (1 + blur * blur));
				for (int y = 0; y < 128; y += 2)
					for (int x = 0; x < 160; x += 2)
						frame[192 * y + x] = std::lround(level + (x & 2 ? amplitude : -amplitude));
				score = ContrastAf::contrast(frame, 160, 128, 192);
			}
			bool scanning = af.scanning();
			active = pending;
			pending = af.advance(score);
			restarts += !scanning && af.scanning();
			if (i >= 105)
				CHECK(af.focused() && af.position() == peak);
		}
		CHECK(restarts <= 1);
	}
}

static void track(ContrastAf &af, int peak, int limit, bool flat = false)
{
	for (int i = 0; i < limit; ++i) {
		int previous = af.position();
		/* The plateau forces a wider search after a large focus jump. */
		double x = (peak - previous) / 32.0;
		double score = flat && std::abs(x) > 1 ? 0.001 : 1 / (1 + x * x);
		int next = af.advance(af.needsSample() ? score : -1);
		CHECK(std::abs(next - previous) <= 16);
		CHECK(next >= 287 && next <= 607);
	}
}

static void testContinuous()
{
	for (int from = 287; from <= 607; from += 32) {
		for (int to = 287; to <= 607; to += 32) {
			ContrastAf af(287, 607, 287, 16);
			track(af, from, 130);
			CHECK(af.focused() && af.position() == from);
			track(af, to, 130);
			CHECK(af.focused() && af.position() == to);
			track(af, from, 160, true);
			CHECK(af.focused() && af.position() == from);
			for (int i = 0; i < 400; i++) {
				af.advance(af.needsSample() ? 1 + 0.1 * std::sin(i) : -1);
				CHECK(af.focused() && af.position() == from);
			}
		}
	}
	ContrastAf af(287, 607, 287, 16);
	af.pause(false);
	CHECK(af.paused() && af.scanning() && !af.needsSample());
	track(af, 415, 150);
	CHECK(af.position() == 287);
	af.resume();
	track(af, 415, 36);
	af.pause(true);
	CHECK(af.pausing() && !af.paused());
	track(af, 415, 120);
	CHECK(af.paused() && af.focused() && !af.pausing() && af.position() == 415);
	track(af, 511, 200);
	CHECK(af.position() == 415);
	af.resume();
	track(af, 511, 140);
	CHECK(af.focused() && af.position() == 511);
	af.pause(true);
	CHECK(af.paused() && !af.pausing());
	af.resume();

	/* Short defocus, blank frames and a covered lens must not cause hunting. */
	track(af, 287, 7);
	track(af, 511, 60);
	for (int i = 0; i < 500; ++i) {
		af.advance(i < 240 ? -1 : 0);
		CHECK(!af.scanning() && af.position() == 511);
	}

	/* A cover during a new search must restore the previous good position. */
	track(af, 383, 14);
	CHECK(af.scanning());
	for (int i = 0; i < 120; ++i)
		af.advance(-1);
	CHECK(!af.scanning() && !af.focused() && af.position() == 511);
	track(af, 383, 160);
	CHECK(af.focused() && af.position() == 383);

	ContrastAf dark(287, 607, 287, 16);
	for (int i = 0; i < 150; ++i)
		CHECK(dark.advance(-1) == 287);
	CHECK(!dark.scanning() && !dark.focused());
	track(dark, 543, 160, true);
	CHECK(dark.focused() && dark.position() == 543);
	for (int i = 0; i < 200; ++i)
		dark.advance(0.01);
	CHECK(!dark.scanning() && !dark.focused());
	for (int i = 0; i < 1000; ++i) {
		dark.advance(0.01);
		CHECK(!dark.scanning() && dark.position() == 543);
	}
}

static void testSlowCapture()
{
	for (int peak = 287; peak <= 607; peak += 32) {
		ContrastAf af(287, 607, 287, 16);
		int active = af.position();
		int pending = active;
		for (unsigned int i = 0; i < 80; ++i) {
			/* 8.3 fps and two frames of delayed lens response. */
			uint64_t sof = 1000000000ULL + i * 120000000ULL;
			af.frameStart(sof);
			if (i <= 6)
				CHECK(af.needsSample() == (i == 6));
			double score = 1.0 / (1 + std::abs(active - peak));
			active = pending;
			pending = af.advance(af.needsSample() ? score : -1);
			if (pending != active)
				af.lensMoved(sof + 50000000);
			CHECK(std::abs(pending - active) <= 16);
			if (i >= 70)
				CHECK(af.focused() && af.position() == peak);
		}
	}
}

static void testSearch()
{
	for (int peak = 287; peak <= 607; peak += 32) {
		ContrastAf af(287, 607, 287, 16);
		int previous = 287;
		int samples = 0;
		for (int frame = 0; frame < 110; frame++) {
			double score = -1;
			if (af.needsSample()) {
				CHECK(frame >= 20);
				score = 1.0 / (1 + std::abs(previous - peak));
				samples += af.scanning();
			}
			int position = af.advance(score);
			CHECK(std::abs(previous - position) <= 16);
			CHECK(287 <= position && position <= 607);
			CHECK((position - 287) % 16 == 0);
			if (frame >= 95) {
				CHECK(!af.scanning());
				CHECK(position == peak);
			}
			previous = position;
		}
		CHECK(samples == 22);
	}
	for (int failure = 0; failure < 22; failure++) {
		ContrastAf af(287, 607, 287, 16);
		int sample = 0;
		for (int frame = 0; frame < 160; frame++)
			af.advance(af.needsSample() && sample++ < failure ? 0.1 : -1);
		CHECK(!af.scanning());
		CHECK(af.position() == 287);
	}
	for (int span : { 1, 13, 30, 101, 305, 631, 1022 }) {
		ContrastAf af(1, span + 1, 1, 16);
		int last = 1;
		for (int i = 0; i < 400; i++) {
			int next = af.advance(af.needsSample() ? last : -1);
			CHECK(std::abs(last - next) <= 16);
			CHECK(next >= 1 && next <= span + 1);
			last = next;
		}
		CHECK(!af.scanning() && last == span + 1);
	}
	for (int last = 287; last <= 607; ++last) {
		ContrastAf af(287, 607, last, 16);
		int previous = last;
		for (int frame = 0; frame < 150; ++frame) {
			double score = af.needsSample() ? 1.0 / (1 + std::abs(previous - 415)) : -1;
			int next = af.advance(score);
			CHECK(std::abs(previous - next) <= 16);
			previous = next;
		}
		CHECK(!af.scanning() && af.position() == 415);
	}
	std::vector<uint8_t> in(1080 * 2000, 16);
	CHECK(ContrastAf::contrast(in, 1920, 1080, 2000) < 0);
	std::fill(in.begin(), in.end(), 255);
	CHECK(ContrastAf::contrast(in, 1920, 1080, 2000) < 0);
	std::fill(in.begin(), in.end(), 100);
	CHECK(ContrastAf::contrast(in, 1920, 1080, 2000) == 0);
	for (int y = 0; y < 1080; y++)
		for (int x = 0; x < 1920; x++)
			if ((x | y) & 1)
				in[y * 2000 + x] = (x & 2) ? 250 : 0;
	CHECK(ContrastAf::contrast(in, 1920, 1080, 2000) == 0);
	for (int y = 0; y < 1080; y += 2)
		for (int x = 0; x < 1920; x += 2)
			in[y * 2000 + x] = x & 2 ? 80 : 120;
	double score = ContrastAf::contrast(in, 1920, 1080, 2000);
	CHECK(score > 0.1);
	std::vector<uint8_t> raw10(in.size() * 2);
	for (size_t i = 0; i < in.size(); ++i) {
		raw10[2 * i] = (in[i] << 2) | (i & 3);
		raw10[2 * i + 1] = in[i] >> 6;
	}
	/* The RAW10 grid estimates the full scan from fixed, staggered sites. */
	double sparse = ContrastAf::contrast(raw10, 1920, 1080, 4000, true);
	CHECK(std::abs(sparse / score - 1) < 0.01);
	CHECK(ContrastAf::contrast(raw10, 1920, 1080, 4000, true) == sparse);
	CHECK(ContrastAf::contrast(raw10, 1920, 1080, 2000, true) < 0);
	raw10.pop_back();
	CHECK(ContrastAf::contrast(raw10, 1920, 1080, 4000, true) < 0);
	CHECK(ContrastAf::contrast(in, 1920, 1080, 1200) < 0);
	CHECK(ContrastAf::contrast(in, 1920, 1080, 0) < 0);
	in.pop_back();
	CHECK(ContrastAf::contrast(in, 1920, 1080, 2000) < 0);
}

int main()
{
	testHardwareFallback();
	testTarget();
	testContinuous();
	testSlowCapture();
	testSearch();
	return 0;
}

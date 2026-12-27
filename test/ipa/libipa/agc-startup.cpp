/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the SoftISP exposure curve with quantized startup statistics.
 */

#include "agc_mean_luminance.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>

#include <libcamera/base/file.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/yaml_parser.h"

#include "test.h"

using namespace libcamera;
using namespace libcamera::ipa;
using namespace std::chrono_literals;

namespace {

struct UniformScene : public AgcMeanLuminance::Traits {
	explicit UniformScene(unsigned int bin)
		: luminance(bin / 60.0)
	{
	}

	double estimateLuminance(double gain) const override
	{
		return std::min(1.0, luminance * gain);
	}

	double luminance;
};

AgcMeanLuminance::Result meter(AgcMeanLuminance &agc, utils::Duration exposure,
			       unsigned int bin)
{
	/* 64 luminance bins minus the four below the black level. */
	std::array<uint32_t, 60> bins{};
	bins[bin] = 100;
	return agc.calculateNewEv({
		.traits = UniformScene(bin),
		.yHist = Histogram(bins),
		.effectiveExposureValue = exposure,
		.constraintModeIndex = controls::AeConstraintModeNormal,
		.exposureModeIndex = controls::AeExposureModeNormal,
	});
}

int exercise(const ValueNode &settings)
{
	auto config = AgcMeanLuminance::Configuration::parse(settings);
	if (!config)
		return TestFail;

	AgcMeanLuminance tuned(std::move(*config));
	AgcMeanLuminance untuned({});
	for (auto *agc : { &tuned, &untuned }) {
		agc->configure(1us, nullptr);
		agc->setLimits(4us, 66607us, 1, 16, {});
	}

	/* Two early measurements can both precede the first sensor update. */
	for (int i = 0; i < 2; ++i) {
		auto first = meter(tuned, 2300us, 0);
		if (first.exposureTime != 18400us || first.analogueGain != 1) {
			std::cerr << "Initial exposure overshoot" << std::endl;
			return TestFail;
		}
	}

	auto indoor = meter(tuned, 18400us, 9);
	if (indoor.exposureTime != 33ms || indoor.analogueGain <= 1 ||
	    indoor.analogueGain > 4) {
		std::cerr << "Lost the indoor preview frame rate" << std::endl;
		return TestFail;
	}

	auto dark = meter(tuned, 100ms, 0);
	if (dark.exposureTime != 66607us || dark.analogueGain <= 4)
		return TestFail;

	/* Remain in darkness beyond startup, then restore light. */
	for (int i = 0; i < 12; ++i) {
		dark = meter(tuned, 66607us * 16, 0);
		if (dark.exposureTime != 66607us || dark.analogueGain != 16 ||
		    dark.digitalGain != 1)
			return TestFail;
	}

	if (meter(tuned, 66607us * 16, 59).analogueGain >= 16) {
		std::cerr << "Exposure filter failed to recover" << std::endl;
		return TestFail;
	}

	if (meter(untuned, 2300us, 0).analogueGain != 16) {
		std::cerr << "Untuned sensor behaviour changed" << std::endl;
		return TestFail;
	}

	return TestPass;
}

} /* namespace */

int main(int argc, char **argv)
{
	if (argc != 2)
		return TestFail;

	File file(argv[1]);
	if (!file.open(File::OpenModeFlag::ReadOnly))
		return TestFail;
	auto data = YamlParser::parse(file);
	if (!data)
		return TestFail;
	for (const ValueNode &algorithm : (*data)["algorithms"].asList()) {
		if (algorithm.contains("Agc"))
			return exercise(algorithm["Agc"]);
	}
	return TestFail;
}

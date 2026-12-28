/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise the real software IPA and the per-frame MT6763 DIP controls using
 * synthetic Bayer data. No camera device, image files or GPU are required.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>

#include <linux/videodev2.h>

#include <libcamera/base/utils.h>

#include <libcamera/camera_manager.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/ipa/softisp_ipa_interface.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/ipa_module.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swstats_cpu.h"

#include "../../src/libcamera/pipeline/simple/mtk_dip.h"
#include "../../src/libcamera/pipeline/simple/mtk_raw.h"
#include "test.h"

using namespace libcamera;
using namespace libcamera::ipa::softisp;

namespace {

using Lut = std::span<const uint16_t>;

bool validCurve(Lut lut)
{
	if (lut.size() != 145 || lut.front() || lut.back() != 1023)
		return false;

	for (unsigned int i = 1; i < lut.size(); i++) {
		if (lut[i] < lut[i - 1] || lut[i] - lut[i - 1] > 63)
			return false;
	}
	return true;
}

bool testLimits()
{
	DebayerParams params;
	if (MtkDip::controls(params, false).contains(MtkDip::kColourMatrix))
		return false;
	auto values = MtkDip::controls(params, true);
	Lut lut = values.get(MtkDip::kGammaCurve).get<Lut>();
	if (!validCurve(lut) || values.get(V4L2_CID_RED_BALANCE).get<int32_t>() != 256 ||
	    values.get(V4L2_CID_BLUE_BALANCE).get<int32_t>() != 256 ||
	    values.get(V4L2_CID_BLACK_LEVEL).get<int32_t>())
		return false;

	unsigned int i = 0;
	for (unsigned int x = 0; x < 1023; x += x < 128 ? 2 : x < 256 ? 4 : x < 512 ? 8 : 32) {
		if (lut[i++] != x)
			return false;
	}

	params.gains = RGB<double>({ -0.5, 1, 16 });
	params.blackLevel = RGB<double>(1);
	for (float exponent : { 0.1f, 10.0f, NAN }) {
		params.gamma = exponent;
		for (float contrast : { 0.0f, 100000.0f, NAN }) {
			params.contrastExp = contrast;
			values = MtkDip::controls(params, true);
			if (!validCurve(values.get(MtkDip::kGammaCurve).get<Lut>()) ||
			    values.get(V4L2_CID_RED_BALANCE).get<int32_t>() != 0 ||
			    values.get(V4L2_CID_BLUE_BALANCE).get<int32_t>() != 1023 ||
			    values.get(V4L2_CID_BLACK_LEVEL).get<int32_t>() != 255)
				return false;
		}
	}
	return true;
}

bool testLensShading()
{
	/* Exercise vector-size chunks, a scalar tail and line padding. */
	StreamConfiguration cfg;
	cfg.size = { 34, 30 };
	cfg.stride = 72;
	cfg.pixelFormat = formats::SGRBG10;
	MtkRaw raw;
	if (raw.configure(cfg, false))
		return false;

	DebayerParams params;
	params.blackLevel = RGB<double>(64.0 / 1023);
	auto &lut = params.lscLut;
	for (unsigned int i = 0; i < 17 * 17; ++i) {
		lut[i * 4] = 192;
		lut[i * 4 + 1] = 64 + 4 * (i % 17);
		lut[i * 4 + 2] = 64 + 8 * (i / 17);
	}
	std::vector<uint8_t> bytes(cfg.stride * cfg.size.height, 0xab);
	if (raw.correct(std::span(bytes).first(bytes.size() - 1), params) != -EINVAL)
		return false;
	for (int value : { 0, 64, 128, 450, 1023 }) {
		for (unsigned int y = 0; y < cfg.size.height; ++y)
			for (unsigned int x = 0; x < cfg.size.width; ++x) {
				uint8_t *p = bytes.data() + y * cfg.stride + 2 * x;
				p[0] = value & 255;
				p[1] = value >> 8;
			}
		if (raw.correct(bytes, params))
			return false;
		for (unsigned int y = 0; y < cfg.size.height; ++y) {
			for (unsigned int x = 0; x < cfg.size.width; ++x) {
				const uint8_t *p = bytes.data() + y * cfg.stride + 2 * x;
				int actual = p[0] | p[1] << 8;
				double u = (x + 0.5) / cfg.size.width;
				double v = (y + 0.5) / cfg.size.height;
				double gain = (y & 1) == (x & 1) ? 1 + u : (y & 1) ? 1 + 2 * v : 3;
				int expected = std::min<long>(1023, 64 + std::lround(std::max(value - 64, 0) * gain));
				if (std::abs(actual - expected) > 4)
					return false;
			}
			for (unsigned int x = 2 * cfg.size.width; x < cfg.stride; ++x)
				if (bytes[y * cfg.stride + x] != 0xab)
					return false;
		}
	}

	auto snapshot = bytes;
	params.lscLut = DebayerParams::identityLscLut;
	return !raw.correct(bytes, params) && bytes == snapshot;
}

bool simulate(CameraManager &manager, IPAModule &module, bool front)
{
	Control<int32_t> exposure(V4L2_CID_EXPOSURE, "Exposure", "v4l2", {});
	Control<int32_t> gain(V4L2_CID_ANALOGUE_GAIN, "Gain", "v4l2", {});
	Control<int32_t> vblank(V4L2_CID_VBLANK, "VBlank", "v4l2", {});
	ControlIdMap ids{ { exposure.id(), &exposure }, { gain.id(), &gain },
			  { vblank.id(), &vblank } };

	IPACameraSensorInfo info{};
	info.model = front ? "s5k3p9" : "ov16885";
	const auto *properties = CameraSensorProperties::get(info.model);
	if (!properties || properties->unitCellSize != Size(1000, 1000) ||
	    properties->sensorDelays.exposureDelay != 2 ||
	    properties->sensorDelays.gainDelay != 2 ||
	    properties->sensorDelays.vblankDelay != 2 ||
	    properties->testPatternModes.at(controls::draft::TestPatternModeColorBars) != 1)
		return false;
	info.outputSize = front ? Size(2328, 1752) : Size(2304, 1728);
	info.activeArea = front ? Rectangle(0, 0, 4656, 3504) : Rectangle(48, 40, 4608, 3456);
	info.analogCrop = info.activeArea;
	info.pixelRate = front ? 560000000 : 320000000;
	info.minLineLength = info.maxLineLength = front ? 5088 : 2800;
	info.minFrameLength = front ? 3668 : 3808;
	info.maxFrameLength = front ? 7336 : 7618;
	int32_t vbmin = info.minFrameLength - info.outputSize.height;
	int32_t vbmax = info.maxFrameLength - info.outputSize.height;
	ControlInfoMap ctrls({
		{ &exposure, front ? ControlInfo(4, 3663, 256) : ControlInfo(8, 3796, 3776) },
		{ &gain, front ? ControlInfo(32, 512, 32) : ControlInfo(128, 1984, 512) },
		{ &vblank, ControlInfo(vbmin, vbmax, vbmin) },
	}, ids);

	SwStatsCpu meter(manager);
	StreamConfiguration cfg;
	cfg.pixelFormat = formats::SGRBG10;
	cfg.size = info.outputSize;
	cfg.stride = cfg.size.width * 2;
	cfg.frameSize = cfg.stride * cfg.size.height;
	if (!meter.isValid() || meter.configure(cfg, 1, { 96, 72 }))
		return false;
	meter.setWindow(Rectangle(cfg.size));

	SharedMem pixels("dip-raw10", cfg.frameSize);
	SharedMemObject<DebayerParams> params("dip-params");
	if (!pixels || !params)
		return false;
	FrameBuffer::Plane planes[] = { { pixels.fd(), 0, cfg.frameSize } };
	FrameBuffer input(planes);
	MappedFrameBuffer mapped(&input, MappedFrameBuffer::MapFlag::Read);
	if (!mapped.isValid())
		return false;

	ControlInfoMap ipaControls;
	bool ccm, lsc;
	SizeRange limits;
	PipelineConfig config;
	const auto path = utils::libcameraSourcePath() + "src/ipa/softisp/data/";
	std::unique_ptr<IPASoftIspInterface> ipa(
		static_cast<IPASoftIspInterface *>(module.createInterface()));
	if (!ipa || ipa->init(IPASettings{ path + info.model + ".yaml", info.model },
			       meter.getStatsFD(), params.fd(), info, ctrls,
			       &ipaControls, &ccm, &lsc, &limits, &config) ||
	    !ccm || !lsc || ipa->configure({ info, ctrls }, &ipaControls) || ipa->start())
		return false;

	ControlList last(ctrls);
	last.set(exposure, 256);
	last.set(gain, front ? 32 : 128);
	last.set(vblank, vbmin);
	unsigned int processed = 0, updated = 0;
	ipa->metadataReady.connect(&processed, [&](uint32_t frame, const ControlList &md) {
		if (frame == processed && md.contains(controls::ExposureTime.id()) &&
		    md.get(controls::LensShadingCorrectionEnable) == (frame != 25) &&
		    md.contains(controls::ColourCorrectionMatrix.id()))
			++processed;
	});
	ipa->setSensorControls.connect(&updated, [&](const ControlList &out) {
		last = out;
		++updated;
	});

	/* Unbalanced light and a black stripe, then a uniformly bright scene. */
	auto *raw = reinterpret_cast<uint16_t *>(pixels.mem().data());
	for (unsigned int y = 0; y < cfg.size.height; ++y) {
		for (unsigned int x = 0; x < cfg.size.width; ++x) {
			int code = (y & 1) == (x & 1) ? 130 : (y & 1) ? 54 : 75;
			raw[y * cfg.size.width + x] = (x < cfg.size.width / 8 ? 4 : code) << 2;
		}
	}

	uint64_t dark = 0, bright = 0;
	/* Both 3400 K and 4800 K can select two different calibrated grids,
	 * depending on the direction in which temperature changes.
	 */
	static constexpr int temperatures[] = { 2850, 3400, 3750, 3400, 4800, 6500, 4800 };
	static constexpr uint8_t blueRear[] = { 232, 232, 202, 202, 202, 198, 198 };
	static constexpr uint8_t blueFront[] = { 243, 243, 216, 216, 216, 225, 225 };
	for (unsigned int frame = 0; frame < 48; ++frame) {
		ControlList request(controls::controls);
		if (frame == 24) {
			std::fill_n(raw, cfg.frameSize / 2, 950);
			request.set(controls::Gamma, 1.0f);
			request.set(controls::Contrast, 1.0f);
		}
		if (frame == 25 || frame == 26)
			request.set(controls::LensShadingCorrectionEnable, frame == 26);
		bool checkGrid = frame >= 34 && frame < 34 + std::size(temperatures);
		if (checkGrid) {
			request.set(controls::AwbEnable, false);
			request.set(controls::ColourTemperature, temperatures[frame - 34]);
		}
		if (frame == 46) {
			/* The first native gain/matrix anchor, exactly representable. */
			request.set(controls::AwbEnable, false);
			request.set(controls::ColourGains, { (front ? 1241 : 1155) / 512.0f,
							    775 / 512.0f });
		} else if (frame == 47) {
			request.set(controls::ColourTemperature, 6500);
		}
		ipa->queueRequest(frame, request);
		ipa->computeParams(frame);
		if (checkGrid && params->lscLut[2] != (front ? blueFront : blueRear)[frame - 34])
			return false;
		if ((frame == 25) != (params->lscLut == DebayerParams::identityLscLut) ||
		    params->lscLut[4 * 144 + 1] != 64)
			return false;
		if (frame == 47 && (params->lscLut[0] != (front ? 255 : 233) ||
				    params->lscLut[1] != (front ? 224 : 203) ||
				    params->lscLut[2] != (front ? 225 : 198)))
			return false;
		if (frame < 24 || frame >= 40) {
			meter.processFrame(frame, 0, mapped);
		} else {
			/* Inject a bright 16x16 hardware grid instead of raw statistics. */
			SwIspStats hw{};
			hw.valid = true;
			hw.numPixels_ = 256;
			hw.sum_ = RGB<uint64_t>(237 * 256);
			hw.yHistogram[237 / 4] = 256;
			meter.finishFrame(frame, 0, &hw);
		}
		ipa->processStats(frame, 0, last);

		auto values = MtkDip::controls(*params, true);
		Lut lut = values.get(MtkDip::kGammaCurve).get<Lut>();
		int32_t black = values.get(V4L2_CID_BLACK_LEVEL).get<int32_t>();
		int32_t red = values.get(V4L2_CID_RED_BALANCE).get<int32_t>();
		int32_t blue = values.get(V4L2_CID_BLUE_BALANCE).get<int32_t>();
		Lut matrix = values.get(MtkDip::kColourMatrix).get<Lut>();
		if (matrix.size() != 9 || matrix[0] <= 4096 + 512)
			return false;
		for (unsigned int i = 0; i < 9; i += 3) {
			if (matrix[i] + matrix[i + 1] + matrix[i + 2] != 3 * 4096 + 512)
				return false;
		}
		if (frame == 46) {
			const int rear[]{ 919, -355, -52, -61, 670, -97, 4, -308, 816 };
			const int selfie[]{ 908, -351, -45, -95, 715, -108, 14, -271, 769 };
			for (unsigned int i = 0; i < 9; ++i)
				if (matrix[i] != 4096 + (front ? selfie[i] : rear[i]))
					return false;
		}
		if (frame == 47 && (red != (front ? 650 : 533) || blue != (front ? 335 : 363)))
			return false;
		if (processed != frame + 1 || updated != processed || !validCurve(lut) ||
		    (frame == 0 && (black != 64 || lut[64] < 200)) ||
		    (frame == 23 && (black != 16 || red < 320 || blue < 450)) ||
		    (frame >= 24 && lut[64] != 128)) {
			std::cerr << info.model << " frame " << frame << " black " << black
				  << " gains " << red << "/" << blue << std::endl;
			return false;
		}
		uint64_t energy = uint64_t(last.get(exposure).value()) * last.get(gain).value();
		if (frame == 23)
			dark = energy;
		if (frame == 47)
			bright = energy;
	}

	ipa->stop();
	if (!front) {
		/* Reconfiguring at the same CCT still has to re-sample the grid. */
		info.analogCrop = Rectangle(432, 688, 3840, 2160);
		info.outputSize = Size(1920, 1080);
		if (ipa->configure({ info, ctrls }, &ipaControls) || ipa->start())
			return false;
		ControlList controls(controls::controls);
		controls.set(controls::AwbEnable, false);
		controls.set(controls::ColourTemperature, 6500);
		controls.set(controls::LensShadingCorrectionEnable, false);
		ipa->queueRequest(0, controls);
		ipa->computeParams(0);
		if (params->lscLut != DebayerParams::identityLscLut)
			return false;
		controls.set(controls::LensShadingCorrectionEnable, true);
		ipa->queueRequest(1, controls);
		ipa->computeParams(1);
		if (params->lscLut[0] <= 64 || params->lscLut[0] >= 233 ||
		    params->lscLut[4 * 144 + 1] != 64)
			return false;
		ipa->stop();
	}
	return dark > bright && bright != 0;
}

} /* namespace */

class MtkDipTest : public Test
{
protected:
	int run() override
	{
		if (!testLimits() || !testLensShading())
			return TestFail;

		CameraManager manager;
		IPAModule module(utils::libcameraBuildPath() + "src/ipa/softisp/ipa_softisp.so");
		if (!module.isValid() || !module.load())
			return TestFail;

		return simulate(manager, module, false) && simulate(manager, module, true)
			       ? TestPass : TestFail;
	}
};

TEST_REGISTER(MtkDipTest)

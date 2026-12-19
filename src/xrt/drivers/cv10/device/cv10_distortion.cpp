// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 optical parameters and RGB radial distortion implementation.
 * @ingroup drv_cv10
 */
#include "cv10_distortion.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <vector>

namespace cv10 {
namespace {

float
mix(float a, float b, float t)
{
	return a + (b - a) * t;
}

std::optional<int>
parseIntStrict(std::string_view s)
{
	if (s.empty()) {
		return std::nullopt;
	}
	size_t i = 0;
	bool neg = false;
	if (s[0] == '-' || s[0] == '+') {
		neg = (s[0] == '-');
		i = 1;
	}
	if (i >= s.size()) {
		return std::nullopt;
	}
	long value = 0;
	for (; i < s.size(); i++) {
		if (s[i] < '0' || s[i] > '9') {
			return std::nullopt;
		}
		value = value * 10 + (s[i] - '0');
		if (value > 1000000) {
			return std::nullopt;
		}
	}
	return neg ? -static_cast<int>(value) : static_cast<int>(value);
}

std::string_view
trim(std::string_view s)
{
	while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
		s.remove_prefix(1);
	}
	while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) {
		s.remove_suffix(1);
	}
	return s;
}

std::optional<EyeCalibration>
parseCalibrationText(std::string_view text)
{
	text = trim(text);
	if (text.empty() || text.size() > static_cast<size_t>(kCalibrationMaxBytes)) {
		return std::nullopt;
	}
	/* Split on CRLF / LF / CR, mirroring Android's saved.trim().split("\\R"). */
	std::vector<std::string_view> lines;
	size_t pos = 0;
	while (pos < text.size()) {
		size_t end = pos;
		while (end < text.size() && text[end] != '\n' && text[end] != '\r') {
			end++;
		}
		lines.emplace_back(text.substr(pos, end - pos));
		if (lines.size() > 3) {
			return std::nullopt;
		}
		if (end == text.size()) {
			break;
		}
		if (text[end] == '\r' && end + 1 < text.size() && text[end + 1] == '\n') {
			pos = end + 2;
		} else {
			pos = end + 1;
		}
	}
	if (lines.size() != 3 || lines[0] != kCalibrationHeader) {
		return std::nullopt;
	}

	const auto side_opt = parseIntStrict(lines[1]);
	if (!side_opt || (*side_opt != 3 && *side_opt != 5)) {
		return std::nullopt;
	}
	const int side = *side_opt;
	const int expected = side * side * 2;
	const int step = 260 / (side - 1);
	std::array<int32_t, 50> offsets{};

	std::string_view values = lines[2];
	if (values.empty()) {
		return std::nullopt;
	}
	int count = 0;
	while (true) {
		if (count >= expected) {
			return std::nullopt;
		}
		const size_t comma = values.find(',');
		const std::string_view token = (comma == std::string_view::npos) ? values : values.substr(0, comma);
		const auto value_opt = parseIntStrict(token);
		if (!value_opt) {
			return std::nullopt;
		}
		const int value = *value_opt;
		if (value < -kCalibrationMaxOffset || value > kCalibrationMaxOffset) {
			return std::nullopt;
		}
		const int point = count / 2;
		if ((point % side) > 0 && std::abs(value - offsets[count - 2]) > step) {
			return std::nullopt;
		}
		if (point >= side && std::abs(value - offsets[count - 2 * side]) > step) {
			return std::nullopt;
		}
		offsets[count++] = value;
		if (comma == std::string_view::npos) {
			break;
		}
		values = values.substr(comma + 1);
	}
	if (count != expected) {
		return std::nullopt;
	}

	EyeCalibration cal;
	cal.side = side;
	cal.offsets = offsets;
	return cal;
}

} // namespace

bool
loadCalibrationFile(const std::string &path, EyeCalibration &out)
{
	if (path.empty()) {
		return false;
	}
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		return false;
	}
	char buf[kCalibrationMaxBytes + 2];
	in.read(buf, sizeof(buf));
	const std::streamsize n = in.gcount();
	if (n > kCalibrationMaxBytes || n <= 0) {
		return false;
	}
	const auto parsed = parseCalibrationText(std::string_view(buf, static_cast<size_t>(n)));
	if (!parsed) {
		return false;
	}
	out = *parsed;
	return true;
}

xrt_vec2
correctEyeUv(const EyeCalibration &cal, uint32_t view, xrt_vec2 uv)
{
	if (cal.side <= 0) {
		return uv;
	}
	/* Work in left-eye chart coordinates. Reflect the right eye horizontally. */
	const float chart_u = 0.5f + (uv.x - 0.5f) / kChartWidth * (view == 0 ? 1.0f : -1.0f);
	const float chart_v = 0.5f + (uv.y - 0.5f) / kChartHeight;
	float u = chart_u;
	float v = chart_v;
	const int last = cal.side - 1;

	for (int i = 0; i < 56; ++i) {
		const float x = std::fmin(1.0f, std::fmax(0.0f, u)) * static_cast<float>(last);
		const float y = std::fmin(1.0f, std::fmax(0.0f, v)) * static_cast<float>(last);
		const int col = x < static_cast<float>(last) ? static_cast<int>(x) : last - 1;
		const int row = y < static_cast<float>(last) ? static_cast<int>(y) : last - 1;
		float tx = x - static_cast<float>(col);
		float ty = y - static_cast<float>(row);
		tx = tx * tx * (3.0f - 2.0f * tx);
		ty = ty * ty * (3.0f - 2.0f * ty);
		const int32_t *top = cal.offsets.data() + 2 * (row * cal.side + col);
		const int32_t *bottom = top + 2 * cal.side;
		const float dx = mix(mix(static_cast<float>(top[0]), static_cast<float>(top[2]), tx),
		                     mix(static_cast<float>(bottom[0]), static_cast<float>(bottom[2]), tx), ty) *
		                 0.001f;
		const float dy = mix(mix(static_cast<float>(top[1]), static_cast<float>(top[3]), tx),
		                     mix(static_cast<float>(bottom[1]), static_cast<float>(bottom[3]), tx), ty) *
		                 0.001f;
		const float next_u = chart_u - dx;
		const float next_v = chart_v - dy;
		const bool converged = std::fmax(std::fabs(next_u - u), std::fabs(next_v - v)) < 1e-7f;
		u = next_u;
		v = next_v;
		if (converged) {
			break;
		}
	}
	uv.x += (u - chart_u) * kChartWidth * (view == 0 ? 1.0f : -1.0f);
	uv.y += (v - chart_v) * kChartHeight;
	return uv;
}

void
sampleDistortion(const EyeCalibration &cal,
                 uint32_t view,
                 float u,
                 float v,
                 float angle_right,
                 xrt_uv_triplet &out)
{
	/* Halliday/CV10 optics from the stock P40 runtime. One panel pixel is 24 um. */
	static constexpr float kRadiusMeters[3] = {0.01807f, 0.01800f, 0.01787f};
	static constexpr float kCoefficients[] = {0.9989f, 0.3699f, -0.4853f, 2.306f, -3.277f, 1.604f};
	const float scale_at_unit_radius = 1.5165f;
	const float pixel_meters = kEyePanelMeters / 1600.0f;

	/* The compositor supplies eye-oriented UVs. OEM tangent directions use Y up. */
	const float x = (u - 0.5f) * kEyePanelMeters + (view == 0 ? pixel_meters : 0.0f);
	const float y = (0.5f - v) * kEyePanelMeters + (view == 1 ? pixel_meters : 0.0f);
	const float distance_squared = x * x + y * y;
	const float uv_per_tangent = 0.5f / std::tan(angle_right);
	xrt_vec2 *channels[] = {&out.r, &out.g, &out.b};

	for (int channel = 0; channel < 3; ++channel) {
		const float radius = kRadiusMeters[channel];
		const float r_squared = distance_squared / (radius * radius);
		float scale = kCoefficients[5];
		for (int power = 4; power >= 0; --power) {
			scale = kCoefficients[power] + r_squared * scale;
		}
		const float factor = uv_per_tangent * scale / (radius * scale_at_unit_radius);
		const xrt_vec2 uv = {0.5f + x * factor, 0.5f - y * factor};
		*channels[channel] = correctEyeUv(cal, view, uv);
	}
}

} // namespace cv10

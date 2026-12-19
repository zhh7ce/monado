// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  Unified configuration implementation for drv_cv10.
 * @ingroup drv_cv10
 */
#include "cv10_config.hpp"

#include "cv10_proto.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <system_error>
#include <unistd.h>

namespace cv10 {
namespace {

void
cfgWarn(const std::string &source, const char *fmt, ...)
{
	char msg[512];
	va_list ap;
	va_start(ap, fmt);
	std::vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	if (!source.empty()) {
		std::fprintf(stderr, "CV10 config: %s: %s\n", source.c_str(), msg);
	} else {
		std::fprintf(stderr, "CV10 config: %s\n", msg);
	}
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

std::optional<bool>
parseBool(std::string_view value)
{
	std::string lower(value);
	std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
	if (lower == "1" || lower == "true" || lower == "yes" || lower == "on") {
		return true;
	}
	if (lower == "0" || lower == "false" || lower == "no" || lower == "off") {
		return false;
	}
	return std::nullopt;
}

std::optional<std::string>
envStr(const char *name)
{
	const char *s = std::getenv(name);
	if (s == nullptr || s[0] == '\0') {
		return std::nullopt;
	}
	return std::string(s);
}

} // namespace

Config::Config()
{
	defaults();
}

void
Config::defaults()
{
	ipd_mm = kDefaultIpdMm;
	refresh_hz = kDefaultRefreshHz;
	eye_height_m = kDefaultEyeHeightM;
	panel_wake = true;
	log_verbose = false;
	brightness = kBrightnessUnchanged;
	brightness_max = kDefaultBrightnessMax;
	panel_off_on_exit = false;
	eye_profile.clear();
	connector.clear();
	config_path.clear();
}

bool
Config::setValue(std::string_view key, std::string_view value, const std::string &source)
{
	const std::string k(key);
	const std::string v(value);
	if (k == "ipd_mm" || k == "eye_height_m") {
		char *end = nullptr;
		const double parsed = std::strtod(v.c_str(), &end);
		if (end == v.c_str() || *end != '\0' || !std::isfinite(parsed)) {
			cfgWarn(source, "invalid %s='%s', ignored", k.c_str(), v.c_str());
			return false;
		}
		if (k == "ipd_mm") {
			ipd_mm = static_cast<float>(parsed);
		} else {
			eye_height_m = static_cast<float>(parsed);
		}
		return true;
	}
	if (k == "refresh" || k == "brightness" || k == "brightness_max") {
		char *end = nullptr;
		const long parsed = std::strtol(v.c_str(), &end, 10);
		const bool valid_syntax = end != v.c_str() && *end == '\0';
		bool valid = valid_syntax;
		if (k == "refresh") {
			valid = valid && parsed >= -100000 && parsed <= 100000;
		} else if (k == "brightness") {
			valid = valid && parsed >= -1 && parsed <= 1000;
		} else {
			valid = valid && parsed >= -1000 && parsed <= 1000;
		}
		if (!valid) {
			cfgWarn(source, "invalid %s='%s', ignored", k.c_str(), v.c_str());
			return false;
		}
		if (k == "refresh") {
			refresh_hz = static_cast<int>(parsed);
		} else if (k == "brightness") {
			brightness = static_cast<int>(parsed);
		} else {
			brightness_max = static_cast<int>(parsed);
		}
		return true;
	}
	if (k == "panel_wake" || k == "log_verbose" || k == "panel_off_on_exit") {
		const auto parsed = parseBool(value);
		if (!parsed) {
			cfgWarn(source, "invalid %s='%s', ignored", k.c_str(), v.c_str());
			return false;
		}
		if (k == "panel_wake") {
			panel_wake = *parsed;
		} else if (k == "log_verbose") {
			log_verbose = *parsed;
		} else {
			panel_off_on_exit = *parsed;
		}
		return true;
	}
	if (k == "eye_profile") {
		eye_profile = v;
		return true;
	}
	if (k == "connector") {
		connector = v;
		return true;
	}
	cfgWarn(source, "unknown key '%s', ignored", k.c_str());
	return false;
}

bool
Config::parseText(std::string_view text, const std::string &source)
{
	size_t pos = 0;
	size_t line_no = 0;
	while (pos < text.size()) {
		size_t end = text.find('\n', pos);
		std::string_view line = (end == std::string_view::npos) ? text.substr(pos) : text.substr(pos, end - pos);
		pos = (end == std::string_view::npos) ? text.size() : end + 1;
		line_no++;
		if (line.size() >= 1024) {
			cfgWarn(source, "line %zu too long, ignored", line_no);
			continue;
		}
		line = trim(line);
		if (line.empty() || line.front() == '#' || line.front() == ';') {
			continue;
		}
		const size_t eq = line.find('=');
		if (eq == std::string_view::npos) {
			cfgWarn(source, "line %zu has no '=', ignored", line_no);
			continue;
		}
		const std::string_view key = trim(line.substr(0, eq));
		const std::string_view value = trim(line.substr(eq + 1));
		if (key.empty()) {
			cfgWarn(source, "line %zu has empty key, ignored", line_no);
			continue;
		}
		setValue(key, value, source);
	}
	return true;
}

void
Config::applyEnv()
{
	const struct
	{
		const char *env;
		const char *key;
	} vars[] = {
	    {"CV10_IPD_MM", "ipd_mm"},
	    {"CV10_REFRESH", "refresh"},
	    {"CV10_EYE_HEIGHT_M", "eye_height_m"},
	    {"CV10_PANEL_WAKE", "panel_wake"},
	    {"CV10_LOG_VERBOSE", "log_verbose"},
	    {"CV10_BRIGHTNESS", "brightness"},
	    {"CV10_BRIGHTNESS_MAX", "brightness_max"},
	    {"CV10_PANEL_OFF_ON_EXIT", "panel_off_on_exit"},
	    {"CV10_EYE_PROFILE", "eye_profile"},
	    {"CV10_CONNECTOR", "connector"},
	};
	for (const auto &var : vars) {
		if (const auto value = envStr(var.env)) {
			setValue(var.key, *value, std::string("$") + var.env);
		}
	}
}

void
Config::validate(const std::string &source)
{
	if (!(ipd_mm >= kMinIpdMm && ipd_mm <= kMaxIpdMm)) {
		const float clamped = ipd_mm < kMinIpdMm ? kMinIpdMm : kMaxIpdMm;
		cfgWarn(source, "ipd_mm=%.2f out of [%.0f, %.0f], clamping to %.0f", static_cast<double>(ipd_mm),
		        static_cast<double>(kMinIpdMm), static_cast<double>(kMaxIpdMm), static_cast<double>(clamped));
		ipd_mm = clamped;
	}
	if (refresh_hz < kMinRefreshHz || refresh_hz > kMaxRefreshHz) {
		cfgWarn(source, "refresh=%d out of [%d, %d], using fallback %d", refresh_hz, kMinRefreshHz,
		        kMaxRefreshHz, kDefaultRefreshHz);
		refresh_hz = kDefaultRefreshHz;
	}
	if (!(eye_height_m >= kMinEyeHeightM && eye_height_m <= kMaxEyeHeightM)) {
		cfgWarn(source, "eye_height_m=%.3f out of [%.1f, %.1f], using %.2f",
		        static_cast<double>(eye_height_m), static_cast<double>(kMinEyeHeightM),
		        static_cast<double>(kMaxEyeHeightM), static_cast<double>(kDefaultEyeHeightM));
		eye_height_m = kDefaultEyeHeightM;
	}
	if (brightness_max < 0 || brightness_max > kBrightnessMaxLevel) {
		const int clamped = brightness_max < 0 ? 0
		                                       : (brightness_max > kBrightnessMaxLevel ? kBrightnessMaxLevel
		                                                                                  : brightness_max);
		cfgWarn(source, "brightness_max=%d out of [0, %d], clamping to %d", brightness_max,
		        kBrightnessMaxLevel, clamped);
		brightness_max = clamped;
	}
	if (brightness < kBrightnessUnchanged) {
		cfgWarn(source, "brightness=%d below -1, treating as 'leave unchanged'", brightness);
		brightness = kBrightnessUnchanged;
	} else if (brightness > brightness_max) {
		cfgWarn(source, "brightness=%d above brightness_max=%d, clamping to %d", brightness, brightness_max,
		        brightness_max);
		brightness = brightness_max;
	}
}

bool
Config::resolvePath(std::string &out)
{
	out.clear();
	if (const auto override = envStr("CV10_CONFIG")) {
		out = *override;
		return true;
	}
	if (const auto xdg = envStr("XDG_CONFIG_HOME")) {
		out = *xdg + "/monado/cv10.conf";
		return true;
	}
	if (const auto home = envStr("HOME")) {
		out = *home + "/.config/monado/cv10.conf";
		return true;
	}
	return false;
}

void
Config::load()
{
	defaults();
	if (resolvePath(config_path)) {
		std::ifstream in(config_path, std::ios::binary);
		if (in) {
			std::string content;
			constexpr size_t kMaxBytes = 16383;
			char buf[kMaxBytes + 1];
			in.read(buf, static_cast<std::streamsize>(kMaxBytes));
			const std::streamsize got = in.gcount();
			if (got == static_cast<std::streamsize>(kMaxBytes) && in.peek() != std::char_traits<char>::eof()) {
				cfgWarn(config_path, "file larger than %zu bytes, extra ignored", kMaxBytes);
			}
			content.assign(buf, static_cast<size_t>(got));
			parseText(content, config_path);
		}
	} else {
		cfgWarn("env", "cannot resolve config path (HOME/XDG_CONFIG_HOME unset), using defaults");
	}
	applyEnv();
	validate("effective");
}

bool
Config::storeKey(const std::string &path, std::string_view key, std::string_view value)
{
	if (path.empty() || key.empty()) {
		return false;
	}
	const std::filesystem::path target(path);
	if (target.has_parent_path()) {
		std::error_code ec;
		std::filesystem::create_directories(target.parent_path(), ec);
		if (ec) {
			cfgWarn(path, "cannot create directory %s: %s", target.parent_path().c_str(), ec.message().c_str());
			return false;
		}
	}
	const std::string tmp_path = path + ".tmp." + std::to_string(static_cast<long>(getpid()));
	std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
	if (!out) {
		cfgWarn(path, "cannot write %s: %s", tmp_path.c_str(), std::strerror(errno));
		return false;
	}

	std::ifstream in(path, std::ios::binary);
	std::string content;
	if (in) {
		content.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
	} else {
		out << "# CV10 Linux driver configuration (managed by drv_cv10 / cv10-ctl)\n";
	}

	bool replaced = false;
	bool last_was_newline = true;
	size_t pos = 0;
	while (pos < content.size()) {
		const size_t nl = content.find('\n', pos);
		const size_t end = (nl == std::string::npos) ? content.size() : nl + 1;
		std::string line = content.substr(pos, end - pos);
		last_was_newline = !line.empty() && line.back() == '\n';
		std::string_view sv(line);
		if (!sv.empty() && sv.back() == '\n') {
			sv.remove_suffix(1);
		}
		const size_t eq = sv.find('=');
		bool match = false;
		if (eq != std::string_view::npos) {
			std::string_view k = trim(std::string_view(sv).substr(0, eq));
			match = trim(k) == key;
		}
		if (match && !replaced) {
			out << key << " = " << value << '\n';
			replaced = true;
		} else {
			out.write(line.data(), static_cast<std::streamsize>(line.size()));
		}
		pos = end;
	}

	if (!replaced) {
		if (!last_was_newline) {
			out.put('\n');
		}
		out << key << " = " << value << '\n';
	}
	out.flush();
	if (!out) {
		out.close();
		cfgWarn(path, "cannot flush %s: %s", tmp_path.c_str(), std::strerror(errno));
		std::remove(tmp_path.c_str());
		return false;
	}
	out.close();
	if (std::rename(tmp_path.c_str(), path.c_str()) != 0) {
		cfgWarn(path, "cannot replace %s: %s", path.c_str(), std::strerror(errno));
		std::remove(tmp_path.c_str());
		return false;
	}
	return true;
}

std::string
Config::expandPath(std::string_view in)
{
	if (in.size() >= 1 && in[0] == '~' && (in.size() == 1 || in[1] == '/')) {
		if (const auto home = envStr("HOME")) {
			return *home + std::string(in.substr(1));
		}
	}
	return std::string(in);
}

std::string
Config::defaultEyeProfile() const
{
	std::string dir;
	if (!config_path.empty()) {
		dir = config_path;
	} else if (!resolvePath(dir)) {
		return {};
	}
	const size_t slash = dir.rfind('/');
	if (slash != std::string::npos) {
		dir.resize(slash);
	} else {
		dir = ".";
	}
	return dir + "/cv10-eye.cv10";
}

int
Config::brightnessLevelFromFloat(float brightness) const
{
	if (brightness_max <= 0) {
		return 0;
	}
	if (!std::isfinite(brightness) || brightness <= 0.0f) {
		return 0;
	}
	if (brightness >= 1.0f) {
		return brightness_max;
	}
	int level = static_cast<int>(std::lroundf(brightness * static_cast<float>(brightness_max)));
	level = std::clamp(level, 0, brightness_max);
	return level;
}

float
Config::brightnessFloatFromLevel(int level) const
{
	if (brightness_max <= 0) {
		return 0.0f;
	}
	if (level <= 0) {
		return 0.0f;
	}
	if (level >= brightness_max) {
		return 1.0f;
	}
	return static_cast<float>(level) / static_cast<float>(brightness_max);
}

} // namespace cv10

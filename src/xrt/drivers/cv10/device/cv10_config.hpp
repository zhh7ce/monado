// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  Unified configuration for the HUAWEI VR Glass CV10 driver.
 * @ingroup drv_cv10
 *
 * Configuration is read from $CV10_CONFIG or $XDG_CONFIG_HOME/monado/cv10.conf
 * (default ~/.config/monado/cv10.conf) as "key = value" lines. CV10_*
 * environment variables override the file values. No Monado / libusb
 * dependencies, so it can be unit-tested on the host and reused by cv10-ctl.
 */
#pragma once

#include <cstddef>
#include <string>
#include <string_view>

namespace cv10 {

inline constexpr float kDefaultIpdMm = 71.0f;
inline constexpr float kMinIpdMm = 55.0f;
inline constexpr float kMaxIpdMm = 80.0f;
inline constexpr int kDefaultRefreshHz = 90;
inline constexpr int kMinRefreshHz = 30;
inline constexpr int kMaxRefreshHz = 240;
inline constexpr float kDefaultEyeHeightM = 1.50f;
inline constexpr float kMinEyeHeightM = 0.5f;
inline constexpr float kMaxEyeHeightM = 2.5f;
/*! Default level count exposed (Android version exposes 0..4). */
inline constexpr int kDefaultBrightnessMax = 4;
/*! Sentinel: do not write brightness on connect, keep current backlight. */
inline constexpr int kBrightnessUnchanged = -1;

/*! Effective driver configuration. */
class Config
{
public:
	float ipd_mm = kDefaultIpdMm;             //!< Virtual IPD in millimetres (55..80).
	int refresh_hz = kDefaultRefreshHz;       //!< Expected refresh rate / DRM fallback.
	float eye_height_m = kDefaultEyeHeightM;  //!< Eye height for the head model in metres.
	bool panel_wake = true;                   //!< Asynchronously wake panel / switch cable to PC.
	bool log_verbose = false;                 //!< Verbose USB / IMU logging.
	int brightness = kBrightnessUnchanged;    //!< 0..brightness_max, or -1 = unchanged.
	int brightness_max = kDefaultBrightnessMax; //!< Highest selectable level (0..9).
	bool panel_off_on_exit = false;           //!< Send AT^SWITCHSCREEN=0 on destroy.
	std::string eye_profile;                  //!< Optional .cv10 eye profile ("" = default path).
	std::string connector;                    //!< Optional compositor connector override.
	std::string config_path;                  //!< Resolved config file path ("" if unresolved).

	Config();

	void defaults();

	/*! Parses key = value text; fields not mentioned stay untouched. Returns false only on invalid args. */
	bool parseText(std::string_view text, const std::string &source = "config");

	/*! Applies CV10_* environment overrides on top of file values. */
	void applyEnv();

	/*! Validates and clamps/defaults out-of-range values with warnings. */
	void validate(const std::string &source = "config");

	/*! Loads defaults, config file (if present), env overrides, then validates. */
	void load();

	/*! Resolves $CV10_CONFIG, else $XDG_CONFIG_HOME/monado/cv10.conf, else ~/.config/monado/cv10.conf. */
	static bool resolvePath(std::string &out);

	/*! Persists one key into the config file, keeping other lines and comments. */
	static bool storeKey(const std::string &path, std::string_view key, std::string_view value);

	/*! Expands a leading ~/ using $HOME. */
	static std::string expandPath(std::string_view in);

	/*! Default eye profile path next to the config file. */
	std::string defaultEyeProfile() const;

	/*! Maps a Monado 0..1 brightness float to a 0..brightness_max HID level. */
	int brightnessLevelFromFloat(float brightness) const;

	/*! Maps a HID level to a Monado 0..1 brightness float. */
	float brightnessFloatFromLevel(int level) const;

private:
	bool setValue(std::string_view key, std::string_view value, const std::string &source);
};

} // namespace cv10

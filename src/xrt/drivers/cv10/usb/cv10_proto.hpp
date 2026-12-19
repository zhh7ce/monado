// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 wire constants and pure parser functions (host-testable).
 * @ingroup drv_cv10
 *
 * Header-only, no libusb / threading / Monado dependencies. Used by the USB
 * state machine and by the host unit tests.
 */
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <regex>
#include <span>
#include <string_view>

namespace cv10 {

/* ---------- motion sample contract (produced by usb, consumed by device/tools) ---------- */

/*! Plain 3-vector used inside motion samples. */
struct Vec3
{
	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
};

/*!
 * One parsed CV10 motion sensor frame with host timestamping.
 *
 * device_ns comes from the HID report, monotonic_ns is the mapped host
 * CLOCK_MONOTONIC arrival time, discontinuity is set when a timestamp
 * gap/rollback or queue drop occurred, and generation increments every time
 * the stream (re)starts so consumers reset on reconnect.
 */
struct MotionSample
{
	int64_t device_ns = 0;      //!< Device clock, nanoseconds.
	int64_t monotonic_ns = 0;   //!< Host monotonic arrival time, nanoseconds.
	Vec3 accel;                 //!< m/s^2.
	Vec3 gyro;                  //!< rad/s.
	bool discontinuity = false; //!< True when this sample starts a new continuous segment.
	uint32_t generation = 0;    //!< USB stream generation, incremented on every (re)connect.
};

/* ---------- wire constants ---------- */

/* Interface 3: motion / wear sensor HID reports. */
inline constexpr int kMotionInterface = 3;
inline constexpr unsigned char kMotionEp = 0x84;
inline constexpr int kMotionPacketSize = 60;
inline constexpr int kMotionReportId = 1;
/* setSensor payload is {id, sensor, 0, 0, 0} via HID SET_REPORT. */
inline constexpr int kSensorPayloadLen = 5;

/* Interface 0: PCUI AT command channel. */
inline constexpr int kPcuiInterface = 0;
inline constexpr uint8_t kPcuiClass = 0xff;
inline constexpr uint8_t kPcuiSubclass = 0x13;
inline constexpr uint8_t kPcuiProtocol = 0x12;
inline constexpr unsigned char kPcuiEpOut = 0x01;
inline constexpr unsigned char kPcuiEpIn = 0x81;

/* HID report type placed in wValue high byte (feature report). */
inline constexpr uint16_t kHidFeatureReport = 0x0300;
/* GET_REPORT wValue for the proximity/wear status feature report (id 4). */
inline constexpr uint16_t kWearReportValue = 0x0304;

/* Interface 3 backlight: SET_REPORT 03 <level>, then GET_REPORT 0A. */
inline constexpr unsigned char kBrightnessReportId = 0x03;
inline constexpr uint16_t kBrightnessSetValue = 0x0303;
inline constexpr uint16_t kBrightnessGetValue = 0x030a;
/*! Hardware backlight levels accepted by the device are 0..9. */
inline constexpr int kBrightnessMaxLevel = 9;

/* ---------- 60-byte HID motion report parser ---------- */

inline std::optional<MotionSample>
parseMotionReport(std::span<const unsigned char> report)
{
	if (report.size() != static_cast<size_t>(kMotionPacketSize)) {
		return std::nullopt;
	}
	const unsigned char *buf = report.data();
	auto readLe32 = [](const unsigned char *p) {
		return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
		       (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
	};
	auto readLeFloat = [&](const unsigned char *p) {
		const uint32_t bits = readLe32(p);
		float value;
		std::memcpy(&value, &bits, sizeof(value));
		return value;
	};

	/* Validation identical to Android Cv10UsbReader.read(). */
	if (buf[0] != kMotionReportId || readLe32(buf + 12) != 0 || readLe32(buf + 28) != 1) {
		return std::nullopt;
	}
	const uint64_t ns = (static_cast<uint64_t>(readLe32(buf + 4)) << 32) | readLe32(buf + 8);
	if (ns == 0) {
		return std::nullopt;
	}
	MotionSample sample;
	sample.device_ns = static_cast<int64_t>(ns);
	constexpr float kGravity = 9.8f;
	constexpr float kDegToRad = 0.017453292519943295f;
	sample.accel = Vec3{readLeFloat(buf + 16) * kGravity, readLeFloat(buf + 20) * kGravity,
	                    readLeFloat(buf + 24) * kGravity};
	sample.gyro = Vec3{readLeFloat(buf + 32) * kDegToRad, readLeFloat(buf + 36) * kDegToRad,
	                   readLeFloat(buf + 40) * kDegToRad};
	const bool finite = std::isfinite(sample.accel.x) && std::isfinite(sample.accel.y) &&
	                    std::isfinite(sample.accel.z) && std::isfinite(sample.gyro.x) &&
	                    std::isfinite(sample.gyro.y) && std::isfinite(sample.gyro.z);
	if (!finite) {
		return std::nullopt;
	}
	return sample;
}

/* ---------- PCUI AT reply parsing ---------- */

/*! Returns true if any CR/LF-delimited line equals @p token ("OK"/"ERROR"). */
inline bool
atHasLine(std::string_view reply, std::string_view token)
{
	size_t pos = 0;
	while (pos < reply.size()) {
		const size_t end = reply.find_first_of("\r\n", pos);
		const std::string_view line =
		    (end == std::string_view::npos) ? reply.substr(pos) : reply.substr(pos, end - pos);
		if (line == token) {
			return true;
		}
		if (end == std::string_view::npos) {
			break;
		}
		pos = reply.find_first_not_of("\r\n", end);
		if (pos == std::string_view::npos) {
			break;
		}
	}
	return false;
}

/*! Returns true if the reply contains an OK line (and no ERROR line). */
inline bool
atReplyOk(std::string_view reply)
{
	return atHasLine(reply, "OK") && !atHasLine(reply, "ERROR");
}

/*!
 * Parses an AT^GETSOURCE? reply of the form
 * "^SOURCE TYPE(0:phone, 1:PC):<0|1>".
 * Returns 0 (phone) or 1 (PC) if found.
 */
inline std::optional<int>
atParseSource(std::string_view reply)
{
	static constexpr std::string_view kNeedle = "^SOURCE TYPE(0:phone, 1:PC):";
	const size_t pos = reply.find(kNeedle);
	if (pos == std::string_view::npos) {
		return std::nullopt;
	}
	const size_t value_pos = pos + kNeedle.size();
	if (value_pos >= reply.size()) {
		return std::nullopt;
	}
	if (reply[value_pos] == '0') {
		return 0;
	}
	if (reply[value_pos] == '1') {
		return 1;
	}
	return std::nullopt;
}

/*! Returns true if the AT^CABLEINFO? reply reports an original VL105 cable box. */
inline bool
atIsVl105Cable(std::string_view reply)
{
	static const std::regex kPattern("\\^CABLEINFO=1[0-9A-Fa-f]{8}[0-9]{3}[+-][0-9]{3}");
	return std::regex_search(reply.begin(), reply.end(), kPattern);
}

/*! Case-insensitive substring search. */
inline bool
atContainsCaseInsensitive(std::string_view reply, std::string_view needle)
{
	if (needle.empty()) {
		return true;
	}
	auto iequals = [](char a, char b) {
		return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
	};
	return std::search(reply.begin(), reply.end(), needle.begin(), needle.end(), iequals) != reply.end();
}

} // namespace cv10

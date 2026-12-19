// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 HID channel (USB interface 3): motion IN + feature reports.
 * @ingroup drv_cv10
 *
 * Owns one libusb handle claimed on interface 3, its mutex, the interrupt IN
 * endpoint for motion reports and the EP0 class control transfers used for
 * HID feature reports (setSensor / wear / brightness). Cadence, reconnect and
 * command semantics stay in cv10::Usb.
 */
#pragma once

#include <mutex>
#include <string>

struct libusb_device;
struct libusb_device_handle;

namespace cv10 {

class HidChannel
{
public:
	HidChannel() = default;
	~HidChannel();
	HidChannel(const HidChannel &) = delete;
	HidChannel &operator=(const HidChannel &) = delete;

	/*!
	 * Open @p device and claim interface 3. Enables the motion sensor
	 * (required) and the proximity/wear sensor (optional). The caller keeps
	 * the device alive for the duration of this call.
	 */
	bool open(libusb_device *device, bool verbose = false);

	/*! Release the interface and close the handle. */
	void close();

	bool isOpen() const;

	/*!
	 * Read one interrupt IN report (motion stream).
	 * Returns the libusb status; @p transferred receives the byte count.
	 */
	int readInterrupt(unsigned char *buf, int len, int timeout_ms, int &transferred);

	/*! Read the proximity/wear feature report: 1, 0, or false when unavailable. */
	bool readWear(int &state);

	/*! Read the backlight feature report (0..kBrightnessMaxLevel). */
	bool getBrightness(int &out_level);

	/*!
	 * Write backlight level 0..kBrightnessMaxLevel, wait for the firmware
	 * cache update and verify by readback.
	 */
	bool setBrightness(int level, int *out_readback = nullptr);

	std::string lastError() const;

private:
	int setSensor(int id, int sensor, bool verbose);
	void setError(const char *fmt, ...);

	libusb_device_handle *handle_ = nullptr;
	int iface_ = -1;
	unsigned char ep_in_ = 0x84;
	mutable std::mutex mutex_;
	mutable std::mutex error_mutex_;
	std::string last_error_;
};

} // namespace cv10

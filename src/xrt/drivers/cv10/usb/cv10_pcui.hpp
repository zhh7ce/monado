// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 PCUI channel (USB interface 0): AT command transport.
 * @ingroup drv_cv10
 *
 * Owns one libusb handle claimed on interface 0 and its mutex. Sends one AT
 * command per query over bulk OUT and collects the reply from bulk IN until
 * an OK/ERROR line or timeout. Reply semantics stay in cv10::Usb.
 */
#pragma once

#include <mutex>
#include <string>
#include <string_view>

struct libusb_device;
struct libusb_device_handle;

namespace cv10 {

class PcuiChannel
{
public:
	PcuiChannel() = default;
	~PcuiChannel();
	PcuiChannel(const PcuiChannel &) = delete;
	PcuiChannel &operator=(const PcuiChannel &) = delete;

	/*! Open @p device and claim PCUI interface 0. */
	bool open(libusb_device *device);

	/*! Release the interface and close the handle. */
	void close();

	bool isOpen() const;

	/*!
	 * Send one AT command and collect the reply until OK/ERROR or timeout.
	 * Returns 0 when a reply was collected, -1 on failure/timeout.
	 */
	int query(std::string_view cmd, std::string &reply, int timeout_ms, long *elapsed_ms = nullptr);

	std::string lastError() const;

private:
	void setError(const char *fmt, ...);

	libusb_device_handle *handle_ = nullptr;
	int iface_ = -1;
	unsigned char ep_out_ = 0x01;
	unsigned char ep_in_ = 0x81;
	mutable std::mutex mutex_;
	mutable std::mutex error_mutex_;
	std::string last_error_;
};

} // namespace cv10

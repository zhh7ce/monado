// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 HID channel implementation (interface 3).
 * @ingroup drv_cv10
 */
#include "cv10_hid.hpp"

#include "cv10_proto.hpp"

#include <libusb-1.0/libusb.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <thread>

namespace cv10 {
namespace {

/* EP0 acknowledges the write before the firmware updates its brightness cache. */
constexpr unsigned int kBrightnessTransferTimeoutMs = 350;
constexpr int64_t kBrightnessReadbackDelayNs = 60LL * 1000 * 1000;

using ConfigPtr = std::unique_ptr<libusb_config_descriptor, decltype(&libusb_free_config_descriptor)>;

} // namespace

HidChannel::~HidChannel()
{
	close();
}

void
HidChannel::setError(const char *fmt, ...)
{
	char msg[256];
	va_list ap;
	va_start(ap, fmt);
	std::vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	std::lock_guard lk(error_mutex_);
	last_error_ = msg;
}

std::string
HidChannel::lastError() const
{
	std::lock_guard lk(error_mutex_);
	return last_error_;
}

bool
HidChannel::isOpen() const
{
	return handle_ != nullptr;
}

int
HidChannel::setSensor(int id, int sensor, bool verbose)
{
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr) {
		return -1;
	}
	const unsigned char payload[kSensorPayloadLen] = {static_cast<unsigned char>(id),
	                                                  static_cast<unsigned char>(sensor), 0, 0, 0};
	const int ret = libusb_control_transfer(handle_, 0x21, 0x09,
	                                        static_cast<uint16_t>(kHidFeatureReport | id),
	                                        static_cast<uint16_t>(iface_),
	                                        const_cast<unsigned char *>(payload), sizeof(payload), 500);
	if (verbose) {
		std::fprintf(stderr, "[usb:hid] setSensor(%d,%d) -> %d\n", id, sensor, ret);
	}
	return ret;
}

bool
HidChannel::open(libusb_device *device, bool verbose)
{
	if (handle_ != nullptr) {
		return true;
	}
	if (device == nullptr) {
		setError("未发现 CV10 USB 设备 12d1:107e");
		return false;
	}
	libusb_config_descriptor *raw_config = nullptr;
	if (libusb_get_active_config_descriptor(device, &raw_config) != 0 || raw_config == nullptr) {
		setError("无法读取 USB 配置描述符");
		return false;
	}
	ConfigPtr config(raw_config, libusb_free_config_descriptor);

	int iface_number = -1;
	unsigned char ep_in = kMotionEp;
	for (int i = 0; i < config->bNumInterfaces && iface_number < 0; i++) {
		const libusb_interface &iface = config->interface[i];
		for (int a = 0; a < iface.num_altsetting; a++) {
			const libusb_interface_descriptor &alts = iface.altsetting[a];
			if (alts.bInterfaceNumber != kMotionInterface || alts.bInterfaceClass != LIBUSB_CLASS_HID) {
				continue;
			}
			for (int e = 0; e < alts.bNumEndpoints; e++) {
				const libusb_endpoint_descriptor &ep = alts.endpoint[e];
				if ((ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_INTERRUPT &&
				    (ep.bEndpointAddress & LIBUSB_ENDPOINT_IN) != 0 &&
				    ep.wMaxPacketSize >= kMotionPacketSize) {
					iface_number = alts.bInterfaceNumber;
					ep_in = ep.bEndpointAddress;
					break;
				}
			}
		}
	}
	if (iface_number < 0) {
		setError("未在接口 3 找到 HID 中断 IN 端点（0x84），设备描述符与 CV10 实测不符");
		return false;
	}

	libusb_device_handle *handle = nullptr;
	int ret = libusb_open(device, &handle);
	if (ret != 0) {
		setError("打开 USB 设备失败: %s（检查 udev 规则或改用 root）", libusb_error_name(ret));
		return false;
	}
#ifdef __linux__
	(void)libusb_set_auto_detach_kernel_driver(handle, 1);
#endif
	ret = libusb_claim_interface(handle, iface_number);
	if (ret != 0) {
		(void)libusb_detach_kernel_driver(handle, iface_number);
		ret = libusb_claim_interface(handle, iface_number);
	}
	if (ret != 0) {
		setError("claim 接口 %d 失败: %s（可能被内核驱动或其他进程占用）", iface_number,
		         libusb_error_name(ret));
		libusb_close(handle);
		return false;
	}
	(void)libusb_clear_halt(handle, ep_in);

	handle_ = handle;
	iface_ = iface_number;
	ep_in_ = ep_in;
	if (setSensor(5, 2, verbose) != kSensorPayloadLen) {
		setError("setSensor(5,2) 启用运动传感器失败（未收到 5 字节确认）");
		close();
		return false;
	}
	/* Proximity/wear sensor is optional for motion but gates panel backlight. */
	const bool proximity_enabled = (setSensor(5, 4, verbose) == kSensorPayloadLen);
	if (!proximity_enabled && verbose) {
		std::fprintf(stderr, "[usb:hid] setSensor(5,4) 佩戴传感器启用失败（继续）\n");
	}
	return true;
}

void
HidChannel::close()
{
	std::lock_guard lk(mutex_);
	if (handle_ != nullptr) {
		if (iface_ >= 0) {
			(void)libusb_release_interface(handle_, iface_);
		}
		libusb_close(handle_);
	}
	handle_ = nullptr;
	iface_ = -1;
}

int
HidChannel::readInterrupt(unsigned char *buf, int len, int timeout_ms, int &transferred)
{
	transferred = 0;
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr) {
		return LIBUSB_ERROR_NO_DEVICE;
	}
	return libusb_interrupt_transfer(handle_, ep_in_, buf, len, &transferred, timeout_ms);
}

bool
HidChannel::readWear(int &state)
{
	unsigned char value = 0;
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr) {
		return false;
	}
	const int ret = libusb_control_transfer(handle_, 0xa1, 0x01, kWearReportValue,
	                                        static_cast<uint16_t>(iface_), &value, 1, 150);
	if (ret == 1 && (value == 0 || value == 1)) {
		state = value;
		return true;
	}
	return false;
}

bool
HidChannel::getBrightness(int &out_level)
{
	unsigned char value = 0;
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr) {
		setError("USB 设备未打开，无法读取亮度");
		return false;
	}
	const int ret = libusb_control_transfer(handle_, 0xa1, 0x01, kBrightnessGetValue,
	                                        static_cast<uint16_t>(iface_), &value, 1,
	                                        kBrightnessTransferTimeoutMs);
	if (ret != 1) {
		setError("亮度读取失败: %s (ret=%d)", ret < 0 ? libusb_error_name(ret) : "short transfer", ret);
		return false;
	}
	if (value > kBrightnessMaxLevel) {
		setError("亮度回读值非法: %u", static_cast<unsigned>(value));
		return false;
	}
	out_level = static_cast<int>(value);
	return true;
}

bool
HidChannel::setBrightness(int level, int *out_readback)
{
	unsigned char value = 0;
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr) {
		setError("USB 设备未打开，无法设置亮度");
		return false;
	}
	const unsigned char report[2] = {kBrightnessReportId, static_cast<unsigned char>(level)};
	int ret = libusb_control_transfer(handle_, 0x21, 0x09, kBrightnessSetValue,
	                                  static_cast<uint16_t>(iface_),
	                                  const_cast<unsigned char *>(report), sizeof(report),
	                                  kBrightnessTransferTimeoutMs);
	if (ret != static_cast<int>(sizeof(report))) {
		setError("亮度写入失败: %s (ret=%d)", ret < 0 ? libusb_error_name(ret) : "short transfer", ret);
		return false;
	}
	/* Match Android: EP0 acks before the headset task updates its cache. */
	std::this_thread::sleep_for(std::chrono::nanoseconds(kBrightnessReadbackDelayNs));
	ret = libusb_control_transfer(handle_, 0xa1, 0x01, kBrightnessGetValue,
	                              static_cast<uint16_t>(iface_), &value, 1,
	                              kBrightnessTransferTimeoutMs);
	if (ret != 1) {
		setError("亮度回读失败: %s (ret=%d)", ret < 0 ? libusb_error_name(ret) : "short transfer", ret);
		return false;
	}
	if (static_cast<int>(value) != level) {
		setError("亮度写入校验失败: 请求 %d，回读 %u", level, static_cast<unsigned>(value));
		return false;
	}
	if (out_readback != nullptr) {
		*out_readback = static_cast<int>(value);
	}
	return true;
}

} // namespace cv10

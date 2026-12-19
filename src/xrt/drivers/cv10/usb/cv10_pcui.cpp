// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 PCUI channel implementation (interface 0).
 * @ingroup drv_cv10
 */
#include "cv10_pcui.hpp"

#include "cv10_proto.hpp"

#include <libusb-1.0/libusb.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>

namespace cv10 {
namespace {

using ConfigPtr = std::unique_ptr<libusb_config_descriptor, decltype(&libusb_free_config_descriptor)>;

int64_t
monoMs()
{
	return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch())
	    .count();
}

} // namespace

PcuiChannel::~PcuiChannel()
{
	close();
}

void
PcuiChannel::setError(const char *fmt, ...)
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
PcuiChannel::lastError() const
{
	std::lock_guard lk(error_mutex_);
	return last_error_;
}

bool
PcuiChannel::isOpen() const
{
	return handle_ != nullptr;
}

bool
PcuiChannel::open(libusb_device *device)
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
	unsigned char ep_out = kPcuiEpOut;
	unsigned char ep_in = kPcuiEpIn;
	for (int i = 0; i < config->bNumInterfaces && iface_number < 0; i++) {
		const libusb_interface &iface = config->interface[i];
		for (int a = 0; a < iface.num_altsetting; a++) {
			const libusb_interface_descriptor &alts = iface.altsetting[a];
			if (alts.bInterfaceNumber != kPcuiInterface || alts.bInterfaceClass != kPcuiClass ||
			    alts.bInterfaceSubClass != kPcuiSubclass || alts.bInterfaceProtocol != kPcuiProtocol) {
				continue;
			}
			unsigned char out_addr = 0;
			unsigned char in_addr = 0;
			for (int e = 0; e < alts.bNumEndpoints; e++) {
				const libusb_endpoint_descriptor &ep = alts.endpoint[e];
				if ((ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK) {
					continue;
				}
				if (ep.bEndpointAddress == kPcuiEpOut) {
					out_addr = ep.bEndpointAddress;
				} else if (ep.bEndpointAddress == kPcuiEpIn) {
					in_addr = ep.bEndpointAddress;
				}
			}
			if (out_addr != 0 && in_addr != 0) {
				iface_number = alts.bInterfaceNumber;
				ep_out = out_addr;
				ep_in = in_addr;
			}
		}
	}
	if (iface_number < 0) {
		setError("未找到 PCUI 接口 0（ff/13/12, bulk 0x01/0x81），设备描述符与 CV10 实测不符");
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
		setError("claim PCUI 接口 0 失败: %s（被占用或权限不足）", libusb_error_name(ret));
		libusb_close(handle);
		return false;
	}
	handle_ = handle;
	iface_ = iface_number;
	ep_out_ = ep_out;
	ep_in_ = ep_in;
	return true;
}

void
PcuiChannel::close()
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
PcuiChannel::query(std::string_view cmd, std::string &reply, int timeout_ms, long *elapsed_ms)
{
	reply.clear();
	std::lock_guard lk(mutex_);
	if (handle_ == nullptr || cmd.empty()) {
		if (handle_ == nullptr) {
			setError("PCUI 通道未打开（接口 0 不可用）");
		}
		return -1;
	}
	std::string tx(cmd);
	tx += "\r\n";
	if (tx.size() >= 512) {
		setError("PCUI 命令过长");
		return -1;
	}
	const int64_t start = monoMs();
	const int64_t deadline = start + (timeout_ms > 0 ? timeout_ms : 2000);

	const int sent = libusb_bulk_transfer(handle_, ep_out_, reinterpret_cast<unsigned char *>(tx.data()),
	                                      static_cast<int>(tx.size()), nullptr, 1000);
	if (sent != LIBUSB_SUCCESS) {
		setError("PCUI 发送失败: %s", libusb_error_name(sent));
		return -1;
	}

	int result = -1;
	unsigned char rx[512];
	while (monoMs() < deadline) {
		int received = 0;
		const int rc = libusb_bulk_transfer(handle_, ep_in_, rx, sizeof(rx), &received, 200);
		if (rc == LIBUSB_ERROR_TIMEOUT) {
			continue;
		}
		if (rc != 0) {
			setError("PCUI 读取失败: %s", libusb_error_name(rc));
			break;
		}
		if (received <= 0) {
			continue;
		}
		reply.append(reinterpret_cast<const char *>(rx), static_cast<size_t>(received));
		if (atHasLine(reply, "OK") || atHasLine(reply, "ERROR")) {
			result = 0;
			break;
		}
	}
	if (elapsed_ms != nullptr) {
		*elapsed_ms = static_cast<long>(monoMs() - start);
	}
	if (reply.empty()) {
		setError("PCUI 无应答（超时）");
	}
	return result;
}

} // namespace cv10

// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 USB module: lifecycle, stream state machine, control and query.
 * @ingroup drv_cv10
 *
 * Physical transfers live in HidChannel (cv10_hid.cpp) and PcuiChannel
 * (cv10_pcui.cpp); this file owns device discovery, the lifecycle lock, the
 * acquisition thread, sample queue, time mapping and all set/get semantics.
 */
#include "cv10_usb.hpp"

#include <libusb-1.0/libusb.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <system_error>
#include <thread>

namespace cv10 {
namespace {

/* CV10 USB identity (HUAWEI GLASS HID). */
constexpr uint16_t kUsbVendorId = 0x12d1;
constexpr uint16_t kUsbProductId = 0x107e;

/* USB-owned pacing and firmware timing. Callers never pass these in. */
constexpr size_t kQueueCap = 4;
constexpr int64_t kWearPollIntervalNs = 200LL * 1000 * 1000;
constexpr int64_t kReconnectDelayNs = 500LL * 1000 * 1000;
constexpr int kStreamReadTimeoutMs = 100;
constexpr int64_t kWaitSliceNs = 20LL * 1000 * 1000;
constexpr int64_t kTimeGapResetNs = 50LL * 1000 * 1000;

int64_t
monoNs()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
	    .count();
}

bool
isCv10Device(const libusb_device_descriptor *desc)
{
	return desc != nullptr && desc->idVendor == kUsbVendorId && desc->idProduct == kUsbProductId;
}

libusb_device *
findCv10Device(libusb_context *ctx)
{
	if (ctx == nullptr) {
		return nullptr;
	}
	libusb_device **list = nullptr;
	const ssize_t count = libusb_get_device_list(ctx, &list);
	if (count < 0) {
		return nullptr;
	}
	libusb_device *found = nullptr;
	for (ssize_t i = 0; i < count; i++) {
		libusb_device_descriptor desc{};
		if (libusb_get_device_descriptor(list[i], &desc) == 0 && isCv10Device(&desc)) {
			found = libusb_ref_device(list[i]);
			break;
		}
	}
	libusb_free_device_list(list, 1);
	return found;
}

using DevicePtr = std::unique_ptr<libusb_device, decltype(&libusb_unref_device)>;

} // namespace

/* ============ error helpers ============ */

void
Usb::setError(const char *fmt, ...)
{
	char msg[256];
	va_list ap;
	va_start(ap, fmt);
	std::vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	std::lock_guard lk(error_mutex_);
	last_error_ = msg;
}

void
Usb::clearError()
{
	std::lock_guard lk(error_mutex_);
	last_error_.clear();
}

std::string
Usb::errorCopy() const
{
	std::lock_guard lk(error_mutex_);
	return last_error_;
}

void
Usb::propagateError(const std::string &message)
{
	if (!message.empty()) {
		setError("%s", message.c_str());
	}
}

/* ============ state transitions (lifecycle_ exclusive lock held) ============ */

bool
Usb::connectLocked()
{
	DevicePtr found(findCv10Device(ctx_), libusb_unref_device);
	if (!found) {
		setError("未发现 CV10 USB 设备 12d1:107e");
		connected_.store(false, std::memory_order_relaxed);
		return false;
	}
	if (!hid_.open(found.get(), verbose_.load(std::memory_order_relaxed))) {
		propagateError(hid_.lastError());
		pcui_.close();
		connected_.store(false, std::memory_order_relaxed);
		return false;
	}
	if (!pcui_.open(found.get())) {
		const std::string pcui_err = pcui_.lastError();
		clearError();
		if (verbose_.load(std::memory_order_relaxed)) {
			std::fprintf(stderr, "[usb] PCUI 通道打开失败（控制功能不可用）: %s\n", pcui_err.c_str());
		}
	}
	wear_state_.store(-1, std::memory_order_relaxed);
	queueClear();
	generation_.fetch_add(1, std::memory_order_relaxed);
	connected_.store(true, std::memory_order_release);
	return true;
}

void
Usb::disconnectLocked()
{
	hid_.close();
	pcui_.close();
	connected_.store(false, std::memory_order_relaxed);
	wear_state_.store(-1, std::memory_order_relaxed);
}

/* ============ lifecycle ============ */

Usb::Usb()
{
	libusb_context *ctx = nullptr;
	if (libusb_init(&ctx) == 0) {
		ctx_ = ctx;
	} else {
		ctx_ = nullptr;
		setError("初始化 libusb 失败");
	}
}

Usb::~Usb()
{
	close();
	if (ctx_ != nullptr) {
		libusb_exit(ctx_);
		ctx_ = nullptr;
	}
}

bool
Usb::open()
{
	{
		std::unique_lock lk(lifecycle_);
		if (running_.load(std::memory_order_acquire)) {
			return true;
		}
		if (ctx_ == nullptr) {
			setError("初始化 libusb 失败");
			return false;
		}
		clearError();
		if (!connectLocked()) {
			return false;
		}
		running_.store(true, std::memory_order_release);
	}
	try {
		stream_thread_ = std::thread([this] { streamLoop(); });
	} catch (const std::system_error &) {
		running_.store(false, std::memory_order_release);
		std::unique_lock lk(lifecycle_);
		disconnectLocked();
		setError("无法启动运动传感器采集线程");
		return false;
	}
	stream_started_ = true;
	return true;
}

void
Usb::close()
{
	running_.store(false, std::memory_order_release);
	queue_cv_.notify_all();
	if (stream_started_) {
		if (stream_thread_.joinable()) {
			stream_thread_.join();
		}
		stream_started_ = false;
	}
	std::unique_lock lk(lifecycle_);
	disconnectLocked();
}

void
Usb::setVerbose(bool verbose)
{
	verbose_.store(verbose, std::memory_order_relaxed);
}

std::string
Usb::lastError() const
{
	return errorCopy();
}

bool
Usb::devicePresent()
{
	libusb_context *ctx = nullptr;
	if (libusb_init(&ctx) != 0) {
		return false;
	}
	libusb_device *dev = findCv10Device(ctx);
	const bool found = dev != nullptr;
	if (dev != nullptr) {
		libusb_unref_device(dev);
	}
	libusb_exit(ctx);
	return found;
}


/* ============ acquisition thread + sample queue ============ */

bool
Usb::waitRunning(int64_t total_ns)
{
	int64_t elapsed = 0;
	while (elapsed < total_ns && running_.load(std::memory_order_acquire)) {
		int64_t chunk = total_ns - elapsed;
		if (chunk > kWaitSliceNs) {
			chunk = kWaitSliceNs;
		}
		std::this_thread::sleep_for(std::chrono::nanoseconds(chunk));
		elapsed += chunk;
	}
	return running_.load(std::memory_order_acquire);
}

void
Usb::queueClear()
{
	std::lock_guard lk(queue_mutex_);
	queue_.clear();
}

void
Usb::queuePush(MotionSample &sample)
{
	{
		std::lock_guard lk(queue_mutex_);
		if (queue_.size() == kQueueCap) {
			/* Drop the oldest frame and tell the consumer the segment has a gap. */
			queue_.pop_front();
			sample.discontinuity = true;
		}
		queue_.push_back(sample);
	}
	queue_cv_.notify_one();
}

int
Usb::queuePop(MotionSample &out, int timeout_ms)
{
	std::unique_lock lk(queue_mutex_);
	if (queue_.empty() && timeout_ms > 0 && running_.load(std::memory_order_acquire)) {
		queue_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
		                   [this] { return !queue_.empty() || !running_.load(std::memory_order_acquire); });
	}
	if (!queue_.empty()) {
		out = queue_.front();
		queue_.pop_front();
		return 1;
	}
	return running_.load(std::memory_order_acquire) ? 0 : -1;
}

int
Usb::readStream(int64_t &last_wear_ns, int &last_wear_logged, unsigned char *buf, int &transferred, int len)
{
	std::shared_lock lk(lifecycle_);
	if (!hid_.isOpen()) {
		return LIBUSB_ERROR_NO_DEVICE;
	}
	const int64_t now = monoNs();
	if (now - last_wear_ns >= kWearPollIntervalNs) {
		last_wear_ns = now;
		int state = -1;
		if (hid_.readWear(state)) {
			wear_state_.store(state, std::memory_order_relaxed);
			if (verbose_.load(std::memory_order_relaxed) && state != last_wear_logged) {
				last_wear_logged = state;
				std::fprintf(stderr, "[usb] wear_state=%d\n", state);
			}
		}
	}
	return hid_.readInterrupt(buf, len, kStreamReadTimeoutMs, transferred);
}

void
Usb::streamLoop()
{
	/* Inline device-clock -> host-monotonic mapper (low-envelope offset). */
	bool tm_valid = false;
	int64_t tm_offset = 0;
	int64_t tm_last_mapped = 0;
	int64_t tm_prev_dev = 0;
	auto tmReset = [&] {
		tm_valid = false;
		tm_offset = 0;
		tm_last_mapped = 0;
		tm_prev_dev = 0;
	};
	auto tmMap = [&](int64_t device_ns, int64_t arrival_ns) {
		const int64_t observed = arrival_ns - device_ns;
		if (!tm_valid || observed < tm_offset) {
			tm_offset = observed;
		} else {
			const int64_t drift = (device_ns - tm_prev_dev) / 1000;
			const int64_t delta = observed - tm_offset;
			tm_offset += (delta < drift) ? delta : drift;
		}
		int64_t mapped = device_ns + tm_offset;
		if (tm_valid && mapped <= tm_last_mapped) {
			mapped = tm_last_mapped + 1;
		}
		tm_prev_dev = device_ns;
		tm_last_mapped = mapped;
		tm_valid = true;
		return mapped;
	};

	int64_t last_wear_ns = 0;
	int last_wear_logged = -2;
	while (running_.load(std::memory_order_acquire)) {
		if (!hid_.isOpen()) {
			/* Disconnected: back off, then try to bring both channels back. */
			if (!waitRunning(kReconnectDelayNs)) {
				break;
			}
			std::unique_lock lk(lifecycle_);
			if (!hid_.isOpen() && running_.load(std::memory_order_acquire)) {
				if (connectLocked()) {
					tmReset();
					last_wear_ns = 0;
					last_wear_logged = -2;
					if (verbose_.load(std::memory_order_relaxed)) {
						std::fprintf(stderr, "[usb] 重新连接成功，generation=%u\n",
						             generation_.load(std::memory_order_relaxed));
					}
				} else if (verbose_.load(std::memory_order_relaxed)) {
					const std::string err = errorCopy();
					std::fprintf(stderr, "[usb] 重新连接失败: %s\n", err.c_str());
				}
			}
			continue;
		}

		unsigned char buf[64];
		int transferred = 0;
		const int ret = readStream(last_wear_ns, last_wear_logged, buf, transferred, sizeof(buf));
		if (ret == LIBUSB_ERROR_TIMEOUT) {
			continue;
		}
		if (ret != 0) {
			setError("运动传感器数据流中断: %s", libusb_error_name(ret));
			if (verbose_.load(std::memory_order_relaxed)) {
				std::fprintf(stderr, "[usb] motion stream lost: %s\n", libusb_error_name(ret));
			}
			std::unique_lock lk(lifecycle_);
			if (hid_.isOpen()) {
				disconnectLocked();
			}
			continue;
		}

		auto parsed = parseMotionReport(std::span<const unsigned char>(buf, static_cast<size_t>(transferred)));
		if (!parsed) {
			if (verbose_.load(std::memory_order_relaxed) && transferred != kMotionPacketSize) {
				std::fprintf(stderr, "[usb:hid] 忽略长度 %d 的包\n", transferred);
			}
			continue;
		}
		MotionSample sample = *parsed;
		const int64_t arrival = monoNs();
		const bool disc = tm_valid &&
		                  (sample.device_ns <= tm_prev_dev || sample.device_ns - tm_prev_dev > kTimeGapResetNs);
		if (disc) {
			tmReset();
		}
		sample.monotonic_ns = tmMap(sample.device_ns, arrival);
		sample.discontinuity = disc;
		sample.generation = generation_.load(std::memory_order_relaxed);
		queuePush(sample);
	}
}

/* ============ control operations (set) ============ */

bool
Usb::setScreen(bool on)
{
	std::string reply;
	long elapsed_ms = 0;
	bool result = false;
	{
		std::shared_lock lk(lifecycle_);
		const int rc = pcui_.query(on ? "AT^SWITCHSCREEN=1" : "AT^SWITCHSCREEN=0", reply, 2000, &elapsed_ms);
		if (rc == 0) {
			if (atReplyOk(reply)) {
				result = true;
			} else {
				setError("AT^SWITCHSCREEN 应答不是 OK");
			}
		} else {
			propagateError(pcui_.lastError());
		}
	}
	if (verbose_.load(std::memory_order_relaxed)) {
		std::fprintf(stderr, "[usb] set_screen(%d) -> %d (%ld ms)\n", on ? 1 : 0, result ? 0 : -1, elapsed_ms);
	}
	return result;
}

bool
Usb::setSource(int source)
{
	if (source != 0 && source != 1) {
		setError("视频来源必须是 0(手机) 或 1(PC)，收到 %d", source);
		return false;
	}
	const std::string cmd = "AT^SETSOURCE=" + std::to_string(source);
	std::string reply;
	std::shared_lock lk(lifecycle_);
	const int rc = pcui_.query(cmd, reply, 1500, nullptr);
	if (rc == 0) {
		if (atReplyOk(reply)) {
			return true;
		}
		setError("AT^SETSOURCE 应答不是 OK");
	} else {
		propagateError(pcui_.lastError());
	}
	return false;
}

bool
Usb::setBrightness(int level, int *out_readback)
{
	if (level < 0 || level > kBrightnessMaxLevel) {
		setError("亮度必须是 0..%d 的整数，收到 %d", kBrightnessMaxLevel, level);
		return false;
	}
	std::shared_lock lk(lifecycle_);
	const bool ok = hid_.setBrightness(level, out_readback);
	if (!ok) {
		propagateError(hid_.lastError());
	}
	return ok;
}

/* ============ snapshot / stream queries (get) ============ */

int
Usb::getMotion(MotionSample &out, int timeout_ms)
{
	return queuePop(out, timeout_ms);
}

int
Usb::getWear() const
{
	return wear_state_.load(std::memory_order_relaxed);
}

bool
Usb::getBrightness(int &out_level)
{
	std::shared_lock lk(lifecycle_);
	const bool ok = hid_.getBrightness(out_level);
	if (!ok) {
		propagateError(hid_.lastError());
	}
	return ok;
}

bool
Usb::getSource(int &out_source)
{
	std::string reply;
	std::shared_lock lk(lifecycle_);
	const int rc = pcui_.query("AT^GETSOURCE?", reply, 1500, nullptr);
	if (rc != 0) {
		propagateError(pcui_.lastError());
		return false;
	}
	const auto source = atParseSource(reply);
	if (!source) {
		setError("无法解析 AT^GETSOURCE? 应答");
		return false;
	}
	out_source = *source;
	return true;
}

bool
Usb::getIdentity(std::string *model, std::string *version)
{
	if (model != nullptr) {
		model->clear();
	}
	if (version != nullptr) {
		version->clear();
	}
	bool ok = false;
	std::string reply;
	{
		std::shared_lock lk(lifecycle_);
		if (pcui_.query("AT^DEVMODEL?", reply, 1500, nullptr) == 0) {
			if (model != nullptr) {
				*model = reply;
			}
			if (atContainsCaseInsensitive(reply, "CV10")) {
				ok = true;
			}
		}
		if (pcui_.query("AT^SWVER", reply, 1500, nullptr) == 0) {
			if (version != nullptr) {
				*version = reply;
			}
			if (atContainsCaseInsensitive(reply, "CV10")) {
				ok = true;
			}
		}
	}
	if (!ok) {
		setError("无法确认 CV10 身份（DEVMODEL/SWVER 无 CV10 应答）");
	}
	return ok;
}

bool
Usb::getCableInfo(std::string *cable_info)
{
	if (cable_info != nullptr) {
		cable_info->clear();
	}
	std::string reply;
	{
		std::shared_lock lk(lifecycle_);
		if (pcui_.query("AT^CABLEINFO?", reply, 700, nullptr) != 0) {
			propagateError(pcui_.lastError());
			return false; /* no cable box / command not supported */
		}
	}
	if (cable_info != nullptr) {
		*cable_info = reply;
	}
	return atIsVl105Cable(reply);
}

UsbState
Usb::getState() const
{
	UsbState state;
	state.connected = connected_.load(std::memory_order_acquire);
	state.generation = generation_.load(std::memory_order_relaxed);
	return state;
}

} // namespace cv10

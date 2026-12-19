// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 USB module: one class holding the whole USB state machine.
 * @ingroup drv_cv10
 *
 * Callers simply hold a cv10::Usb object (by value or in a unique_ptr):
 *   - lifecycle: open() / close() (destructor closes)
 *   - set:       setScreen() / setSource() / setBrightness()
 *   - get:       getWear() / getBrightness() / getSource() / getIdentity() /
 *                getCableInfo() / getState()
 *   - stream:    getMotion() (next 3DoF motion frame, blocking with timeout)
 *
 * The physical device is reached through two channels owned by this object:
 * HidChannel (interface 3: motion interrupt IN + HID feature reports) and
 * PcuiChannel (interface 0: bulk AT command transport). Usb itself discovers
 * the device once, owns the libusb context, lifecycle lock, acquisition
 * thread, device-to-monotonic time mapping, sample queue, inline 200 ms wear
 * poll, reconnect backoff and generation counter. Callers never pass timing
 * parameters in.
 */
#pragma once

#include "cv10_hid.hpp"
#include "cv10_pcui.hpp"
#include "cv10_proto.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>

struct libusb_context;

namespace cv10 {

/*! Snapshot of connection state and stream generation. */
struct UsbState
{
	bool connected = false;
	uint32_t generation = 0;
};

class Usb
{
public:
	/*! Initialises libusb; open() reports an error if that failed. */
	Usb();
	~Usb();
	Usb(const Usb &) = delete;
	Usb &operator=(const Usb &) = delete;

	/*!
	 * Connect once (HID required, PCUI optional) and start the acquisition
	 * thread. After this call disconnects are recovered internally.
	 * Returns false if the initial HID connection cannot be established.
	 */
	bool open();

	/*! Stop the acquisition thread and release the USB interfaces. */
	void close();

	/*! Toggle USB transport diagnostics on stderr. */
	void setVerbose(bool verbose);

	/*! Human-readable description of the most recent error. */
	std::string lastError() const;

	/*! Stateless discovery: true when a 12d1:107e device is present. */
	static bool devicePresent();

	/*! Turn the headset display panel on/off (AT^SWITCHSCREEN=1/0). */
	bool setScreen(bool on);

	/*! Select video source: 0 = phone, 1 = PC. */
	bool setSource(int source);

	/*!
	 * Set backlight level 0..kBrightnessMaxLevel and verify by readback.
	 * Returns true on success; fills @p out_readback when non-null.
	 */
	bool setBrightness(int level, int *out_readback = nullptr);

	/*! Latest wear state maintained by the inline 200 ms poll: 1, 0 or -1 unknown. */
	int getWear() const;

	/*! Read the current backlight level (0..9) from the device. */
	bool getBrightness(int &out_level);

	/*! Read the current video source: 0 = phone, 1 = PC. */
	bool getSource(int &out_source);

	/*!
	 * Query model and firmware version. Returns true when the replies
	 * identify a CV10 device. Output pointers may be null.
	 */
	bool getIdentity(std::string *model = nullptr, std::string *version = nullptr);

	/*!
	 * Query AT^CABLEINFO?. Returns true if an original VL105 cable box
	 * answered. Fills @p cable_info with the raw reply when non-null.
	 */
	bool getCableInfo(std::string *cable_info = nullptr);

	UsbState getState() const;

	/*!
	 * Take the next motion sample from the USB queue.
	 *   = 1  sample filled (gyro/accel, monotonic_ns, discontinuity, generation)
	 *   = 0  timeout (timeout_ms <= 0 means non-blocking)
	 *   < 0  handle closed
	 */
	int getMotion(MotionSample &out, int timeout_ms);

private:
	/* error helpers */
	void setError(const char *fmt, ...);
	void clearError();
	std::string errorCopy() const;
	void propagateError(const std::string &message);

	/* state transitions (caller holds lifecycle_ exclusively) */
	bool connectLocked();
	void disconnectLocked();

	/* acquisition thread + sample queue */
	bool waitRunning(int64_t total_ns);
	void streamLoop();
	int readStream(int64_t &last_wear_ns, int &last_wear_logged, unsigned char *buf, int &transferred, int len);
	void queuePush(MotionSample &sample);
	void queueClear();
	int queuePop(MotionSample &out, int timeout_ms);

	libusb_context *ctx_ = nullptr;

	/* Physical device channels: each owns its handle, interface and mutex. */
	HidChannel hid_;
	PcuiChannel pcui_;

	/* readers: public control/query calls; writer: stream connect/disconnect */
	std::shared_mutex lifecycle_;
	mutable std::mutex error_mutex_;
	std::string last_error_;
	std::atomic<bool> verbose_{false};

	std::atomic<bool> running_{false};
	std::atomic<bool> connected_{false};
	std::atomic<uint32_t> generation_{0};
	std::atomic<int> wear_state_{-1};

	std::mutex queue_mutex_;
	std::condition_variable queue_cv_;
	std::deque<MotionSample> queue_;
	std::thread stream_thread_;
	bool stream_started_ = false;
};

} // namespace cv10

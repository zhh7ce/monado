// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  HUAWEI VR Glass CV10 3DoF HMD: xrt_device adapter.
 * @ingroup drv_cv10
 *
 * The device module is one class (cv10::Cv10Device) plus the C entry point
 * cv10_device_create() declared in cv10_interface.h. Probing lives in
 * probe/cv10_prober.cpp.
 *
 * Cv10Device owns all runtime state directly:
 *   - configuration + eye calibration
 *   - 3DoF fusion and pose history
 *   - the USB motion consumer thread
 *   - the asynchronous PCUI panel-wake thread
 *   - the DRM display-mode monitor thread
 * Shared pure helpers live in cv10_drm.*, cv10_distortion.*, cv10_pose_models.hpp.
 */
#include "cv10_interface.h"

#include "cv10_config.hpp"
#include "cv10_distortion.hpp"
#include "cv10_drm.hpp"
#include "cv10_pose_models.hpp"
#include "cv10_usb.hpp"

#include "math/m_api.h"
#include "math/m_imu_3dof.h"
#include "math/m_relation_history.h"
#include "os/os_time.h"
#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_tracking_origin.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_defines.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace cv10 {
namespace {

constexpr int kMotionWaitTimeoutMs = 200;
constexpr int64_t kMotionErrorSleepNs = 100LL * 1000 * 1000;
constexpr int64_t kStalePoseNs = 250LL * 1000 * 1000;
constexpr int64_t kMaxPredictionNs = 50LL * 1000 * 1000;
constexpr int kPanelPollMs = 100;
constexpr int kPanelRetryDelayMs = 600;
constexpr int kDisplayPollSlices = 10; // x 100 ms = 1 s between DRM polls

xrt_space_relation
identityRelation()
{
	xrt_space_relation rel = XRT_SPACE_RELATION_ZERO;
	return rel;
}

} // namespace

class Cv10Device : public xrt_device
{
public:
	Cv10Device() : xrt_device{} {}
	~Cv10Device();

	Cv10Device(const Cv10Device &) = delete;
	Cv10Device &operator=(const Cv10Device &) = delete;

	bool initialize();

private:
	/* xrt_device callbacks: C entry points installed in setupDeviceFields(). */
	static xrt_result_t updateInputsCb(xrt_device *xdev);
	static xrt_result_t trackedPoseCb(xrt_device *xdev,
	                                  xrt_input_name name,
	                                  int64_t at_timestamp_ns,
	                                  xrt_space_relation *out_relation);
	static xrt_result_t viewPosesCb(xrt_device *xdev,
	                                const xrt_vec3 *default_eye_relation,
	                                int64_t at_ns,
	                                xrt_view_type view_type,
	                                uint32_t view_count,
	                                xrt_space_relation *out_head_relation,
	                                xrt_fov *out_fovs,
	                                xrt_pose *out_poses);
	static xrt_result_t computeDistortionCb(xrt_device *xdev,
	                                        uint32_t view,
	                                        float u,
	                                        float v,
	                                        xrt_uv_triplet *out);
	static xrt_result_t getBrightnessCb(xrt_device *xdev, float *out_brightness);
	static xrt_result_t setBrightnessCb(xrt_device *xdev, float brightness, bool relative);
	static void destroyCb(xrt_device *xdev);

	/* initialize() steps */
	void setupDeviceFields();
	bool setupOptics();
	bool setupTracking();
	bool connectUsb();
	bool startWorkers();

	/* configuration / calibration */
	void logConfig() const;
	void loadEyeProfile();
	void applyConfiguredBrightness();

	/* 3DoF tracking (fusion + pose history) */
	bool initTracking();
	void closeTracking();
	void resetTracking();
	int64_t pushTrackingSample(const MotionSample &sample);
	bool queryTrackingPose(int64_t at_timestamp_ns, xrt_space_relation &out_relation);

	/* USB motion consumer thread */
	void usbWorker();

	/* asynchronous PCUI panel wake */
	void startPanel();
	void requestPanelWake();
	void closePanel();
	void panelLoop();
	void panelWakeOnce();
	bool panelSelectPcSource();
	void panelOffOnExit();

	/* DRM display mode monitor */
	void startDisplayMonitor();
	void stopDisplayMonitor();
	void displayLoop();
	void onDisplayMode(uint64_t frame_interval_ns, int refresh_hz);

	Config cfg_;
	EyeCalibration eye_cal_;

	xrt_hmd_parts hmd_storage_{};
	std::array<xrt_input, 2> inputs_storage_{};
	xrt_tracking_origin tracking_origin_storage_{};

	/* tracking state */
	m_imu_3dof fusion_{};
	m_relation_history *history_ = nullptr;
	bool fusion_inited_ = false;
	float eye_height_m_ = kDefaultEyeHeightM;

	/* USB + worker */
	std::unique_ptr<Usb> usb_;
	std::atomic<bool> worker_running_{false};
	std::thread usb_worker_;

	/* panel worker */
	std::mutex panel_mutex_;
	std::condition_variable panel_cv_;
	std::atomic<bool> panel_running_{false};
	std::atomic<bool> wake_requested_{false};
	std::thread panel_thread_;

	/* display monitor worker */
	std::atomic<bool> display_running_{false};
	std::optional<DrmConnector> drm_conn_;
	std::thread display_thread_;
};

/* ---------- configuration / calibration ---------- */

void
Cv10Device::logConfig() const
{
	U_LOG_I("CV10: config=%s ipd=%.1fmm refresh_fallback=%dHz eye_height=%.2fm panel_wake=%d "
	        "brightness=%d(max=%d) panel_off_on_exit=%d eye_profile='%s' connector='%s' log_verbose=%d",
	        cfg_.config_path.empty() ? "(defaults)" : cfg_.config_path.c_str(), static_cast<double>(cfg_.ipd_mm),
	        cfg_.refresh_hz, static_cast<double>(cfg_.eye_height_m), cfg_.panel_wake ? 1 : 0, cfg_.brightness,
	        cfg_.brightness_max, cfg_.panel_off_on_exit ? 1 : 0, cfg_.eye_profile.c_str(), cfg_.connector.c_str(),
	        cfg_.log_verbose ? 1 : 0);
}

void
Cv10Device::loadEyeProfile()
{
	const bool explicit_path = !cfg_.eye_profile.empty();
	const std::string path = explicit_path ? Config::expandPath(cfg_.eye_profile) : cfg_.defaultEyeProfile();
	eye_cal_ = EyeCalibration{};

	bool readable = false;
	if (!path.empty()) {
		std::ifstream probe(path, std::ios::binary);
		readable = probe.good();
	}
	if (!readable) {
		if (explicit_path) {
			U_LOG_W("CV10: eye calibration profile '%s' not readable (%s), using default optics", path.c_str(),
			        std::strerror(errno));
		} else {
			U_LOG_I("CV10: no eye calibration profile at %s, using default optics (side=0)", path.c_str());
		}
		return;
	}
	EyeCalibration cal;
	if (loadCalibrationFile(path, cal)) {
		eye_cal_ = cal;
		U_LOG_I("CV10: loaded eye calibration profile '%s' (%dx%d grid)", path.c_str(), cal.side, cal.side);
	} else {
		U_LOG_W("CV10: invalid eye calibration profile '%s' (expect %s, side 3/5, offsets within ±%d), "
		        "using default optics (side=0)",
		        path.c_str(), std::string(kCalibrationHeader).c_str(), kCalibrationMaxOffset);
		eye_cal_ = EyeCalibration{};
	}
}

void
Cv10Device::applyConfiguredBrightness()
{
	if (cfg_.brightness < 0) {
		return; /* -1 / unset: leave current backlight untouched */
	}
	const int level = std::min(cfg_.brightness, cfg_.brightness_max);
	int readback = -1;
	if (usb_->setBrightness(level, &readback)) {
		U_LOG_I("CV10: restored configured brightness level %d (max %d)", readback, cfg_.brightness_max);
	} else {
		U_LOG_W("CV10: could not apply configured brightness level %d: %s", level,
		        usb_->lastError().c_str());
	}
}

/* ---------- 3DoF tracking ---------- */

bool
Cv10Device::initTracking()
{
	m_imu_3dof_init(&fusion_, M_IMU_3DOF_USE_GRAVITY_DUR_20MS);
	fusion_inited_ = true;
	m_relation_history_create(&history_);
	eye_height_m_ = cfg_.eye_height_m;
	return history_ != nullptr;
}

void
Cv10Device::closeTracking()
{
	if (history_ != nullptr) {
		m_relation_history_destroy(&history_);
		history_ = nullptr;
	}
	if (fusion_inited_) {
		m_imu_3dof_close(&fusion_);
		fusion_inited_ = false;
	}
}

void
Cv10Device::resetTracking()
{
	if (history_ != nullptr) {
		m_relation_history_clear(history_);
	}
	if (fusion_inited_) {
		m_imu_3dof_reset(&fusion_);
	}
}

int64_t
Cv10Device::pushTrackingSample(const MotionSample &sample)
{
	const int64_t mapped = sample.monotonic_ns;

	if (sample.discontinuity) {
		U_LOG_W("CV10: IMU timestamp discontinuity, resetting pose history");
		resetTracking();
	}

	const xrt_vec3 accel = {sample.accel.x, sample.accel.y, sample.accel.z};
	const xrt_vec3 gyro = {sample.gyro.x, sample.gyro.y, sample.gyro.z};
	m_imu_3dof_update(&fusion_, sample.device_ns, &accel, &gyro);

	xrt_space_relation rel = identityRelation();
	rel.pose.orientation = fusion_.rot;
	math_quat_rotate_vec3(&rel.pose.orientation, &gyro, &rel.angular_velocity);
	rel.relation_flags = static_cast<xrt_space_relation_flags>(
	    static_cast<uint32_t>(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) |
	    static_cast<uint32_t>(XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT) |
	    static_cast<uint32_t>(XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT) |
	    static_cast<uint32_t>(XRT_SPACE_RELATION_POSITION_VALID_BIT));
	m_relation_history_push(history_, &rel, mapped);

	return mapped;
}

bool
Cv10Device::queryTrackingPose(int64_t at_timestamp_ns, xrt_space_relation &out_relation)
{
	out_relation = identityRelation();
	out_relation.pose.orientation.w = 1.0f;

	int64_t latest = 0;
	xrt_space_relation last{};
	const int64_t now = os_monotonic_get_ns();
	if (!m_relation_history_get_latest(history_, &latest, &last) || now - latest > kStalePoseNs) {
		return false;
	}

	/* Cap prediction even if a client requests a distant future pose. */
	const int64_t query = at_timestamp_ns > latest + kMaxPredictionNs ? latest + kMaxPredictionNs : at_timestamp_ns;
	if (m_relation_history_get(history_, query, &out_relation) == M_RELATION_HISTORY_RESULT_INVALID) {
		out_relation = identityRelation();
		out_relation.pose.orientation.w = 1.0f;
		return false;
	}

	applyHeadModel(eye_height_m_, out_relation);
	return true;
}

/* ---------- xrt_device callbacks ---------- */

xrt_result_t
Cv10Device::updateInputsCb(xrt_device *xdev)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	const int state = self->usb_->getWear();
	xrt_input *wear = &self->inputs[1];
	const bool active = state >= 0;
	const bool value = state == 1;

	if (wear->active != active || wear->value.boolean != value) {
		wear->timestamp = os_monotonic_get_ns();
	}
	wear->active = active;
	wear->value.boolean = value;
	return XRT_SUCCESS;
}

xrt_result_t
Cv10Device::trackedPoseCb(xrt_device *xdev,
                          xrt_input_name name,
                          int64_t at_timestamp_ns,
                          xrt_space_relation *out_relation)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	if (name != XRT_INPUT_GENERIC_HEAD_POSE) {
		*out_relation = identityRelation();
		out_relation->pose.orientation.w = 1.0f;
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}
	/* queryTrackingPose writes an identity pose and returns false when stale/invalid —
	 * the driver still reports success with that identity pose, as before. */
	(void)self->queryTrackingPose(at_timestamp_ns, *out_relation);
	return XRT_SUCCESS;
}

xrt_result_t
Cv10Device::viewPosesCb(xrt_device *xdev,
                        const xrt_vec3 *default_eye_relation,
                        int64_t at_ns,
                        xrt_view_type view_type,
                        uint32_t view_count,
                        xrt_space_relation *out_head_relation,
                        xrt_fov *out_fovs,
                        xrt_pose *out_poses)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	xrt_vec3 eye_relation = *default_eye_relation;
	if (self->cfg_.ipd_mm > 0.0f) {
		eye_relation.x = self->cfg_.ipd_mm / 1000.0f;
	}
	return u_device_get_view_poses(xdev, &eye_relation, at_ns, view_type, view_count, out_head_relation,
	                               out_fovs, out_poses);
}

xrt_result_t
Cv10Device::computeDistortionCb(xrt_device *xdev, uint32_t view, float u, float v, xrt_uv_triplet *out)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	sampleDistortion(self->eye_cal_, view, u, v, self->hmd->distortion.fov[view].angle_right, *out);
	return XRT_SUCCESS;
}

/* Backlight uses HID feature reports and persists changes to config. */

xrt_result_t
Cv10Device::getBrightnessCb(xrt_device *xdev, float *out_brightness)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	int level = 0;
	if (out_brightness == nullptr) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}
	if (!self->usb_->getBrightness(level)) {
		U_LOG_W("CV10: get_brightness failed: %s", self->usb_->lastError().c_str());
		return XRT_ERROR_USB_COMMAND_FAILED;
	}
	if (level > self->cfg_.brightness_max) {
		level = self->cfg_.brightness_max;
	}
	*out_brightness = self->cfg_.brightnessFloatFromLevel(level);
	return XRT_SUCCESS;
}

xrt_result_t
Cv10Device::setBrightnessCb(xrt_device *xdev, float brightness, bool relative)
{
	auto *self = static_cast<Cv10Device *>(xdev);
	float target = brightness;

	if (relative) {
		int current = 0;
		if (!self->usb_->getBrightness(current)) {
			U_LOG_W("CV10: set_brightness(relative): read current failed: %s",
			        self->usb_->lastError().c_str());
			return XRT_ERROR_USB_COMMAND_FAILED;
		}
		if (current > self->cfg_.brightness_max) {
			current = self->cfg_.brightness_max;
		}
		target = self->cfg_.brightnessFloatFromLevel(current) + brightness;
	}
	const int level = self->cfg_.brightnessLevelFromFloat(target);
	int readback = -1;
	if (!self->usb_->setBrightness(level, &readback)) {
		U_LOG_W("CV10: set_brightness(level %d) failed: %s", level, self->usb_->lastError().c_str());
		return XRT_ERROR_USB_COMMAND_FAILED;
	}
	self->cfg_.brightness = readback;
	if (self->cfg_.config_path.empty() ||
	    !Config::storeKey(self->cfg_.config_path, "brightness", std::to_string(readback))) {
		U_LOG_W("CV10: brightness set to level %d/%d, but could not persist to '%s'", readback,
		        self->cfg_.brightness_max, self->cfg_.config_path.empty() ? "(none)" : self->cfg_.config_path.c_str());
	} else {
		U_LOG_I("CV10: brightness set to level %d/%d and saved to '%s'", readback, self->cfg_.brightness_max,
		        self->cfg_.config_path.c_str());
	}
	return XRT_SUCCESS;
}

void
Cv10Device::destroyCb(xrt_device *xdev)
{
	delete static_cast<Cv10Device *>(xdev);
}

/* ---------- USB motion worker ---------- */

void
Cv10Device::usbWorker()
{
	MotionSample sample;
	bool first_logged = false;
	uint32_t last_generation = 0;
	int64_t last_stats_ns = 0;
	unsigned long long count = 0;
	int last_wear = -2;
	float peak_rad_s = 0.0f;

	while (worker_running_.load(std::memory_order_acquire)) {
		const int r = usb_->getMotion(sample, kMotionWaitTimeoutMs);
		if (r == 0) {
			continue; /* timeout: no sample yet */
		}
		if (r < 0) {
			U_LOG_W("CV10: USB motion stream unavailable: %s", usb_->lastError().c_str());
			std::this_thread::sleep_for(std::chrono::nanoseconds(kMotionErrorSleepNs));
			continue;
		}

		/* Reconnect / new stream segment: reset pose state and re-apply
		 * device-side preferences that may have been lost on re-enumeration. */
		if (sample.generation != last_generation) {
			if (last_generation != 0) {
				U_LOG_I("CV10: USB IMU reconnected (generation %u)", sample.generation);
				applyConfiguredBrightness();
				if (cfg_.panel_wake) {
					requestPanelWake();
				}
			}
			last_generation = sample.generation;
			resetTracking();
			first_logged = false;
			last_stats_ns = 0;
			peak_rad_s = 0.0f;
		}

		const int64_t mapped = pushTrackingSample(sample);

		if (!first_logged) {
			first_logged = true;
			U_LOG_I("CV10: 3DoF tracking initialized from USB, first mapped sample %lld ns",
			        static_cast<long long>(mapped));
			last_stats_ns = os_monotonic_get_ns();
		}
		count++;
		const float gyro_speed = std::sqrt(sample.gyro.x * sample.gyro.x + sample.gyro.y * sample.gyro.y +
		                                   sample.gyro.z * sample.gyro.z);
		if (gyro_speed > peak_rad_s) {
			peak_rad_s = gyro_speed;
		}
		const int64_t arrival = os_monotonic_get_ns();
		if (arrival - last_stats_ns >= 2000000000LL) {
			last_stats_ns = arrival;
			const xrt_quat q = fusion_.rot;
			const int wear = usb_->getWear();
			if (wear != last_wear) {
				last_wear = wear;
				U_LOG_I("CV10: wear state=%d", wear);
			}
			U_LOG_I("CV10: USB pose samples=%llu q_xyzw=(%.4f,%.4f,%.4f,%.4f) "
			        "gyro_rad_s=(%.3f,%.3f,%.3f) peak_rad_s=%.3f",
			        count, static_cast<double>(q.x), static_cast<double>(q.y), static_cast<double>(q.z),
			        static_cast<double>(q.w), static_cast<double>(sample.gyro.x),
			        static_cast<double>(sample.gyro.y), static_cast<double>(sample.gyro.z),
			        static_cast<double>(peak_rad_s));
		}
	}
}

/* ---------- asynchronous PCUI panel wake ---------- */

bool
Cv10Device::panelSelectPcSource()
{
	int source = -1;
	if (!usb_->getSource(source)) {
		U_LOG_W("CV10: PCUI get source failed: %s", usb_->lastError().c_str());
		return false;
	}
	if (source == 1) {
		return true;
	}
	if (!usb_->setSource(1)) {
		U_LOG_W("CV10: PCUI AT^SETSOURCE=1 failed: %s", usb_->lastError().c_str());
		return false;
	}
	U_LOG_I("CV10: PCUI source switched to PC (AT^SETSOURCE=1)");
	return true;
}

void
Cv10Device::panelWakeOnce()
{
	for (int attempt = 0; attempt < 2; attempt++) {
		if (!panel_running_.load(std::memory_order_acquire)) {
			return;
		}

		std::string model;
		std::string version;
		if (!usb_->getIdentity(&model, &version)) {
			U_LOG_W("CV10: PCUI identity check failed: %s", usb_->lastError().c_str());
		}

		std::string cable;
		if (usb_->getCableInfo(&cable)) {
			U_LOG_I("CV10: PCUI cable info: %s", cable.c_str());
		} else {
			U_LOG_W("CV10: PCUI cable info unavailable: %s", usb_->lastError().c_str());
		}

		if (panelSelectPcSource()) {
			if (usb_->setScreen(true)) {
				U_LOG_I("CV10: PCUI AT^SWITCHSCREEN=1 OK");
				return;
			}
			U_LOG_W("CV10: PCUI panel on failed: %s", usb_->lastError().c_str());
		}
		if (attempt == 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(kPanelRetryDelayMs));
		}
	}
}

void
Cv10Device::panelLoop()
{
	for (;;) {
		{
			std::unique_lock lk(panel_mutex_);
			panel_cv_.wait_for(lk, std::chrono::milliseconds(kPanelPollMs), [this] {
				return wake_requested_.load(std::memory_order_acquire) ||
				       !panel_running_.load(std::memory_order_acquire);
			});
			if (!panel_running_.load(std::memory_order_acquire)) {
				break;
			}
			if (!wake_requested_.exchange(false, std::memory_order_acq_rel)) {
				continue;
			}
		}
		panelWakeOnce();
	}
}

void
Cv10Device::startPanel()
{
	{
		std::lock_guard lk(panel_mutex_);
		panel_running_.store(true, std::memory_order_release);
	}
	try {
		panel_thread_ = std::thread([this] { panelLoop(); });
	} catch (const std::system_error &) {
		{
			std::lock_guard lk(panel_mutex_);
			panel_running_.store(false, std::memory_order_release);
		}
		U_LOG_W("CV10: failed to start PCUI panel thread, continuing without it");
	}
}

void
Cv10Device::requestPanelWake()
{
	{
		std::lock_guard lk(panel_mutex_);
		wake_requested_.store(true, std::memory_order_release);
	}
	panel_cv_.notify_all();
}

void
Cv10Device::panelOffOnExit()
{
	if (usb_->setScreen(false)) {
		U_LOG_I("CV10: panel off on exit OK (AT^SWITCHSCREEN=0)");
	} else {
		U_LOG_W("CV10: panel off on exit failed: %s", usb_->lastError().c_str());
	}
}

void
Cv10Device::closePanel()
{
	{
		std::lock_guard lk(panel_mutex_);
		panel_running_.store(false, std::memory_order_release);
	}
	panel_cv_.notify_all();
	if (panel_thread_.joinable()) {
		panel_thread_.join();
	}
	if (usb_ && cfg_.panel_off_on_exit) {
		panelOffOnExit();
	}
}

/* ---------- DRM display mode monitor ---------- */

void
Cv10Device::onDisplayMode(uint64_t frame_interval_ns, int refresh_hz)
{
	std::atomic_ref<uint64_t>(hmd->screens[0].nominal_frame_interval_ns)
	    .store(frame_interval_ns, std::memory_order_relaxed);
	U_LOG_I("CV10: actual display mode frame interval %llu ns (%d Hz) [overrides CV10_REFRESH=%dHz fallback]",
	        static_cast<unsigned long long>(frame_interval_ns), refresh_hz, cfg_.refresh_hz);
}

void
Cv10Device::displayLoop()
{
	bool logged_missing = false;
	bool logged_unavailable = false;
	int last_w = 0;
	int last_h = 0;
	double last_refresh = 0.0;
	int last_actual_hz = 0;

	while (display_running_.load(std::memory_order_acquire)) {
		if (!drm_conn_) {
			drm_conn_ = findCv10();
			if (drm_conn_) {
				logged_missing = false;
				U_LOG_I("CV10: %s", describeDrmConnector(*drm_conn_).c_str());
			} else if (!logged_missing) {
				logged_missing = true;
				U_LOG_W("CV10: DRM connector HUAWEIAV03 not found; using CV10_REFRESH=%dHz fallback",
				        cfg_.refresh_hz);
			}
		}
		if (drm_conn_) {
			const auto mode = readCurrentMode(*drm_conn_);
			if (mode && mode->refresh_hz >= 20.0 && mode->refresh_hz <= kMaxRefreshHz) {
				if (last_actual_hz == 0 || mode->width != last_w || mode->height != last_h ||
				    std::fabs(mode->refresh_hz - last_refresh) > 0.05) {
					const uint64_t interval_ns = static_cast<uint64_t>(1000000000.0 / mode->refresh_hz + 0.5);
					const int hz = static_cast<int>(std::lround(mode->refresh_hz));
					onDisplayMode(interval_ns, hz);
					last_w = mode->width;
					last_h = mode->height;
					last_refresh = mode->refresh_hz;
					last_actual_hz = hz;
					logged_unavailable = true;
				}
			} else if (!logged_unavailable) {
				logged_unavailable = true;
				U_LOG_W("CV10: DRM current mode unavailable (not modeset yet or no permission), "
				        "keeping CV10_REFRESH=%dHz",
				        cfg_.refresh_hz);
			}
		}
		for (int slice = 0; slice < kDisplayPollSlices && display_running_.load(std::memory_order_relaxed); slice++) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
	}
}

void
Cv10Device::startDisplayMonitor()
{
	display_running_.store(true, std::memory_order_release);
	try {
		display_thread_ = std::thread([this] { displayLoop(); });
	} catch (const std::system_error &) {
		display_running_.store(false, std::memory_order_release);
		U_LOG_W("CV10: failed to start display mode thread, using CV10_REFRESH=%dHz", cfg_.refresh_hz);
	}
}

void
Cv10Device::stopDisplayMonitor()
{
	display_running_.store(false, std::memory_order_release);
	if (display_thread_.joinable()) {
		display_thread_.join();
	}
}

/* ---------- lifecycle ---------- */

Cv10Device::~Cv10Device()
{
	worker_running_.store(false, std::memory_order_release);
	if (usb_worker_.joinable()) {
		usb_worker_.join();
	}
	closePanel();
	stopDisplayMonitor();
	usb_.reset();
	closeTracking();
	if (hmd_storage_.distortion.mesh.vertices != nullptr) {
		free(hmd_storage_.distortion.mesh.vertices);
		hmd_storage_.distortion.mesh.vertices = nullptr;
	}
	if (hmd_storage_.distortion.mesh.indices != nullptr) {
		free(hmd_storage_.distortion.mesh.indices);
		hmd_storage_.distortion.mesh.indices = nullptr;
	}
}

void
Cv10Device::setupDeviceFields()
{
	name = XRT_DEVICE_GENERIC_HMD;
	device_type = XRT_DEVICE_TYPE_HMD;
	std::snprintf(str, sizeof(str), "Huawei VR Glass CV10 (USB IMU)");
	std::snprintf(serial, sizeof(serial), "Huawei-CV10-USB");

	supported.orientation_tracking = true;
	supported.position_tracking = false;
	supported.presence = true;
	supported.brightness_control = true;

	input_count = inputs_storage_.size();
	inputs = inputs_storage_.data();
	output_count = 0;
	outputs = nullptr;
	hmd = &hmd_storage_;
	tracking_origin = &tracking_origin_storage_;
	hmd->view_count = 2;
	inputs_storage_[0].name = XRT_INPUT_GENERIC_HEAD_POSE;
	inputs_storage_[1].name = XRT_INPUT_GENERIC_HEAD_DETECT;
	inputs_storage_[0].active = true;
	inputs_storage_[1].active = false;

	u_device_populate_function_pointers(this, &Cv10Device::trackedPoseCb, &Cv10Device::destroyCb);
	update_inputs = &Cv10Device::updateInputsCb;
	get_view_poses = &Cv10Device::viewPosesCb;
	compute_distortion = &Cv10Device::computeDistortionCb;
	get_visibility_mask = u_device_get_visibility_mask;
	get_brightness = &Cv10Device::getBrightnessCb;
	set_brightness = &Cv10Device::setBrightnessCb;
}

bool
Cv10Device::setupOptics()
{
	/* 3200x1600 panel, 0.0384m square per eye, 95 deg symmetric FOV per eye. */
	u_device_simple_info optics{};
	optics.display.w_pixels = kDrmNativeWidth;
	optics.display.h_pixels = kDrmNativeHeight;
	optics.display.w_meters = 2.0f * kEyePanelMeters;
	optics.display.h_meters = kEyePanelMeters;
	optics.lens_horizontal_separation_meters = kEyePanelMeters;
	optics.lens_vertical_position_meters = kEyePanelMeters / 2.0f;
	optics.fov[0] = static_cast<float>(DEG_TO_RAD(kFovDegrees));
	optics.fov[1] = optics.fov[0];
	if (!u_device_setup_split_side_by_side(this, &optics)) {
		U_LOG_E("CV10: u_device_setup_split_side_by_side failed");
		return false;
	}
	hmd->views[0].rot = u_device_rotation_left;
	hmd->views[1].rot = u_device_rotation_right;
	hmd->screens[0].nominal_frame_interval_ns = static_cast<uint64_t>(1000000000LL / cfg_.refresh_hz);

	hmd->distortion.models = XRT_DISTORTION_MODEL_COMPUTE;
	hmd->distortion.preferred = XRT_DISTORTION_MODEL_COMPUTE;
	u_distortion_mesh_fill_in_compute(this);
	return true;
}

bool
Cv10Device::setupTracking()
{
	u_tracking_origin_init(tracking_origin, XRT_TRACKING_TYPE_OTHER, "Huawei CV10 IMU");
	loadEyeProfile();
	if (!initTracking()) {
		U_LOG_E("CV10: failed to create relation history");
		return false;
	}
	return true;
}

bool
Cv10Device::connectUsb()
{
	usb_ = std::make_unique<Usb>();
	usb_->setVerbose(cfg_.log_verbose);
	if (!usb_->open()) {
		U_LOG_W("CV10: failed to open USB IMU: %s", usb_->lastError().c_str());
		return false;
	}
	applyConfiguredBrightness();
	return true;
}

bool
Cv10Device::startWorkers()
{
	if (cfg_.panel_wake) {
		startPanel();
	}
	startDisplayMonitor();

	worker_running_.store(true, std::memory_order_release);
	try {
		usb_worker_ = std::thread([this] { usbWorker(); });
	} catch (const std::system_error &) {
		worker_running_.store(false, std::memory_order_release);
		U_LOG_E("CV10: failed to start USB thread");
		return false;
	}
	if (cfg_.panel_wake) {
		requestPanelWake();
	}
	return true;
}

bool
Cv10Device::initialize()
{
	/* Unified config file + CV10_* environment overrides. */
	cfg_.load();
	logConfig();

	setupDeviceFields();
	if (!setupOptics() || !setupTracking() || !connectUsb() || !startWorkers()) {
		return false;
	}

	U_LOG_I("CV10: created HMD '%s' ipd=%.1fmm refresh_fallback=%dHz eye_height=%.2fm panel_wake=%d "
	        "config='%s'",
	        str, static_cast<double>(cfg_.ipd_mm), cfg_.refresh_hz, static_cast<double>(cfg_.eye_height_m),
	        cfg_.panel_wake ? 1 : 0, cfg_.config_path.empty() ? "(defaults)" : cfg_.config_path.c_str());
	return true;
}

} // namespace cv10

extern "C" xrt_device *
cv10_device_create(void)
{
	auto *device = new (std::nothrow) cv10::Cv10Device();
	if (device == nullptr) {
		return nullptr;
	}
	if (!device->initialize()) {
		delete device;
		return nullptr;
	}
	return device;
}

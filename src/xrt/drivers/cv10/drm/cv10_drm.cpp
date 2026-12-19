// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  Read-only DRM connector / EDID discovery implementation.
 * @ingroup drv_cv10
 */
#include "cv10_drm.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <span>
#include <sstream>
#include <system_error>

#ifdef CV10_HAVE_LIBDRM
#include <fcntl.h>
#include <unistd.h>
#include <xf86drm.h>
#include <xf86drmMode.h>
#endif

namespace cv10 {
namespace {

constexpr size_t kEdidMinLen = 128;
constexpr size_t kEdidDescriptorBase = 54;
constexpr size_t kEdidDescriptorSize = 18;

std::optional<std::string>
readTextFile(const std::filesystem::path &path)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		return std::nullopt;
	}
	std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	while (!data.empty() && (data.back() == '\n' || data.back() == '\r' || data.back() == ' ')) {
		data.pop_back();
	}
	return data;
}

std::optional<std::string> parseEdidProduct(std::span<const unsigned char> edid);
std::vector<DrmMode> parseEdidModes(std::span<const unsigned char> edid);

std::optional<std::vector<unsigned char>>
readBinaryFile(const std::filesystem::path &path)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		return std::nullopt;
	}
	return std::vector<unsigned char>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

bool
edidHeaderValid(std::span<const unsigned char> edid)
{
	return edid.size() >= kEdidMinLen && edid[0] == 0x00 && edid[1] == 0xff && edid[6] == 0xff;
}

std::string
edidDescriptorText(const unsigned char *src)
{
	size_t len = 13;
	while (len > 0 && (src[len - 1] == ' ' || src[len - 1] == '\n' || src[len - 1] == 0 || src[len - 1] == 0x0a)) {
		len--;
	}
	while (len > 0 && *src == ' ') {
		src++;
		len--;
	}
	std::string text;
	for (size_t i = 0; i < len; i++) {
		const unsigned char c = src[i];
		if (c == 0 || c == 0x0a) {
			break;
		}
		text.push_back(static_cast<char>(c));
	}
	return text;
}

std::optional<DrmConnector>
fillConnector(const std::string &entry)
{
	DrmConnector out;
	out.sysfs_name = entry;
	const size_t dash = entry.find('-');
	out.card = (dash == std::string::npos) ? entry : entry.substr(0, dash);
	out.connector = (dash == std::string::npos) ? std::string() : entry.substr(dash + 1);

	const std::filesystem::path base = std::filesystem::path("/sys/class/drm") / entry;
	const auto status = readTextFile(base / "status");
	if (!status) {
		return std::nullopt;
	}
	out.status = *status;
	out.connected = (out.status == "connected");

	const auto edid = readBinaryFile(base / "edid");
	if (edid && edid->size() >= kEdidMinLen) {
		out.has_edid = true;
		const std::span<const unsigned char> span(*edid);
		out.edid_product = parseEdidProduct(span).value_or("");
		out.modes = parseEdidModes(span);
	}

	const auto modes_text = readTextFile(base / "modes");
	if (modes_text) {
		std::istringstream stream(*modes_text);
		std::string line;
		while (std::getline(stream, line)) {
			if (!line.empty() && line.back() == '\r') {
				line.pop_back();
			}
			if (line.empty()) {
				continue;
			}
			out.sysfs_mode_count++;
			if (line == "3200x1600") {
				out.has_sysfs_native = true;
			}
		}
	}
	return out;
}

std::optional<std::string>
parseEdidProduct(std::span<const unsigned char> edid)
{
	if (!edidHeaderValid(edid)) {
		return std::nullopt;
	}
	/* Preferred monitor name descriptor (tag 0xFC), then raw substring fallback. */
	for (size_t i = 0; i < 4; i++) {
		const size_t offset = kEdidDescriptorBase + i * kEdidDescriptorSize;
		if (offset + kEdidDescriptorSize > edid.size()) {
			break;
		}
		const unsigned char *d = edid.data() + offset;
		if (d[0] == 0 && d[1] == 0 && d[3] == 0xfc) {
			std::string product = edidDescriptorText(d + 5);
			if (!product.empty()) {
				return product;
			}
		}
	}
	const std::string needle(kDrmProduct);
	for (size_t i = 0; i + needle.size() <= edid.size(); i++) {
		if (std::memcmp(edid.data() + i, needle.data(), needle.size()) == 0) {
			return needle;
		}
	}
	return std::nullopt;
}

std::vector<DrmMode>
parseEdidModes(std::span<const unsigned char> edid)
{
	std::vector<DrmMode> modes;
	if (!edidHeaderValid(edid)) {
		return modes;
	}
	for (size_t i = 0; i < 4; i++) {
		const size_t offset = kEdidDescriptorBase + i * kEdidDescriptorSize;
		if (offset + kEdidDescriptorSize > edid.size()) {
			break;
		}
		const unsigned char *d = edid.data() + offset;
		const uint32_t clock = static_cast<uint32_t>(d[0]) | (static_cast<uint32_t>(d[1]) << 8); /* 10 kHz units */
		if (clock == 0) {
			continue; /* monitor descriptor */
		}
		const int h_active = d[2] | ((d[4] & 0xf0) << 4);
		const int h_blank = d[3] | ((d[4] & 0x0f) << 8);
		const int v_active = d[5] | ((d[7] & 0xf0) << 4);
		const int v_blank = d[6] | ((d[7] & 0x0f) << 8);
		const int h_total = h_active + h_blank;
		const int v_total = v_active + v_blank;
		if (h_total <= 0 || v_total <= 0) {
			continue;
		}
		DrmMode mode;
		mode.width = h_active;
		mode.height = v_active;
		mode.refresh_hz =
		    static_cast<double>(clock) * 10000.0 / (static_cast<double>(h_total) * static_cast<double>(v_total));
		modes.push_back(mode);
	}
	return modes;
}

bool
equalsIgnoreCase(std::string_view a, std::string_view b)
{
	if (a.size() != b.size()) {
		return false;
	}
	for (size_t i = 0; i < a.size(); i++) {
		if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) {
			return false;
		}
	}
	return true;
}

} // namespace

std::string
describeDrmConnector(const DrmConnector &c)
{
	std::string modes;
	for (size_t i = 0; i < c.modes.size(); i++) {
		if (i > 0) {
			modes += ", ";
		}
		char entry[64];
		std::snprintf(entry, sizeof(entry), "%dx%d@%.2f", c.modes[i].width, c.modes[i].height,
		              c.modes[i].refresh_hz);
		modes += entry;
	}
	char buffer[512];
	std::snprintf(buffer, sizeof(buffer), "DRM connector %s (%s) status=%s EDID=%s modes=[%s] sysfs_modes=%d%s",
	              c.sysfs_name.c_str(), c.connector.c_str(), c.status.c_str(),
	              c.edid_product.empty() ? "?" : c.edid_product.c_str(), modes.empty() ? "none" : modes.c_str(),
	              c.sysfs_mode_count, c.has_sysfs_native ? " (3200x1600 native present)" : "");
	return buffer;
}

std::vector<DrmConnector>
scanDrm()
{
	std::vector<DrmConnector> connectors;
	std::error_code ec;
	std::filesystem::directory_iterator it("/sys/class/drm", ec);
	if (ec) {
		return connectors;
	}
	for (const auto &entry : it) {
		const std::string name = entry.path().filename().string();
		if (name.rfind("card", 0) != 0 || name.find('-') == std::string::npos) {
			continue;
		}
		const auto connector = fillConnector(name);
		if (connector) {
			connectors.push_back(*connector);
		}
	}
	return connectors;
}

std::optional<DrmConnector>
findCv10()
{
	const auto all = scanDrm();
	std::optional<DrmConnector> best;
	for (const auto &connector : all) {
		if (!connector.has_edid || !equalsIgnoreCase(connector.edid_product, kDrmProduct)) {
			continue;
		}
		if (!best || (connector.connected && !best->connected)) {
			best = connector;
		}
	}
	return best;
}

/* ---------- active mode readback (libdrm) ---------- */

#ifdef CV10_HAVE_LIBDRM
namespace {

std::string
drmConnectorName(const drmModeConnector *conn)
{
	const char *type = "Unknown";
	switch (conn->connector_type) {
	case DRM_MODE_CONNECTOR_DisplayPort: type = "DP"; break;
	case DRM_MODE_CONNECTOR_HDMIA: type = "HDMI-A"; break;
	case DRM_MODE_CONNECTOR_HDMIB: type = "HDMI-B"; break;
	case DRM_MODE_CONNECTOR_VGA: type = "VGA"; break;
	case DRM_MODE_CONNECTOR_DVII: type = "DVI-I"; break;
	case DRM_MODE_CONNECTOR_DVID: type = "DVI-D"; break;
	case DRM_MODE_CONNECTOR_DVIA: type = "DVI-A"; break;
	case DRM_MODE_CONNECTOR_VIRTUAL: type = "Virtual"; break;
	case DRM_MODE_CONNECTOR_DSI: type = "DSI"; break;
	case DRM_MODE_CONNECTOR_SPI: type = "SPI"; break;
	case DRM_MODE_CONNECTOR_USB: type = "USB"; break;
	default: break;
	}
	return std::string(type) + "-" + std::to_string(conn->connector_type_id);
}

struct FdGuard
{
	int fd = -1;
	~FdGuard()
	{
		if (fd >= 0) {
			close(fd);
		}
	}
};

} // namespace
#endif

std::optional<DrmMode>
readCurrentMode(const DrmConnector &conn)
{
#ifdef CV10_HAVE_LIBDRM
	if (conn.card.empty() || conn.connector.empty()) {
		return std::nullopt;
	}
	const std::string path = "/dev/dri/" + conn.card;
	FdGuard fd;
	fd.fd = open(path.c_str(), O_RDWR | O_CLOEXEC);
	if (fd.fd < 0) {
		fd.fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
	}
	if (fd.fd < 0) {
		return std::nullopt;
	}

	std::unique_ptr<drmModeRes, decltype(&drmModeFreeResources)> res(drmModeGetResources(fd.fd),
	                                                                 drmModeFreeResources);
	if (!res) {
		return std::nullopt;
	}
	for (int i = 0; i < res->count_connectors; i++) {
		std::unique_ptr<drmModeConnector, decltype(&drmModeFreeConnector)> c(
		    drmModeGetConnector(fd.fd, res->connectors[i]), drmModeFreeConnector);
		if (!c) {
			continue;
		}
		if (drmConnectorName(c.get()) != conn.connector || c->encoder_id == 0) {
			continue;
		}
		std::unique_ptr<drmModeEncoder, decltype(&drmModeFreeEncoder)> enc(drmModeGetEncoder(fd.fd, c->encoder_id),
		                                                                   drmModeFreeEncoder);
		if (!enc || enc->crtc_id == 0) {
			continue;
		}
		std::unique_ptr<drmModeCrtc, decltype(&drmModeFreeCrtc)> crtc(drmModeGetCrtc(fd.fd, enc->crtc_id),
		                                                             drmModeFreeCrtc);
		if (!crtc || !crtc->mode_valid || crtc->mode.htotal == 0 || crtc->mode.vtotal == 0 ||
		    crtc->mode.clock == 0) {
			continue;
		}
		DrmMode mode;
		mode.width = static_cast<int>(crtc->mode.hdisplay);
		mode.height = static_cast<int>(crtc->mode.vdisplay);
		mode.refresh_hz = static_cast<double>(crtc->mode.clock) * 1000.0 /
		                  (static_cast<double>(crtc->mode.htotal) * static_cast<double>(crtc->mode.vtotal));
		return mode;
	}
	return std::nullopt;
#else
	(void)conn;
	return std::nullopt;
#endif
}

} // namespace cv10

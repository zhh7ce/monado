// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief Minimal standalone CV10 panel wake tool (PCUI AT commands over USB).
 *
 * Sends AT^SETSOURCE=1 (if not already in PC source) and AT^SWITCHSCREEN=1
 * to the HUAWEI VR Glass CV10 HID/PCUI interface (12d1:107e, interface 0).
 * Does not need Monado; stops working if another process has claimed the
 * PCUI interface.
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o cv10-wake cv10-wake.c $(pkg-config --cflags --libs libusb-1.0)
 */
#include <libusb-1.0/libusb.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define CV10_VID 0x12d1
#define CV10_PID 0x107e
#define PCUI_IFACE 0
#define PCUI_EP_OUT 0x01
#define PCUI_EP_IN 0x81
#define REPLY_CAP 1024

static long long
now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int
has_line(const char *reply, const char *token)
{
	const char *p = reply;
	const size_t tok_len = strlen(token);
	while (*p != '\0') {
		const char *end = p;
		while (*end != '\0' && *end != '\r' && *end != '\n') {
			end++;
		}
		if ((size_t)(end - p) == tok_len && memcmp(p, token, tok_len) == 0) {
			return 1;
		}
		if (*end == '\0') {
			break;
		}
		p = end;
		while (*p == '\r' || *p == '\n') {
			p++;
		}
	}
	return 0;
}

static void
print_reply(const char *reply)
{
	int started = 0;
	for (const char *p = reply; *p != '\0'; p++) {
		if (*p == '\r') {
			continue;
		}
		if (*p == '\n') {
			if (started) {
				printf(" | ");
			}
			started = 0;
			continue;
		}
		putchar(*p);
		started = 1;
	}
	putchar('\n');
}

static int
pcui_query(libusb_device_handle *handle, const char *cmd, char *reply, size_t cap, int timeout_ms)
{
	if (cap == 0) {
		return -1;
	}
	reply[0] = '\0';

	char tx[512];
	const int n = snprintf(tx, sizeof(tx), "%s\r\n", cmd);
	if (n <= 0 || (size_t)n >= sizeof(tx)) {
		fprintf(stderr, "命令过长\n");
		return -1;
	}

	int sent = 0;
	int rc = libusb_bulk_transfer(handle, PCUI_EP_OUT, (unsigned char *)tx, n, &sent, 1000);
	if (rc < 0) {
		fprintf(stderr, "发送 %s 失败: %s\n", cmd, libusb_error_name(rc));
		return -1;
	}

	long long deadline = now_ms() + (timeout_ms > 0 ? timeout_ms : 2000);
	size_t len = 0;
	while (now_ms() < deadline) {
		unsigned char rx[512];
		int received = 0;
		rc = libusb_bulk_transfer(handle, PCUI_EP_IN, rx, sizeof(rx), &received, 200);
		if (rc == LIBUSB_ERROR_TIMEOUT) {
			continue;
		}
		if (rc < 0) {
			fprintf(stderr, "读取 %s 应答失败: %s\n", cmd, libusb_error_name(rc));
			return -1;
		}
		if (received <= 0) {
			continue;
		}
		size_t space = cap - 1 - len;
		size_t copy = (size_t)received < space ? (size_t)received : space;
		if (copy > 0) {
			memcpy(reply + len, rx, copy);
			len += copy;
			reply[len] = '\0';
		}
		if (has_line(reply, "OK") || has_line(reply, "ERROR")) {
			return 0;
		}
	}

	fprintf(stderr, "%s 无应答（超时）\n", cmd);
	return -1;
}

static int
parse_source(const char *reply)
{
	static const char needle[] = "^SOURCE TYPE(0:phone, 1:PC):";
	const char *p = strstr(reply, needle);
	if (p == NULL) {
		return -1;
	}
	p += sizeof(needle) - 1;
	if (*p == '0') {
		return 0;
	}
	if (*p == '1') {
		return 1;
	}
	return -1;
}

int
main(int argc, char **argv)
{
	int info_only = 0;
	int phone_only = 0;
	if (argc > 1 && (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0)) {
		printf("用法: %s [--info | --phone]\n", argv[0]);
		printf("向 HUAWEI VR Glass CV10 (12d1:107e) 发送 PCUI 开屏命令。\n");
		printf("  --info   只查询设备型号/固件/线材/当前视频源，不发送控制命令。\n");
		printf("  --phone  发送 AT^SETSOURCE=0，把视频源切回手机（切换后 12d1:107e 可能消失，需要拔插才能切回 PC）。\n");
		printf("需要当前用户对 /dev/bus/usb 设备有读写权限，普通用户无权限时请用 sudo 运行。\n");
		return 0;
	}
	if (argc > 1 && strcmp(argv[1], "--info") == 0) {
		info_only = 1;
	}
	if (argc > 1 && strcmp(argv[1], "--phone") == 0) {
		phone_only = 1;
	}

	libusb_context *ctx = NULL;
	int rc = libusb_init(&ctx);
	if (rc < 0) {
		fprintf(stderr, "libusb 初始化失败: %s\n", libusb_error_name(rc));
		return 1;
	}

	libusb_device **list = NULL;
	const ssize_t count = libusb_get_device_list(ctx, &list);
	if (count < 0) {
		fprintf(stderr, "枚举 USB 设备失败: %s\n", libusb_error_name((int)count));
		libusb_exit(ctx);
		return 1;
	}

	libusb_device_handle *handle = NULL;
	int bus = -1;
	int addr = -1;
	for (ssize_t i = 0; i < count; i++) {
		struct libusb_device_descriptor desc;
		if (libusb_get_device_descriptor(list[i], &desc) != 0) {
			continue;
		}
		if (desc.idVendor != CV10_VID || desc.idProduct != CV10_PID) {
			continue;
		}
		bus = libusb_get_bus_number(list[i]);
		addr = libusb_get_device_address(list[i]);
		rc = libusb_open(list[i], &handle);
		if (rc == 0) {
			break;
		}
		fprintf(stderr, "打开 12d1:107e (bus %d addr %d) 失败: %s\n", bus, addr, libusb_error_name(rc));
		if (rc == LIBUSB_ERROR_ACCESS) {
			fprintf(stderr, "权限不足：请用 sudo 运行，或安装 12d1:107e 的 udev uaccess 规则后拔插设备。\n");
		}
		handle = NULL;
	}
	libusb_free_device_list(list, 1);

	if (handle == NULL) {
		fprintf(stderr, "未发现可打开的 CV10 PCUI 设备 12d1:107e（HUAWEI GLASS HID）。\n");
		fprintf(stderr, "请确认眼镜已连接，且 lsusb 里同时有 12d1:1092 和 12d1:107e；必要时重新拔插。\n");
		libusb_exit(ctx);
		return 1;
	}

#ifdef __linux__
	(void)libusb_set_auto_detach_kernel_driver(handle, 1);
#endif
	rc = libusb_claim_interface(handle, PCUI_IFACE);
	if (rc != 0) {
		(void)libusb_detach_kernel_driver(handle, PCUI_IFACE);
		rc = libusb_claim_interface(handle, PCUI_IFACE);
	}
	if (rc != 0) {
		fprintf(stderr, "claim 接口 %d 失败: %s（可能被 monado-service 等进程占用）\n", PCUI_IFACE,
		        libusb_error_name(rc));
		libusb_close(handle);
		libusb_exit(ctx);
		return 1;
	}

	printf("找到 CV10 PCUI 设备: bus %d addr %d\n", bus, addr);

	int exit_code = 0;
	char reply[REPLY_CAP];

	if (info_only) {
		static const char *const queries[] = {"AT^DEVMODEL?", "AT^SWVER", "AT^CABLEINFO?", "AT^GETSOURCE?"};
		for (size_t i = 0; i < sizeof(queries) / sizeof(queries[0]); i++) {
			if (pcui_query(handle, queries[i], reply, sizeof(reply), 1500) == 0) {
				printf("%s -> ", queries[i]);
				print_reply(reply);
			} else {
				fprintf(stderr, "%s 无应答\n", queries[i]);
			}
		}
		(void)libusb_release_interface(handle, PCUI_IFACE);
		libusb_close(handle);
		libusb_exit(ctx);
		return 0;
	}

	if (phone_only) {
		if (pcui_query(handle, "AT^SETSOURCE=0", reply, sizeof(reply), 1500) == 0) {
			printf("AT^SETSOURCE=0 -> ");
			print_reply(reply);
			if (!has_line(reply, "OK")) {
				fprintf(stderr, "切换手机源未返回 OK\n");
				exit_code = 1;
			} else {
				printf("已切回手机源（AT^SETSOURCE=0）。\n");
			}
		} else {
			fprintf(stderr, "AT^SETSOURCE=0 无应答\n");
			exit_code = 1;
		}
		(void)libusb_release_interface(handle, PCUI_IFACE);
		libusb_close(handle);
		libusb_exit(ctx);
		return exit_code;
	}

	int source = -1;
	if (pcui_query(handle, "AT^GETSOURCE?", reply, sizeof(reply), 1500) == 0) {
		printf("AT^GETSOURCE? -> ");
		print_reply(reply);
		source = parse_source(reply);
	} else {
		printf("AT^GETSOURCE? 无应答，仍尝试切到 PC 源并开屏\n");
	}

	if (source == 1) {
		printf("当前已经是 PC 源\n");
	} else {
		if (pcui_query(handle, "AT^SETSOURCE=1", reply, sizeof(reply), 1500) == 0) {
			printf("AT^SETSOURCE=1 -> ");
			print_reply(reply);
			if (!has_line(reply, "OK")) {
				fprintf(stderr, "切换 PC 源未返回 OK\n");
			}
		}
	}

	if (pcui_query(handle, "AT^SWITCHSCREEN=1", reply, sizeof(reply), 2000) == 0) {
		printf("AT^SWITCHSCREEN=1 -> ");
		print_reply(reply);
		if (has_line(reply, "OK")) {
			printf("已发送开屏命令（AT^SWITCHSCREEN=1）。\n");
		} else {
			fprintf(stderr, "开屏命令未返回 OK\n");
			exit_code = 1;
		}
	} else {
		fprintf(stderr, "开屏命令无应答\n");
		exit_code = 1;
	}

	(void)libusb_release_interface(handle, PCUI_IFACE);
	libusb_close(handle);
	libusb_exit(ctx);
	return exit_code;
}

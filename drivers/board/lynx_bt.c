/*
 * Bluetooth of the Pixel 7a (lynx, gs201): the Bluetooth half of its Qualcomm WCN6740 on the UART of APM USI1
 * (0x181B0000, serial@181B0000 in the phone's FDT), H4 at 115200 with the UART's automatic flow control.
 * Active with boot-arg lynx_bt=1 (appended automatically by lynxld when built with hpbtfw21.tlv + hpnv21.bin).
 *
 * Boot order (matches Android cnss2 -> btpower):
 *   1. lynxld stages hpbtfw21.tlv + hpnv21.bin at 0xf1400000 (LXBT header) WITHOUT powering WCN6740 yet.
 *   2. lynx_wifi brings up WCN6740 Wi-Fi cold first (GPA3 HIGH -> GPH2-5 buck -> WLAN_EN -> BOOTSTRAP=0x40 /
 *      SECBOOT=0 -> BHI/MHI/ath11k), then signals lynx_wifi_bt_ready = 1.
 *   3. This driver configures APM USI1 UART (115200 8N1 AFC), GPA3 (0x2222), raises BT_EN (GPP16-2,3),
 *      downloads hpbtfw21.tlv + hpnv21.bin (patching NVM tag 2 with /chosen mac-address-bluetooth0), runs
 *      HCI_Reset, hands the controller to Darwin 27 bt_host (board_bt_start), and sets kern.hakios.bt_state = 2.
 *
 * Boot-args:
 *   lynx_bt=1         enable Bluetooth controller bring-up and handoff to bluetoothd
 *   lynx_bt_scan=N    optional N seconds (0..60, default 0) of passive LE advertising scan before handoff
 *   lynx_bt_bcm=1     rewrite Read_Local_Version manufacturer 0x001d -> 0x000f (Broadcom 0x4383, default 1)
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <sys/board/bt.h>
#include <sys/errno.h>
#include <sys/systm.h>

#include "bt_wcn6750_qca.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);
extern void hakios_bt_set_state(int state);
extern volatile uint32_t lynx_wifi_bt_ready;

#define UART_PHYS       0x181B0000ull
#define CMU_APM_PHYS    0x18000000ull
#define SYS_APM_PHYS    0x18020000ull
#define SYS_USI1_OFF    0x04e4u
#define GPA3_PHYS       0x180D0000ull
#define GPA3_OFF        0x0060u
#define GPA6_PHYS       0x180E0000ull
#define GPP16_PHYS      0x10840000ull
#define GPP16_OFF       0x0200u
#define GPH2_PHYS       0x14440000ull
#define BT_STAGE_PHYS   0xf1400000ull
#define BT_STAGE_SIZE   0x40000u
#define BT_STAGE_MAGIC  0x5442584cu     /* "LXBT" */

#define CMU_DIV_OFF     0x1814u
#define CMU_FORCE       ((1u << 20) | (1u << 21))

#define UTRSTAT         0x10u
#define UERSTAT         0x14u
#define UFSTAT          0x18u
#define UTXH            0x20u
#define URXH            0x24u

#define IBS_SLEEP_IND   0xfeu
#define IBS_WAKE_IND    0xfdu
#define IBS_WAKE_ACK    0xfcu

static vm_offset_t uart;
static uint32_t rx_errors, rx_stray, ibs_sleeps, ibs_wakes, qca_logs;
static uint32_t rewrite_bcm = 1;
static uint32_t bt_baud = 3200000u;
static int bt_rx_ev;
static volatile uint32_t bt_kicked;
static volatile uint64_t last_active_ms;

static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void rmw(vm_offset_t a, uint32_t mask, uint32_t v) { wr(a, (rd(a) & ~mask) | v); }

static uint64_t
now_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ull;
}

static void
lynx_bt_kick(void)
{
	bt_kicked = 1;
	thread_wakeup((event_t)&bt_rx_ev);
}

static bool h4_write(const uint8_t *data, uint32_t length);

/*
 * Wait for a byte from the UART FIFO before until_ms.
 * When first_byte is true, uses adaptive kick-interruptible slices: 1 ms while active (< 500 ms since last TX/RX)
 * for low-latency A2DP/HID streaming, and 15 ms when idle to keep CPU/thermals low.
 * When first_byte is false (mid-packet), polls every 200 us without aborting on kick so the H4 stream stays framed.
 */
static int
rx_byte(uint8_t *b, uint64_t until_ms, bool first_byte)
{
	for (;;) {
		if (rd(uart + UFSTAT) & 0x1ffu) {
			rx_errors |= rd(uart + UERSTAT) & 0xfu;
			*b = (uint8_t)rd(uart + URXH);
			return 1;
		}
		if (first_byte && bt_kicked) {
			bt_kicked = 0;
			return 0;
		}
		uint64_t now = now_ms();
		if (now >= until_ms) {
			return 0;
		}
		if (first_byte) {
			uint64_t rem = until_ms - now;
			uint32_t max_slice = (now - last_active_ms < 500ull) ? 1u : 15u;
			uint32_t slice = rem > max_slice ? max_slice : (uint32_t)rem;
			uint64_t deadline;

			clock_interval_to_deadline(slice, NSEC_PER_MSEC, &deadline);
			assert_wait_deadline((event_t)&bt_rx_ev, THREAD_UNINT, deadline);
			if ((rd(uart + UFSTAT) & 0x1ffu) || bt_kicked) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				continue;
			}
			thread_block(THREAD_CONTINUE_NULL);
		} else {
			delay_for_interval(200, NSEC_PER_USEC);
		}
	}
}

/*
 * Read one complete H4 packet (type byte first: 4 event, 2 ACL, 3 SCO, 5 ISO).
 * Answers Qualcomm in-band sleep bytes (0xfe SLEEP_IND, 0xfd WAKE_IND -> 0xfc WAKE_ACK) transparently.
 * Returns packet length (>0), 0 if no packet started within wait_ms (or kicked), or <0 on framing/size error.
 */
static int
h4_read(uint8_t *h4, unsigned room, uint32_t wait_ms)
{
	static const uint8_t wake_ack = IBS_WAKE_ACK;
	uint64_t until = now_ms() + wait_ms;
	uint32_t header, body;

	for (;;) {
		if (!rx_byte(&h4[0], until, true)) {
			return 0;
		}
		if (h4[0] == IBS_SLEEP_IND) {
			if (ibs_sleeps++ < 3 || ibs_sleeps % 1000 == 0) {
				lynx_tlog("lynx_bt: IBS SLEEP_IND (%u sleeps, %u wakes)\n", ibs_sleeps, ibs_wakes);
			}
			continue;
		}
		if (h4[0] == IBS_WAKE_IND) {
			ibs_wakes++;
			(void)h4_write(&wake_ack, 1);
			last_active_ms = now_ms();
			continue;
		}
		if (h4[0] == IBS_WAKE_ACK) {
			continue;
		}
		if (h4[0] >= 2 && h4[0] <= 5) {
			break;
		}
		rx_stray++;
	}
	last_active_ms = now_ms();
	header = (h4[0] == 4) ? 2u : (h4[0] == 3 ? 3u : 4u);
	until = now_ms() + 300;
	for (uint32_t i = 0; i < header; i++) {
		if (!rx_byte(&h4[1 + i], until, false)) {
			return -EIO;
		}
	}
	switch (h4[0]) {
	case 4:  body = h4[2]; break;
	case 3:  body = h4[3]; break;
	case 5:  body = (uint32_t)(h4[3] | (h4[4] << 8)) & 0x3fffu; break;
	default: body = (uint32_t)(h4[3] | (h4[4] << 8)); break;
	}
	if (1u + header + body > room) {
		uint8_t sink;
		uint64_t drain_until = now_ms() + 300 + body / 8;
		for (uint32_t i = 0; i < body; i++) {
			if (!rx_byte(&sink, drain_until, false)) {
				break;
			}
		}
		return -EMSGSIZE;
	}
	until = now_ms() + 300 + body / 8;
	for (uint32_t i = 0; i < body; i++) {
		if (!rx_byte(&h4[1 + header + i], until, false)) {
			return -EIO;
		}
	}
	return (int)(1u + header + body);
}

static bool
h4_write(const uint8_t *data, uint32_t length)
{
	uint64_t until = now_ms() + 1000;

	for (uint32_t i = 0; i < length; i++) {
		while (rd(uart + UFSTAT) & (1u << 24)) {
			if (now_ms() >= until) {
				return false;
			}
			delay_for_interval(100, NSEC_PER_USEC);
		}
		wr(uart + UTXH, data[i]);
		until = now_ms() + 1000;
	}
	last_active_ms = now_ms();
	return true;
}

static void
uart_configure(uint32_t rate)
{
	/* Exynos APM USI1 UART runs at 394 MHz / 2 = 197 MHz (196.608 MHz); UBRDIV = d/16 - 1, UFRACVAL = d & 15. */
	uint32_t d = 197000000u / rate;
	if ((d & 15u) != 15u && (197000000u / d - rate) > (rate - 197000000u / (d + 1u))) {
		d++;
	}
	uint32_t q = d / 16u - 1u;

	wr(uart + 0x04u, 0u);           /* UCON off */
	wr(uart + 0x38u, 15u);          /* UINTM mask all */
	wr(uart + 0x00u, 3u);           /* ULCON 8N1 */
	wr(uart + 0x28u, q);            /* UBRDIV */
	wr(uart + 0x2cu, d & 15u);      /* UFRACVAL */
	wr(uart + 0x08u, 7u);           /* UFCON reset RX/TX FIFOs */
	delay(10);
	wr(uart + 0x08u, 1u);           /* UFCON FIFO enable */
	wr(uart + 0x0cu, 0x10u);        /* UMCON automatic flow control (RTS/CTS) */
	wr(uart + 0x04u, 5u);           /* UCON RX/TX polling enable */
}

static uint8_t nvm_buf[16384];

/* ---- WCN6740 Bluetooth firmware bring-up (ported from lynxld/bt_up.c, runs AFTER Wi-Fi) ---- */

static uint8_t dl_ev[260];
static uint8_t dl_seg[4 + 2 + 243];

static int
dl_get_byte(uint8_t *b, uint64_t until_ms)
{
	for (;;) {
		if (rd(uart + UFSTAT) & 0x1ffu) {
			(void)rd(uart + UERSTAT);
			*b = (uint8_t)rd(uart + URXH);
			return 1;
		}
		if (now_ms() >= until_ms) {
			return 0;
		}
		delay_for_interval(200, NSEC_PER_USEC);
	}
}

static int
dl_event(uint32_t wait_ms)
{
	uint64_t until = now_ms() + wait_ms;
	uint8_t b;
	uint32_t n;

	do {
		if (!dl_get_byte(&b, until)) {
			return -1;
		}
	} while (b != 0x04);
	if (!dl_get_byte(&dl_ev[0], until) || !dl_get_byte(&dl_ev[1], until)) {
		return -1;
	}
	for (n = 0; n < dl_ev[1]; n++) {
		if (!dl_get_byte(&dl_ev[2 + n], until)) {
			return -1;
		}
	}
	return (int)(2u + n);
}

static int
dl_cmd(const uint8_t *cmd, uint32_t n, uint32_t wait_ms)
{
	if (!h4_write(cmd, n)) {
		return -1;
	}
	for (int i = 0; i < 4; i++) {
		int len = dl_event(wait_ms);
		if (len < 0) {
			return -1;
		}
		if (dl_ev[0] == 0x0e && len >= 5 && dl_ev[3] == cmd[1] && dl_ev[4] == cmd[2]) {
			return len;
		}
	}
	return -1;
}

#define NVM_ADDRESS 92u

static bool
dl_firmware_blob(const uint8_t *data, uint32_t size, bool skip)
{
	uint32_t done = 0;

	while (done < size) {
		uint32_t n = (size - done > 243u) ? 243u : (size - done);
		bool last = (done + n == size || n < 243u);

		dl_seg[0] = 0x01;
		dl_seg[1] = 0x00;
		dl_seg[2] = 0xfc;
		dl_seg[3] = (uint8_t)(n + 2u);
		dl_seg[4] = 0x1e;
		dl_seg[5] = (uint8_t)n;
		memcpy(dl_seg + 6, data + done, n);
		if (!h4_write(dl_seg, 6u + n)) {
			return false;
		}
		done += n;
		if (!skip || last) {
			int len = dl_event(last ? 5000u : 1000u);
			if (len < 0 || (!skip && (dl_ev[0] != 0x0e || len < 7 || dl_ev[5] != 0x00 || dl_ev[6] != 0x1e))) {
				return false;
			}
		}
	}
	return true;
}

static bool
dl_firmware_mmio(const volatile uint8_t *data, uint32_t size, bool skip)
{
	uint32_t done = 0;

	while (done < size) {
		uint32_t n = (size - done > 243u) ? 243u : (size - done);
		bool last = (done + n == size || n < 243u);

		dl_seg[0] = 0x01;
		dl_seg[1] = 0x00;
		dl_seg[2] = 0xfc;
		dl_seg[3] = (uint8_t)(n + 2u);
		dl_seg[4] = 0x1e;
		dl_seg[5] = (uint8_t)n;
		for (uint32_t i = 0; i < n; i++) {
			dl_seg[6 + i] = data[done + i];
		}
		if (!h4_write(dl_seg, 6u + n)) {
			return false;
		}
		done += n;
		if (!skip || last) {
			int len = dl_event(last ? 5000u : 1000u);
			if (len < 0 || (!skip && (dl_ev[0] != 0x0e || len < 7 || dl_ev[5] != 0x00 || dl_ev[6] != 0x1e))) {
				return false;
			}
		}
	}
	return true;
}

static bool
lynx_bt_bringup_wcn6740(void)
{
	static const uint8_t c_version[] = { 1, 0x00, 0xfc, 1, 0x19 };
	static const uint8_t c_nolog[] = { 1, 0x17, 0xfc, 2, 0x14, 0x00 };
	static const uint8_t c_reset[] = { 1, 0x03, 0x0c, 0 };

	vm_offset_t stage = ml_io_map(BT_STAGE_PHYS, BT_STAGE_SIZE);
	if (!stage) {
		lynx_tlog("lynx_bt: could not map BT firmware stage at %#llx\n", BT_STAGE_PHYS);
		return false;
	}
	uint32_t magic = rd(stage + 0);
	uint32_t psize = rd(stage + 4);
	uint32_t nsize = rd(stage + 8);
	if (magic != BT_STAGE_MAGIC || psize < 32u || nsize < 160u || 16u + psize + nsize > BT_STAGE_SIZE) {
		lynx_tlog("lynx_bt: no staged firmware at %#llx (magic %#x psz %u nsz %u)\n",
		    BT_STAGE_PHYS, magic, psize, nsize);
		return false;
	}
	const volatile uint8_t *bt_patch = (const volatile uint8_t *)(stage + 16u);
	const volatile uint8_t *bt_nvm = (const volatile uint8_t *)(stage + 16u + psize);
	if (bt_patch[0] != 1 || bt_patch[14] != 3 || bt_nvm[0] != 2 || bt_nvm[135] != 17 || bt_nvm[148] != 0x11) {
		lynx_tlog("lynx_bt: staged firmware headers do not match WCN6740\n");
		return false;
	}

	uint8_t bd_addr[6];
	const uint8_t *use_addr = NULL;
	DTEntry chosen;
	const void *mac_prop = NULL;
	unsigned int mac_sz = 0;
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
	    SecureDTGetProperty(chosen, "mac-address-bluetooth0", &mac_prop, &mac_sz) == kSuccess && mac_sz >= 6 &&
	    bt_nvm[80] == 2 && bt_nvm[81] == 0 && bt_nvm[82] == 6) {
		memcpy(bd_addr, mac_prop, 6);
		if ((bd_addr[0] | bd_addr[1] | bd_addr[2] | bd_addr[3] | bd_addr[4] | bd_addr[5]) != 0) {
			use_addr = bd_addr;
		}
	}

	vm_offset_t cmu = ml_io_map(CMU_APM_PHYS, 0x4000u);
	vm_offset_t sys = ml_io_map(SYS_APM_PHYS, 0x1000u);
	vm_offset_t gpa3 = ml_io_map(GPA3_PHYS, 0x1000u);
	vm_offset_t gpa6 = ml_io_map(GPA6_PHYS, 0x1000u);
	vm_offset_t gpp16 = ml_io_map(GPP16_PHYS, 0x1000u);
	vm_offset_t gph2 = ml_io_map(GPH2_PHYS, 0x1000u);
	if (!cmu || !sys || !gpa3 || !gpa6 || !gpp16 || !gph2) {
		lynx_tlog("lynx_bt: MMIO map failed\n");
		return false;
	}

	uint64_t t0 = now_ms();
	if ((rd(cmu + 0x1000u) & 3u) != 1u || (rd(cmu + 0x1004u) & 3u) != 0u || !(rd(cmu + 0x2084u) & (1u << 21))) {
		lynx_tlog("lynx_bt: APM clock source is not 394 MHz (1000=%#x 1004=%#x 2084=%#x)\n",
		    rd(cmu + 0x1000u), rd(cmu + 0x1004u), rd(cmu + 0x2084u));
		return false;
	}
	rmw(cmu + 0x20acu, 0, CMU_FORCE);
	rmw(cmu + 0x20b0u, 0, CMU_FORCE);
	rmw(cmu + 0x2100u, 0, CMU_FORCE);
	rmw(cmu + 0x211cu, 0, CMU_FORCE);
	rmw(cmu + 0x306cu, 1u, 2u);
	delay(100);
	rmw(cmu + CMU_DIV_OFF, 0x7fu, 1u);     /* 394 MHz / 2 = 197 MHz */
	for (unsigned i = 0; i < 1000 && (rd(cmu + CMU_DIV_OFF) & (1u << 16)); i++) {
		delay(10);
	}
	if (rd(cmu + CMU_DIV_OFF) & (1u << 16)) {
		lynx_tlog("lynx_bt: APM UART clock divider busy\n");
		return false;
	}

	rmw(sys + SYS_USI1_OFF, 7u, 1u);
	wr(uart + 0xc4u, 1u);
	delay(1);
	wr(uart + 0xc4u, 0u);
	delay(1);
	wr(uart + 0xc8u, 2u);

	rmw(gpa3 + GPA3_OFF, 0xffffu, 0x2222u);
	rmw(gpa3 + GPA3_OFF + 8u, 0xffffu, 0u);

	uart_configure(115200u);

	/* Ensure shared 0.95 V buck (GPH2-5) is up (Wi-Fi already raised it if enabled), then assert BT_EN (GPP16-2,3) */
	rmw(gpa6, 15u << 24, 0u);
	rmw(gpa6 + 8u, 15u << 24, 1u << 24);
	rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
	rmw(gpp16 + GPP16_OFF, 0xff00u, 0x1100u);
	delay_for_interval(100, NSEC_PER_MSEC);
	if (!(rd(gph2 + 4u) & (1u << 5))) {
		rmw(gph2 + 4u, 0u, 1u << 5);
		rmw(gph2, 15u << 20, 1u << 20);
		delay_for_interval(10, NSEC_PER_MSEC);
	}
	rmw(gpp16 + GPP16_OFF + 4u, 0u, 1u << 2);
	delay_for_interval(50, NSEC_PER_MSEC);
	rmw(gpp16 + GPP16_OFF + 4u, 0u, 1u << 3);
	while (dl_event(30u) >= 0) {
	}

	int n = dl_cmd(c_version, sizeof(c_version), 300u);
	if (n < 20 || dl_ev[5] != 0x00 || dl_ev[6] != 0x19) {
		lynx_tlog("lynx_bt: WCN6740 ROM did not answer version probe (n=%d)\n", n);
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	if (dl_ev[8] != bt_patch[16] || dl_ev[9] != bt_patch[17] ||
	    dl_ev[14] != bt_patch[18] || dl_ev[15] != bt_patch[19]) {
		lynx_tlog("lynx_bt: staged rampatch chip ID mismatch\n");
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}

	/* Switch UART to 3.2 Mbps (or 3.0 Mbps) before firmware download, matching Android & bt_wcn6750.c */
	uint32_t active_baud = 115200u;
	uint8_t qca_baud_code = BT_QCA_BAUD_115200;
	if (bt_baud == 3200000u || bt_baud == 3000000u) {
		uint8_t code = (bt_baud == 3200000u) ? BT_QCA_BAUD_3200000 : BT_QCA_BAUD_3000000;
		uint8_t c_baud[5] = { 0x01, (uint8_t)BT_QCA_BAUD_OPCODE, (uint8_t)(BT_QCA_BAUD_OPCODE >> 8), 0x01, code };

		/* Deassert RTS (turn off AFC, RTS=inactive) while switching baud rate so controller holds reply */
		wr(uart + 0x0cu, 0u);
		delay(100);
		if (h4_write(c_baud, sizeof(c_baud))) {
			for (unsigned w = 0; w < 2000 && !(rd(uart + UTRSTAT) & (1u << 2)); w++) {
				delay(10);
			}
			delay_for_interval(10, NSEC_PER_MSEC);
			uart_configure(bt_baud);
			while (dl_event(30u) >= 0) {
			}
			n = dl_cmd(c_version, sizeof(c_version), 500u);
			if (n >= 20 && dl_ev[5] == 0x00 && dl_ev[6] == 0x19) {
				active_baud = bt_baud;
				qca_baud_code = code;
				lynx_tlog("lynx_bt: UART switched to %u baud (verified)\n", active_baud);
			} else {
				lynx_tlog("lynx_bt: %u baud switch failed (n=%d), aborting\n", bt_baud, n);
				rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
				return false;
			}
		}
	}

	if (!dl_firmware_mmio(bt_patch, psize, true)) {
		lynx_tlog("lynx_bt: rampatch download failed\n");
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	delay_for_interval(10, NSEC_PER_MSEC);

	if (nsize > sizeof(nvm_buf)) {
		lynx_tlog("lynx_bt: NVM too large (%u > %u)\n", nsize, (unsigned)sizeof(nvm_buf));
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	for (uint32_t i = 0; i < nsize; i++) {
		nvm_buf[i] = bt_nvm[i];
	}
	char said[256];
	int fitted = bt_qca_nvm_fit(nvm_buf, nsize, qca_baud_code, use_addr, said, sizeof(said), 0);
	if (fitted < 0) {
		lynx_tlog("lynx_bt: hpnv21.bin could not be fitted (%d)\n", fitted);
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	lynx_tlog("lynx_bt: hpnv21.bin fitted (%d tags): %s\n", fitted, said);

	if (!dl_firmware_blob(nvm_buf, nsize, false)) {
		lynx_tlog("lynx_bt: NVM download failed\n");
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	(void)dl_cmd(c_nolog, sizeof(c_nolog), 500u);
	n = dl_cmd(c_reset, sizeof(c_reset), 2000u);
	if (n < 6 || dl_ev[5] != 0x00) {
		lynx_tlog("lynx_bt: HCI_Reset after firmware download failed (n=%d)\n", n);
		rmw(gpp16 + GPP16_OFF + 4u, (1u << 2) | (1u << 3), 0u);
		return false;
	}
	lynx_tlog("lynx_bt: WCN6740 BT firmware loaded in %llu ms at %u baud (patch %u B, nvm %u B)\n",
	    now_ms() - t0, active_baud, psize, nsize);
	return true;
}

/* ---- Startup verification & optional passive LE air scan ---- */

static uint8_t probe_pkt[1100];
static uint32_t adv_reports, adv_devices;
static uint8_t adv_seen[32][6];

static void
advertising(const uint8_t *p, uint32_t length)
{
	uint32_t count = p[0], at = 1;

	for (uint32_t r = 0; r < count; r++) {
		char name[32] = "";
		const uint8_t *addr;
		uint32_t dlen;
		bool known = false;

		if (at + 9 > length) {
			return;
		}
		addr = p + at + 2;
		dlen = p[at + 8];
		if (at + 9 + dlen + 1 > length) {
			return;
		}
		adv_reports++;
		for (uint32_t i = 0; i < adv_devices && i < 32; i++) {
			known |= memcmp(adv_seen[i], addr, 6) == 0;
		}
		if (!known) {
			for (uint32_t a = 0; a + 1 < dlen;) {
				uint32_t alen = p[at + 9 + a], atype = p[at + 9 + a + 1];

				if (alen == 0 || a + 1 + alen > dlen) {
					break;
				}
				if (atype == 0x09 || atype == 0x08) {
					uint32_t n = alen - 1 < sizeof(name) - 1 ? alen - 1 : (uint32_t)sizeof(name) - 1;

					for (uint32_t i = 0; i < n; i++) {
						uint8_t c = p[at + 9 + a + 2 + i];
						name[i] = (c >= 32 && c < 127) ? (char)c : '.';
					}
					name[n] = 0;
				}
				a += 1 + alen;
			}
			if (adv_devices < 32) {
				memcpy(adv_seen[adv_devices], addr, 6);
			}
			if (adv_devices < 12) {
				lynx_tlog("lynx_bt: heard %02x:%02x:%02x:%02x:%02x:%02x (%s), %d dBm%s%s\n",
				    addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
				    p[at + 1] ? "random" : "public", (int8_t)p[at + 9 + dlen],
				    name[0] ? ", name " : "", name);
			}
			adv_devices++;
		}
		at += 9 + dlen + 1;
	}
}

static int
probe_command(const char *name, uint16_t opcode, const uint8_t *parameters, uint8_t length)
{
	uint8_t cmd[4 + 255];

	cmd[0] = 0x01;
	cmd[1] = (uint8_t)opcode;
	cmd[2] = (uint8_t)(opcode >> 8);
	cmd[3] = length;
	for (uint32_t i = 0; i < length; i++) {
		cmd[4 + i] = parameters[i];
	}
	if (!h4_write(cmd, 4u + length)) {
		lynx_tlog("lynx_bt: %s: UART TX timeout\n", name);
		return -1;
	}
	for (int i = 0; i < 16; i++) {
		int n = h4_read(probe_pkt, sizeof(probe_pkt), 1000);

		if (n <= 0) {
			break;
		}
		if (probe_pkt[0] == 0x04 && probe_pkt[1] == 0x0e && n >= 7 &&
		    probe_pkt[4] == cmd[1] && probe_pkt[5] == cmd[2]) {
			if (probe_pkt[6] != 0) {
				lynx_tlog("lynx_bt: %s: status %#x\n", name, probe_pkt[6]);
			}
			return probe_pkt[6] == 0 ? n : -1;
		}
		if (probe_pkt[0] == 0x04 && probe_pkt[1] == 0x3e && n >= 5 && probe_pkt[3] == 0x02) {
			advertising(probe_pkt + 4, (uint32_t)n - 4);
		}
	}
	lynx_tlog("lynx_bt: %s: no answer\n", name);
	return -1;
}

static void
look_at_the_air(uint32_t seconds)
{
	static const uint8_t event_mask[8] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f };
	static const uint8_t scan_parameters[7] = { 0x00, 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 };
	static const uint8_t scan_on[2] = { 0x01, 0x00 }, scan_off[2] = { 0x00, 0x00 };
	uint64_t until;

	if (probe_command("Set_Event_Mask", 0x0c01, event_mask, sizeof(event_mask)) < 0 ||
	    probe_command("LE_Set_Scan_Parameters", 0x200b, scan_parameters, sizeof(scan_parameters)) < 0 ||
	    probe_command("LE_Set_Scan_Enable", 0x200c, scan_on, sizeof(scan_on)) < 0) {
		lynx_tlog("lynx_bt: passive scan could not be started\n");
		return;
	}
	until = now_ms() + (uint64_t)seconds * 1000ull;
	while (now_ms() < until) {
		int n = h4_read(probe_pkt, sizeof(probe_pkt), 200);

		if (n >= 5 && probe_pkt[0] == 0x04 && probe_pkt[1] == 0x3e && probe_pkt[3] == 0x02) {
			advertising(probe_pkt + 4, (uint32_t)n - 4);
		}
	}
	(void)probe_command("LE_Set_Scan_Enable (off)", 0x200c, scan_off, sizeof(scan_off));
	lynx_tlog("lynx_bt: scan: %u reports from %u devices in %u s (err %#x, stray %u)\n",
	    adv_reports, adv_devices, seconds, rx_errors, rx_stray);
}

/* ---- board_bt_controller callbacks for Darwin 27 bt_host.c ---- */

static int
lynx_bt_send(const uint8_t *h4, unsigned length)
{
	if (length == 6 && memcmp(h4, "\x01\x6d\x0c\x02\x01\x01", 6) == 0) {
		static const uint8_t le_host[] = { 0x01, 0x6d, 0x0c, 0x02, 0x01, 0x00 };

		lynx_tlog("lynx_bt: Write LE Host Support: 01 01 -> 01 00\n");
		return h4_write(le_host, sizeof(le_host)) ? 0 : EIO;
	}
	return h4_write(h4, length) ? 0 : EIO;
}

static int
lynx_bt_receive(uint8_t *h4, unsigned room, unsigned wait_ms)
{
	static uint32_t err_said, bcm_said;
	int n = h4_read(h4, room, wait_ms);

	/* Drop Qualcomm controller debug log ACL packets (handle 0x2edc) so bluetoothd stays clean */
	if (n >= 5 && h4[0] == 0x02 && (((uint16_t)h4[1] | ((uint16_t)(h4[2] & 0x0fu) << 8)) == 0x2edcu)) {
		qca_logs++;
		return 0;
	}
	if (rewrite_bcm && n >= 15 && h4[0] == 0x04 && h4[1] == 0x0e &&
	    h4[4] == 0x01 && h4[5] == 0x10 && h4[6] == 0x00 &&
	    (h4[11] != 0x0f || h4[12] != 0x00)) {
		if (bcm_said++ < 4) {
			lynx_tlog("lynx_bt: Read_Local_Version: manufacturer %#06x -> 0x000f (Broadcom 0x4383)\n",
			    h4[11] | (h4[12] << 8));
		}
		h4[11] = 0x0f;
		h4[12] = 0x00;
		h4[13] = 0x83;
		h4[14] = 0x43;
	}
	if (n < 0) {
		if (err_said++ < 16) {
			lynx_tlog("lynx_bt: H4 read error %d on type %u (rx_err %#x, stray %u)\n",
			    n, h4[0], rx_errors, rx_stray);
		}
		return 0;
	}
	return n;
}

static const struct board_bt_controller lynx_bt_ctrl = {
	.name = "gs201 / lynx / WCN6740",
	.send = lynx_bt_send,
	.receive = lynx_bt_receive,
	.kick = lynx_bt_kick,
};

static void
lynx_bt_start_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t wifi_mode = 0, scan_secs = 0;
	int n, err;

	/* Wait for lynx_wifi to finish cold-booting WCN6740 BHI/MHI first (Android cnss2 -> btpower order) */
	if (PE_parse_boot_argn("wifi", &wifi_mode, sizeof(wifi_mode)) && wifi_mode != 0) {
		uint64_t wait_until = now_ms() + 35000ull;
		lynx_tlog("lynx_bt: waiting for lynx_wifi to finish WCN6740 bring-up...\n");
		while (!lynx_wifi_bt_ready && now_ms() < wait_until) {
			uint64_t deadline;
			clock_interval_to_deadline(200, NSEC_PER_MSEC, &deadline);
			assert_wait_deadline((event_t)&lynx_wifi_bt_ready, THREAD_UNINT, deadline);
			if (lynx_wifi_bt_ready) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				break;
			}
			thread_block(THREAD_CONTINUE_NULL);
		}
		lynx_tlog("lynx_bt: Wi-Fi phase done (ready=%u), starting WCN6740 Bluetooth\n", lynx_wifi_bt_ready);
	}

	if (!lynx_bt_bringup_wcn6740()) {
		hakios_bt_set_state(-1);
		thread_terminate(current_thread());
		return;
	}

	while (h4_read(probe_pkt, sizeof(probe_pkt), 50) != 0) {
	}

	n = probe_command("Read_Local_Version", 0x1001, NULL, 0);
	if (n < 15 || probe_pkt[6] != 0) {
		lynx_tlog("lynx_bt: WCN6740 did not answer after firmware load\n");
		hakios_bt_set_state(-1);
		thread_terminate(current_thread());
		return;
	}
	lynx_tlog("lynx_bt: WCN6740 alive: HCI %u.%04x, LMP %u.%04x, manufacturer %#06x\n",
	    probe_pkt[7], probe_pkt[8] | (probe_pkt[9] << 8),
	    probe_pkt[10], probe_pkt[13] | (probe_pkt[14] << 8),
	    probe_pkt[11] | (probe_pkt[12] << 8));

	n = probe_command("Read_BD_ADDR", 0x1009, NULL, 0);
	if (n >= 13 && probe_pkt[6] == 0) {
		lynx_tlog("lynx_bt: BD_ADDR %02x:%02x:%02x:%02x:%02x:%02x\n",
		    probe_pkt[12], probe_pkt[11], probe_pkt[10],
		    probe_pkt[9], probe_pkt[8], probe_pkt[7]);
	}

	PE_parse_boot_argn("lynx_bt_scan", &scan_secs, sizeof(scan_secs));
	if (scan_secs > 0 && scan_secs <= 60) {
		look_at_the_air(scan_secs);
	}

	err = board_bt_start(&lynx_bt_ctrl);
	if (err != 0) {
		lynx_tlog("lynx_bt: board_bt_start failed (%d)\n", err);
		hakios_bt_set_state(-1);
	} else {
		hakios_bt_set_state(2);
		lynx_tlog("lynx_bt: WCN6740 handed to Darwin 27 bt_host (H4BC + Skywalk, bt_state=2)\n");
	}
	thread_terminate(current_thread());
}

static void
lynx_bt_delayed(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	thread_t thread;

	if (kernel_thread_start(lynx_bt_start_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "lynx_bt");
		thread_deallocate(thread);
	}
}

__startup_func
static void
lynx_bt_init(void)
{
	static thread_call_t start_call;
	uint32_t enabled = 0;
	uint64_t deadline;

	if (!PE_parse_boot_argn("lynx_bt", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	PE_parse_boot_argn("lynx_bt_bcm", &rewrite_bcm, sizeof(rewrite_bcm));
	PE_parse_boot_argn("lynx_bt_baud", &bt_baud, sizeof(bt_baud));
	uart = ml_io_map(UART_PHYS, 0x1000);
	if (!uart) {
		return;
	}
	hakios_bt_set_state(1);
	start_call = thread_call_allocate(lynx_bt_delayed, NULL);
	clock_interval_to_deadline(4, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(start_call, deadline);
}

STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, lynx_bt_init);

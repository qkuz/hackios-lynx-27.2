/*
 * Pixel 7a (lynx, gs201) proper power-off and restart handler for XNU halt_all_cpus().
 *
 * Addresses verified against live Android 17 lynx FDT:
 *   /exynos-pmu: reg = 0x18060000 (size 0x10000)
 *   /pixel-reboot: reboot-cmd-offset = 0x810 -> PMU_REBOOT_CMD = 0x18060810
 *   PMU_PS_HOLD_CONTROL = 0x18063e9c (bit 8 = PS_HOLD_OUTPUT_HIGH)
 *   /acpm_ipc: mailbox 0x18210000, SRAM 0x18500000, initdata-base 0xA000, PMIC channel 2
 */
#include <kern/clock.h>
#include <kern/startup.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

#include "board.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);

#define PMU_REBOOT_CMD          0x18060810UL
#define PMU_PS_HOLD_CONTROL     0x18063e9cUL
#define PS_HOLD_OUTPUT_HIGH     (1u << 8)
#define REBOOT_BOOTLOADER       0xfc

#define TENSOR_SMC_PMU_SEC_REG  0x82000504UL
#define PSCI_SYSTEM_OFF         0x84000008UL
#define PSCI_SYSTEM_RESET       0x84000009UL
#define PSCI_SYSTEM_RESET2      0xc4000012UL

#define ACPM_MBOX_BASE          0x18210000UL
#define ACPM_SRAM_BASE          0x18500000UL
#define ACPM_SRAM_SIZE          0x48000UL
#define ACPM_INITDATA_OFF       0xA000UL
#define ACPM_PMIC_CH            2u
#define ACPM_INTGR1             0x40u
#define ACPM_INTCR0             0x24u
#define ACPM_DESC_STRIDE        0x48u

#define RTC_TYPE                2u
#define PMIC_READ               0u
#define PMIC_UPDATE             2u
#define RTC_SMPL                0x02u
#define RTC_WTSR                0x03u
#define SMPL_EN                 0x01u
#define WTSR_EN                 0x01u
#define COLDRST_EN              0x10u

static vm_offset_t acpm_mbox;
static vm_offset_t acpm_sram;
static uint32_t acpm_seq = 1;

static uint64_t
lynx_smc(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = a3;

	__asm__ volatile ("smc #0"
	    : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
	    :
	    : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

static inline uint32_t
r32(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
w32(vm_offset_t addr, uint32_t v)
{
	*(volatile uint32_t *)addr = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * Single polled ACPM IPC transfer on gs201 channel 2 (S2MPG12 PMIC/RTC).
 * Safe to call right before power-off; does nothing if SRAM descriptor sanity fails.
 */
static bool
lynx_acpm_pmic_xfer(uint32_t cmd[4])
{
	uint32_t ch_tab, ap_max, desc = 0;
	uint32_t rx_rear, rx_front, rx_base, tx_rear, tx_front, tx_base, q_len, q_elem;
	uint32_t seq, next_front;

	if (!acpm_mbox || !acpm_sram) {
		return false;
	}
	ch_tab = r32(acpm_sram + ACPM_INITDATA_OFF + 0x08u);
	ap_max = r32(acpm_sram + ACPM_INITDATA_OFF + 0x18u);
	if (ap_max == 0 || ap_max > 32 || ch_tab >= ACPM_SRAM_SIZE) {
		return false;
	}
	for (uint32_t i = 0; i < ap_max; i++) {
		uint32_t off = ch_tab + i * ACPM_DESC_STRIDE;
		if (off + ACPM_DESC_STRIDE > ACPM_SRAM_SIZE) {
			return false;
		}
		if (r32(acpm_sram + off) == ACPM_PMIC_CH) {
			desc = off;
			break;
		}
	}
	if (!desc) {
		return false;
	}
	rx_rear  = r32(acpm_sram + desc + 0x10u);
	rx_front = r32(acpm_sram + desc + 0x14u);
	rx_base  = r32(acpm_sram + desc + 0x18u);
	tx_rear  = r32(acpm_sram + desc + 0x28u);
	tx_front = r32(acpm_sram + desc + 0x2cu);
	tx_base  = r32(acpm_sram + desc + 0x30u);
	q_len    = r32(acpm_sram + desc + 0x34u);
	q_elem   = r32(acpm_sram + desc + 0x38u);
	if (q_len < 3 || q_len > 256 || q_elem != 16 ||
	    rx_base + q_len * 16u > ACPM_SRAM_SIZE ||
	    tx_base + q_len * 16u > ACPM_SRAM_SIZE ||
	    rx_front >= q_len || tx_rear >= q_len || tx_front >= q_len) {
		return false;
	}
	/* Drain any stale replies first */
	if (tx_rear != tx_front) {
		w32(acpm_sram + desc + 0x28u, tx_front);
		tx_rear = tx_front;
	}
	next_front = (rx_front + 1u) % q_len;
	if (next_front == rx_rear) {
		return false;
	}
	seq = acpm_seq++;
	if (acpm_seq >= 64) {
		acpm_seq = 1;
	}
	cmd[0] = (cmd[0] & ~(0x3fu << 16)) | (seq << 16);
	for (uint32_t i = 0; i < 4; i++) {
		w32(acpm_sram + rx_base + rx_front * 16u + i * 4u, cmd[i]);
	}
	w32(acpm_sram + desc + 0x14u, next_front);
	w32(acpm_mbox + ACPM_INTGR1, 1u << ACPM_PMIC_CH);

	for (uint32_t tries = 0; tries < 50000; tries++) {
		uint32_t cur_front = r32(acpm_sram + desc + 0x2cu);
		if (cur_front != tx_rear) {
			uint32_t slot = tx_rear;
			for (uint32_t i = 0; i < 4; i++) {
				cmd[i] = r32(acpm_sram + tx_base + slot * 16u + i * 4u);
			}
			w32(acpm_sram + desc + 0x28u, (slot + 1u) % q_len);
			w32(acpm_mbox + ACPM_INTCR0, 1u << ACPM_PMIC_CH);
			return true;
		}
		delay(1);
	}
	return false;
}

static bool
s2mpg12_rtc_access(uint32_t func, uint32_t reg, uint32_t val, uint32_t mask, uint8_t *out)
{
	uint32_t cmd[4] = {
		(RTC_TYPE << 8) | (reg & 0xffu),
		(func & 0xffu) | ((val & 0xffu) << 8) | ((mask & 0xffu) << 16),
		0,
		0
	};
	if (!lynx_acpm_pmic_xfer(cmd) || (cmd[1] >> 24) != 0) {
		return false;
	}
	if (out) {
		*out = (uint8_t)(cmd[1] >> 8);
	}
	return true;
}

static void
lynx_disable_pmic_auto_restart(void)
{
	uint8_t smpl = 0, wtsr = 0, smpl_after = 0, wtsr_after = 0;
	bool r_ok, c_ok;

	r_ok = s2mpg12_rtc_access(PMIC_READ, RTC_SMPL, 0, 0, &smpl) &&
	    s2mpg12_rtc_access(PMIC_READ, RTC_WTSR, 0, 0, &wtsr);
	c_ok = s2mpg12_rtc_access(PMIC_UPDATE, RTC_SMPL, 0, SMPL_EN, NULL) &&
	    s2mpg12_rtc_access(PMIC_UPDATE, RTC_WTSR, 0, WTSR_EN | COLDRST_EN, NULL);
	(void)s2mpg12_rtc_access(PMIC_READ, RTC_SMPL, 0, 0, &smpl_after);
	(void)s2mpg12_rtc_access(PMIC_READ, RTC_WTSR, 0, 0, &wtsr_after);
	lynx_tlog("lynx_power: PMIC S2MPG12 SMPL %#x->%#x WTSR %#x->%#x (%s)\n",
	    smpl, smpl_after, wtsr, wtsr_after, (r_ok && c_ok) ? "ok" : "acpm err");
}

void hakios_platform_halt(int reboot);

void
hakios_platform_halt(int reboot)
{
	const struct hakios_board *b = hakios_board();
	uint32_t after = 0;

	if (b == NULL || strcmp(b->name, "lynx") != 0) {
		return;
	}
	if (PE_parse_boot_argn("loader_return_after", &after, sizeof(after)) && after != 0) {
		return;
	}
	if (reboot) {
		uint32_t fastboot = 0;

		if (PE_parse_boot_argn("restart_fastboot", &fastboot, sizeof(fastboot)) && fastboot != 0) {
			lynx_tlog("lynx_power: restart into fastboot\n");
			lynx_smc(TENSOR_SMC_PMU_SEC_REG, PMU_REBOOT_CMD, 1, REBOOT_BOOTLOADER);
			lynx_smc(PSCI_SYSTEM_RESET2, 0, 0, 0);
			lynx_smc(PSCI_SYSTEM_RESET, 0, 0, 0);
		}
		lynx_tlog("lynx_power: normal restart via PSCI\n");
		lynx_smc(TENSOR_SMC_PMU_SEC_REG, PMU_REBOOT_CMD, 1, 0);
		lynx_smc(PSCI_SYSTEM_RESET2, 0, 0, 0);
		lynx_smc(PSCI_SYSTEM_RESET, 0, 0, 0);
	} else {
		lynx_tlog("lynx_power: shutting down Pixel 7a\n");
		lynx_disable_pmic_auto_restart();
		lynx_smc(TENSOR_SMC_PMU_SEC_REG, PMU_REBOOT_CMD, 1, 0);
		lynx_smc(PSCI_SYSTEM_OFF, 0, 0, 0);
		/* Fallback: drop PS_HOLD output high bit via secure PMU SMC */
		uint64_t hold = lynx_smc(TENSOR_SMC_PMU_SEC_REG, PMU_PS_HOLD_CONTROL, 0, 0);
		lynx_tlog("lynx_power: PSCI SYSTEM_OFF returned; dropping PS_HOLD (%#llx)\n", hold);
		lynx_smc(TENSOR_SMC_PMU_SEC_REG, PMU_PS_HOLD_CONTROL, 1, hold & ~(uint64_t)PS_HOLD_OUTPUT_HIGH);
		delay(500000);
	}
	lynx_tlog("lynx_power: PSCI returned, falling back to loader_return\n");
}

__startup_func
static void
lynx_power_init(void)
{
	const struct hakios_board *b = hakios_board();

	if (b == NULL || strcmp(b->name, "lynx") != 0) {
		return;
	}
	acpm_mbox = ml_io_map(ACPM_MBOX_BASE, 0x1000);
	acpm_sram = ml_io_map(ACPM_SRAM_BASE, ACPM_SRAM_SIZE);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, lynx_power_init);

/*
 * The Wi-Fi of the Pixel 7a (lynx): the Qualcomm WCN6740 on PCIe root-complex channel 1 (pcie@14520000,
 * 17cb:1103, link 5.0 GT/s x1), brought up step by step, exactly as the loader probe that found it
 * (probes/pcieprobe.c) does, but in the kernel and with the one piece the probe left out: the chip's DMA
 * to our memory is made to pass the two gates in front of it -- the S2MPU of HSI2 (0x145e0000) and the
 * PCIe System MMU (0x145c0000) -- before the firmware is offered. Nothing here is touched unless a
 * boot-arg asks for it, and a step that does not find what it needs ends the sequence instead of going on
 * blind; what was switched on is switched back off.
 *
 *   wifi=N    perform steps 1 to N and stop (0: nothing). Each step says what it is about to touch before
 *             it touches it, and what it found after, through lynx_tlog (the ramoops console).
 *      1      the rails, the clocks, the PHY, the pins: the link trained to L0, the chip's configuration
 *             space read, its bar0 assigned and the outbound ATU viewport programmed
 *      2      the MHI registers read and said (MHIREGLEN .. MHISTATUS, the BHI and BHIE offsets)
 *      3      the S2MPU opened (all gigabytes, read-write) and the PCIe SysMMU given a 1:1 first-level
 *             table, the WLAN domain released (WLAON_QFPROM_PWR_CTRL's shutdown / low-rail bits cleared,
 *             which is what the v7 probe showed was missing), then the SBL (the first 512 KiB of
 *             fw/amss20.bin) handed to the chip over BHI and BHI_EXECENV awaited (0 PBL -> 1 SBL)
 *      4      the MHI context arrays built and the MMIO registers programmed, then the RESET -> READY
 *             transition awaited (MHISTATUS bit 0)
 *
 * More boot-args: wifi_delay=SECONDS (10) before step 1 (the small image has to be there for the
 * firmware); wifi_dl_s=SECONDS (4) how long step 3 awaits the SBL; wifi_iatu=N read (1) or write (2) the
 * inbound iATU region 0 for diagnosis; wifi_keep=1 the chip and the link stay up while the system runs
 * (they are stopped when the run ends in order).
 *
 * What the hardware is, and where each value comes from: Google's kernel for this phone (SOURCES.md in
 * probes/, read for how the hardware behaves -- that code is GPL and none of it is here; the register
 * offsets, bit values and order are facts and are written again in this file's own words). The one source
 * that is ours is probes/pcieprobe.c: every sequence below was already run on the phone there (PMIC rails
 * through ACPM, the PHY-isolation SMC, the link training, the ATU, the MHI reads, the BHI doorbell), so
 * this driver is that probe moved into the kernel, plus the S2MPU / SysMMU stage that Android's pKVM and
 * PCIe-iommu drivers do for every buffer before the chip may touch it.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/board/qrtr.h>
#include <sys/board/sta.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#if __has_include(<vm/vm_kern_xnu.h>)
#include <vm/vm_kern_xnu.h>
#endif

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern uint64_t kvtophys(vm_offset_t va);
extern void clean_dcache(vm_offset_t addr, unsigned count, int phys);
extern void flush_dcache(vm_offset_t addr, unsigned count, int phys);
extern kern_return_t thread_terminate(thread_t thread);
extern void thread_set_thread_name(thread_t thread, const char *name);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
/* Every lynx driver logs through the touch driver's lynx_tlog (printf and the ramoops console). */
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);

extern int hakios_lx_start(void);
extern void hakios_lx_stop(void);
extern void hakios_lx_net_early(void);
extern void lx_peek_early_pool(vm_offset_t *va, unsigned long *bytes);

/* ---- the PCIe root complex channel 1, as the FDT /pcie@14520000 lays it out ---- */
#define ELBI            0x14520000ull
#define IA              0x14500000ull
#define PHY             0x14550000ull
#define DBI             0x14800000ull
#define PCS             0x14540000ull
#define CFG             0x60ffe000ull   /* the "config" window (cfg0_base / cfg0_size) */
#define CFG_SIZE        0x2000u
#define CMU             0x14400000ull   /* CMU_HSI2 */
#define CMUTOP          0x1e080000ull   /* CMU_TOP */
#define PMU             0x18060000ull   /* /system-controller@18060000 */
#define GPH2            0x14440000ull   /* PERST 0, CLKREQ 1, WLAN_EN 4, buck 5 */
#define MAP_SIZE        0x10000u

/* ---- the two DMA gates in front of the chip's reads of our memory ---- */
#define S2MPU           0x145e0000ull
#define SYSMMU          0x145c0000ull

/* the chip's bar0, where Android puts it, and the outbound window the probe programs for it */
#define BAR0            0x60200000ull
#define BAR0_SIZE       0x200000u       /* 2 MiB */

/* the chip's remap window (cnss2's cnss_pci_select_window): on-chip registers at 0x80000 and above are
 * reached by writing the window number (offset >> 19) | enable into bar+0x310C, then reading
 * bar+0x80000 + (offset & 0x7ffff). The probe's winrd() does the same; this adds the write side. */
#define REMAP_BAR_CTRL  0x310C
#define WINDOW_ENABLE    0x40000000u
#define WINDOW_START     0x80000u
#define WINDOW_SHIFT     19u
#define WINDOW_MASK      0x7ffffu

/* WLAON_QFPROM_PWR_CTRL: the chip's own WLAN power control. Before the firmware, the two "keep the WLAN
 * domain down" bits must be cleared -- cnss2's cnss_pci_set_wlaon_pwr_ctrl(false, false, false) right
 * before cnss_pci_start_mhi (ref/cnss2/pci.c:2566). VDD4BLOW holds the WLAN/BT rail low, SHUTDOWN holds
 * the WLAN core in shutdown; with them set the PBL takes the BHI doorbell (it latches IMGADDR/IMGSIZE
 * into ERRDGB, which is what v7 saw) but never issues a DMA read of the image. */
#define WLAON_QFPROM_PWR_CTRL_REG           0x1F8031C
#define QFPROM_PWR_CTRL_VDD4BLOW_SW_EN_MASK 0x4
#define QFPROM_PWR_CTRL_SHUTDOWN_EN_MASK    0x1

#define WIFI_REGION_PHYS 0xf0000000ull  /* unused <4 GiB DRAM (0xf0000000-0xf13fffff, 20 MiB); FB_PA is at 0xfac00000! */
#define WIFI_REGION_SIZE 0x1400000u     /* 20 MiB: amss20.bin + BHIe + SysMMU + MHI (< 4 GiB like Android) */

/* the DesignWare inbound iATU, region 0/1, in the same unrolled space the probe's ATU0 (0x300000) uses for
 * the outbound viewports: direction = bit 8 of the region base (pcie-designware.h PCIE_ATU_UNROLL_BASE). */
#define ATU_INBOUND0    0x300100u       /* DBI + this: inbound region 0 (CTRL1 +0, CTRL2 +4, ... TARGET +0x14) */
#define ATU_INBOUND1    0x300300u       /* DBI + this: inbound region 1 (DRAM bank 2-4 above 4 GiB) */

/* ---- rc.h offsets (the probe used them all) ---- */
#define PCIE_APP_LTSSM_ENABLE           0x054
#define PCIE_ELBI_RDLH_LINKUP           0x2C8
#define PCIE_PM_DSTATE                  0x2E8
#define PCIE_LINKDOWN_RST_CTRL_SEL      0x3A0
#define PCIE_SOFT_RESET                 0x3A4
#define SOFT_PWR_RESET                  (0x1 << 1)
#define SOFT_NON_STICKY_RESET           (0x1 << 3)
#define PCIE_QCH_SEL                    0x3A8
#define PCIE_APP_REQ_EXIT_L1_MODE       0x3BC
#define PCIE_MSTR_PEND_SEL_NAK          0x474
#define PCIE_DBI_L1_EXIT_DISABLE        0x1078
#define PCIE_MISC_CONTROL               0x8BC
#define PCIE_AUX_CLK_FREQ_OFF           0xB40
#define PCIE_L1_SUBSTATES_OFF           0xB44
#define PCIE_CAP_OFFSET                 0x70
#define PM_CAP_OFFSET                   0x40
#define ATU0                            0x300000        /* viewport 0 at +0, viewport 1 at +0x200 */
#define S_L0                            0x11            /* the link state we wait for */

/* ---- MHI and BHI registers at bar0 (drivers/bus/mhi/common.h, kept as ref/mhi/common.h) ---- */
#define MHIREGLEN       0x00
#define MHIVER          0x08
#define MHICFG          0x10
#define CHDBOFF         0x18
#define ERDBOFF         0x20
#define BHIOFF          0x28
#define BHIEOFF         0x2c
#define MHICTRL         0x38
#define MHISTATUS       0x48
#define CCABAP_LOWER    0x58
#define CCABAP_HIGHER   0x5c
#define ECABAP_LOWER    0x60
#define ECABAP_HIGHER   0x64
#define CRCBAP_LOWER    0x68
#define CRCBAP_HIGHER   0x6c
#define CRDB_LOWER      0x70
#define MHICTRLBASE_LOWER 0x80
#define MHICTRLBASE_HIGHER 0x84
#define MHICTRLLIMIT_LOWER 0x88
#define MHICTRLLIMIT_HIGHER 0x8c
#define MHIDATABASE_LOWER 0x98
#define MHIDATABASE_HIGHER 0x9c
#define MHIDATALIMIT_LOWER 0xa0
#define MHIDATALIMIT_HIGHER 0xa4

#define BHI_BHIVERSION_MINOR    0x00
#define BHI_IMGADDR_LOW         0x08
#define BHI_IMGADDR_HIGH        0x0c
#define BHI_IMGSIZE             0x10
#define BHI_IMGTXDB             0x18
#define BHI_INTVEC              0x20
#define BHI_EXECENV             0x28
#define BHI_STATUS              0x2c
#define BHI_ERRCODE             0x30
#define BHI_ERRDBG1             0x34
#define BHI_ERRDBG2             0x38
#define BHI_ERRDBG3             0x3c
#define BHI_SERIALNU            0x40

#define BHI_STATUS_MASK         0xc0000000u     /* bits 31:30: 0 reset, 2 taken, 3 error */
#define BHI_STATUS_SUCCESS      0x2u
#define BHI_STATUS_ERROR        0x3u
#define MHICTRL_RESET           (1u << 1)
#define MHICTRL_MHISTATE_MASK   0x0000ff00u
#define MHISTATUS_READY         0x1u

/* ---- the S2MPU (arch/arm64/kvm/s2mpu.c + kvm_s2mpu.h: same offsets, v8 = 0x11000000) ---- */
#define S2MPU_CTRL0             0x0
#define S2MPU_CTRL1             0x4
#define S2MPU_CFG               0x10
#define S2MPU_VERSION           0x60
#define S2MPU_INFO              0x64
#define S2MPU_STATUS            0x68
#define S2MPU_PROT_EN_CLR       0x54
#define S2MPU_NUM_CONTEXT       0x100
#define S2MPU_CONTEXT_CFG       0x104
#define S2MPU_ALL_INVALIDATION  0x1000
#define S2MPU_L1ENTRY_ATTR(vid, gb)     (0x4004 + (vid) * 0x200 + (gb) * 8)
#define S2MPU_FAULT_STATUS      0x2000
#define S2MPU_CTRL0_ENABLE      (1u << 0)
#define S2MPU_CTRL0_FAULT_SLVERR (1u << 2)     /* v8's fault response (v9 uses the same bit for DECERR) */
#define S2MPU_STATUS_BUSY       (1u << 0)
#define S2MPU_STATUS_INVALIDATING (1u << 1)
#define S2MPU_VER_MASK          0xffff0000u
#define S2MPU_VER_8             0x11000000u
#define S2MPU_VER_9             0x20000000u
#define S2MPU_L1ENTRY_1G_RW     (3u << 1)      /* L1ENTRY_ATTR_1G(MPT_PROT_RW): bits 2:1 = 3 */

/* ---- the PCIe System MMU (exynos-pcie-iommu.ko: SysMMU v8.1.0, pcie-vid-num = 1 on lynx) ---- */
#define SYSMMU_CTRL             0x000
#define SYSMMU_CFG              0x004
#define SYSMMU_INT_STATUS       0x060
#define SYSMMU_INT_CLEAR        0x064
#define SYSMMU_FAULT_VA_LOW     0x1010
#define SYSMMU_FAULT_INFO       0x1014
#define SYSMMU_2004             0x2004
#define SYSMMU_CTRL_ENABLE      (0x5)          /* the driver's CTRL_ENABLE (enable, the mode the kernel uses) */
#define SYSMMU_CTRL_BLOCK       (0x7)
#define SYSMMU_CTRL_DISABLE     0x0
#define SYSMMU_VID              1u             /* FDT /sysmmu@145C0000: pcie-vid-num = <0x1> */
#define SYSMMU_VM_CTRL0         0x8000
#define SYSMMU_VM_CTRL          (0x8000 + (SYSMMU_VID << 12)) /* 0x9000: VID 1 */
#define SYSMMU_VM_FLPT_BASE     (0x800c + (SYSMMU_VID << 12)) /* 0x900c: first-level page-table base (PPN) */
#define SYSMMU_VM_ALL_INV       (0x8010 + (SYSMMU_VID << 12)) /* 0x9010: invalidate all, VID 1 */
#define SYSMMU_VID_ENABLE       (1u << 0)
#define SYSMMU_VID_STALL        (1u << 3)
#define SYSMMU_SECT             2               /* a first-level 1 MiB section descriptor (exynos-pcie-iommu.ko) */
#define SYSMMU_SHAREABLE        (1u << 4)       /* bit 4 for LV1 section (IOMMU_CACHE); 0 for non-IOCC */
#define SYSMMU_LV1_ENTRIES      65536           /* 64 GiB of 1 MiB sections */
#define SYSMMU_LV1_SIZE         (SYSMMU_LV1_ENTRIES * 4)

/* the first part of the firmware handed to the chip's first loader (sbl_size = SZ_512K in cnss2) */
#define FW_NAME                 "amss20.bin"
#define SBL_SIZE                (0x80000u)

/* CMU gates and QCHs of BLK_HSI2 (14400000): pcie@14520000 is ch 1 = PCIE_004 / GEN4B (cmupmucal.ko) */
static const uint16_t gates[] = {
	0x2008, 0x200c,                     /* PCIE_003 / PCIE_004 PHY_REFCLK_IN */
	0x2060, 0x2064, 0x2068, 0x206c,     /* PCIE_004 G4X1 DBI / MSTR / SLV ACLK, SUB_CTRL APB */
	0x2050, 0x2054, 0x2058, 0x205c,     /* PCIE_003 G4X2 DBI / MSTR / SLV ACLK, SUB_CTRL APB */
	0x2070, 0x2074, 0x2078,             /* PCS_PMA UDBG / PIPE_PAL / PHY APB */
	0x202c,                             /* AS_APB_PCIEPHY */
	0x2080, 0x2020, 0x2024,             /* PCIE_IA_GEN4B_1, SSMT_PCIE_IA_GEN4B_1 */
	0x2094, 0x2098, 0x209c, 0x20a0,     /* QE_PCIE_GEN4A / GEN4B */
	0x20c8, 0x20cc, 0x20d0, 0x20d4,     /* UASC_PCIE_GEN4A DBI / SLV */
	0x20d8, 0x20dc, 0x20e0, 0x20e4,     /* UASC_PCIE_GEN4B DBI / SLV */
	0x2040, 0x2044, 0x20f4, 0x20f8,     /* LH_ACEL_SI_D_HSI2, LH_AXI_MI_P_HSI2_CU, XIU_D/P_HSI2 */
	0x20b0, 0x20ac, 0x2010, 0x2014, 0x2004, 0x20c4, /* RSTNSYNC NOC/NOCP/LH, SLH_AXI, SYSREG */
};
static const uint16_t qchs[] = {
	0x3000,                             /* index 0 left untouched (PCIE_GEN4_1_QCH_REF0) */
	0x3004, 0x3044, 0x304c, 0x3054,     /* PCIE_GEN4_1 REF1 / APB_2 / AXI_2 / DBG_2 (GEN4B!) */
	0x3040, 0x3048, 0x3050,             /* PCIE_GEN4_1 APB_1 / AXI_1 / DBG_1 */
	0x3058, 0x305c, 0x3060,             /* PCS_APB, PMA_APB, UDBG */
	0x3068, 0x3078, 0x308c,             /* PCIE_IA_GEN4B_1, QE_PCIE_GEN4B, SSMT_PCIE_IA_GEN4B_1 */
	0x30a4, 0x30a8,                     /* UASC_PCIE_GEN4B DBI_1 / SLV_1 */
	0x3074, 0x309c, 0x30a0,             /* QE_PCIE_GEN4A, UASC_PCIE_GEN4A */
	0x302c, 0x3030, 0x3034, 0x3080, 0x3098, /* LH_ACEL_SI_D_HSI2, LH_AXI_P, SLH_AXI, SYSREG */
};

/* the DMA gates' own clocks (the probe gates these before touching S2MPU/SysMMU) */
static const uint16_t dma_gates[] = { 0x20c0, 0x2028, 0x20b8, 0x20bc };
static const uint16_t dma_qchs[] = { 0x3090, 0x3094, 0x3084 };

static uint32_t steps, step;
volatile uint32_t lynx_wifi_bt_ready;
static vm_offset_t elbi, ia, phy, dbi, dbi2, atu, pcs, cmu, cmutop, pmu, gph2, s2mpu, sysmmu, sysreg, cfg, bar0, wifi_reg;
static bool link_up;            /* set by step 1; steps 2..4 touch the chip's bar only if it is */
/* what step 1 found and changed, to be put back by teardown (the probe restores all of it) */
static uint32_t saved_con, saved_dat, saved_pud, saved_opt;
static bool saved_bypassed;

static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void wr16(vm_offset_t a, uint16_t v) { *(volatile uint16_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void rmw(vm_offset_t a, uint32_t clr, uint32_t set) { wr(a, (rd(a) & ~clr) | set); }
static inline uint32_t r32(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void w32(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; __asm__ volatile ("dsb sy" ::: "memory"); }

/* the chip's remap window, read and write (cnss_pci_reg_read/write in cnss2, via bar + 0x310C) */
static uint32_t
winrd(vm_offset_t bar, uint32_t offset)
{
	wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((offset >> WINDOW_SHIFT) & 0x3fu));
	(void)rd(bar + REMAP_BAR_CTRL);         /* make sure the window switch took effect */
	return rd(bar + WINDOW_START + (offset & WINDOW_MASK));
}

static void
winwr(vm_offset_t bar, uint32_t offset, uint32_t val)
{
	wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((offset >> WINDOW_SHIFT) & 0x3fu));
	(void)rd(bar + REMAP_BAR_CTRL);
	wr(bar + WINDOW_START + (offset & WINDOW_MASK), val);
}

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* waits up to max_ms for (reg & mask) == want; true if it came */
static bool
wait_for(vm_offset_t a, uint32_t mask, uint32_t want, uint32_t max_ms)
{
	uint64_t until = now_ms() + max_ms;

	do {
		if ((rd(a) & mask) == want) {
			return true;
		}
		delay(1000);
	} while (now_ms() < until);
	return (rd(a) & mask) == want;
}

static bool
announce(unsigned int n, const char *what)
{
	if (n > steps) {
		return false;
	}
	step = n;
	lynx_tlog("lynx_wifi: %u: %s\n", n, what);
	return true;
}

/*
 * The PHY-isolation bypass: rc.c's rmw_priv_reg() is an SMC into EL3 (SMC_CMD_PRIV_REG 0x82000504,
 * exynos-pd_el3.c / exynos-smc.h): x1 the register, x2 PRIV_REG_OPTION_RMW (2), x3 the mask, x4 the
 * value. The probe calls it at EL2; the kernel calls it at EL1 and EL3 answers the same way. Returns the
 * SMC's x0 (0 or an EXYNOS_ERROR_*), and the register is re-read by the caller.
 */
static int
smc_priv_reg(uint64_t reg, uint32_t mask, uint32_t val)
{
	register uint64_t x0 __asm__("x0") = 0x82000504ull;
	register uint64_t x1 __asm__("x1") = reg;
	register uint64_t x2 __asm__("x2") = 2;        /* PRIV_REG_OPTION_RMW */
	register uint64_t x3 __asm__("x3") = mask;
	register uint64_t x4 __asm__("x4") = val;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;
	register uint64_t x7 __asm__("x7") = 0;

	__asm__ volatile ("smc #0"
	    : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6), "+r" (x7)
	    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return (int)x0;
}

/* ---- a minimal ACPM client: read / update one S2MPG13 register (the probe's acpm.c, MIT, condensed) ---- */

#define ACPM_MBOX       0x18210000u
#define ACPM_SRAM       0x18500000u
#define ACPM_SRAM_SIZE  0x48000u
#define ACPM_INITDATA   0xa000u
#define ACPM_CH_ID      2u
#define ACPM_PMIC_ADDR  1u
#define ACPM_SPEEDY     1u              /* the sub-PMIC (S2MPG13) is on speedy channel 1 */
#define ACPM_INTGR1     0x40u
#define ACPM_INTCR0     0x24u
#define ACPM_INTSR0     0x2cu
#define ACPM_STRIDE     0x48u
#define INIT_CH_TAB     0x08u
#define INIT_AP_MAX     0x18u
#define D_ID            0u
#define D_TYPE          3u
#define D_RX_REAR       4u
#define D_RX_FRONT      5u
#define D_RX_BASE       6u
#define D_TX_REAR       10u
#define D_TX_FRONT      11u
#define D_TX_BASE       12u
#define D_Q_LEN         13u
#define D_Q_ELEM        14u
#define FUNC_READ       0u
#define FUNC_UPDATE     2u
#define SEQ_SHIFT       16u
#define RET_SHIFT       24u

static vm_offset_t acpm_mbox, acpm_sram;

/* the channel's descriptor and queue pointers, read and validated once per transaction */
struct acpm_chan {
	uint32_t rr, rf, sr, sf, qlen, esz_b;
	vm_offset_t req_rear, req_front, req_base, rsp_rear, rsp_front, rsp_base;
};

static int
acpm_describe(struct acpm_chan *h)
{
	uintptr_t init = acpm_sram + ACPM_INITDATA;
	uint32_t n, tab, id = 0, off, bytes, idx;
	vm_offset_t desc;

	h->req_rear = h->req_front = h->req_base = h->rsp_rear = h->rsp_front = h->rsp_base = 0;
	h->rr = h->rf = h->sr = h->sf = h->qlen = h->esz_b = 0;
	n = r32(init, INIT_AP_MAX);
	tab = r32(init, INIT_CH_TAB);
	if (n < 1 || n > 32 || (tab & 3u) || (uint64_t)tab + (uint64_t)n * ACPM_STRIDE > ACPM_SRAM_SIZE) {
		return -1;
	}
	for (idx = 0; idx < n; idx++) {
		id = r32(acpm_sram + tab, idx * ACPM_STRIDE + 4 * D_ID);
		if (id == ACPM_CH_ID) {
			break;
		}
	}
	if (idx == n) {
		return -2;
	}
	desc = acpm_sram + tab + idx * ACPM_STRIDE;
	if (r32(desc, 4 * D_TYPE) != 1 || idx != ACPM_CH_ID) {
		return -3;
	}
	h->qlen = r32(desc, 4 * D_Q_LEN);
	h->esz_b = r32(desc, 4 * D_Q_ELEM);      /* q_elem_size, bytes (elem_unit 1) */
	if (h->qlen < 3 || h->qlen > 256 || h->esz_b != 16) {
		return -4;
	}
	/* the four pointer words and the two queue buffers, all SRAM offsets, bounds-checked */
	bytes = h->qlen * h->esz_b;
	off = r32(desc, 4 * D_RX_REAR);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->req_rear = acpm_sram + off;
	off = r32(desc, 4 * D_RX_FRONT);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->req_front = acpm_sram + off;
	off = r32(desc, 4 * D_TX_REAR);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->rsp_rear = acpm_sram + off;
	off = r32(desc, 4 * D_TX_FRONT);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->rsp_front = acpm_sram + off;
	off = r32(desc, 4 * D_RX_BASE);
	if ((off & 3u) || (uint64_t)off + bytes > ACPM_SRAM_SIZE) {
		return -6;
	}
	h->req_base = acpm_sram + off;
	off = r32(desc, 4 * D_TX_BASE);
	if ((off & 3u) || (uint64_t)off + bytes > ACPM_SRAM_SIZE) {
		return -6;
	}
	h->rsp_base = acpm_sram + off;
	h->rr = r32(h->req_rear, 0);
	h->rf = r32(h->req_front, 0);
	h->sr = r32(h->rsp_rear, 0);
	h->sf = r32(h->rsp_front, 0);
	if (h->rr >= h->qlen || h->rf >= h->qlen || h->sr >= h->qlen || h->sf >= h->qlen) {
		return -7;
	}
	return 0;
}

/*
 * One 4-word request and its reply. w0 carries REG | (pmic_addr << 8) | (speedy << 12); w1 is FUNC_READ
 * (0) or FUNC_UPDATE | (val << 8) | (mask << 16). The reply's value is (rep[1] >> 8) & 0xff. No retry, no
 * rollback past the publish point, as acpm.c: a failure after the front write leaves the channel as it is.
 */
static int
acpm_xfer(uint32_t w0, uint32_t w1, uint32_t *value)
{
	static uint32_t seq = 1;
	struct acpm_chan h;
	uint32_t req[4], rep[4], nf, sf, sr, cnt;
	vm_offset_t slot, ent;
	int e;

	seq = seq % 63u + 1u;
	req[0] = w0 | (seq << SEQ_SHIFT);
	req[1] = w1;
	req[2] = req[3] = 0;
	if ((e = acpm_describe(&h)) != 0) {
		return e;
	}
	if (h.rf != h.rr || h.sf != h.sr) {             /* a queue is not empty: refuse, never touch it */
		return -8;
	}
	nf = (h.rf + 1) % h.qlen;
	if ((h.rf + 2) % h.qlen == h.sf || nf == h.rr) { /* the full conditions of acpm_ipc.c:712/:723 */
		return -9;
	}
	slot = h.req_base + 16u * h.rf;
	for (int i = 0; i < 4; i++) {
		w32(slot, 4 * i, req[i]);
	}
	w32(h.req_front, 0, nf);                        /* published: the APM may run it from here on */
	w32(acpm_mbox + ACPM_INTGR1, 0, 1u << ACPM_CH_ID);
	for (uint64_t until = now_ms() + 50;;) {        /* 50 ms, the probe's bound */
		sf = r32(h.rsp_front, 0);
		sr = r32(h.rsp_rear, 0);
		if (sf != sr) {
			break;
		}
		if (now_ms() >= until) {
			return -10;
		}
		delay(1000);
	}
	if (sf >= h.qlen || sr >= h.qlen) {
		return -11;
	}
	ent = h.rsp_base + 16u * sr;
	for (int i = 0; i < 4; i++) {
		rep[i] = r32(ent, 4 * i);
	}
	cnt = (sf + h.qlen - sr) % h.qlen;
	w32(h.rsp_rear, 0, sf);                         /* drain: rear := front */
	w32(acpm_mbox + ACPM_INTCR0, 0, 1u << ACPM_CH_ID);
	if (((rep[0] >> SEQ_SHIFT) & 0x3fu) != seq || cnt != 1) {
		return -12;
	}
	if ((rep[1] >> RET_SHIFT) != 0) {
		return -13;
	}
	*value = (rep[1] >> 8) & 0xffu;
	return 0;
}

/* the S2MPG13's LDO3S (0x2e, code 10 = 0.85 V) and LDO18S (0x3d, code 44 = 1.8 V): enable bits 7:6 */
static int
acpm_rail_on(uint32_t reg, uint32_t vsel, const char *name)
{
	uint32_t v = 0;
	int e;

	e = acpm_xfer((reg & 0xffu) | (ACPM_PMIC_ADDR << 8) | (ACPM_SPEEDY << 12), FUNC_READ, &v);
	lynx_tlog("lynx_wifi: 1: %s: read err %d ctrl 0x%02x\n", name, e, v);
	if (e != 0) {
		return 0;
	}
	if (v & 0xc0u) {
		return 1;
	}
	if ((v & 0x3fu) != vsel) {
		lynx_tlog("lynx_wifi: 1: %s: off, and its voltage code is not Android's (0x%02x)\n", name, v & 0x3fu);
		return 0;
	}
	e = acpm_xfer((reg & 0xffu) | (ACPM_PMIC_ADDR << 8) | (ACPM_SPEEDY << 12), FUNC_UPDATE | (0xc0u << 8) | (0xc0u << 16), &v);
	(void)acpm_xfer((reg & 0xffu) | (ACPM_PMIC_ADDR << 8) | (ACPM_SPEEDY << 12), FUNC_READ, &v);
	lynx_tlog("lynx_wifi: 1: %s: switched on: err %d ctrl now 0x%02x\n", name, e, v);
	return e == 0 && (v & 0xc0u) != 0;
}

/* ---- the PHY calibration (gs201's pcie-exynos-gs201-rc-cal.c, the probe's gs201_cal.h, rewritten) ---- */

static void
phy_all_pwrdn(void)
{
	const struct { uint32_t o, v; } w[] = {
		{ 0x404, 0xA8 }, { 0x408, 0x20 }, { 0x40C, 0x0A },
		{ 0x800, 0x0A }, { 0x804, 0xBF }, { 0xA40, 0x02 }, { 0xA44, 0x2A }, { 0xA48, 0xAA }, { 0xA4C, 0xA8 }, { 0xA50, 0x80 },
		{ 0x1000, 0x0A }, { 0x1004, 0xBF }, { 0x1240, 0x02 }, { 0x1244, 0x2A }, { 0x1248, 0xAA }, { 0x124C, 0xA8 }, { 0x1250, 0x80 },
	};

	for (unsigned i = 0; i < sizeof(w) / sizeof(w[0]); i++) {
		wr(phy + w[i].o, w[i].v);
	}
	rmw(phy + 0x400, 0x1 << 7, 0);         /* disable PHY PMA */
	rmw(pcs + 0x184, 0xB0, 0);             /* disable rate switching */
}

static void
phy_all_pwrdn_clear(void)
{
	const struct { uint32_t o, v; } w[] = {
		{ 0x404, 0x00 }, { 0x408, 0x00 }, { 0x40C, 0x00 },
		{ 0x800, 0x00 }, { 0x804, 0x00 }, { 0xA40, 0x00 }, { 0xA44, 0x00 }, { 0xA48, 0x00 }, { 0xA4C, 0x00 }, { 0xA50, 0x00 },
		{ 0x1000, 0x00 }, { 0x1004, 0x00 }, { 0x1240, 0x00 }, { 0x1244, 0x00 }, { 0x1248, 0x00 }, { 0x124C, 0x00 }, { 0x1250, 0x00 },
	};

	wr(phy + 0xD8, 0x28);
	delay(1000);                            /* mdelay(1) */
	for (unsigned i = 0; i < sizeof(w) / sizeof(w[0]); i++) {
		wr(phy + w[i].o, w[i].v);
	}
	wr(pcs + 0x184, 0x0);                   /* reset rate change and powerdown value */
}

/* one lane's PMA and RX tuning words; the second set of RX-tune writes is the same array replayed */
static void
phy_lane(uint64_t lane)
{
	static const struct { uint32_t o, v; } pma[] = {
		{ 0x82C, 0x08 }, { 0x830, 0x24 }, { 0x878, 0x80 }, { 0x894, 0x40 }, { 0x8C0, 0x00 }, { 0x8F4, 0x30 },
		{ 0x908, 0x05 }, { 0x90C, 0xE0 }, { 0x914, 0xD4 }, { 0x91C, 0xD3 }, { 0x920, 0xCE }, { 0x924, 0x01 },
		{ 0x928, 0x35 }, { 0x92C, 0xBA }, { 0x930, 0x41 }, { 0x934, 0x15 }, { 0x938, 0x13 }, { 0x93C, 0x4E },
		{ 0x948, 0x43 }, { 0x94C, 0xFC }, { 0x954, 0x10 }, { 0x958, 0x69 }, { 0x964, 0x40 }, { 0x9B4, 0xF6 },
		{ 0x9C0, 0x2D }, { 0x9C4, 0xB7 }, { 0x9CC, 0x3C }, { 0x9DC, 0x7E }, { 0xA40, 0x02 }, { 0xA70, 0x26 },
		{ 0xA74, 0x00 }, { 0xB40, 0x06 }, { 0xB44, 0x06 }, { 0xB48, 0x04 }, { 0xB4C, 0x03 }, { 0xB50, 0x03 },
		{ 0xB54, 0x03 }, { 0xB58, 0x03 }, { 0xB5C, 0x03 }, { 0xC10, 0x1B }, { 0xC44, 0x10 }, { 0xC48, 0x10 },
		{ 0xC4C, 0x10 }, { 0xC50, 0x10 }, { 0xC54, 0x02 }, { 0xC58, 0x02 }, { 0xC5C, 0x02 }, { 0xC60, 0x02 },
		{ 0xC6C, 0x02 }, { 0xC70, 0x02 }, { 0xCA8, 0xE7 }, { 0xCAC, 0x00 }, { 0xCB0, 0x0E }, { 0xCCC, 0x1C },
		{ 0xCD4, 0x05 }, { 0xCD8, 0x77 }, { 0xCDC, 0x7A }, { 0xDB4, 0x2F },
		{ 0x8FC, 0x80 }, { 0x914, 0xF4 }, { 0x91C, 0xD3 }, { 0x920, 0xCA }, { 0x928, 0x3D }, { 0x92C, 0xB8 },
		{ 0x930, 0x41 }, { 0x934, 0x17 }, { 0x93C, 0x4C }, { 0x948, 0x73 }, { 0x94C, 0xFC }, { 0x96C, 0x55 },
		{ 0x988, 0x78 }, { 0x994, 0x3B }, { 0x9B4, 0xF6 }, { 0x9C4, 0xFF }, { 0x9C8, 0x20 }, { 0xA08, 0x2F },
		{ 0xB9C, 0x3F }, { 0x9CC, 0x00 }, { 0xCD8, 0xFF }, { 0xCDC, 0x6E },
		{ 0x82C, 0x0F }, { 0x830, 0x60 }, { 0x834, 0x7E },
		{ 0xC08, 0x00 }, { 0xC10, 0x09 }, { 0xC40, 0x04 }, { 0xC70, 0x00 }, { 0x9B4, 0x76 },
	};

	for (unsigned i = 0; i < sizeof(pma) / sizeof(pma[0]); i++) {
		wr(lane + pma[i].o, pma[i].v);
	}
}

static void
phy_config(void)
{
	static const struct { uint32_t o, v; } common[] = {
		{ 0x018, 0x50 }, { 0x048, 0x33 }, { 0x068, 0x01 }, { 0x070, 0x12 }, { 0x08C, 0x00 }, { 0x090, 0x21 },
		{ 0x0B0, 0x14 }, { 0x0B8, 0x50 }, { 0x0E0, 0x51 }, { 0x100, 0x00 }, { 0x104, 0x80 }, { 0x140, 0x38 },
		{ 0x180, 0xA4 }, { 0x188, 0x03 }, { 0x2A8, 0x38 }, { 0x2E4, 0x12 },
		{ 0x400, 0x80 }, { 0x408, 0x20 }, { 0x550, 0x00 }, { 0x5A8, 0x00 }, { 0x5EC, 0xFF },
		{ 0x458, 0x02 }, { 0x5B0, 0x34 }, { 0x450, 0x20 },
		{ 0xAC, 0x34 }, { 0xB4, 0x34 }, { 0xE0, 0x50 }, { 0xF4, 0x00 }, { 0xF8, 0x08 }, { 0x104, 0xA0 },
		{ 0x11C, 0x19 }, { 0x124, 0x17 }, { 0x220, 0x41 },
	};
	static const struct { uint32_t o, v; } clk38[] = {      /* both lanes: PHY INPUT CLK 38.4 */
		{ 0xBCC, 0x41 }, { 0xBD4, 0x41 }, { 0xBDC, 0x68 }, { 0xBE0, 0x00 }, { 0xBE4, 0xD0 },
	};
	uint32_t val;

	wr(phy + 0xD8, 0x28);                   /* init input clk path */

	val = rd(pcs + 0x008);
	val |= (1 << 7);
	wr(pcs + 0x008, val);                   /* PCS MUX glitch W/A (num-lanes 1) */

	/* PHY CMN_RST, INIT_RST, PORT_RST asserted then deasserted */
	wr(elbi + 0x1404, 0x1);
	wr(elbi + 0x1408, 0x1);
	wr(elbi + 0x1400, 0x1);
	wr(elbi + 0x1404, 0x0);
	wr(elbi + 0x1408, 0x0);
	wr(elbi + 0x1400, 0x0);
	delay(10);
	wr(elbi + 0x1404, 0x1);
	delay(10);

	for (unsigned i = 0; i < sizeof(common) / sizeof(common[0]); i++) {
		wr(phy + common[i].o, common[i].v);
	}
	phy_lane(phy);                          /* lane 0 (num-lanes 1) */
	for (unsigned i = 0; i < sizeof(clk38) / sizeof(clk38[0]); i++) {
		wr(phy + clk38[i].o, clk38[i].v);
		wr(phy + 0x800 + clk38[i].o, clk38[i].v);
	}

	/* PCS setting (num-lanes 1): aggregation off, the RC / L2-entry / L1.2 / PLL-BIAS words */
	wr(pcs + 0x004, 0x00);
	wr(pcs + 0x154, 0x700D5);
	wr(pcs + 0x150, 0x300FF);
	wr(pcs + 0x170, 0x40);
	val = rd(pcs + 0x008);
	val |= (1 << 4) | (1 << 5);
	wr(pcs + 0x008, val);
	wr(pcs + 0x190, 0x100B0808);

	/* PHY CMN_RST, PORT_RST released */
	wr(elbi + 0x1400, 0x1);
	wr(elbi + 0x1408, 0x1);

	/* additional PMA configuration: the XO clock, then AFC cal from an initial value (a CDR workaround) */
	val = rd(phy + 0x5D0);
	val |= (0x1 << 4);
	val &= ~(0x1 << 3);
	wr(phy + 0x5D0, val);
	wr(phy + 0xBF4, 0x4);
}

/* ---- the DBI (root complex) setup, dw_pcie_setup_rc + exynos_pcie_setup_rc ---- */
static void
dbi_setup(void)
{
	uint32_t val;

	rmw(dbi + PCIE_MISC_CONTROL, 0, 1u);    /* dw_pcie_dbi_ro_wr_en */
	val = rd(dbi + 0x710);
	val &= ~(1u << 7);
	val |= 1u << 5;
	wr(dbi + 0x710, val);
	val &= ~(0x3fu << 16);
	val |= 0x1u << 16;
	wr(dbi + 0x710, val);
	val = rd(dbi + 0x80C);
	val &= ~(0x1fu << 8);
	val |= 0x1u << 8;
	wr(dbi + 0x80C, val);
	wr(dbi + 0x10, 0x00000004);
	wr(dbi + 0x14, 0);
	val = rd(dbi + 0x3C);
	val &= 0xffff00ff;
	val |= 0x00000100;
	wr(dbi + 0x3C, val);
	val = rd(dbi + 0x18);
	val &= 0xff000000;
	val |= 0x00ff0100;
	wr(dbi + 0x18, val);
	/* disable IO and prefetchable memory bridge windows (BASE > LIMIT) */
	wr(dbi + 0x1c, 0x000000f0u);
	wr(dbi + 0x24, 0x0000fff0u);
	wr(dbi + 0x28, 0u);
	wr(dbi + 0x2c, 0u);
	val = rd(dbi + 0x04);
	val &= 0xffff0000;
	val |= 0x1 | 0x2 | 0x4 | 0x100;
	wr(dbi + 0x04, val);
	wr(dbi + 0x10, 0);
	wr16(dbi + 0x0A, 0x0604);              /* PCI_CLASS_BRIDGE_PCI */
	val = rd(dbi + 0x80C);
	val |= 1u << 17;
	wr(dbi + 0x80C, val);
	rmw(dbi + PCIE_MISC_CONTROL, 1u, 0);

	/* exynos_pcie_setup_rc() */
	wr(dbi + PCIE_MISC_CONTROL, 1u);
	wr(dbi2 + 0x10, 0);
	wr(dbi2 + 0x30, 0);
	wr16(dbi + 0x00, 0x144d);              /* PCI_VENDOR_ID_SAMSUNG */
	wr16(dbi + 0x02, 0xecec + 1);          /* PCI_DEVICE_ID_EXYNOS + ch_num */
	val = rd(dbi + PCIE_CAP_OFFSET + 0x0C);
	val &= ~(0x00038000u | 0x0000000fu);
	val |= 0x7u << 15;
	val |= 0x3;
	wr(dbi + PCIE_CAP_OFFSET + 0x0C, val);
	wr(dbi + PCIE_AUX_CLK_FREQ_OFF, 0x1A);
	wr(dbi + PCIE_L1_SUBSTATES_OFF, 0xEA);
	wr(dbi + PM_CAP_OFFSET + 0x04, 0);
	val = rd(dbi + PCIE_CAP_OFFSET + 0x30);
	val &= ~0xfu;
	val |= 2;                              /* FDT max-link-speed */
	wr(dbi + PCIE_CAP_OFFSET + 0x30, val);
	val = rd(dbi + PCIE_CAP_OFFSET + 0x28);
	val &= ~0xfu;
	wr(dbi + PCIE_CAP_OFFSET + 0x28, val);
	/* exynos_pcie_rc_msi_init: configure RC MSI catcher window and unmask MSI */
	wr(dbi + 0x820, 0xfa000000u);
	wr(dbi + 0x824, 0u);
	wr(dbi + 0x828, 0xffffffffu);
	wr(dbi + 0x82c, rd(dbi + 0x82c) & ~0xffffffffu);
	wr(elbi + 0x18, rd(elbi + 0x18) | (1u << 17));
	/* exynos_pcie_rc_set_iocc: skipped when use-cache-coherency = false (lynx FDT); override with wifi_iocc=1 */
	{
		uint32_t use_iocc = 0;
		uint32_t s730 = rd(sysreg + 0x730);

		PE_parse_boot_argn("wifi_iocc", &use_iocc, sizeof(use_iocc));
		if (use_iocc) {
			wr(dbi + 0x8e8, 0x10101010u);
			wr(sysreg + 0x730, s730 | 0x3u);
		} else {
			wr(dbi + 0x8e8, 0);
			wr(sysreg + 0x730, s730 & ~0x3u);
		}
		lynx_tlog("lynx_wifi: 1: iocc=%u sysreg730 0x%x -> 0x%x\n", use_iocc, s730, rd(sysreg + 0x730));
	}
	rmw(dbi + PCIE_MISC_CONTROL, 1u, 0);
}

/* up to 10 ms looking a microsecond apart; true when (reg & mask) == want */
static bool
wait_bits(vm_offset_t a, uint32_t mask, uint32_t want)
{
	uint32_t v = 0;
	int i;

	for (i = 0; i < 10000; i++) {
		delay(1);
		v = rd(a);
		if ((v & mask) == want) {
			break;
		}
	}
	lynx_tlog("lynx_wifi: 1: waiting %s: %d looks, value 0x%x\n", i < 10000 ? "done" : "TIMED OUT", i, v);
	return i < 10000;
}

static bool
establish_link(void)
{
	uint32_t val, last = 0xff;
	uint64_t t0;

	phy_config();
	lynx_tlog("lynx_wifi: 1: phy config written\n");
	wait_bits(phy + 0x03F0, 1u << 3, 1u << 3);      /* pll lock */
	wait_bits(phy + 0x0E0C, 1u << 2, 1u << 2);      /* cdr lock */
	wait_bits(phy + 0x0DE8, 0xf, 0xf);              /* offset cal */

	val = rd(elbi + PCIE_SOFT_RESET);
	val &= ~SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(1000);
	val |= SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	wr(elbi + 0x80, 0x04);                          /* device type */
	val = rd(elbi + PCIE_SOFT_RESET);
	val |= SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(11);
	val &= ~SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(1000);
	val |= SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);

	wr(dbi + 0x890, 0x12000);                       /* EQ off */
	rmw(gph2 + 4, 0, 1u << 0);                      /* PERST high */
	delay(19000);
	val = rd(elbi + PCIE_APP_REQ_EXIT_L1_MODE);
	val |= 0x1;
	val |= 0x1 << 4;
	wr(elbi + PCIE_APP_REQ_EXIT_L1_MODE, val);
	wr(elbi + PCIE_LINKDOWN_RST_CTRL_SEL, 0x1 << 1);
	val = rd(elbi + PCIE_QCH_SEL);
	val &= ~((0xFu << 8) | (0xFu << 4) | 0xFu);
	wr(elbi + PCIE_QCH_SEL, val);
	wr(elbi + PCIE_MSTR_PEND_SEL_NAK, 0x1);
	wr(elbi + PCIE_DBI_L1_EXIT_DISABLE, 0x1);
	dbi_setup();
	/* exynos_pcie_rc_assert_phy_reset (use-ia) + exynos_pcie_rc_enable_interrupts */
	wr(elbi + 0x388, 0x400u);
	wr(ia + 0x30, (uint32_t)ELBI);
	wr(ia + 0x34, (uint32_t)PHY);
	wr(ia + 0x38, (uint32_t)IA);
	wr(ia + 0x40, 0x00023000u);
	wr(ia + 0x100, 0x50000004u);
	wr(ia + 0x104, 0x100u);
	wr(ia + 0x108, 0x20420008u);
	wr(ia + 0x10c, 0x100u);
	wr(ia + 0x110, 0x50000004u);
	wr(ia + 0x114, 0x400u);
	wr(ia + 0x118, 0x10000008u);
	wr(ia + 0x11c, 0u);
	wr(ia + 0x120, 0x40020008u);
	wr(ia + 0x124, 0x100u);
	wr(ia + 0x128, 0x50000004u);
	wr(ia + 0x12c, 0xf0u);
	wr(ia + 0x130, 0x20d10fc0u);
	wr(ia + 0x134, 0xf0u);
	wr(ia + 0x138, 0x40010a48u);
	wr(ia + 0x13c, 0x20u);
	wr(ia + 0x140, 0x40010a48u);
	wr(ia + 0x144, 0x30u);
	wr(ia + 0x148, 0x40010a48u);
	wr(ia + 0x14c, 0u);
	wr(ia + 0x150, 0x40010bf4u);
	wr(ia + 0x154, 0x5u);
	wr(ia + 0x158, 0x40010bf4u);
	wr(ia + 0x15c, 0x4u);
	wr(ia + 0x160, 0x30010fc0u);
	wr(ia + 0x164, 0xf0u);
	wr(ia + 0x168, 0x40010bf4u);
	wr(ia + 0x16c, 0x5u);
	wr(ia + 0x170, 0x40000008u);
	wr(ia + 0x174, 0x400u);
	wr(ia + 0x178, 0x80000000u);
	wr(ia + 0x17c, 0u);
	wr(ia + 0x000, 0x1u);
	wr(elbi + 0x14, rd(elbi + 0x14) | 0x400u);
	wr(elbi + 0x18, rd(elbi + 0x18) | (1u << 24));
	lynx_tlog("lynx_wifi: 1: D state 0x%x, LTSSM before 0x%x\n", rd(elbi + PCIE_PM_DSTATE) & 0x3,
	    rd(elbi + PCIE_ELBI_RDLH_LINKUP) & 0x3f);

	wr(elbi + PCIE_APP_LTSSM_ENABLE, 0x1);
	t0 = now_ms();
	for (;;) {                                      /* 100 ms, 10 us apart */
		val = rd(elbi + PCIE_ELBI_RDLH_LINKUP) & 0x3f;
		if (val != last) {
			lynx_tlog("lynx_wifi: 1: ltssm %u\n", val);
			last = val;
		}
		if (val == S_L0) {
			break;
		}
		if (now_ms() - t0 > 100) {
			break;
		}
		delay(10);
	}
	lynx_tlog("lynx_wifi: 1: ltssm final 0x%x\n", val);
	return val == S_L0;
}

/* ---- step 1: rails, clocks, SMC bypass, pins, link, bar0 and the outbound viewport ---- */
static void
lynx_wifi_step1(void)
{
	uint32_t opt, con, dat, pud;

	if (!announce(1, "the rails, clocks, PHY and link")) {
		return;
	}
	/* as ABL left it, reads only */
	lynx_tlog("lynx_wifi: 1: pmu+0x3ec4 (phy isolation) 0x%x, pmu+0x3c10 (TCXO) 0x%x\n", rd(pmu + 0x3ec4), rd(pmu + 0x3C10));
	con = rd(gph2);
	dat = rd(gph2 + 4);
	pud = rd(gph2 + 8);
	opt = rd(cmu + 0x800);
	saved_con = con;
	saved_dat = dat;
	saved_pud = pud;
	saved_opt = opt;
	saved_bypassed = false;
	lynx_tlog("lynx_wifi: 1: gph2 con 0x%x dat 0x%x pud 0x%x\n", con, dat, pud);

	/* the PHY's rails: LDO3S 0.85 V (code 10) and LDO18S 1.8 V (code 44) */
	if (!acpm_rail_on(0x2e, 10, "LDO3S") || !acpm_rail_on(0x3d, 44, "LDO18S")) {
		lynx_tlog("lynx_wifi: 1: a PHY rail is off and was not switched on: stopping\n");
		return;
	}
	delay(5000);

	/* the TCXO always-on bits, then the automatic gating of OSCCLK off while the link comes up */
	if ((rd(pmu + 0x3C10) & 0x40cu) != 0x40cu) {
		lynx_tlog("lynx_wifi: 1: TCXO always-on bits missing: writing them as the driver does\n");
		wr(pmu + 0x3C10, rd(pmu + 0x3C10) | 0x40cu);
	}
	wr(cmu + 0x800, opt & ~(1u << 28));
	if (!(rd(cmutop + 0x20c8) & (1u << 21))) {
		rmw(cmutop + 0x20c8, 0, 3u << 20);
	}
	if (!(rd(cmu + 0x620) & (1u << 4))) {           /* user mux to CLKCMU_HSI2_PCIE (99.84 MHz) */
		rmw(cmu + 0x620, 0, 1u << 4);
		for (int i = 0; i < 1000 && (rd(cmu + 0x620) & (1u << 16)); i++) {
			delay(1);
		}
	}
	for (unsigned i = 0; i < sizeof(gates) / sizeof(gates[0]); i++) {
		rmw(cmu + gates[i], 0, 3u << 20);
	}
	for (unsigned i = 1; i < sizeof(qchs) / sizeof(qchs[0]); i++) {
		rmw(cmu + qchs[i], 1u, 2u);
	}
	delay(200);
	lynx_tlog("lynx_wifi: 1: clocks forced on\n");

	/* Always pull GPA3 (BT_UART) HIGH like Android uart18-bus idle before WCN6740 POR:
	 * lynx_bt now boots AFTER lynx_wifi finishes MHI/BHI, so WCN6740 always latches BOOTSTRAP=0x40 / SECBOOT=0. */
	{
		vm_offset_t gpa3_m = ml_io_map(0x180d0000ull, 0x1000u);
		if (gpa3_m) {
			wr(gpa3_m + 0x68u, 0u);
			wr(gpa3_m + 0x64u, 0xfu);
			wr(gpa3_m + 0x60u, 0x1111u);
		}
	}
	/* Match Android order: raise BUCK (110ms) then WLAN_EN (100ms) while PHY is still isolated (pmu+0x3ec4 == 0) */
	rmw(gph2 + 4, 1u << 0, 0);
	rmw(gph2, 0xffu, 0x21u);
	rmw(gph2 + 8, 0xfu << 4, 0x3u << 4);
	rmw(gph2 + 4, 0, 1u << 5);
	rmw(gph2, 0xfu << 20, 0x1u << 20);             /* buck high */
	delay(110000);
	rmw(gph2 + 4, 0, 1u << 4);
	rmw(gph2, 0xfu << 16, 0x1u << 16);             /* WLAN_EN high */
	delay(100000);
	lynx_tlog("lynx_wifi: 1: gph2 con 0x%x dat 0x%x (raised while PHY isolated)\n", rd(gph2), rd(gph2 + 4));

	/* the PHY isolation: if bit 0 is clear, EL3 must set it (the driver's write is an SMC) */
	if (!(rd(pmu + 0x3ec4) & 1u)) {
		lynx_tlog("lynx_wifi: 1: PHY isolation is on: asking EL3 for bypass\n");
		lynx_tlog("lynx_wifi: 1: smc returns %d\n", smc_priv_reg(PMU + 0x3ec4, 0x1, 0x1));
		delay(1000);
		saved_bypassed = (rd(pmu + 0x3ec4) & 1u) != 0;
		lynx_tlog("lynx_wifi: 1: pmu+0x3ec4 now 0x%x\n", rd(pmu + 0x3ec4));
	}

	/* exynos_pcie_rc_poweron: the PHY's power-down cleared, then up to three link tries */
	phy_all_pwrdn_clear();
	lynx_tlog("lynx_wifi: 1: phy power-down cleared\n");
	for (int tryn = 0; tryn < 3 && !link_up; tryn++) {
		lynx_tlog("lynx_wifi: 1: link try %d\n", tryn);
		if (establish_link()) {
			link_up = true;
			break;
		}
		rmw(gph2 + 4, 1u << 0, 0);
		wr(elbi + PCIE_APP_LTSSM_ENABLE, 0);
		delay(2000);
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 1: THE LINK DID NOT COME UP\n");
		return;
	}
	lynx_tlog("lynx_wifi: 1: LINK UP (L0); rc ids 0x%x, lnkctl/lnksta 0x%x\n", rd(dbi + 0x0), rd(dbi + PCIE_CAP_OFFSET + 0x10));
	delay(100000);                                  /* the wait before the first configuration request */

	/* the config viewport (bus 1, device 0, function 0) and the chip's configuration space */
	wr(atu + 0x08, (uint32_t)CFG);
	wr(atu + 0x0C, 0);
	wr(atu + 0x10, (uint32_t)CFG + CFG_SIZE - 1);
	wr(atu + 0x14, 1u << 24);
	wr(atu + 0x18, 0);
	wr(atu + 0x00, 0x4);                     /* PCIE_ATU_TYPE_CFG0 */
	wr(atu + 0x04, 1u << 31);
	delay(1000);
	lynx_tlog("lynx_wifi: 1: wifi vendor/device 0x%x (want 0x110317cb), command/status 0x%x, bar0 0x%x\n", rd(cfg + 0x00),
	    rd(cfg + 0x04), rd(cfg + 0x10));

	/* bar0 where Android puts it, the bridge's memory window, then the outbound viewport covering BAR0 */
	wr(cfg + 0x10, (uint32_t)BAR0);
	wr(cfg + 0x14, 0);
	wr(dbi + 0x20, 0x6020u | (0x6030u << 16));
	wr(atu + 0x200 + 0x00, 0x0);
	wr(atu + 0x200 + 0x08, (uint32_t)BAR0);
	wr(atu + 0x200 + 0x0C, 0);
	wr(atu + 0x200 + 0x10, (uint32_t)BAR0 + BAR0_SIZE - 1);
	wr(atu + 0x200 + 0x14, (uint32_t)BAR0);
	wr(atu + 0x200 + 0x18, 0);
	wr(atu + 0x200 + 0x04, 1u << 31);
	rmw(cfg + 0x04, 0, 0x2u | 0x4u | 0x400u);       /* memory space, bus master, INTx disable */
	/* EP PCIe DevCtl (0x78): MPS=128B (bits 7:5 = 0), MRRS=512B (bits 14:12 = 2), NoSnoop/RelaxedOrdering intact */
	wr(cfg + 0x78, (rd(cfg + 0x78) & ~((0x7u << 12) | (0x7u << 5))) | (2u << 12));
	/* EP PCI capabilities: ensure PM D0 and enable MSI targeting RC MSI window (0xfa000000) */
	{
		uint32_t pos = rd(cfg + 0x34) & 0xffu;
		uint32_t pm_off = 0, msi_off = 0;

		for (int guard = 0; pos >= 0x40u && guard < 48; guard++) {
			uint32_t hdr = rd(cfg + pos);
			uint32_t id = hdr & 0xffu;

			if (id == 0x01u && !pm_off) {
				pm_off = pos;
				rmw(cfg + pos + 4u, 0x3u, 0);
			} else if (id == 0x05u && !msi_off) {
				uint32_t mmc = (hdr >> 17) & 0x7u;
				uint32_t data_off = (hdr & (1u << 23)) ? (pos + 0x0cu) : (pos + 0x08u);

				msi_off = pos;
				wr(cfg + pos + 0x04u, 0xfa000000u);
				if (hdr & (1u << 23)) {
					wr(cfg + pos + 0x08u, 0u);
				}
				wr16(cfg + data_off, 0u);
				if (hdr & (1u << 24)) {
					wr(cfg + data_off + 0x04u, 0u);
				}
				wr(cfg + pos, (hdr & ~(0x7u << 20)) | (mmc << 20) | (1u << 16));
			}
			pos = (hdr >> 8) & 0xffu;
		}
		lynx_tlog("lynx_wifi: 1: ep caps pm@0x%x=0x%x msi@0x%x=0x%x (addr 0x%x data 0x%x) devctl 0x%x\n",
		    pm_off, pm_off ? rd(cfg + pm_off + 4u) : 0,
		    msi_off, msi_off ? rd(cfg + msi_off) : 0,
		    msi_off ? rd(cfg + msi_off + 4u) : 0,
		    msi_off ? rd(cfg + msi_off + ((rd(cfg + msi_off) & (1u << 23)) ? 0x0cu : 0x08u)) : 0,
		    rd(cfg + 0x78));
	}
	/* exynos_pcie_rc_poweron: ELBI 0xc00..0xc08 history buffer (keep CMU+0x800 auto-gating OFF during bringup) */
	wr(elbi + 0xc00, rd(elbi + 0xc00) & ~4u);
	wr(elbi + 0xc04, 0xffffffffu);
	wr(elbi + 0xc08, 0xffffffffu);
	wr(elbi + 0xc00, rd(elbi + 0xc00) | 3u);
	delay(1000);
	lynx_tlog("lynx_wifi: 1: wifi bar0 now 0x%x, command now 0x%x, rc mem window 0x%x, elbi+c00 0x%x cmu800 0x%x\n", rd(cfg + 0x10),
	    rd(cfg + 0x04), rd(dbi + 0x20), rd(elbi + 0xc00), rd(cmu + 0x800));
	/* Walk RC and EP PCIe extended capabilities (0x100..0xfff) to locate real AER / RAS-DES offsets */
	for (int which = 0; which < 2; which++) {
		vm_offset_t base = which ? cfg : dbi;
		uint32_t off = 0x100u;
		char buf[192];
		int pos = 0;

		buf[0] = 0;
		for (int g = 0; g < 24 && off >= 0x100u && off < 0xffcu; g++) {
			uint32_t hdr = rd(base + off);
			uint32_t id = hdr & 0xffffu;
			uint32_t next = (hdr >> 20) & 0xffcu;

			if (hdr == 0 || hdr == 0xffffffffu) {
				break;
			}
			if (pos < (int)sizeof(buf) - 24) {
				pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos, " %04x@%x", id, off);
			}
			if (next <= off && next != 0) {
				break;
			}
			off = next;
		}
		lynx_tlog("lynx_wifi: 1: %s extcaps:%s\n", which ? "ep" : "rc", buf);
	}
}

/* ---- step 2: the MHI registers ---- */
static void
lynx_wifi_step2(void)
{
	vm_offset_t bar = bar0;
	uint32_t bhi, bhie;

	if (!announce(2, "the MHI registers")) {
		return;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 2: no link: nothing is read\n");
		return;
	}
	lynx_tlog("lynx_wifi: 2: MHIREGLEN 0x%x MHIVER 0x%x MHICFG 0x%x CHDBOFF 0x%x ERDBOFF 0x%x\n", rd(bar + MHIREGLEN),
	    rd(bar + MHIVER), rd(bar + MHICFG), rd(bar + CHDBOFF), rd(bar + ERDBOFF));
	lynx_tlog("lynx_wifi: 2: BHIOFF 0x%x BHIEOFF 0x%x MHICTRL 0x%x MHISTATUS 0x%x\n", rd(bar + BHIOFF), rd(bar + BHIEOFF),
	    rd(bar + MHICTRL), rd(bar + MHISTATUS));
	bhi = rd(bar + BHIOFF);
	bhie = rd(bar + BHIEOFF);
	if (bhi && bhi < 0x100000 && !(bhi & 3)) {
		lynx_tlog("lynx_wifi: 2: BHI version %u.%u EXECENV 0x%x STATUS 0x%x ERRCODE 0x%x SERIALNU 0x%x\n",
		    rd(bar + bhi + 0x04), rd(bar + bhi + 0x00), rd(bar + bhi + BHI_EXECENV), rd(bar + bhi + BHI_STATUS),
		    rd(bar + bhi + BHI_ERRCODE), rd(bar + bhi + BHI_SERIALNU));
	}
	if (bhie && bhie < 0x100000 && !(bhie & 3)) {
		lynx_tlog("lynx_wifi: 2: BHIE_MSMSOCID 0x%x\n", rd(bar + bhie + 0x00));
	}
}

/* ---- step 3: open the DMA gates, then the BHI download of the SBL ---- */

static void
s2mpu_open(void)
{
	uint32_t ver = rd(s2mpu + S2MPU_VERSION), fault = rd(s2mpu + S2MPU_FAULT_STATUS), n = 0;
	uint32_t ctrl0 = rd(s2mpu + S2MPU_CTRL0);
	uint64_t until;

	lynx_tlog("lynx_wifi: 3: s2mpu: VERSION 0x%08x FAULT_STATUS 0x%x CTRL0 0x%x\n", ver, fault, ctrl0);
	if ((ver & S2MPU_VER_MASK) == S2MPU_VER_9) {
		wr(s2mpu + S2MPU_PROT_EN_CLR, 0xffu);
		wr(s2mpu + S2MPU_ALL_INVALIDATION, 1u);
		delay(100);
		lynx_tlog("lynx_wifi: 3: s2mpu v9: PROT_EN_CLR applied, FAULT_STATUS 0x%x\n", rd(s2mpu + S2MPU_FAULT_STATUS));
		return;
	}
	if (!(ctrl0 & S2MPU_CTRL0_ENABLE)) {
		lynx_tlog("lynx_wifi: 3: s2mpu: already disabled (CTRL0 0x%x): leaving in bypass\n", ctrl0);
		return;
	}
	if ((ver & S2MPU_VER_MASK) == S2MPU_VER_9) {    /* v9: contexts first, before the L1ENTRY writes mean anything */
		uint32_t num = rd(s2mpu + S2MPU_NUM_CONTEXT) & 0xf, cfg = 0;

		for (uint32_t ctx = 0; ctx < 8 && ctx < num; ctx++) {
			cfg |= (ctx << (4 * ctx)) | (1u << (4 * ctx + 3));     /* context n = VID n */
		}
		if (!cfg) {
			lynx_tlog("lynx_wifi: 3: s2mpu: no contexts\n");
			return;
		}
		wr(s2mpu + S2MPU_CONTEXT_CFG, cfg);
	} else if ((ver & S2MPU_VER_MASK) != S2MPU_VER_8) {
		lynx_tlog("lynx_wifi: 3: s2mpu: a version the driver does not know (0x%x)\n", ver);
		return;
	}
	/* every gigabyte, every VID, read-write; 4..33 are read-only in hardware, leave them */
	for (uint32_t vid = 0; vid < 8; vid++) {
		for (uint32_t gb = 0; gb < 64; gb++) {
			if (gb >= 4 && gb <= 33) {
				continue;
			}
			wr(s2mpu + S2MPU_L1ENTRY_ATTR(vid, gb), S2MPU_L1ENTRY_1G_RW);
			n++;
		}
	}
	wr(s2mpu + S2MPU_ALL_INVALIDATION, 1u);         /* then wait for the invalidation to finish */
	until = now_ms() + 100;
	while ((rd(s2mpu + S2MPU_STATUS) & (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING)) ==
	    (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING) && now_ms() < until) {
		delay(1000);
	}
	wr(s2mpu + S2MPU_CFG, 0);
	wr(s2mpu + S2MPU_CTRL1, 0);
	wr(s2mpu + S2MPU_CTRL0, S2MPU_CTRL0_ENABLE | S2MPU_CTRL0_FAULT_SLVERR);
	lynx_tlog("lynx_wifi: 3: s2mpu: %u L1 entries opened, CTRL0 now 0x%x\n", n, rd(s2mpu + S2MPU_CTRL0));
}

static void __attribute__((unused))
s2mpu_force_open(void)
{
	uint32_t ver = rd(s2mpu + S2MPU_VERSION), n = 0;
	uint64_t until;

	if ((ver & S2MPU_VER_MASK) != S2MPU_VER_8) {
		return;
	}
	for (uint32_t vid = 0; vid < 8; vid++) {
		for (uint32_t gb = 0; gb < 64; gb++) {
			if (gb >= 4 && gb <= 33) {
				continue;
			}
			wr(s2mpu + S2MPU_L1ENTRY_ATTR(vid, gb), S2MPU_L1ENTRY_1G_RW);
			n++;
		}
	}
	wr(s2mpu + S2MPU_ALL_INVALIDATION, 1u);
	until = now_ms() + 100;
	while ((rd(s2mpu + S2MPU_STATUS) & (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING)) ==
	    (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING) && now_ms() < until) {
		delay(1000);
	}
	wr(s2mpu + S2MPU_CFG, 0);
	wr(s2mpu + S2MPU_CTRL1, 0);
	wr(s2mpu + S2MPU_CTRL0, S2MPU_CTRL0_ENABLE | S2MPU_CTRL0_FAULT_SLVERR);
	lynx_tlog("lynx_wifi: 3: s2mpu force-open: %u L1 entries, CTRL0 0x%x FAULT 0x%x\n",
	    n, rd(s2mpu + S2MPU_CTRL0), rd(s2mpu + S2MPU_FAULT_STATUS));
}

static void
sysmmu_disable_all(void)
{
	for (uint32_t v = 0; v < 8; v++) {
		wr(sysmmu + 0x8000u + (v << 12), 0);
	}
	wr(sysmmu + SYSMMU_2004, 0);
	wr(sysmmu + SYSMMU_CFG, 0);
	wr(sysmmu + SYSMMU_CTRL, SYSMMU_CTRL_DISABLE);
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * Program the PCIe System MMU with a 256 KiB-aligned first-level table in wifi_region (< 4 GiB).
 * mode: 0 = full bypass, 1 = 1:1 sections on VID 0 & 1, 2 = FAULT TRAP (all-zero table on VID 0..7).
 */
static void
sysmmu_setup_mode(uint32_t mode, uint32_t use_iocc)
{
	vm_offset_t tbl_va;
	uint64_t tbl_pa;

	lynx_tlog("lynx_wifi: 3: sysmmu pre (mode %u): VER 0x%x CTRL 0x%x CFG 0x%x 2004 0x%x VM0 0x%x VM1 0x%x\n",
	    mode, rd(sysmmu + 0x34u), rd(sysmmu + SYSMMU_CTRL), rd(sysmmu + SYSMMU_CFG), rd(sysmmu + SYSMMU_2004),
	    rd(sysmmu + SYSMMU_VM_CTRL0), rd(sysmmu + SYSMMU_VM_CTRL));
	if (mode == 0) {
		sysmmu_disable_all();
		lynx_tlog("lynx_wifi: 3: sysmmu disabled (bypass, CTRL 0x%x)\n", rd(sysmmu + SYSMMU_CTRL));
		return;
	}
	if (!wifi_reg) {
		lynx_tlog("lynx_wifi: 3: sysmmu: no wifi_reg for 256K-aligned table\n");
		return;
	}
	/* 0xe00000 = 14 MiB offset -> 0xfb600000 (256 KiB aligned, < 4 GiB, inside 16 MiB wifi_region) */
	if (mode == 1) {
		tbl_va = wifi_reg + 0xe00000u;
		tbl_pa = WIFI_REGION_PHYS + 0xe00000u;
		for (uint32_t i = 0; i < SYSMMU_LV1_ENTRIES; i++) {
			*(volatile uint32_t *)(tbl_va + 4 * i) = (i << 16) | SYSMMU_SECT | (use_iocc ? SYSMMU_SHAREABLE : 0u);
		}
	} else {
		tbl_va = wifi_reg + 0xe40000u;
		tbl_pa = WIFI_REGION_PHYS + 0xe40000u;
		for (uint32_t i = 0; i < SYSMMU_LV1_ENTRIES; i++) {
			*(volatile uint32_t *)(tbl_va + 4 * i) = 0u;
		}
	}
	clean_dcache(tbl_va, SYSMMU_LV1_SIZE, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");

	sysmmu_disable_all();
	wr(sysmmu + SYSMMU_INT_CLEAR, 0xffffffffu);
	wr(sysmmu + SYSMMU_2004, 0);
	wr(sysmmu + SYSMMU_CFG, (0xfu << 7) | 0x800u);
	wr(sysmmu + SYSMMU_CTRL, SYSMMU_CTRL_ENABLE);
	uint32_t nvid = (mode == 2) ? 8u : 2u;
	for (uint32_t v = 0; v < nvid; v++) {
		wr(sysmmu + 0x800cu + (v << 12), (uint32_t)(tbl_pa >> 12));
		wr(sysmmu + 0x8010u + (v << 12), 1u);
		if (use_iocc) {
			wr(sysmmu + 0x8004u + (v << 12), rd(sysmmu + 0x8004u + (v << 12)) | 0x30000000u);
		}
		wr(sysmmu + 0x8000u + (v << 12), SYSMMU_VID_ENABLE);
		wr(sysmmu + 0x8010u + (v << 12), 1u);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_wifi: 3: sysmmu mode %u (0..%u): table 0x%llx (ppn 0x%x) CTRL 0x%x CFG 0x%x VM0 0x%x VM1 0x%x\n",
	    mode, nvid - 1, tbl_pa, (uint32_t)(tbl_pa >> 12),
	    rd(sysmmu + SYSMMU_CTRL), rd(sysmmu + SYSMMU_CFG),
	    rd(sysmmu + SYSMMU_VM_CTRL0), rd(sysmmu + SYSMMU_VM_CTRL));
}

/* Map ONLY a single 1 MiB section (iova_mb << 20 -> phys_pa & ~0xfffff) on VID 0 (all other 65535 entries = 0). */
static void
sysmmu_setup_single_section(uint32_t iova_mb, uint64_t phys_pa, uint32_t use_iocc)
{
	vm_offset_t tbl_va;
	uint64_t tbl_pa;
	uint32_t pte;

	if (!wifi_reg || iova_mb >= SYSMMU_LV1_ENTRIES) {
		return;
	}
	tbl_va = wifi_reg + 0xe40000u;
	tbl_pa = WIFI_REGION_PHYS + 0xe40000u;
	for (uint32_t i = 0; i < SYSMMU_LV1_ENTRIES; i++) {
		*(volatile uint32_t *)(tbl_va + 4 * i) = 0u;
	}
	pte = ((uint32_t)(phys_pa >> 20) << 16) | SYSMMU_SECT | (use_iocc ? SYSMMU_SHAREABLE : 0u);
	*(volatile uint32_t *)(tbl_va + 4 * iova_mb) = pte;
	clean_dcache(tbl_va, SYSMMU_LV1_SIZE, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");

	sysmmu_disable_all();
	wr(sysmmu + SYSMMU_INT_CLEAR, 0xffffffffu);
	wr(sysmmu + SYSMMU_2004, 0);
	wr(sysmmu + SYSMMU_CFG, (0xfu << 7) | 0x800u);
	wr(sysmmu + SYSMMU_CTRL, SYSMMU_CTRL_ENABLE);
	wr(sysmmu + 0x800cu, (uint32_t)(tbl_pa >> 12));
	wr(sysmmu + 0x8010u, 1u);
	if (use_iocc) {
		wr(sysmmu + 0x8004u, rd(sysmmu + 0x8004u) | 0x30000000u);
	}
	wr(sysmmu + 0x8000u, SYSMMU_VID_ENABLE);
	wr(sysmmu + 0x8010u, 1u);
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_wifi: 3: sysmmu 1-sect VID0: iova 0x%x00000 -> pa 0x%llx (pte 0x%x iocc=%u)\n",
	    iova_mb, phys_pa & ~0xfffffull, pte, use_iocc);
}

static void __attribute__((unused))
dump_wcn_sram(const char *tag, vm_offset_t bar)
{
	uint32_t s24[4], s00[4], elf_off = 0xffffffffu, nz_pages = 0;

	/* Scan all 4 MiB of WCN6740 SRAM (0x01400000..0x017fffff, 8 windows of 512 KiB) at 4 KiB page boundaries */
	for (uint32_t w = 0; w < 8u; w++) {
		uint32_t base = 0x01400000u + (w << WINDOW_SHIFT);
		wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((base >> WINDOW_SHIFT) & 0x3fu));
		(void)rd(bar + REMAP_BAR_CTRL);
		if (w == 0) {
			for (uint32_t i = 0; i < 4; i++) {
				s00[i] = rd(bar + WINDOW_START + 4u * i);
				s24[i] = rd(bar + WINDOW_START + 0x24000u + 4u * i);
			}
		}
		for (uint32_t off = 0; off < 0x80000u; off += 0x1000u) {
			uint32_t v = rd(bar + WINDOW_START + off);
			if (v != 0) {
				nz_pages++;
			}
			if (v == 0x464c457fu && elf_off == 0xffffffffu) {
				elf_off = base + off;
			}
		}
	}
	lynx_tlog("lynx_wifi: 3: [%s] sram4M: 01400000=[%08x %08x %08x %08x] 01424000=[%08x %08x %08x %08x] nz_pg=%u ELF_at=0x%x\n",
	    tag, s00[0], s00[1], s00[2], s00[3], s24[0], s24[1], s24[2], s24[3], nz_pages, elf_off);
}

static void
sysmmu_identity(void)
{
	uint32_t use_mmu = 1, use_iocc = 0;

	PE_parse_boot_argn("wifi_sysmmu", &use_mmu, sizeof(use_mmu));
	PE_parse_boot_argn("wifi_iocc", &use_iocc, sizeof(use_iocc));
	sysmmu_setup_mode(use_mmu ? 1u : 0u, use_iocc);
}

/* the DMA gates' own clocks, then the gates themselves (the probe gates these before touching S2MPU/SysMMU) */
static void
dma_gates_on(void)
{
	for (unsigned i = 0; i < sizeof(dma_gates) / sizeof(dma_gates[0]); i++) {
		rmw(cmu + dma_gates[i], 0, 3u << 20);
	}
	for (unsigned i = 0; i < sizeof(dma_qchs) / sizeof(dma_qchs[0]); i++) {
		rmw(cmu + dma_qchs[i], 1u, 2u);
	}
	delay(200);
}

static void sleep_ms(unsigned ms);

/* Read /fw/<name> from the mounted root volume when not present in the ramdisk image. */
static uint8_t *
lynx_wifi_fw_disk(const char *name, uint64_t *size, bool wait_root)
{
	char path[128];
	vfs_context_t context;
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (wait_root && rootvnode == NULLVP) {
		lynx_tlog("lynx_wifi: waiting for root filesystem for /fw/%s\n", name);
		for (unsigned i = 0; i < 150 && rootvnode == NULLVP; i++) {
			sleep_ms(200);
		}
	}
	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "/fw/%s", name);
	context = vfs_context_kernel();
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 ||
	    attributes.va_data_size == 0 || attributes.va_data_size > (16ull << 20)) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (error != 0 || left != 0) {
		lynx_tlog("lynx_wifi: %s: read error %d, %d bytes left\n", path, error, left);
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	lynx_tlog("lynx_wifi: loaded %s from root (%llu bytes)\n", path, (uint64_t)attributes.va_data_size);
	*size = attributes.va_data_size;
	return data;
}

static void mhi_copy_to_wcomb(void *dst, const void *src, size_t len);

/* the SBL (and full amss20.bin for BHIe) into reserved wifi_region (<4 GiB), or fallback contiguous RAM */
static vm_offset_t
sbl_buffer(uint64_t *phys, uint64_t *fw_size_out)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", FW_NAME, &size, NULL);
	uint8_t *disk = NULL;
	vm_offset_t buf = 0;

	if (fw == NULL || size < SBL_SIZE) {
		disk = lynx_wifi_fw_disk(FW_NAME, &size, true);
		fw = disk;
	}
	if (fw == NULL || size < SBL_SIZE) {
		if (disk != NULL) {
			kfree_data(disk, size);
		}
		lynx_tlog("lynx_wifi: 3: no fw/%s in ramdisk or /fw/%s (or short)\n", FW_NAME, FW_NAME);
		return 0;
	}
	*fw_size_out = size;
	if (wifi_reg == 0 && size <= WIFI_REGION_SIZE - 0x400000u) {
		wifi_reg = ml_io_map_unmappable((vm_offset_t)WIFI_REGION_PHYS, WIFI_REGION_SIZE, VM_WIMG_WCOMB);
	}
	if (wifi_reg != 0 && size <= 0x600000u) {
		mhi_copy_to_wcomb((void *)wifi_reg, fw, (size_t)size);
		__asm__ volatile ("dsb sy" ::: "memory");
		if (disk != NULL) {
			kfree_data(disk, size);
		}
		*phys = WIFI_REGION_PHYS;
		lynx_tlog("lynx_wifi: 3: fw/%s: %llu bytes staged in wifi_region at 0x%llx\n", FW_NAME, size, *phys);
		return wifi_reg;
	}
	if (kmem_alloc_contig(kernel_map, &buf, SBL_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		if (disk != NULL) {
			kfree_data(disk, size);
		}
		lynx_tlog("lynx_wifi: 3: no 512 KiB for the SBL buffer\n");
		return 0;
	}
	memcpy((void *)buf, fw, SBL_SIZE);
	clean_dcache(buf, SBL_SIZE, FALSE);
	if (disk != NULL) {
		kfree_data(disk, size);
	}
	*phys = kvtophys(buf);
	lynx_tlog("lynx_wifi: 3: fw/%s: %llu bytes, the first %u handed to the chip at 0x%llx\n", FW_NAME, size, SBL_SIZE, *phys);
	return buf;
}

static void
wlaon_pwr_ctrl(void)
{
	vm_offset_t bar = bar0;
	uint32_t before = winrd(bar, WLAON_QFPROM_PWR_CTRL_REG);
	uint32_t after;

	lynx_tlog("lynx_wifi: 3: WLAON_QFPROM_PWR_CTRL before 0x%x\n", before);
	winwr(bar, WLAON_QFPROM_PWR_CTRL_REG,
	    before & ~(QFPROM_PWR_CTRL_VDD4BLOW_SW_EN_MASK | QFPROM_PWR_CTRL_SHUTDOWN_EN_MASK));
	after = winrd(bar, WLAON_QFPROM_PWR_CTRL_REG);
	lynx_tlog("lynx_wifi: 3: WLAON_QFPROM_PWR_CTRL after 0x%x (the 0x1|0x4 bits cleared)\n", after);
}

/*
 * The DesignWare inbound iATU, region 0 (and region 1 for >4 GiB DRAM), read for diagnosis (wifi_iatu=1)
 * and programmed as address-match identity windows (wifi_iatu=2, default) so PCIe DMA reaches host RAM.
 */
static void __attribute__((unused))
inbound_atu(unsigned int level)
{
	vm_offset_t a = atu + 0x100u;
	vm_offset_t a1 = atu + 0x300u;
	uint32_t ctrl1, ctrl2, lower, limit, target;

	if (level < 1) {
		return;
	}
	ctrl1 = rd(a + 0x00);
	ctrl2 = rd(a + 0x04);
	lower = rd(a + 0x08);
	limit = rd(a + 0x10);
	target = rd(a + 0x14);
	lynx_tlog("lynx_wifi: 3: inbound ATU r0: CTRL1 0x%x CTRL2 0x%x BASE 0x%x LIMIT 0x%x TARGET 0x%x\n",
	    ctrl1, ctrl2, lower, limit, target);
	if (level < 2) {
		return;
	}
	/* Region 0: 0x00000000..0xffffffff -> 1:1 (address match mode, covers wifi_region 0xfa800000) */
	wr(a + 0x08, 0x00000000u);
	wr(a + 0x0c, 0x00000000u);
	wr(a + 0x10, 0xffffffffu);
	wr(a + 0x20, 0x00000000u);      /* UPPER_LIMIT */
	wr(a + 0x14, 0x00000000u);
	wr(a + 0x18, 0x00000000u);
	wr(a + 0x00, 0x0);              /* CTRL1: MEM */
	wr(a + 0x04, (1u << 31));       /* CTRL2: ENABLE, address-match mode (no BAR_MODE) */
	/* Region 1: 0x880000000..0x8ffffffff -> 1:1 (<=4 GiB per region so INCREASE_REGION_SIZE not needed) */
	wr(a1 + 0x08, 0x80000000u);
	wr(a1 + 0x0c, 0x00000008u);
	wr(a1 + 0x10, 0xffffffffu);
	wr(a1 + 0x20, 0x00000008u);
	wr(a1 + 0x14, 0x80000000u);
	wr(a1 + 0x18, 0x00000008u);
	wr(a1 + 0x00, 0x0);
	wr(a1 + 0x04, (1u << 31));
	/* Region 2: 0x900000000..0x9ffffffff -> 1:1 */
	{
		vm_offset_t a2 = atu + 0x500u;
		wr(a2 + 0x08, 0x00000000u);
		wr(a2 + 0x0c, 0x00000009u);
		wr(a2 + 0x10, 0xffffffffu);
		wr(a2 + 0x20, 0x00000009u);
		wr(a2 + 0x14, 0x00000000u);
		wr(a2 + 0x18, 0x00000009u);
		wr(a2 + 0x00, 0x0);
		wr(a2 + 0x04, (1u << 31));
	}
	/* Region 3: 0xa00000000..0xaffffffff -> 1:1 */
	{
		vm_offset_t a3 = atu + 0x700u;
		wr(a3 + 0x08, 0x00000000u);
		wr(a3 + 0x0c, 0x0000000au);
		wr(a3 + 0x10, 0xffffffffu);
		wr(a3 + 0x20, 0x0000000au);
		wr(a3 + 0x14, 0x00000000u);
		wr(a3 + 0x18, 0x0000000au);
		wr(a3 + 0x00, 0x0);
		wr(a3 + 0x04, (1u << 31));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_wifi: 3: inbound ATU r0 written: CTRL1 0x%x CTRL2 0x%x TARGET 0x%x UPPER_LIM 0x%x\n", rd(a + 0x00),
	    rd(a + 0x04), rd(a + 0x14), rd(a + 0x20));
}

static void
disable_inbound_atu(void)
{
	wr(atu + 0x100u + 0x04, 0);
	wr(atu + 0x300u + 0x04, 0);
	wr(atu + 0x500u + 0x04, 0);
	wr(atu + 0x700u + 0x04, 0);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void sleep_ms(unsigned ms);

static bool
bhi_try_once_sz(const char *tag, uint64_t img, uint32_t img_sz, uint32_t dl_ms)
{
	vm_offset_t bar = bar0, bhi = rd(bar + BHIOFF);
	uint32_t st = 0, ee = 0, lastst = 0xffffffffu, lastee = 0xffffffffu;
	uint64_t until = now_ms() + dl_ms;

	if (bhi == 0 || bhi >= 0x100000 || (bhi & 3)) {
		lynx_tlog("lynx_wifi: 3: no usable BHI (BHIOFF 0x%x): the download is not attempted\n", bhi);
		return false;
	}
	static uint32_t txdb = 0x1234567u;
	wr(elbi + 0x00u, rd(elbi + 0x00u));
	wr(elbi + 0x04u, rd(elbi + 0x04u));
	wr(elbi + 0x08u, rd(elbi + 0x08u));
	wr(dbi + 0x830u, rd(dbi + 0x830u));
	wr(bar + bhi + BHI_INTVEC, 0);
	wr(bar + bhi + BHI_STATUS, 0);
	wr(bar + bhi + BHI_IMGADDR_HIGH, (uint32_t)(img >> 32));
	wr(bar + bhi + BHI_IMGADDR_LOW, (uint32_t)img);
	wr(bar + bhi + BHI_IMGSIZE, img_sz);
	wr(bar + bhi + BHI_IMGTXDB, txdb++);
	lynx_tlog("lynx_wifi: 3: [%s] BHI doorbell rung for 0x%llx (sz 0x%x)\n", tag, img, img_sz);
	{
		/* Trace TCSR_PBL (0x01B000F8) transitions during the first 25 ms */
		uint32_t tr[16];
		uint32_t nt = 0, lastp = 0xffffffffu;
		uint64_t t_end = now_ms() + 25;

		wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((0x01B000F8u >> WINDOW_SHIFT) & 0x3fu));
		(void)rd(bar + REMAP_BAR_CTRL);
		while (now_ms() < t_end && nt < 16u) {
			uint32_t p = rd(bar + WINDOW_START + (0x01B000F8u & WINDOW_MASK));
			if (p != lastp) {
				tr[nt++] = p;
				lastp = p;
			}
			delay(20);
		}
		lynx_tlog("lynx_wifi: 3: [%s] TCSR_PBL trace (%u): %x %x %x %x %x %x %x %x\n",
		    tag, nt,
		    nt > 0 ? tr[0] : 0, nt > 1 ? tr[1] : 0, nt > 2 ? tr[2] : 0, nt > 3 ? tr[3] : 0,
		    nt > 4 ? tr[4] : 0, nt > 5 ? tr[5] : 0, nt > 6 ? tr[6] : 0, nt > 7 ? tr[7] : 0);
	}
	for (;;) {
		st = rd(bar + bhi + BHI_STATUS);
		ee = rd(bar + bhi + BHI_EXECENV);
		if (st != lastst || ee != lastee) {
			lynx_tlog("lynx_wifi: 3: [%s] BHI_STATUS 0x%x BHI_EXECENV 0x%x\n", tag, st, ee);
			lastst = st;
			lastee = ee;
		}
		if (((st >> 30) & 3u) == BHI_STATUS_ERROR || ee == 1) {
			break;
		}
		if (now_ms() >= until) {
			break;
		}
		sleep_ms(1);
	}
	lynx_tlog("lynx_wifi: 3: [%s] ERRCODE 0x%x ERRDGB1..3 0x%x 0x%x 0x%x; MHISTATUS 0x%x MHICTRL 0x%x MHIVER 0x%x\n",
	    tag, rd(bar + bhi + BHI_ERRCODE), rd(bar + bhi + BHI_ERRDBG1), rd(bar + bhi + BHI_ERRDBG2), rd(bar + bhi + BHI_ERRDBG3),
	    rd(bar + MHISTATUS), rd(bar + MHICTRL), rd(bar + MHIVER));
	if (ee == 1) {
		return true;
	}
	lynx_tlog("lynx_wifi: 3: [%s] diag: TCSR_PBL 0x%x BOOT_CFG 0x%x SOC_WAKE 0x%x sysreg730 0x%x cfg_cmdsts 0x%x dbi_cmdsts 0x%x cfg_devctl 0x%x dbi_devctl 0x%x cfg_lnkctl 0x%x\n",
	    tag, winrd(bar, 0x01B000F8u), winrd(bar, 0x01E22B34u), rd(bar + 0x3004u), rd(sysreg + 0x730u),
	    rd(cfg + 0x04), rd(dbi + 0x04), rd(cfg + 0x78u), rd(dbi + 0x78u), rd(cfg + 0x80u));
	lynx_tlog("lynx_wifi: 3: [%s] diag: sysmmu CTRL 0x%x INT 0x%x VA 0x%x INFO0 0x%x INFO1 0x%x VM0 0x%x VM1 0x%x; iatu r0 CTRL2 0x%x; AER cfg 0x%x/0x%x dbi 0x%x/0x%x/0x%x; msi_sts 0x%x; elbi_irq 0x%x/0x%x/0x%x; s2mpu CTRL0 0x%x f=0x%x\n",
	    tag, rd(sysmmu + SYSMMU_CTRL), rd(sysmmu + SYSMMU_INT_STATUS), rd(sysmmu + SYSMMU_FAULT_VA_LOW),
	    rd(sysmmu + 0x1014u), rd(sysmmu + 0x1018u),
	    rd(sysmmu + SYSMMU_VM_CTRL0), rd(sysmmu + SYSMMU_VM_CTRL), rd(atu + 0x104u),
	    rd(cfg + 0x104u), rd(cfg + 0x110u), rd(dbi + 0x104u), rd(dbi + 0x110u), rd(dbi + 0x130u),
	    rd(dbi + 0x830u),
	    rd(elbi + 0x00u), rd(elbi + 0x04u), rd(elbi + 0x08u),
	    rd(s2mpu + S2MPU_CTRL0), rd(s2mpu + S2MPU_FAULT_STATUS));
	lynx_tlog("lynx_wifi: 3: [%s] pbl: [0..4] 0x%x 0x%x 0x%x 0x%x 0x%x [5..9] 0x%x 0x%x 0x%x 0x%x 0x%x; PARF 0=0x%x LTSSM=0x%x MHI=0x%x; WLAON 0x%x/0x%x\n",
	    tag, winrd(bar, 0x01403DA0u), winrd(bar, 0x01403DA4u), winrd(bar, 0x01403DA8u), winrd(bar, 0x01403DACu), winrd(bar, 0x01403DB0u),
	    winrd(bar, 0x01403DB4u), winrd(bar, 0x01403DB8u), winrd(bar, 0x01403DBCu), winrd(bar, 0x01403DC0u), winrd(bar, 0x01403DC4u),
	    winrd(bar, 0x01E08000u), winrd(bar, 0x01E081B0u), winrd(bar, 0x01E08050u), winrd(bar, 0x01F80000u), winrd(bar, 0x01F8002Cu));
	return false;
}

static void
bhi_chip_reset(vm_offset_t bar)
{
	uint32_t v;

	winwr(bar, 0x1E08228u, 0xffffffffu);
	winwr(bar, 0x1F80504u, 0);
	v = rd(bar + 0x3008u);
	wr(bar + 0x3008u, v | 1u);
	(void)rd(bar + 0x3008u);
	delay(20000);
	wr(bar + 0x3008u, v & ~1u);
	(void)rd(bar + 0x3008u);
	delay(20000);
	wr(bar + MHICTRL, MHICTRL_RESET);
	delay(50000);
	wlaon_pwr_ctrl();
	wr(bar + 0x3004u, 1u);
	(void)rd(bar + 0x3004u);
	delay(5000);
}

static uint64_t staged_fw_size;

static bool
bhi_download(uint64_t img, uint64_t fw_size)
{
	vm_offset_t bar = bar0, bhi = rd(bar + BHIOFF);
	bool ok = false;

	/* Verify first 512 KiB of amss20.bin in wifi_region (expect sum32=0x4b6ad6f5) */
	if (wifi_reg) {
		uint32_t sum32 = 0;
		for (uint32_t i = 0; i < SBL_SIZE / 4u; i++) {
			sum32 += *(volatile uint32_t *)(wifi_reg + 4u * i);
		}
		lynx_tlog("lynx_wifi: 3: fw512k verify: sum32=0x%08x (want 0x4b6ad6f5) w[0]=0x%x w[1028]=0x%x w[2000]=0x%x w[30c60]=0x%x w[7fffc]=0x%x\n",
		    sum32, rd(wifi_reg + 0x0u), rd(wifi_reg + 0x1028u), rd(wifi_reg + 0x2000u),
		    rd(wifi_reg + 0x30c60u), rd(wifi_reg + 0x7fffcu));
	}

	/* Pre-doorbell snapshot: verify ELF at wifi_reg and PBL state BEFORE ringing BHI_IMGTXDB */
	lynx_tlog("lynx_wifi: 3: pre-db: fw0=0x%x TCSR_PBL=0x%x BOOT_CFG=0x%x BOOTSTRAP=0x%x SECBOOT=0x%x pbl[0,4,9]=0x%x/0x%x/0x%x CMU_MUX=0x%x/0x%x/0x%x/0x%x\n",
	    wifi_reg ? rd(wifi_reg) : 0u, winrd(bar, 0x01B000F8u), winrd(bar, 0x01E22B34u),
	    winrd(bar, 0x01910008u), winrd(bar, 0x01E22B24u),
	    winrd(bar, 0x01403DA0u), winrd(bar, 0x01403DB0u), winrd(bar, 0x01403DC4u),
	    rd(cmu + 0x600u), rd(cmu + 0x610u), rd(cmu + 0x620u), rd(cmu + 0x630u));

	/* Attempt 0: Real amss20.bin SBL (SysMMU bypass for BHI, then SysMMU 1:1 for MHI/BHIe) */
	disable_inbound_atu();
	sysmmu_setup_mode(0u, 0u);
	ok = bhi_try_once_sz("0:real_trace", img, SBL_SIZE, 2000);

	if (ok && rd(bar + bhi + BHI_EXECENV) == 1) {
		sysmmu_setup_mode(1u, 0u);
		staged_fw_size = (img == WIFI_REGION_PHYS && wifi_reg) ? fw_size : 0;
		lynx_tlog("lynx_wifi: 3: WIFI FIRST LOADER (SBL) RUNNING (fw_size=%llu, deferring BHIe until M0 like Android)\n",
		    staged_fw_size);
		return true;
	}
	lynx_tlog("lynx_wifi: 3: BHI DOWNLOAD DID NOT COMPLETE\n");
	return false;
}

static bool
lynx_wifi_step3(void)
{
	vm_offset_t buf;
	uint64_t phys = 0, fw_size = 0;

	if (!announce(3, "the S2MPU and the System MMU opened, the WLAN domain released, then the SBL over BHI")) {
		return false;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 3: no link: nothing is done\n");
		return false;
	}
	buf = sbl_buffer(&phys, &fw_size);
	if (buf == 0) {
		return false;
	}
	dma_gates_on();
	s2mpu_open();
	sysmmu_identity();
	wlaon_pwr_ctrl();               /* release the WLAN domain before the doorbell (the v7 finding) */
	return bhi_download(phys, fw_size);
}

/* ---- step 4: the MHI context arrays and the RESET -> READY transition ---- */

/*
 * Every MHI context -- channel, event, command -- is the same shape (struct mhi_chan_ctxt /
 * mhi_event_ctxt / mhi_cmd_ctxt in common.h): three 32-bit words, then four 64-bit ring words
 * (base, len, read ptr, write ptr), all accessed as 32-bit words on WCOMB uncached memory: 44 bytes.
 */
struct mhi_ctxt { volatile uint32_t w[11]; };
struct mhi_tre  { volatile uint32_t w[4]; };   /* ptr_lo, ptr_hi, dw0, dw1 */
#define MHI_CTX_SIZE    sizeof(struct mhi_ctxt)
#define MHI_TRE_SIZE    sizeof(struct mhi_tre)

#define MHI_CMD_ELEMS   32u
#define MHI_ER0_ELEMS   32u
#define MHI_ER1_ELEMS   256u
#define MHI_IPCR_ELEMS  64u
#define MHI_IPCR_BUFLEN 8192u
#define MHI_CH_IPCR_TX  20u
#define MHI_CH_IPCR_RX  21u

#define MHI_ER_TYPE_VALID       1u
#define MHI_CH_STATE_ENABLED    1u
#define MHI_CH_TYPE_OUTBOUND    1u
#define MHI_CH_TYPE_INBOUND     2u
#define MHI_DB_BRST_DISABLE     2u
#define MHI_STATE_M0            2u
#define MHI_CMD_START_CHAN      18u
#define MHI_PKT_TRANSFER        2u
#define MHI_PKT_STATE_CHANGE    0x20u
#define MHI_PKT_CMD_COMP        0x21u
#define MHI_PKT_TX_EVENT        0x22u
#define MHI_PKT_EE_EVENT        0x40u
#define MHI_EV_CC_SUCCESS       1u
#define MHI_EV_CC_EOT           2u
#define MHI_EV_CC_OVERFLOW      3u
#define MHI_EV_CC_EOB           4u
#define MHI_EV_CC_OOB           5u
#define MHI_EV_CC_DB_MODE       6u
#define PCIE_SOC_WAKE_REG       0x3004u

static struct {
	struct mhi_ctxt *chan_ctxt, *er_ctxt, *cmd_ctxt;
	uint64_t chan_pa, er_pa, cmd_pa;
	uint32_t nch, ner;
	struct mhi_tre *er0_ring, *er1_ring, *er2_ring, *cmd_ring, *ch20_ring, *ch21_ring;
	uint64_t er0_pa, er1_pa, er2_pa, cmd_ring_pa, ch20_pa, ch21_pa;
	uint32_t er0_rp, er0_wp, er1_rp, er1_wp, cmd_wp;
	uint32_t ch20_rp, ch20_wp, ch21_rp, ch21_wp;
	uint8_t *tx_buf_va, *rx_buf_va;
	uint64_t tx_buf_pa, rx_buf_pa;
	uint32_t chdb_off, erdb_off;
	bool ready;
	bool m0;
	volatile bool up;
	volatile bool link_wanted;
	volatile bool link_runs;
} mhi;

static LCK_GRP_DECLARE(lynx_wifi_lck_grp, "lynx-wifi");
static LCK_MTX_DECLARE(mhi_tx_lock, &lynx_wifi_lck_grp);
static LCK_MTX_DECLARE(qrtr_lock, &lynx_wifi_lck_grp);
static LCK_MTX_DECLARE(qrtr_calling, &lynx_wifi_lck_grp);

static bool wifi_quiet = true;

static inline void
mhi_ctxt_set64(volatile uint32_t *w, unsigned idx, uint64_t v)
{
	w[idx] = (uint32_t)v;
	w[idx + 1] = (uint32_t)(v >> 32);
}

static inline uint64_t
mhi_ctxt_get64(const volatile uint32_t *w, unsigned idx)
{
	return ((uint64_t)w[idx + 1] << 32) | w[idx];
}

static inline void
mhi_tre_set(struct mhi_tre *t, uint64_t ptr, uint32_t dw0, uint32_t dw1)
{
	t->w[0] = (uint32_t)ptr;
	t->w[1] = (uint32_t)(ptr >> 32);
	t->w[2] = dw0;
	t->w[3] = dw1;
}

static inline void
mhi_db_wr(vm_offset_t reg_base, uint64_t val)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(reg_base + 4u, (uint32_t)(val >> 32));
	wr(reg_base + 0u, (uint32_t)val);
}

static void
mhi_zero_wcomb(void *dst, size_t len)
{
	volatile uint64_t *p = (volatile uint64_t *)dst;

	for (size_t i = 0; i < len / 8u; i++) {
		p[i] = 0;
	}
}

static void
mhi_copy_to_wcomb(void *dst, const void *src, size_t len)
{
	volatile uint8_t *d = (volatile uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;
	size_t i = 0;

	while (i + 4u <= len) {
		uint32_t v;
		memcpy(&v, s + i, 4);
		*(volatile uint32_t *)(d + i) = v;
		i += 4u;
	}
	while (i < len) {
		d[i] = s[i];
		i++;
	}
}

static void
mhi_copy_from_wcomb(void *dst, const void *src, size_t len)
{
	uint8_t *d = (uint8_t *)dst;
	const volatile uint8_t *s = (const volatile uint8_t *)src;
	size_t i = 0;

	while (i + 4u <= len) {
		uint32_t v = *(const volatile uint32_t *)(s + i);
		memcpy(d + i, &v, 4);
		i += 4u;
	}
	while (i < len) {
		d[i] = s[i];
		i++;
	}
}

static void *
mhi_alloc_wcomb(size_t size, uint64_t *pa_out)
{
	static uint32_t pool_off = 0x1000000u;  /* 0xfb800000..0xfbbfffff (4 MiB inside wifi_region, < 4 GiB) */
	size_t aligned = round_page(size);

	if (wifi_reg && pool_off + aligned <= WIFI_REGION_SIZE) {
		vm_offset_t va = wifi_reg + pool_off;
		uint64_t pa = WIFI_REGION_PHYS + pool_off;

		pool_off += (uint32_t)aligned;
		mhi_zero_wcomb((void *)va, aligned);
		__asm__ volatile ("dsb sy" ::: "memory");
		*pa_out = pa;
		return (void *)va;
	}
	return NULL;
}

static void
lynx_wifi_step4(void)
{
	vm_offset_t bar = bar0;
	uint32_t cfg, nch, ner, use_er;

	if (!announce(4, "the MHI contexts and the RESET -> READY transition")) {
		return;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 4: no link: nothing is done\n");
		return;
	}
	/* Step 4a: In SBL, MHISTATUS is already READY (0x101); only reset if not READY (exact Linux flow) */
	if ((rd(bar + MHISTATUS) & MHISTATUS_READY) == 0) {
		wr(bar + MHICTRL, MHICTRL_RESET);
		if (!wait_for(bar + MHICTRL, MHICTRL_RESET, 0, 1000)) {
			lynx_tlog("lynx_wifi: 4: the chip did not clear MHI Reset (MHICTRL 0x%x)\n", rd(bar + MHICTRL));
			return;
		}
		if (!wait_for(bar + MHISTATUS, MHISTATUS_READY, MHISTATUS_READY, 2000)) {
			lynx_tlog("lynx_wifi: 4: the chip did not enter MHI Ready (MHISTATUS 0x%x)\n", rd(bar + MHISTATUS));
			return;
		}
	}
	cfg = rd(bar + MHICFG);
	nch = cfg & 0xffu;
	ner = (cfg >> 16) & 0xffu;
	lynx_tlog("lynx_wifi: 4: MHICFG 0x%x: %u channels, %u event rings; CHDBOFF 0x%x ERDBOFF 0x%x\n",
	    cfg, nch, ner, rd(bar + CHDBOFF), rd(bar + ERDBOFF));
	if (nch <= MHI_CH_IPCR_RX || ner < 3) {
		lynx_tlog("lynx_wifi: 4: insufficient channels (%u) or event rings (%u)\n", nch, ner);
		return;
	}
	use_er = 3u;
	mhi.nch = nch;
	mhi.ner = use_er;
	mhi.chan_ctxt = mhi_alloc_wcomb(nch * MHI_CTX_SIZE, &mhi.chan_pa);
	mhi.er_ctxt = mhi_alloc_wcomb(use_er * MHI_CTX_SIZE, &mhi.er_pa);
	mhi.cmd_ctxt = mhi_alloc_wcomb(MHI_CTX_SIZE, &mhi.cmd_pa);
	mhi.er0_ring = mhi_alloc_wcomb(MHI_ER0_ELEMS * MHI_TRE_SIZE, &mhi.er0_pa);
	mhi.er1_ring = mhi_alloc_wcomb(MHI_ER1_ELEMS * MHI_TRE_SIZE, &mhi.er1_pa);
	mhi.er2_ring = mhi_alloc_wcomb(MHI_ER0_ELEMS * MHI_TRE_SIZE, &mhi.er2_pa);
	mhi.cmd_ring = mhi_alloc_wcomb(MHI_CMD_ELEMS * MHI_TRE_SIZE, &mhi.cmd_ring_pa);
	mhi.ch20_ring = mhi_alloc_wcomb(MHI_IPCR_ELEMS * MHI_TRE_SIZE, &mhi.ch20_pa);
	mhi.ch21_ring = mhi_alloc_wcomb(MHI_IPCR_ELEMS * MHI_TRE_SIZE, &mhi.ch21_pa);
	mhi.tx_buf_va = mhi_alloc_wcomb(MHI_IPCR_ELEMS * MHI_IPCR_BUFLEN, &mhi.tx_buf_pa);
	mhi.rx_buf_va = mhi_alloc_wcomb(MHI_IPCR_ELEMS * MHI_IPCR_BUFLEN, &mhi.rx_buf_pa);
	if (!mhi.chan_ctxt || !mhi.er_ctxt || !mhi.cmd_ctxt || !mhi.er0_ring || !mhi.er1_ring ||
	    !mhi.er2_ring || !mhi.cmd_ring || !mhi.ch20_ring || !mhi.ch21_ring || !mhi.tx_buf_va || !mhi.rx_buf_va) {
		lynx_tlog("lynx_wifi: 4: no memory in wifi_region for MHI contexts/rings\n");
		return;
	}

	mhi.er_ctxt[0].w[0] = 0;
	mhi.er_ctxt[0].w[1] = MHI_ER_TYPE_VALID;
	mhi.er_ctxt[0].w[2] = 1u;               /* ER0: ctrl msivec=1 */
	mhi_ctxt_set64(mhi.er_ctxt[0].w, 3, mhi.er0_pa);
	mhi_ctxt_set64(mhi.er_ctxt[0].w, 5, MHI_ER0_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.er_ctxt[0].w, 7, mhi.er0_pa);
	mhi_ctxt_set64(mhi.er_ctxt[0].w, 9, mhi.er0_pa + (uint64_t)(MHI_ER0_ELEMS - 1u) * MHI_TRE_SIZE);

	mhi.er_ctxt[1].w[0] = 0;
	mhi.er_ctxt[1].w[1] = MHI_ER_TYPE_VALID;
	mhi.er_ctxt[1].w[2] = 2u;               /* ER1: data/IPCR msivec=2 */
	mhi_ctxt_set64(mhi.er_ctxt[1].w, 3, mhi.er1_pa);
	mhi_ctxt_set64(mhi.er_ctxt[1].w, 5, MHI_ER1_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.er_ctxt[1].w, 7, mhi.er1_pa);
	mhi_ctxt_set64(mhi.er_ctxt[1].w, 9, mhi.er1_pa + (uint64_t)(MHI_ER1_ELEMS - 1u) * MHI_TRE_SIZE);

	mhi.er_ctxt[2].w[0] = 0;
	mhi.er_ctxt[2].w[1] = MHI_ER_TYPE_VALID;
	mhi.er_ctxt[2].w[2] = 1u;               /* ER2: misc msivec=1 (like Android) */
	mhi_ctxt_set64(mhi.er_ctxt[2].w, 3, mhi.er2_pa);
	mhi_ctxt_set64(mhi.er_ctxt[2].w, 5, MHI_ER0_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.er_ctxt[2].w, 7, mhi.er2_pa);
	mhi_ctxt_set64(mhi.er_ctxt[2].w, 9, mhi.er2_pa + (uint64_t)(MHI_ER0_ELEMS - 1u) * MHI_TRE_SIZE);

	mhi_ctxt_set64(mhi.cmd_ctxt->w, 3, mhi.cmd_ring_pa);
	mhi_ctxt_set64(mhi.cmd_ctxt->w, 5, MHI_CMD_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.cmd_ctxt->w, 7, mhi.cmd_ring_pa);
	mhi_ctxt_set64(mhi.cmd_ctxt->w, 9, mhi.cmd_ring_pa);

	/* Channels start DISABLED in SBL (mhi_init_dev_ctxt); enabled right before START_CHAN in AMSS */
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[0] = (MHI_DB_BRST_DISABLE << 8);
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[1] = MHI_CH_TYPE_OUTBOUND;
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[2] = 1u;

	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[0] = (MHI_DB_BRST_DISABLE << 8);
	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[1] = MHI_CH_TYPE_INBOUND;
	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[2] = 1u;
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Step 4b: mhi_init_mmio() in READY (exact Linux order!) */
	wr(bar + CCABAP_LOWER, (uint32_t)mhi.chan_pa);
	wr(bar + CCABAP_HIGHER, (uint32_t)(mhi.chan_pa >> 32));
	wr(bar + ECABAP_LOWER, (uint32_t)mhi.er_pa);
	wr(bar + ECABAP_HIGHER, (uint32_t)(mhi.er_pa >> 32));
	wr(bar + CRCBAP_LOWER, (uint32_t)mhi.cmd_pa);
	wr(bar + CRCBAP_HIGHER, (uint32_t)(mhi.cmd_pa >> 32));
	wr(bar + MHICFG, (cfg & 0x0000ffffu) | (use_er << 16));
	wr(bar + MHICTRLBASE_LOWER, 0);
	wr(bar + MHICTRLBASE_HIGHER, 0);
	wr(bar + MHICTRLLIMIT_LOWER, 0xffffffffu);
	wr(bar + MHICTRLLIMIT_HIGHER, 0xfu);
	wr(bar + MHIDATABASE_LOWER, 0);
	wr(bar + MHIDATABASE_HIGHER, 0);
	wr(bar + MHIDATALIMIT_LOWER, 0xffffffffu);
	wr(bar + MHIDATALIMIT_HIGHER, 0xfu);
	mhi.chdb_off = rd(bar + CHDBOFF);
	mhi.erdb_off = rd(bar + ERDBOFF);
	mhi_db_wr(bar + mhi.chdb_off + 127u * 8u, 0ull);        /* WAKE_DB = 0 (mhi_init_mmio) */
	mhi.ready = true;
	lynx_tlog("lynx_wifi: 4: THE CHIP IS IN MHI READY (MHISTATUS 0x%x, MHICTRL 0x%x, chan=0x%llx er=0x%llx)\n",
	    rd(bar + MHISTATUS), rd(bar + MHICTRL), mhi.chan_pa, mhi.er_pa);
}

/* ---- step 5: MHI M0, IPCR channels 20/21, and QRTR over MHI ---- */

#define HAKIOS_QRTR_MAX         8192u
#define QRTR_US                 1u
#define QRTR_CONTROL            0xfffffffeu
#define QRTR_FIRST_PORT         0x4000u
enum { QRTR_DATA = 1, QRTR_HELLO = 2, QRTR_BYE = 3, QRTR_NEW_SERVER = 4, QRTR_DEL_SERVER = 5, QRTR_DEL_CLIENT = 6, QRTR_RESUME_TX = 7 };

struct qrtr_header {
	uint32_t version, type, from_node, from_port, confirm, size, to_node, to_port;
};
struct qrtr_control {
	uint32_t command;
	uint32_t words[4];
};
struct hakios_qrtr_port {
	uint32_t number;
	hakios_qrtr_receive_t receive;
	hakios_qrtr_server_t server;
	void *context;
	struct {
		uint32_t service, instance;
		bool asked;
		bool fresh;
	} lookups[4];
};

static struct hakios_qrtr_port qrtr_ports[16];
static struct {
	uint32_t service, instance, node, port;
	bool there;
} qrtr_servers[64];
static uint32_t qrtr_peer, qrtr_next_port = QRTR_FIRST_PORT, qrtr_in, qrtr_out, qrtr_hellos;
static thread_t link_thread_is;

static void
sleep_ms(unsigned ms)
{
	struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * 1000000L };

	msleep(&mhi, NULL, PZERO, "lynx-wifi", &ts);
}

static bool
qrtr_matches(uint32_t service, uint32_t instance, unsigned s)
{
	return qrtr_servers[s].there && qrtr_servers[s].service == service &&
	    (instance == 0 || qrtr_servers[s].instance == instance);
}

static int
mhi_ipcr_send(const void *buf, uint32_t len)
{
	uint64_t until = now_ms() + 2000;
	uint32_t wp, next_wp;

	if (!mhi.up || len == 0 || len > MHI_IPCR_BUFLEN) {
		return len > MHI_IPCR_BUFLEN ? EMSGSIZE : ENXIO;
	}
	lck_mtx_lock(&mhi_tx_lock);
	for (;;) {
		wp = mhi.ch20_wp;
		next_wp = (wp + 1u) % MHI_IPCR_ELEMS;
		if (next_wp != mhi.ch20_rp) {
			break;
		}
		if (now_ms() >= until || !mhi.up) {
			lck_mtx_unlock(&mhi_tx_lock);
			return EBUSY;
		}
		lck_mtx_unlock(&mhi_tx_lock);
		sleep_ms(1);
		lck_mtx_lock(&mhi_tx_lock);
	}
	mhi_copy_to_wcomb(mhi.tx_buf_va + wp * MHI_IPCR_BUFLEN, buf, len);
	__asm__ volatile ("dsb sy" ::: "memory");
	mhi_tre_set(&mhi.ch20_ring[wp], mhi.tx_buf_pa + (uint64_t)wp * MHI_IPCR_BUFLEN,
	    len & 0xffffu, (MHI_PKT_TRANSFER << 16) | (1u << 9));
	mhi.ch20_wp = next_wp;
	uint64_t db_pa = mhi.ch20_pa + (uint64_t)next_wp * MHI_TRE_SIZE;
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 9, db_pa);
	mhi_db_wr(bar0 + mhi.chdb_off + MHI_CH_IPCR_TX * 8u, db_pa);
	lck_mtx_unlock(&mhi_tx_lock);
	return 0;
}

static int
qrtr_out_packet(uint32_t type, uint32_t from_port, uint32_t to_node, uint32_t to_port, const void *data, uint32_t length)
{
	uint32_t padded = (length + 3u) & ~3u;
	struct qrtr_header *packet;
	int error;

	if (length == 0 || length > HAKIOS_QRTR_MAX || sizeof(*packet) + padded > MHI_IPCR_BUFLEN) {
		return EMSGSIZE;
	}
	packet = kalloc_data(sizeof(*packet) + padded, Z_WAITOK | Z_ZERO);
	if (packet == NULL) {
		return ENOMEM;
	}
	packet->version = 1;
	packet->type = type;
	packet->from_node = QRTR_US;
	packet->from_port = from_port;
	packet->size = length;
	packet->to_node = to_node;
	packet->to_port = to_port;
	memcpy(packet + 1, data, length);
	error = mhi_ipcr_send(packet, (uint32_t)sizeof(*packet) + padded);
	kfree_data(packet, sizeof(*packet) + padded);
	qrtr_out += (error == 0);
	return error;
}

static void
qrtr_tell(uint32_t service, uint32_t instance, uint32_t node, uint32_t port, bool arrived)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server = NULL;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number != 0 && qrtr_ports[p].lookups[l].asked && !qrtr_ports[p].lookups[l].fresh &&
			    qrtr_ports[p].lookups[l].service == service &&
			    (qrtr_ports[p].lookups[l].instance == 0 || qrtr_ports[p].lookups[l].instance == instance)) {
				server = qrtr_ports[p].server;
			}
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			if (server != NULL) {
				server(context, arrived, service, instance & 0xffu, instance >> 8, node, port);
			}
		}
	}
}

static void
qrtr_control(const struct qrtr_header *header, const struct qrtr_control *control)
{
	struct qrtr_control hello = { .command = QRTR_HELLO };
	int found = -1, error;

	switch (control->command) {
	case QRTR_HELLO:
		if (qrtr_hellos++ != 0) {
			break;
		}
		error = qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, header->from_node, QRTR_CONTROL, &hello, sizeof(hello));
		lynx_tlog("lynx_wifi: qrtr: HELLO from node %u; reply: %s\n", header->from_node,
		    error == 0 ? "SENT" : "FAILED");
		break;
	case QRTR_NEW_SERVER:
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == control->words[2] &&
			    qrtr_servers[i].port == control->words[3]) {
				found = (int)i;
				break;
			}
			if (!qrtr_servers[i].there && found < 0) {
				found = (int)i;
			}
		}
		if (found >= 0) {
			qrtr_servers[found].there = true;
			qrtr_servers[found].service = control->words[0];
			qrtr_servers[found].instance = control->words[1];
			qrtr_servers[found].node = control->words[2];
			qrtr_servers[found].port = control->words[3];
		}
		lck_mtx_unlock(&qrtr_lock);
		lynx_tlog("lynx_wifi: qrtr: service %u (%#x) ver %u inst %u at node %u port %u\n", control->words[0],
		    control->words[0], control->words[1] & 0xffu, control->words[1] >> 8, control->words[2], control->words[3]);
		qrtr_tell(control->words[0], control->words[1], control->words[2], control->words[3], true);
		break;
	case QRTR_DEL_SERVER:
	case QRTR_BYE:
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			bool gone;

			lck_mtx_lock(&qrtr_lock);
			gone = qrtr_servers[i].there && (control->command == QRTR_BYE ? qrtr_servers[i].node == header->from_node :
			    qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]);
			qrtr_servers[i].there = qrtr_servers[i].there && !gone;
			lck_mtx_unlock(&qrtr_lock);
			if (gone) {
				qrtr_tell(qrtr_servers[i].service, qrtr_servers[i].instance, qrtr_servers[i].node,
				    qrtr_servers[i].port, false);
			}
		}
		break;
	default:
		break;
	}
}

static void
qrtr_input(const uint8_t *data, uint32_t length)
{
	struct qrtr_header header;
	hakios_qrtr_receive_t receive = NULL;
	void *context = NULL;
	uint32_t at;

	static unsigned qrtr_rx_logged = 0;

	if (qrtr_rx_logged < 16u) {
		uint32_t w0 = 0, w1 = 0, w2 = 0, w3 = 0;
		if (length >= 4) memcpy(&w0, data, 4);
		if (length >= 8) memcpy(&w1, data + 4, 4);
		if (length >= 12) memcpy(&w2, data + 8, 4);
		if (length >= 16) memcpy(&w3, data + 12, 4);
		lynx_tlog("lynx_wifi: qrtr_in #%u len=%u w0..3=%08x %08x %08x %08x\n",
		    qrtr_rx_logged++, length, w0, w1, w2, w3);
	}
	if (length >= sizeof(header) && data[0] == 1) {
		memcpy(&header, data, sizeof(header));
		at = sizeof(header);
	} else if (length >= 16 && data[0] == 3) {
		bzero(&header, sizeof(header));
		header.type = data[1];
		header.confirm = data[2] & 1u;
		memcpy(&header.size, data + 4, 4);
		header.from_node = (uint32_t)(data[8] | (data[9] << 8));
		header.from_port = (uint32_t)(data[10] | (data[11] << 8));
		header.to_node = (uint32_t)(data[12] | (data[13] << 8));
		header.to_port = (uint32_t)(data[14] | (data[15] << 8));
		header.from_port = header.from_port == 0xfffeu ? QRTR_CONTROL : header.from_port;
		header.to_port = header.to_port == 0xfffeu ? QRTR_CONTROL : header.to_port;
		at = 16u + data[3];
	} else {
		return;
	}
	if (header.size == 0 || header.size > length || at > length - header.size) {
		return;
	}
	qrtr_in++;
	if (qrtr_peer == 0) {
		qrtr_peer = header.from_node;
	}
	if (header.type == QRTR_RESUME_TX) {
		return;
	}
	if (header.confirm) {
		struct qrtr_control resume = { .command = QRTR_RESUME_TX, .words = { header.to_node, header.to_port } };

		qrtr_out_packet(QRTR_RESUME_TX, header.to_port, header.from_node, header.from_port, &resume, sizeof(resume));
	}
	if (header.to_port == QRTR_CONTROL) {
		struct qrtr_control control = { 0 };

		memcpy(&control, data + at, header.size < sizeof(control) ? header.size : sizeof(control));
		qrtr_control(&header, &control);
		return;
	}
	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		if (qrtr_ports[p].number == header.to_port && header.type == QRTR_DATA) {
			receive = qrtr_ports[p].receive;
			context = qrtr_ports[p].context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	if (receive != NULL) {
		receive(context, header.from_node, header.from_port, data + at, header.size);
	}
}

static void
qrtr_fresh(void)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server;
			uint32_t service, instance;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number == 0 || !qrtr_ports[p].lookups[l].fresh) {
				lck_mtx_unlock(&qrtr_lock);
				continue;
			}
			qrtr_ports[p].lookups[l].fresh = false;
			server = qrtr_ports[p].server;
			service = qrtr_ports[p].lookups[l].service;
			instance = qrtr_ports[p].lookups[l].instance;
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]) && server != NULL; i++) {
				if (qrtr_matches(service, instance, i)) {
					server(context, true, qrtr_servers[i].service, qrtr_servers[i].instance & 0xffu,
					    qrtr_servers[i].instance >> 8, qrtr_servers[i].node, qrtr_servers[i].port);
				}
			}
		}
	}
}

static struct hakios_qrtr_port *
lynx_qrtr_open(hakios_qrtr_receive_t receive, hakios_qrtr_server_t server, void *context)
{
	struct hakios_qrtr_port *port = NULL;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]) && port == NULL; p++) {
		if (qrtr_ports[p].number == 0) {
			port = &qrtr_ports[p];
			bzero(port, sizeof(*port));
			port->number = qrtr_next_port++;
			port->receive = receive;
			port->server = server;
			port->context = context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return port;
}

static int
lynx_qrtr_send(struct hakios_qrtr_port *port, uint32_t node, uint32_t to, const void *data, size_t length)
{
	if (port == NULL || port->number == 0 || length > HAKIOS_QRTR_MAX) {
		return EINVAL;
	}
	return qrtr_out_packet(QRTR_DATA, port->number, node, to, data, (uint32_t)length);
}

static int
lynx_qrtr_lookup(struct hakios_qrtr_port *port, uint32_t service, uint32_t version, uint32_t instance)
{
	int error = ENOSPC;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned l = 0; l < 4 && error != 0 && port != NULL && port->number != 0; l++) {
		if (!port->lookups[l].asked) {
			port->lookups[l].service = service;
			port->lookups[l].instance = instance != 0 ? (version & 0xffu) | (instance << 8) : 0;
			port->lookups[l].asked = true;
			port->lookups[l].fresh = true;
			error = 0;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return error;
}

static void
lynx_qrtr_close(struct hakios_qrtr_port *port)
{
	struct qrtr_control gone = { .command = QRTR_DEL_CLIENT, .words = { QRTR_US, port ? port->number : 0 } };
	bool outside = current_thread() != link_thread_is;

	if (port == NULL || port->number == 0) {
		return;
	}
	if (qrtr_peer != 0 && mhi.up) {
		qrtr_out_packet(QRTR_DEL_CLIENT, QRTR_CONTROL, qrtr_peer, QRTR_CONTROL, &gone, sizeof(gone));
	}
	if (outside) {
		lck_mtx_lock(&qrtr_calling);
	}
	lck_mtx_lock(&qrtr_lock);
	bzero(port, sizeof(*port));
	lck_mtx_unlock(&qrtr_lock);
	if (outside) {
		lck_mtx_unlock(&qrtr_calling);
	}
}

static const struct hakios_qrtr_ops lynx_qrtr_ops = {
	.open = lynx_qrtr_open,
	.send = lynx_qrtr_send,
	.lookup = lynx_qrtr_lookup,
	.close = lynx_qrtr_close,
};

static unsigned
mhi_poll_er0(int *cmd_cc_out)
{
	uint64_t rp_pa = mhi_ctxt_get64(mhi.er_ctxt[0].w, 7);
	uint32_t dev_rp = (uint32_t)((rp_pa - mhi.er0_pa) / MHI_TRE_SIZE);
	unsigned count = 0;

	if (rp_pa < mhi.er0_pa || dev_rp >= MHI_ER0_ELEMS) {
		return 0;
	}
	while (mhi.er0_rp != dev_rp) {
		struct mhi_tre *ev = &mhi.er0_ring[mhi.er0_rp];
		uint32_t dw0 = ev->w[2], dw1 = ev->w[3];
		uint32_t type = (dw1 >> 16) & 0xffu;
		uint32_t code = (dw0 >> 24) & 0xffu;

		if (type == MHI_PKT_CMD_COMP && cmd_cc_out != NULL) {
			*cmd_cc_out = (int)code;
		} else if (type == MHI_PKT_STATE_CHANGE || type == MHI_PKT_EE_EVENT) {
			lynx_tlog("lynx_wifi: MHI ev0 type 0x%x val 0x%x\n", type, code);
			if (type == MHI_PKT_STATE_CHANGE && code == 0xffu) {
				vm_offset_t bhi = rd(bar0 + BHIOFF), bhie = rd(bar0 + BHIEOFF);
				uint32_t rxst = 0;
				lynx_tlog("lynx_wifi: SYS_ERR diag: smmu INT=0x%x VA=0x%x INFO0=0x%x INFO1=0x%x s2f=0x%x MHISTATUS=0x%x\n",
				    rd(sysmmu + SYSMMU_INT_STATUS), rd(sysmmu + SYSMMU_FAULT_VA_LOW),
				    rd(sysmmu + 0x1014u), rd(sysmmu + 0x1018u),
				    rd(s2mpu + S2MPU_FAULT_STATUS), rd(bar0 + MHISTATUS));
				lynx_tlog("lynx_wifi: SYS_ERR BHI: EXECENV=0x%x STATUS=0x%x ERRCODE=0x%x DBG1..3=0x%x 0x%x 0x%x RXVECST=0x%x WAKE=0x%x\n",
				    rd(bar0 + bhi + BHI_EXECENV), rd(bar0 + bhi + BHI_STATUS),
				    rd(bar0 + bhi + BHI_ERRCODE), rd(bar0 + bhi + BHI_ERRDBG1),
				    rd(bar0 + bhi + BHI_ERRDBG2), rd(bar0 + bhi + BHI_ERRDBG3),
				    rd(bar0 + bhie + 0x78u), rd(bar0 + PCIE_SOC_WAKE_REG));
				for (unsigned ms = 0; ms < 2500; ms += 10) {
					rxst = rd(bar0 + bhie + 0x78u);
					if ((rxst >> 30) == 2u) {
						break;
					}
					sleep_ms(10);
				}
				lynx_tlog("lynx_wifi: SYS_ERR RDDM after wait: EXECENV=0x%x RXVECST=0x%x w0..3=%08x %08x %08x %08x\n",
				    rd(bar0 + bhi + BHI_EXECENV), rxst,
				    wifi_reg ? rd(wifi_reg + 0x600000u) : 0, wifi_reg ? rd(wifi_reg + 0x600004u) : 0,
				    wifi_reg ? rd(wifi_reg + 0x600008u) : 0, wifi_reg ? rd(wifi_reg + 0x60000cu) : 0);
				if (wifi_reg && (rxst >> 30) == 2u) {
					/* Scan 4.5 MiB RDDM dump at +0x600000 for Qualcomm SFR / Fatal / ASSERT strings */
					const volatile uint8_t *p = (const volatile uint8_t *)(wifi_reg + 0x600000u);
					unsigned found = 0;
					for (uint32_t off = 0; off + 16u < 0x480000u && found < 6u; off++) {
						uint8_t c0 = p[off];
						if ((c0 == 'F' && p[off+1] == 'a' && p[off+2] == 't' && p[off+3] == 'a' && p[off+4] == 'l') ||
						    (c0 == 'A' && p[off+1] == 'S' && p[off+2] == 'S' && p[off+3] == 'E' && p[off+4] == 'R' && p[off+5] == 'T') ||
						    (c0 == 'W' && p[off+1] == 'D' && p[off+2] == 'O' && p[off+3] == 'G') ||
						    (c0 == 'E' && p[off+1] == 'X' && p[off+2] == 'C' && p[off+3] == 'E' && p[off+4] == 'P') ||
						    (c0 == 'Q' && p[off+1] == 'C' && p[off+2] == '_' && p[off+3] == 'I' && p[off+4] == 'M')) {
							char msg[160];
							uint32_t start = off > 16u ? off - 16u : 0u;
							unsigned k = 0;
							for (; k < sizeof(msg) - 1u && start + k < 0x480000u; k++) {
								uint8_t ch = p[start + k];
								msg[k] = (ch >= 0x20 && ch < 0x7f) ? (char)ch : '.';
							}
							msg[k] = 0;
							lynx_tlog("lynx_wifi: RDDM[%u] @0x%x: %s\n", found++, off, msg);
							off += 128u;
						}
					}
				}
			}
		}
		mhi.er0_rp = (mhi.er0_rp + 1u) % MHI_ER0_ELEMS;
		mhi.er0_wp = (mhi.er0_wp + 1u) % MHI_ER0_ELEMS;
		mhi_ctxt_set64(mhi.er_ctxt[0].w, 9, mhi.er0_pa + (uint64_t)mhi.er0_wp * MHI_TRE_SIZE);
		count++;
	}
	if (count) {
		mhi_db_wr(bar0 + mhi.erdb_off + 0u, mhi.er0_pa + (uint64_t)mhi.er0_wp * MHI_TRE_SIZE);
	}
	return count;
}

static unsigned
mhi_poll_er1(void)
{
	uint64_t rp_pa = mhi_ctxt_get64(mhi.er_ctxt[1].w, 7);
	uint32_t dev_rp = (uint32_t)((rp_pa - mhi.er1_pa) / MHI_TRE_SIZE);
	unsigned count = 0;

	if (!mhi.er1_ring || rp_pa < mhi.er1_pa || dev_rp >= MHI_ER1_ELEMS) {
		return 0;
	}
	static unsigned er1_logged = 0;
	while (mhi.er1_rp != dev_rp) {
		struct mhi_tre *ev = &mhi.er1_ring[mhi.er1_rp];
		uint64_t ev_ptr = ((uint64_t)ev->w[1] << 32) | ev->w[0];
		uint32_t dw0 = ev->w[2], dw1 = ev->w[3];
		uint32_t type = (dw1 >> 16) & 0xffu;
		uint32_t chid = (dw1 >> 24) & 0xffu;
		uint32_t code = (dw0 >> 24) & 0xffu;
		uint16_t xlen = (uint16_t)(dw0 & 0xffffu);

		if (er1_logged < 24u) {
			lynx_tlog("lynx_wifi: MHI er1 #%u type=0x%x ch=%u cc=%u len=%u ptr=0x%llx\n",
			    er1_logged++, type, chid, code, xlen, ev_ptr);
		}

		if (type == MHI_PKT_TX_EVENT && chid == MHI_CH_IPCR_TX) {
			if (code == MHI_EV_CC_OOB || code == MHI_EV_CC_DB_MODE) {
				lck_mtx_lock(&mhi_tx_lock);
				if (mhi.ch20_wp != mhi.ch20_rp) {
					mhi_db_wr(bar0 + mhi.chdb_off + MHI_CH_IPCR_TX * 8u,
					    mhi.ch20_pa + (uint64_t)mhi.ch20_wp * MHI_TRE_SIZE);
				}
				lck_mtx_unlock(&mhi_tx_lock);
			} else if (ev_ptr >= mhi.ch20_pa && ev_ptr < mhi.ch20_pa + MHI_IPCR_ELEMS * MHI_TRE_SIZE) {
				uint32_t slot = (uint32_t)((ev_ptr - mhi.ch20_pa) / MHI_TRE_SIZE);
				lck_mtx_lock(&mhi_tx_lock);
				mhi.ch20_rp = (slot + 1u) % MHI_IPCR_ELEMS;
				lck_mtx_unlock(&mhi_tx_lock);
			}
		} else if (type == MHI_PKT_TX_EVENT && chid == MHI_CH_IPCR_RX) {
			if (code == MHI_EV_CC_OOB || code == MHI_EV_CC_DB_MODE) {
				if (mhi.ch21_wp != mhi.ch21_rp) {
					mhi_db_wr(bar0 + mhi.chdb_off + MHI_CH_IPCR_RX * 8u,
					    mhi.ch21_pa + (uint64_t)mhi.ch21_wp * MHI_TRE_SIZE);
				}
			} else if (ev_ptr >= mhi.ch21_pa && ev_ptr < mhi.ch21_pa + MHI_IPCR_ELEMS * MHI_TRE_SIZE) {
				uint32_t end_slot = (uint32_t)((ev_ptr - mhi.ch21_pa) / MHI_TRE_SIZE);
				uint32_t target_rp = (end_slot + 1u) % MHI_IPCR_ELEMS;
				bool posted = false;

				while (mhi.ch21_rp != target_rp) {
					uint32_t idx = mhi.ch21_rp;
					uint64_t buf_pa = ((uint64_t)mhi.ch21_ring[idx].w[1] << 32) | mhi.ch21_ring[idx].w[0];
					uint32_t buf_slot = (uint32_t)((buf_pa - mhi.rx_buf_pa) / MHI_IPCR_BUFLEN);
					uint16_t rx_len = (idx == end_slot) ? xlen : MHI_IPCR_BUFLEN;

					if (buf_slot < MHI_IPCR_ELEMS) {
						if (rx_len > 0 && rx_len <= MHI_IPCR_BUFLEN) {
							static uint8_t rx_bounce[MHI_IPCR_BUFLEN];

							lck_mtx_lock(&qrtr_calling);
							mhi_copy_from_wcomb(rx_bounce, mhi.rx_buf_va + buf_slot * MHI_IPCR_BUFLEN, rx_len);
							qrtr_input(rx_bounce, rx_len);
							lck_mtx_unlock(&qrtr_calling);
						}
						mhi_tre_set(&mhi.ch21_ring[mhi.ch21_wp], buf_pa, MHI_IPCR_BUFLEN,
						    (MHI_PKT_TRANSFER << 16) | (1u << 9));
						mhi.ch21_wp = (mhi.ch21_wp + 1u) % MHI_IPCR_ELEMS;
						posted = true;
					}
					mhi.ch21_rp = (idx + 1u) % MHI_IPCR_ELEMS;
				}
				if (posted) {
					uint64_t db_pa = mhi.ch21_pa + (uint64_t)mhi.ch21_wp * MHI_TRE_SIZE;
					mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 9, db_pa);
					mhi_db_wr(bar0 + mhi.chdb_off + MHI_CH_IPCR_RX * 8u, db_pa);
				}
			}
		}
		mhi.er1_rp = (mhi.er1_rp + 1u) % MHI_ER1_ELEMS;
		mhi.er1_wp = (mhi.er1_wp + 1u) % MHI_ER1_ELEMS;
		mhi_ctxt_set64(mhi.er_ctxt[1].w, 9, mhi.er1_pa + (uint64_t)mhi.er1_wp * MHI_TRE_SIZE);
		count++;
	}
	if (count) {
		mhi_db_wr(bar0 + mhi.erdb_off + 8u, mhi.er1_pa + (uint64_t)mhi.er1_wp * MHI_TRE_SIZE);
	}
	return count;
}

static bool
mhi_start_channel(uint32_t chid)
{
	uint32_t slot = mhi.cmd_wp;
	uint64_t db_pa, until;
	int cc = -1;

	mhi_tre_set(&mhi.cmd_ring[slot], 0, 0, (chid << 24) | (MHI_CMD_START_CHAN << 16));
	mhi.cmd_wp = (slot + 1u) % MHI_CMD_ELEMS;
	db_pa = mhi.cmd_ring_pa + (uint64_t)mhi.cmd_wp * MHI_TRE_SIZE;
	mhi_ctxt_set64(mhi.cmd_ctxt->w, 9, db_pa);
	mhi_db_wr(bar0 + CRDB_LOWER, db_pa);
	until = now_ms() + 2000;
	while (now_ms() < until) {
		mhi_poll_er0(&cc);
		if (cc >= 0) {
			lynx_tlog("lynx_wifi: 5: MHI start chan %u -> completion %d\n", chid, cc);
			return cc == MHI_EV_CC_SUCCESS;
		}
		sleep_ms(2);
	}
	lynx_tlog("lynx_wifi: 5: MHI start chan %u timed out\n", chid);
	return false;
}

static void
mhi_link_thread(__unused void *param, __unused wait_result_t result)
{
	uint64_t started = now_ms();
	bool nudged = false;
	uint32_t diag_n = 0;

	link_thread_is = current_thread();
	mhi.link_runs = true;
	while (mhi.link_wanted) {
		unsigned did = 0;

		did += mhi_poll_er0(NULL);
		did += mhi_poll_er1();
		if (!nudged && qrtr_hellos == 0 && now_ms() - started > 500) {
			struct qrtr_control hello = { .command = QRTR_HELLO };

			nudged = true;
			qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, 0xffffffffu, QRTR_CONTROL, &hello, sizeof(hello));
			lynx_tlog("lynx_wifi: qrtr: sent initial broadcast HELLO (ch20_pa=0x%llx ch21_pa=0x%llx er1_pa=0x%llx)\n",
			    mhi.ch20_pa, mhi.ch21_pa, mhi.er1_pa);
		}
		if (qrtr_in == 0 && ((diag_n == 0 && now_ms() - started > 1500) || (diag_n == 1 && now_ms() - started > 4000))) {
			diag_n++;
			lynx_tlog("lynx_wifi: mhi diag #%u: MHISTATUS=0x%x EXECENV=0x%x WAKE=0x%x ER0 rp=0x%llx wp=0x%llx ER1 rp=0x%llx wp=0x%llx\n",
			    diag_n, rd(bar0 + MHISTATUS), rd(bar0 + rd(bar0 + BHIOFF) + BHI_EXECENV), rd(bar0 + PCIE_SOC_WAKE_REG),
			    mhi_ctxt_get64(mhi.er_ctxt[0].w, 7), mhi_ctxt_get64(mhi.er_ctxt[0].w, 9),
			    mhi_ctxt_get64(mhi.er_ctxt[1].w, 7), mhi_ctxt_get64(mhi.er_ctxt[1].w, 9));
			lynx_tlog("lynx_wifi: mhi diag #%u: CH20 cfg=0x%x rp=0x%llx wp=0x%llx | CH21 cfg=0x%x rp=0x%llx wp=0x%llx | smmu CTRL=0x%x INT=0x%x VA=0x%x s2f=0x%x\n",
			    diag_n, mhi.chan_ctxt[MHI_CH_IPCR_TX].w[0], mhi_ctxt_get64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 7),
			    mhi_ctxt_get64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 9),
			    mhi.chan_ctxt[MHI_CH_IPCR_RX].w[0], mhi_ctxt_get64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 7),
			    mhi_ctxt_get64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 9),
			    rd(sysmmu + SYSMMU_CTRL), rd(sysmmu + SYSMMU_INT_STATUS), rd(sysmmu + SYSMMU_FAULT_VA_LOW),
			    rd(s2mpu + S2MPU_FAULT_STATUS));
		}
		lck_mtx_lock(&qrtr_calling);
		qrtr_fresh();
		lck_mtx_unlock(&qrtr_calling);
		if (did == 0) {
			sleep_ms((now_ms() - started < 15000ull) ? 1 : 50);
		}
	}
	link_thread_is = NULL;
	mhi.link_runs = false;
	thread_terminate(current_thread());
}

static void
lynx_wifi_step5(void)
{
	vm_offset_t bar = bar0;
	uint64_t er0_db, er1_db, er2_db;
	thread_t thread;

	if (!announce(5, "MHI M0, IPCR channels 20/21, and QRTR")) {
		return;
	}
	if (!link_up || !mhi.ready || mhi.ner < 3) {
		lynx_tlog("lynx_wifi: 5: MHI not ready (link=%d ready=%d ner=%u)\n", link_up, mhi.ready, mhi.ner);
		return;
	}
	wr(bar + PCIE_SOC_WAKE_REG, 1u);
	(void)rd(bar + PCIE_SOC_WAKE_REG);

	mhi.er0_rp = 0;
	mhi.er0_wp = MHI_ER0_ELEMS - 1u;
	er0_db = mhi.er0_pa + (uint64_t)mhi.er0_wp * MHI_TRE_SIZE;

	mhi.er1_rp = 0;
	mhi.er1_wp = MHI_ER1_ELEMS - 1u;
	er1_db = mhi.er1_pa + (uint64_t)mhi.er1_wp * MHI_TRE_SIZE;

	er2_db = mhi.er2_pa + (uint64_t)(MHI_ER0_ELEMS - 1u) * MHI_TRE_SIZE;

	/* Assert WAKE_DB and transition READY -> M0 */
	mhi_db_wr(bar + mhi.chdb_off + 127u * 8u, 1ull);
	wr(bar + MHICTRL, (rd(bar + MHICTRL) & ~MHICTRL_MHISTATE_MASK) | (MHI_STATE_M0 << 8));
	if (!wait_for(bar + MHISTATUS, MHICTRL_MHISTATE_MASK, MHI_STATE_M0 << 8, 2000)) {
		lynx_tlog("lynx_wifi: 5: chip did not enter M0 (MHISTATUS 0x%x)\n", rd(bar + MHISTATUS));
		return;
	}
	mhi.m0 = true;
	mhi.chdb_off = rd(bar + CHDBOFF);
	mhi.erdb_off = rd(bar + ERDBOFF);
	/* Ring ER0, ER1, ER2 doorbells in M0 */
	mhi_db_wr(bar + mhi.erdb_off + 0u, er0_db);
	mhi_db_wr(bar + mhi.erdb_off + 8u, er1_db);
	mhi_db_wr(bar + mhi.erdb_off + 16u, er2_db);
	lynx_tlog("lynx_wifi: 5: chip is in M0 (MHISTATUS 0x%x, EXECENV 0x%x, CHDB 0x%x ERDB 0x%x)\n",
	    rd(bar + MHISTATUS), rd(bar + rd(bar + BHIOFF) + BHI_EXECENV), mhi.chdb_off, mhi.erdb_off);
	sleep_ms(20);
	mhi_poll_er0(NULL);

	/* Now load AMSS via BHIe while in M0+SBL (exact Android sequence: SBL+M0 -> BHIe -> AMSS!) */
	{
		vm_offset_t bhi = rd(bar + BHIOFF), bhie = rd(bar + BHIEOFF);
		if (rd(bar + bhi + BHI_EXECENV) == 1 && staged_fw_size > SBL_SIZE && wifi_reg && bhie && bhie < 0x100000 && !(bhie & 3)) {
			volatile uint64_t *tbl = (volatile uint64_t *)(wifi_reg + 0xc00000u);
			uint64_t tbl_pa = WIFI_REGION_PHYS + 0xc00000u;
			uint32_t at = 0, n = 0, vst = 0xffffffffu, lastv = 0xfffffffeu;
			uint64_t until;

			while (at < staged_fw_size && n < 32) {
				uint32_t seg = (uint32_t)(staged_fw_size - at);
				if (seg > SBL_SIZE)
					seg = SBL_SIZE;
				tbl[2 * n] = WIFI_REGION_PHYS + at;
				tbl[2 * n + 1] = seg;
				at += seg;
				n++;
			}
			__asm__ volatile ("dsb sy" ::: "memory");
			wr(bar + bhie + 0x30, (uint32_t)(tbl_pa >> 32));
			wr(bar + bhie + 0x2c, (uint32_t)tbl_pa);
			wr(bar + bhie + 0x34, n * 16u);
			wr(bar + bhie + 0x3c, 0x1234568u);
			lynx_tlog("lynx_wifi: 5: BHIe doorbell rung in M0 (%u segs, tbl 0x%llx)\n", n, tbl_pa);
			until = now_ms() + 6000ull;
			while (now_ms() < until) {
				uint32_t ee = rd(bar + bhi + BHI_EXECENV);
				vst = rd(bar + bhie + 0x44);
				mhi_poll_er0(NULL);
				if (vst != lastv) {
					lynx_tlog("lynx_wifi: 5: BHIe TXVECSTATUS 0x%x EXECENV 0x%x\n", vst, ee);
					lastv = vst;
				}
				if (ee == 2) {
					break;
				}
				if ((vst >> 30) == 3) {
					break;
				}
				sleep_ms(2);
			}
			sleep_ms(20);
			mhi_poll_er0(NULL);
			lynx_tlog("lynx_wifi: 5: post-BHIe MHISTATUS 0x%x EXECENV 0x%x CHDB 0x%x ERDB 0x%x\n",
			    rd(bar + MHISTATUS), rd(bar + bhi + BHI_EXECENV), rd(bar + CHDBOFF), rd(bar + ERDBOFF));
			/* Arm BHIE_RXVEC (RDDM 4.5 MiB) at +0x600000 (0xfae00000..0xfb27ffff), leaving amss20.bin at +0 intact for dlpager */
			if (rd(bar + bhi + BHI_EXECENV) == 2) {
				volatile uint64_t *rtbl = (volatile uint64_t *)(wifi_reg + 0xc01000u);
				uint64_t rtbl_pa = WIFI_REGION_PHYS + 0xc01000u;
				for (uint32_t i = 0; i < 9u; i++) {
					rtbl[2 * i] = WIFI_REGION_PHYS + 0x600000ull + (uint64_t)i * SBL_SIZE;
					rtbl[2 * i + 1] = SBL_SIZE;
				}
				mhi_zero_wcomb((void *)(wifi_reg + 0x600000u), 64u);
				__asm__ volatile ("dsb sy" ::: "memory");
				wr(bar + bhie + 0x64u, (uint32_t)(rtbl_pa >> 32));
				wr(bar + bhie + 0x60u, (uint32_t)rtbl_pa);
				wr(bar + bhie + 0x68u, 9u * 16u);
				wr(bar + bhie + 0x70u, 0x1234569u);
				lynx_tlog("lynx_wifi: 5: BHIE_RXVEC (RDDM 4.5 MiB at 0x%llx) armed at 0x%llx\n",
				    WIFI_REGION_PHYS + 0x600000ull, rtbl_pa);
			}
		}
	}

	/* Enable IPCR channels 20/21 now that AMSS is running (exact mhi_init_chan_ctxt order) */
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[0] = MHI_CH_STATE_ENABLED | (MHI_DB_BRST_DISABLE << 8);
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[1] = MHI_CH_TYPE_OUTBOUND;
	mhi.chan_ctxt[MHI_CH_IPCR_TX].w[2] = 1u;
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 3, mhi.ch20_pa);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 5, MHI_IPCR_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 7, mhi.ch20_pa);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_TX].w, 9, mhi.ch20_pa);

	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[0] = MHI_CH_STATE_ENABLED | (MHI_DB_BRST_DISABLE << 8);
	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[1] = MHI_CH_TYPE_INBOUND;
	mhi.chan_ctxt[MHI_CH_IPCR_RX].w[2] = 1u;
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 3, mhi.ch21_pa);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 5, MHI_IPCR_ELEMS * MHI_TRE_SIZE);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 7, mhi.ch21_pa);
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 9, mhi.ch21_pa);
	__asm__ volatile ("dsb sy" ::: "memory");

	if (!mhi_start_channel(MHI_CH_IPCR_TX) || !mhi_start_channel(MHI_CH_IPCR_RX)) {
		return;
	}
	for (uint32_t i = 0; i < MHI_IPCR_ELEMS - 1u; i++) {
		mhi_tre_set(&mhi.ch21_ring[i], mhi.rx_buf_pa + (uint64_t)i * MHI_IPCR_BUFLEN,
		    MHI_IPCR_BUFLEN, (MHI_PKT_TRANSFER << 16) | (1u << 9));
	}
	mhi.ch21_rp = 0;
	mhi.ch21_wp = MHI_IPCR_ELEMS - 1u;
	mhi_ctxt_set64(mhi.chan_ctxt[MHI_CH_IPCR_RX].w, 9, mhi.ch21_pa + (uint64_t)mhi.ch21_wp * MHI_TRE_SIZE);
	mhi_db_wr(bar + mhi.chdb_off + MHI_CH_IPCR_RX * 8u, mhi.ch21_pa + (uint64_t)mhi.ch21_wp * MHI_TRE_SIZE);

	mhi.up = true;
	mhi.link_wanted = true;
	hakios_qmi_set_transport(&lynx_qrtr_ops);
	if (kernel_thread_start(mhi_link_thread, NULL, &thread) != KERN_SUCCESS) {
		mhi.up = false;
		mhi.link_wanted = false;
		lynx_tlog("lynx_wifi: 5: failed to start MHI QRTR poll thread\n");
		return;
	}
	thread_set_thread_name(thread, "lynx-mhi-qrtr");
	thread_deallocate(thread);
	lynx_tlog("lynx_wifi: 5: MHI IPCR + QRTR IS UP; starting ath11k\n");
	lynx_tlog("lynx_wifi: 5: hakios_lx_start() returned %d\n", hakios_lx_start());
}

/* ---- exports to hakios.lx.c and hakios.sta.c ---- */

void
hakios_wifi_say(const char *format, ...)
{
	char line[320];
	va_list ap;

	if (wifi_quiet) {
		return;
	}
	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	lynx_tlog("%s", line);
}

int
hakios_wifi_tell(const char *format, ...)
{
	char line[320];
	va_list ap;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	lynx_tlog("%s", line);
	return 0;
}

uint32_t
hakios_wifi_option(const char *name)
{
	static const struct {
		const char *name;
		uint32_t value;
	} stands_for[] = {
		{ "wifi_lx", 2 }, { "wifi_smmu", 2 }, { "wifi_station", 1 },
		{ "wifi_keep", 1 }, { "wifi_ba", 1 }, { "wifi_wide", 1 },
	};
	uint32_t value = 0;

	if (strcmp(name, "wifi_quiet") == 0) {
		if (PE_parse_boot_argn("wifi_quiet", &value, sizeof(value))) {
			return value;
		}
		return wifi_quiet;
	}
	if (PE_parse_boot_argn(name, &value, sizeof(value))) {
		return value;
	}
	for (unsigned i = 0; steps >= 5 && i < sizeof(stands_for) / sizeof(stands_for[0]); i++) {
		if (strcmp(name, stands_for[i].name) == 0) {
			return stands_for[i].value;
		}
	}
	return 0;
}

bool
hakios_wifi_pci_bar(uint64_t *physical, uint64_t *size)
{
	*physical = BAR0;
	*size = BAR0_SIZE;
	return true;
}

bool
hakios_wifi_radio_window(uint64_t *physical, uint64_t *size)
{
	return hakios_wifi_pci_bar(physical, size);
}

const uint8_t *
hakios_wifi_file(const char *name, uint64_t *size)
{
	return hakios_image_file("fw", name, size, NULL);
}

bool
hakios_wifi_radio_map(uint64_t physical, uint64_t size, unsigned long long *address)
{
	static uint32_t next_iova_mb = 0xc00u;  /* 0xc0000000..0xefffffff (< 4 GiB 32-bit IOVA via SysMMU) */

	if (wifi_reg && sysmmu && physical >= 0x100000000ull) {
		uint64_t pa_base = physical & ~0xfffffull;
		uint64_t pa_off = physical & 0xfffffull;
		uint32_t n_mb = (uint32_t)(((pa_off + size) + 0xfffffull) >> 20);
		uint32_t iova_mb = next_iova_mb;
		vm_offset_t tbl_va = wifi_reg + 0xe00000u;

		if (iova_mb + n_mb > 0xf00u) {
			lynx_tlog("lynx_wifi: radio_map out of <4GiB IOVA space (want %u MiB)\n", n_mb);
			return false;
		}
		for (uint32_t k = 0; k < n_mb; k++) {
			uint64_t sec_pa = pa_base + ((uint64_t)k << 20);
			uint32_t pte = (uint32_t)((sec_pa >> 4) & 0xffff0000u) | SYSMMU_SECT;
			*(volatile uint32_t *)(tbl_va + 4u * (iova_mb + k)) = pte;
			*(volatile uint32_t *)(wifi_reg + 0xe40000u + 4u * (iova_mb + k)) = pte;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		wr(sysmmu + 0x8010u, 1u);       /* flush VID 0 TLB */
		wr(sysmmu + 0x9010u, 1u);       /* flush VID 1 TLB */
		__asm__ volatile ("dsb sy" ::: "memory");
		next_iova_mb += n_mb;
		*address = ((uint64_t)iova_mb << 20) | pa_off;
		lynx_tlog("lynx_wifi: radio_map PA 0x%llx (%llu KiB) -> IOVA 0x%llx (%u MiB sections)\n",
		    physical, (unsigned long long)(size >> 10), *address, n_mb);
		return true;
	}
	*address = physical;
	return true;
}

bool
hakios_wifi_radio_msi(__unused unsigned long long *address, __unused uint32_t *data, __unused uint32_t *first_spi)
{
	return false;                           /* polling mode first */
}

bool
hakios_wifi_dsp_is_up(void)
{
	return mhi.up;
}

const uint8_t *
hakios_wifi_driver_file(const char *name, uint64_t *size)
{
	static const char *const files[][2] = {
		{ "board.bin", "bdwlan.elf" },
		{ "regdb.bin", "regdb.bin" },
		{ "m3.bin", "m3.bin" },
	};
	static struct {
		const uint8_t *data;
		uint64_t size;
	} cached[3];
	const char *last = strrchr(name, '/');

	last = last == NULL ? name : last + 1;
	for (unsigned i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
		if (strcmp(last, files[i][0]) == 0) {
			const uint8_t *data = hakios_image_file("fw", files[i][1], size, NULL);
			if (data != NULL) {
				return data;
			}
			if (cached[i].data == NULL) {
				cached[i].data = lynx_wifi_fw_disk(files[i][1], &cached[i].size, true);
			}
			if (cached[i].data != NULL) {
				*size = cached[i].size;
				return cached[i].data;
			}
			return NULL;
		}
	}
	return NULL;
}

bool
hakios_wifi_radio_address(uint8_t *address)
{
	char text[32] = "";
	uint8_t bytes[6];
	unsigned count = 0, digits = 0, value = 0;
	bool good = true;

	if (!PE_parse_boot_arg_str("wifi_mac", text, sizeof(text)) || text[0] == 0) {
		static const uint8_t fallback[6] = { 0x02, 0x4c, 0x59, 0x4e, 0x57, 0x01 };

		memcpy(address, fallback, 6);
		return true;
	}
	for (const char *c = text;; c++) {
		int d = (*c >= '0' && *c <= '9') ? *c - '0' :
		    (*c >= 'a' && *c <= 'f') ? *c - 'a' + 10 :
		    (*c >= 'A' && *c <= 'F') ? *c - 'A' + 10 : -1;

		if (d >= 0 && digits < 2) {
			value = (value << 4) | (unsigned)d;
			digits++;
		} else if ((*c == ':' || *c == 0) && digits != 0 && count < 6) {
			bytes[count++] = (uint8_t)value;
			digits = value = 0;
		} else {
			good = false;
		}
		if (*c == 0 || !good) {
			break;
		}
	}
	good = good && count == 6 && !(bytes[0] & 1u) && (bytes[0] | bytes[1] | bytes[2] | bytes[3] | bytes[4] | bytes[5]) != 0;
	if (!good) {
		static const uint8_t fallback[6] = { 0x02, 0x4c, 0x59, 0x4e, 0x57, 0x01 };

		memcpy(address, fallback, 6);
		return true;
	}
	memcpy(address, bytes, 6);
	return true;
}

bool
hakios_wifi_network(uint8_t *name, unsigned *name_length, uint8_t *passphrase, unsigned *passphrase_length)
{
	uint64_t size = 0;
	const uint8_t *file = hakios_image_file("fw", "network", &size, NULL);
	const uint8_t *end, *line;
	unsigned lengths[2] = { 0, 0 }, sizes[2] = { *name_length, *passphrase_length };
	uint8_t *where[2] = { name, passphrase };

	if (file == NULL) {
		return false;
	}
	end = file + size;
	line = file;
	for (unsigned n = 0; n < 2 && line < end; n++) {
		const uint8_t *stop = line;

		while (stop < end && *stop != '\n') {
			stop++;
		}
		lengths[n] = (unsigned)(stop - line) - (stop > line && stop[-1] == '\r' ? 1u : 0u);
		if (lengths[n] > sizes[n]) {
			lengths[n] = 0;
		} else {
			memcpy(where[n], line, lengths[n]);
		}
		line = stop + 1;
	}
	if (lengths[0] == 0 || lengths[1] < 8 || lengths[1] > 63) {
		return false;
	}
	*name_length = lengths[0];
	*passphrase_length = lengths[1];
	return true;
}

/* ---- off again, in the reverse order, only what was turned on ---- */
static void
lynx_wifi_teardown(void)
{
	uint32_t v;

	mhi.up = false;
	mhi.link_wanted = false;
	for (unsigned ms = 0; ms < 500 && mhi.link_runs; ms++) {
		sleep_ms(1);
	}
	if (!link_up) {
		return;
	}
	lynx_tlog("lynx_wifi: the chip and the link are switched back off\n");
	rmw(cfg + 0x04, 0x6u, 0);                       /* memory space, bus master off */
	wr(atu + 0x200 + 0x04, 0);                      /* outbound viewport off */
	rmw(gph2 + 4, 1u << 0, 0);                      /* PERST low */
	wr(elbi + PCIE_APP_LTSSM_ENABLE, 0);
	v = rd(elbi + PCIE_SOFT_RESET);
	v &= ~SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, v);
	delay(20);
	v |= SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, v);
	phy_all_pwrdn();
	rmw(gph2 + 4, 1u << 4, 0);                      /* WLAN_EN low */
	delay(5000);
	rmw(gph2 + 4, 1u << 5, 0);                      /* buck low */
	/* the state step 1 found, put back */
	wr(gph2 + 8, saved_pud);
	wr(gph2, saved_con);
	rmw(gph2 + 4, 0x33u, saved_dat & 0x33u);
	if (saved_bypassed) {
		smc_priv_reg(PMU + 0x3ec4, 0x1, 0x0);   /* the PHY isolation back on, as ABL had it */
	}
	wr(cmu + 0x800, saved_opt);
	link_up = false;
}

static void
lynx_wifi_run(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t keep = 0;

	elbi = ml_io_map(ELBI, MAP_SIZE);
	ia = ml_io_map(IA, MAP_SIZE);
	phy = ml_io_map(PHY, MAP_SIZE);
	dbi = ml_io_map(DBI, MAP_SIZE);
	dbi2 = ml_io_map(DBI + 0x100000u, 0x1000u);
	atu = ml_io_map(DBI + ATU0, MAP_SIZE);
	pcs = ml_io_map(PCS, MAP_SIZE);
	cmu = ml_io_map(CMU, MAP_SIZE);
	cmutop = ml_io_map(CMUTOP, MAP_SIZE);
	pmu = ml_io_map(PMU, MAP_SIZE);
	gph2 = ml_io_map(GPH2, MAP_SIZE);
	s2mpu = ml_io_map(S2MPU, MAP_SIZE);
	sysmmu = ml_io_map(SYSMMU, MAP_SIZE);
	sysreg = ml_io_map(0x14420000ull, 0x2000u);
	cfg = ml_io_map(CFG, CFG_SIZE);
	bar0 = ml_io_map(BAR0, BAR0_SIZE);
	acpm_mbox = ml_io_map(ACPM_MBOX, 0x1000);
	acpm_sram = ml_io_map(ACPM_SRAM, ACPM_SRAM_SIZE);
	if (!elbi || !ia || !phy || !dbi || !dbi2 || !atu || !pcs || !cmu || !cmutop || !pmu || !gph2 || !s2mpu || !sysmmu || !sysreg || !cfg || !bar0 ||
	    !acpm_mbox || !acpm_sram) {
		lynx_tlog("lynx_wifi: a block could not be mapped: nothing is done\n");
		return;
	}
	lynx_wifi_step1();
	lynx_wifi_step2();
	if (lynx_wifi_step3()) {
		lynx_wifi_step4();
		lynx_wifi_step5();
	} else if (steps >= 4 && link_up) {
		lynx_tlog("lynx_wifi: firmware startup incomplete; skipping MHI ring setup\n");
	}
	PE_parse_boot_argn("wifi_keep", &keep, sizeof(keep));
	if (!keep && steps < 5) {
		lynx_wifi_teardown();
	}
	lynx_wifi_bt_ready = 1;
	thread_wakeup((event_t)&lynx_wifi_bt_ready);
	thread_terminate(current_thread());
}

static void
lynx_wifi_call(thread_call_param_t which, __unused thread_call_param_t p1)
{
	(void)which;
	(void)p1;
	thread_t thread;

	if (kernel_thread_start(lynx_wifi_run, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
hakios_wifi_init(void)
{
	static thread_call_t start;
	uint32_t delay_s = 10, loud = 0;
	uint64_t deadline;

	if (!PE_parse_boot_argn("wifi", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	if (steps > 5) {
		steps = 5;
	}
	if (PE_parse_boot_argn("wifi_loud", &loud, sizeof(loud)) && loud) {
		wifi_quiet = false;
	} else if (PE_parse_boot_argn("wifi_quiet", &loud, sizeof(loud)) && loud == 0) {
		wifi_quiet = false;
	}
	if (steps >= 5) {
		hakios_lx_net_early();
	}
	PE_parse_boot_argn("wifi_delay", &delay_s, sizeof(delay_s));
	if (delay_s > 120) {
		delay_s = 120;
	}
	start = thread_call_allocate(lynx_wifi_call, NULL);
	clock_interval_to_deadline(delay_s, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(start, deadline);
}

void
hakios_wifi_quiesce(void)
{
	mhi.link_wanted = false;
	mhi.up = false;
}

void
hakios_wifi_stop(void)
{
	hakios_lx_stop();
	lynx_wifi_teardown();
}

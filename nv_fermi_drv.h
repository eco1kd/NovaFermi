/* SPDX-License-Identifier: GPL-2.0 */
#ifndef NV_FERMI_DRV_H
#define NV_FERMI_DRV_H

#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#ifndef NV_FERMI_HOST_TEST
#include <drm/drm_device.h>
#endif

#define DRV_NAME "nv_fermi_drv"
#define NV_FERMI_VERSION "1.0.2"

#define NV_VENDOR_ID_NVIDIA 0x10de

/* Supported PCI device ids (all GF108 based, chipset id 0xC1):
 *   0x0de1 - GeForce GT 430 (GF108)
 *   0x0f00 - GeForce GT 630 (GF108 variant; the GF119/GK107/GK208
 *            rebrands of the GT 630 use different chipsets and are NOT
 *            matched here) */
#define NV_DEVICE_ID_GT430 0x0de1
#define NV_DEVICE_ID_GT630 0x0f00
/* Kept for compatibility with earlier code/docs. */
#define NV_DEVICE_ID_GF108 NV_DEVICE_ID_GT430

#define NV_PMC_BOOT_0 0x000000

#define NV_CHIPSET_GF108 0xC1

#define NV_BOOT0_CHIPSET(boot0) (((boot0) >> 20) & 0x1ff)
#define NV_BOOT0_REVISION(boot0) ((boot0) & 0xff)

#define NV_DCB_SIGNATURE 0x4EDCBDCBu

/* Crystal reference on Fermi boards is 27 MHz. */
#define NV_FERMI_CRYSTAL_KHZ 27000

/* Register window.  1.0.2 adds the read-only clock monitor: the highest
 * register it reads is 0x1373f0 (memory clock source select, a 32-bit
 * access ends at 0x1373f4), so NV_BAR0_MIN_SIZE = 0x138000 still covers
 * every access.  The I2C engine touches the NV50-style I2C data registers
 * (0x00e138 + drive * 0x18) and the shared-pad mux (0x00e500 + share *
 * 0x50); the GPIO sensing registers (0x00e104, 0x00e108, 0x00e280,
 * 0x00e284), the fuse block (0x021000/0x021100/0x022400), the thermal
 * sensor (0x020008/0x02000c/0x020400) and the PWM controllers
 * (0x00e100..0x00e128, 0x00e28c) live far below this. */
#define NV_BAR0_MIN_SIZE 0x138000u

/* VBIOS source windows inside BAR0 and legacy physical shadow */
#define NV_PBUS_BAR0_WINDOW 0x001700u
#define NV_PFB_CSTATUS 0x10020cu
#define NV_PROM_VBIOS_OFFSET 0x300000u
#define NV_PROM_VBIOS_MAX_SIZE (256u * 1024u)
#define NV_PRAMIN_VBIOS_OFFSET 0x700000u
#define NV_LEGACY_VBIOS_PHYS 0x000c0000u
#define NV_LEGACY_VBIOS_SIZE 0x00010000u

/* ------------------------------------------------------------------ */
/*  VBIOS table limits                                                 */
/* ------------------------------------------------------------------ */
#define NV_MAX_I2C_ENTRIES 32
#define NV_MAX_GPIO_ENTRIES 64
#define NV_MAX_I2C_BUSES 10
#define NV_MAX_DISP_OUTPUTS 16
#define NV_MAX_DISP_CONNS 16
#define NV_MAX_PSTATES 32
/* Normalised voltage architecture limits.  Every VID value (0..255) and
 * every vmap entry (0..255) can be represented, so a VBIOS table is never
 * silently truncated: a table larger than the storage is rejected. */
#define NV_MAX_VMAP_ENTRIES 256
#define NV_MAX_VOLT_ENTRIES 256
/* Sanity bounds for voltages stored in uV (0.1 V .. 2.0 V).  Values
 * outside this window are treated as corrupted VBIOS data, not as real
 * voltages. */
#define NV_VOLT_UV_SANE_MIN 100000u
#define NV_VOLT_UV_SANE_MAX 2000000u

/* DCB I2C (CCB) access type, matches DCB 3.0 .. 4.0 type field */
enum nv_i2c_type {
	NV_I2C_NV04_BIT = 0x00,
	NV_I2C_NV4E_BIT = 0x04,
	NV_I2C_NVIO_BIT = 0x05,
	NV_I2C_NVIO_AUX = 0x06,
	NV_I2C_PMGR = 0x80, /* DCB 4.1+: encoded as port pair */
	NV_I2C_UNUSED = 0xff,
};

/* Well known DCB GPIO function ids (decoded from the GPIO table) */
enum nv_gpio_func {
	NV_GPIO_VID0 = 0x04,
	NV_GPIO_VID1 = 0x05,
	NV_GPIO_VID2 = 0x06,
	NV_GPIO_FAN = 0x09,
	NV_GPIO_VID3 = 0x1a,
	NV_GPIO_POWER_ALERT = 0x4c,
	NV_GPIO_VID4 = 0x73,
	NV_GPIO_VID5 = 0x74,
	NV_GPIO_VID6 = 0x75,
	NV_GPIO_VID7 = 0x76,
	NV_GPIO_VID_PWM = 0x81,
	NV_GPIO_LOGO_LED_PWM = 0x84,
	NV_GPIO_UNUSED = 0xff,
};

struct nv_dcb_header {
	u16 offset;
	u8 version;
	u8 header_len;
	u8 entry_count;
	u8 entry_len;
	u16 i2c_table_off;
	u16 gpio_table_off;
	u16 i2c_devices_table_off;
	u16 conn_table_off;
};

/* DCB 4.0 display output types (bits 3:0 of entry word 0) */
enum nv_dcb_output_type {
	NV_DCB_OUT_ANALOG = 0x0,
	NV_DCB_OUT_TV = 0x1,
	NV_DCB_OUT_TMDS = 0x2,
	NV_DCB_OUT_LVDS = 0x3,
	NV_DCB_OUT_DP = 0x6,
	NV_DCB_OUT_EOL = 0xe,
	NV_DCB_OUT_UNUSED = 0xf,
};

/* DCB connector table type codes (byte 0 of connector entry) */
enum nv_dcb_conn_type {
	NV_DCB_CONN_VGA = 0x00,
	NV_DCB_CONN_DVI_I = 0x30,
	NV_DCB_CONN_DVI_D = 0x31,
	NV_DCB_CONN_LVDS = 0x40,
	NV_DCB_CONN_LVDS_SPWG = 0x41,
	NV_DCB_CONN_DP = 0x46,
	NV_DCB_CONN_EDP = 0x47,
	NV_DCB_CONN_HDMI_C = 0x60,
	NV_DCB_CONN_HDMI_A = 0x61,
	NV_DCB_CONN_UNUSED = 0xff,
};

/* Decoded DCB display output entry (Phase 5b.1) */
struct nv_disp_output {
	u8 index;    /* DCB entry index */
	u8 type;     /* enum nv_dcb_output_type */
	u8 i2c_idx;  /* CCB table index for DDC */
	u8 heads;    /* head bitmask (bit 0 = Head 0, bit 1 = Head 1) */
	u8 conn_idx; /* index into DCB connector table */
	u8 or_mask;  /* output resource bitmask */
	u32 raw[2];
};

/* Decoded DCB connector table entry (Phase 5b.1) */
struct nv_disp_conn {
	u8 index;
	u8 type;     /* enum nv_dcb_conn_type */
	u32 raw;
};

/* GF108 VPLL fractional divider coefficients (Phase 5b.2) */
struct nv_vpll_coefs {
	u32 n;
	s32 fn;
	u32 m;
	u32 p;
	u32 actual_khz;
};

#define NV_DISP_MAX_HEADS 2
#define NV_DISP_MAX_DACS 3
#define NV_DISP_MAX_SORS 4

/* Decoded DCB I2C (CCB) entry */
struct nv_i2c_entry {
	u8 type;  /* enum nv_i2c_type */
	u8 drive; /* index into the NV50-style I2C register map */
	u8 sense;
	u8 share; /* 0xff = dedicated pad, otherwise shared (hybrid) pad id */
	u8 auxch;
	u8 raw[4];
};

/* Decoded DCB GPIO table entry */
struct nv_gpio_entry {
	u8 line;
	u8 func;
	u8 log[2];
	u8 param;
	bool open_drain; /* DCB 4.0/4.1 byte 3 bit 0 (info bit 24) */
};

/* Bit fields of a BIT (BIOS Information Table) token */
struct nv_bit_token {
	u8 id;
	u8 version;
	u16 length;
	u16 offset;
};

/* ------------------------------------------------------------------ */
/*  Phase 4 (1.0.2): PERF / PSTATE table                               */
/* ------------------------------------------------------------------ */

/* Clock domains named by the PERF table sub-entries */
enum nv_clk_domain {
	NV_CLK_HUBK06 = 0,
	NV_CLK_HUBK01,
	NV_CLK_COPY,
	NV_CLK_CORE,
	NV_CLK_ROP,
	NV_CLK_MEMORY,
	NV_CLK_VDEC,
	NV_CLK_PMU,
	NV_CLK_HUBK07,
	NV_CLK_DOMAIN_MAX,
};

/* How the raw PERF voltage byte is interpreted.  The raw VBIOS id is kept
 * untouched in nv_pstate.voltage_id; the reference kind says whether it
 * indexes the vmap table or is a voltage in 10 mV units.  Neither kind is a
 * physical VID. */
enum nv_volt_ref {
	NV_VOLT_REF_NONE = 0,
	NV_VOLT_REF_LEGACY_ID, /* PERF < 0x40, or no vmap: 10 mV units */
	NV_VOLT_REF_VMAP_ID,   /* PERF 0x40 byte indexes the vmap table */
};

struct nv_pstate {
	u8 pstate;
	u8 voltage_id; /* raw VBIOS voltage reference, never a physical VID */
	u8 volt_ref;   /* enum nv_volt_ref */
	/* PERF 4.0 (GF108) has no fan byte: the fan policy lives in the
	 * separate fan table (BIT 'P' + 0x58).  Only the legacy PERF layouts
	 * carry a fan mode in the entry itself. */
	bool has_fan_mode;
	u8 fan_mode;
	u8 pcie_code;
	bool uv_valid; /* uv/uv_min/uv_max resolved from VBIOS tables */
	u32 uv;        /* normalised target voltage, uV */
	u32 uv_min;    /* normalised range of this P-state, uV */
	u32 uv_max;
	int uv_error;  /* why the reference could not be resolved */
	u32 freq[NV_CLK_DOMAIN_MAX]; /* kHz, 0 = not present in table */
};

/* Decoded vmap table (Nouveau nvbios_vmap, versions 0x10/0x20) */
struct nv_vmap_entry {
	u8 mode;      /* version 0x20 only, 0 for 0x10 */
	u8 link;      /* linked vmap index, 0xff = none */
	u32 min_uv;
	u32 max_uv;
	s32 arg[6];
};

struct nv_vmap_table {
	bool present;
	u8 version;
	u8 hdr;
	u8 cnt;
	u8 len;
	u8 max0;
	u8 max1;
	u8 max2;
	struct nv_vmap_entry entries[NV_MAX_VMAP_ENTRIES];
	int entry_count;
	/* Non-zero when the VBIOS has a vmap table that could not be parsed.
	 * PERF references then stay unresolved: they are vmap indices and must
	 * not be reinterpreted as anything else. */
	int parse_error;
};

/* Decoded voltage table (Nouveau nvbios_volt, versions 0x12/0x20/0x30/
 * 0x40/0x50).  Entries map a physical VID to uV; this is the only place
 * where the VID <-> voltage relationship comes from. */
enum nv_volt_type {
	NV_VOLT_TYPE_NONE = 0,
	NV_VOLT_TYPE_GPIO,
	NV_VOLT_TYPE_PWM,
};

struct nv_volt_entry {
	u8 vid;
	u32 uv;
};

struct nv_volt_table {
	bool present;
	u8 version;
	u8 hdr;
	u8 cnt;
	u8 len;
	enum nv_volt_type type;
	bool ranged;
	u8 vidmask;
	bool vid_complete; /* every VID 0..vidmask has an exact uV point */
	u32 base_uv;
	/* The step is a SIGNED 16-bit field in the VBIOS (Nouveau:
	 * "s16 step"): a negative step means the voltage falls as the VID
	 * rises. */
	s32 step_uv;
	u32 min_uv;
	u32 max_uv;
	/* PWM control config (version 0x50, flag bit 0): parsed and reported,
	 * never written. */
	u32 pwm_freq_hz;
	u32 pwm_range_uv;
	/* GPIO control config for version 0x50 */
	bool gpio_ranged_flag;
	struct nv_volt_entry entries[NV_MAX_VOLT_ENTRIES];
	int entry_count;
};

/* Capability discovery (read-only view).  Nothing here is enabled just
 * because a table parsed; each boolean means the mechanism is fully
 * understood from the VBIOS/DCB data.  In 1.0.2 these flags describe what
 * the tables say; no voltage is ever written. */
struct nv_volt_caps {
	bool tables_parsed;
	bool table_present;
	enum nv_volt_type type;
	bool gpio_understood; /* every VID line has a DCB GPIO entry */
	bool pwm_understood;  /* PWM config parsed (never driven) */
	bool representable;   /* every P-state target is an exact table point */
	bool all_pstates_resolved;
	u8 vidmask;
	u32 min_uv;
	u32 max_uv;
	u32 pstate_min_uv;
	u32 pstate_max_uv;
	int error; /* first reason the voltage path is incomplete */
};

/* ------------------------------------------------------------------ */
/*  Phase 4 (1.0.2): clock monitor                                     */
/* ------------------------------------------------------------------ */

/* Engine clock indices of the GF100-style clock controller (the PERF table
 * numbers its sub-entries differently; clk.c maps between the two). */
enum nv_clk_engine {
	NV_CLK_ENG_CORE = 0x00,
	NV_CLK_ENG_ROP = 0x01,
	NV_CLK_ENG_HUBK07 = 0x02,
	NV_CLK_ENG_HUBK06 = 0x07,
	NV_CLK_ENG_HUBK01 = 0x08,
	NV_CLK_ENG_COPY = 0x09,
	NV_CLK_ENG_PMU = 0x0c,
	NV_CLK_ENG_VDEC = 0x0e,
};

/* Engine clock indices used by the hardware go up to 0x0e. */
#define NV_CLK_ENG_MAX 16
/* Engine PLL blocks 0x137000 .. 0x1370e0 (idx 0..7). */
#define NV_CLK_PLL_MAX 8

/* The monitor only checks that an already-enabled PLL reports its lock bit;
 * it never waits for a PLL it did not program.  A short bounded poll keeps a
 * sysfs read from stalling on a dead PLL. */
#define NV_CLK_PLL_LOCK_TIMEOUT_US 2000u

/* Live state of one engine clock domain (read-only). */
struct nv_clk_domain_status {
	u32 khz;          /* live frequency, 0 = not clocked */
	u8 path;          /* 0 = divider path, 1 = PLL path */
	u8 source;        /* dsrc bits 0..1: 0 crystal, 2 = 100 MHz, 3 = VCO */
	u8 pll_idx;       /* engine PLL index used, 0xff = none */
	bool pll_enabled;
	bool pll_locked;
	u32 divider;      /* effective divider (0 = output divider disabled) */
	u32 dsrc_raw;     /* 0x137160 + idx*4 */
	u32 ddiv_raw;     /* 0x1371d0 + idx*4 */
	u32 mdiv_raw;     /* 0x137250 + idx*4 */
};

struct nv_clk_status {
	u32 crystal_khz;
	u32 sppll_khz[2];
	bool sppll_enabled[2];
	u32 core_khz;
	u32 gpc_khz;       /* on GF108 the GPC domain is engine 0 (core) */
	u32 mem_khz;
	bool mem_pll_selected; /* 0x1373f0 bit1 */
	bool mpll_enabled;
	bool mpll_locked;
	u32 mpll_khz;
	u32 mem_src_raw;   /* 0x137300 */
	u32 mem_div_raw;   /* 0x137310 */
	u8 mem_source;     /* mem_src bits 0..1 */
	u32 mem_divider;   /* effective memory divider, 0 = disabled */
	struct nv_clk_domain_status eng[NV_CLK_ENG_MAX];
	bool pll_lock_timeout; /* an enabled PLL did not report lock in time */
};

/* ------------------------------------------------------------------ */
/*  Phase 4 (1.0.2): thermal monitor                                   */
/* ------------------------------------------------------------------ */

enum nv_therm_state {
	NV_THERM_OK = 0,
	NV_THERM_WARN,
	NV_THERM_CRITICAL,
	NV_THERM_ERROR, /* no usable reading */
};

struct nv_therm_status {
	bool fused;      /* fuse 0x1a8 says the sensor exists */
	bool ready;      /* sensor enabled and readable */
	bool valid;      /* temp_c holds a plausible reading */
	int temp_c;
	u32 last_raw;
	int last_error;  /* errno of the last failed read, 0 = none */
	u32 reads;
	u32 errors;
	int warn_c;      /* monitor thresholds, not hardware limits */
	int max_c;
	enum nv_therm_state state;
};

/* Decoded VBIOS fan table (BIT 'P' v2 + 0x58, version 0x10, or Fermi
 * thermal table fallback). */
struct nv_fan_table {
	bool present;
	u8 version;
	u8 type; /* 0 toggle, 1/2 PWM */
	u8 min_duty;
	u8 max_duty;
	u32 pwm_freq_hz;
};

/* ------------------------------------------------------------------ */
/*  Phase 4b: PPWR hardware busyness counters                          */
/* ------------------------------------------------------------------ */

enum nv_pmu_slot {
	NV_PMU_SLOT_GR = 0,
	NV_PMU_SLOT_FB,
	NV_PMU_SLOT_VDEC,
	NV_PMU_SLOT_CE,
	NV_PMU_SLOT_COUNT,
};

struct nv_pmu_busy {
	u8 pct[NV_PMU_SLOT_COUNT];
	u32 raw_ref;
	u32 raw_cnt[NV_PMU_SLOT_COUNT];
};

/* ------------------------------------------------------------------ */
/*  Phase 4 (1.0.2): hardware abstraction layer                        */
/* ------------------------------------------------------------------ */

/* One usable bit-banged I2C bus (also registered with the kernel I2C core) */
struct nv_i2c_bus {
	struct nv_fermi_priv *priv;
	int ccb_index;
	u8 drive;
	u8 share;
	u32 reg;  /* I2C data register */
	u32 data; /* shadow of the register value (bit0 SCL, bit1 SDA) */
	struct i2c_adapter adap;
	bool adapter_added;
	char name[24];
};

struct nv_fermi_priv;

/* The hardware abstraction layer.  Every hardware operation goes through
 * this table: the monitor code calls nv_hal_*(), and the register accessors
 * nv_rd32/nv_wr32/nv_mask32 dispatch to read32/write32/mask32.  There is no
 * direct-ioread fallback: a missing callback is a capability error
 * (-EOPNOTSUPP), never permission to touch GF108 BAR0.
 *
 * 1.0.2 is read-only.  The GF108 table implements the read operations and
 * the register accessors (the accessors are still needed by the I2C engine
 * and by the thermal sensor's read-support writes); set_clock, set_voltage
 * and set_fan are NULL, so any request is refused with -EOPNOTSUPP after
 * the write gate (see nv_hal_write_gate()). */
struct nv_hw_ops {
	const char *name;
	u32 (*read32)(struct nv_fermi_priv *priv, u32 reg);
	void (*write32)(struct nv_fermi_priv *priv, u32 reg, u32 val);
	void (*mask32)(struct nv_fermi_priv *priv, u32 reg, u32 mask, u32 val);
	int (*read_clock)(struct nv_fermi_priv *priv, u32 *core_khz,
			  u32 *mem_khz);
	u32 (*domain_khz)(struct nv_fermi_priv *priv, int dom);
	int (*domain_engine)(int dom);
	int (*clock_status)(struct nv_fermi_priv *priv,
			    struct nv_clk_status *out);
	int (*read_voltage)(struct nv_fermi_priv *priv, u32 *uv);
	int (*voltage_capabilities)(struct nv_fermi_priv *priv,
				    struct nv_volt_caps *out);
	int (*read_temperature)(struct nv_fermi_priv *priv, int *temp_c);
	int (*thermal_status)(struct nv_fermi_priv *priv,
			      struct nv_therm_status *out);
	/* State-changing operations: not implemented in 1.0.2 (NULL). */
	int (*set_clock)(struct nv_fermi_priv *priv, int dom, u32 target_khz,
			 u32 *actual_khz);
	int (*set_voltage)(struct nv_fermi_priv *priv, u32 uv);
	int (*set_fan)(struct nv_fermi_priv *priv, int percent);
};

struct nv_fermi_priv {
#ifndef NV_FERMI_HOST_TEST
	struct drm_device drm;
#endif
	bool drm_registered;

	struct pci_dev *pdev;
	void __iomem *bar0;
	resource_size_t bar0_len;
	void __iomem *bar1;
	resource_size_t bar1_len;
	bool bar1_requested;

	/* 1.0.2: the hardware abstraction layer and the monitor lock */
	const struct nv_hw_ops *hw;
	struct mutex mon_lock;

	u8 *vbios;
	size_t vbios_len;

	struct nv_dcb_header dcb;
	bool dcb_valid;

	/* Phase 3: decoding of the I2C/CCB and GPIO tables */
	struct nv_i2c_entry i2c_entries[NV_MAX_I2C_ENTRIES];
	int i2c_entry_count;
	int ccb_version;

	struct nv_gpio_entry gpio_entries[NV_MAX_GPIO_ENTRIES];
	int gpio_entry_count;
	int gpio_version;
	bool gpio_valid;

	/* Phase 3: I2C bit-bang engine state */
	struct nv_i2c_bus i2c_buses[NV_MAX_I2C_BUSES];
	int i2c_bus_count;
	struct mutex i2c_lock;
	u32 crystal_khz;
	bool i2c_ready;

	/* Phase 5b.1/5b.2: parsed DCB display outputs, connectors & PDISP state */
	struct nv_disp_output disp_outputs[NV_MAX_DISP_OUTPUTS];
	int disp_output_count;
	struct nv_disp_conn disp_conns[NV_MAX_DISP_CONNS];
	int disp_conn_count;
	bool disp_valid;
	bool disp_hw_saved;
	bool disp_hw_modified;
	bool disp_scanout_armed;
	u32 disp_scanout_w;
	u32 disp_scanout_h;
	u32 disp_scanout_pitch;
	u64 disp_scanout_off;
	u32 disp_boot_clk_khz[NV_DISP_MAX_HEADS];
	u8 disp_armed_dac_mask; /* bit d = DAC d attached to an active head */
	u8 disp_armed_sor_mask; /* bit s = SOR s attached to an active head */
	u32 disp_saved_vpll_ctrl[NV_DISP_MAX_HEADS];
	u32 disp_saved_vpll_coef[NV_DISP_MAX_HEADS];
	u32 disp_saved_vpll_cfg[NV_DISP_MAX_HEADS];
	u32 disp_saved_vpll_frac[NV_DISP_MAX_HEADS];
	u32 disp_saved_rgclk[NV_DISP_MAX_HEADS];
	u32 disp_saved_dac_clk[NV_DISP_MAX_DACS];
	u32 disp_saved_dac_pwr[NV_DISP_MAX_DACS];
	u32 disp_saved_sor_clk[NV_DISP_MAX_SORS];
	u32 disp_saved_sor_pwr[NV_DISP_MAX_SORS];

	/* Phase 4 (1.0.2): parsed PSTATE profiles */
	struct nv_pstate pstates[NV_MAX_PSTATES];
	int pstate_count;

	/* Phase 4b: boot clock register snapshot for rollback/restore */
	bool clk_saved;
	bool clk_modified;
	u32 clk_saved_ssel;
	u32 clk_saved_core_pll_ctrl;
	u32 clk_saved_core_pll_coef;
	u32 clk_saved_core_rsrc;
	u32 clk_saved_core_rdiv;
	u32 clk_saved_core_dsrc;
	u32 clk_saved_core_ddiv;
	u32 clk_saved_core_mdiv;
	u32 clk_saved_mem_sel;
	u32 clk_saved_mem_mux;
	u32 clk_saved_mem_src;
	u32 clk_saved_mem_div;
	u32 clk_saved_mpll_rsrc;
	u32 clk_saved_mpll_rdiv;
	u32 clk_saved_mpll_ctrl;
	u32 clk_saved_mpll_coef;
	u32 clk_saved_sppll0_ctrl;
	u32 clk_saved_sppll0_coef;
	u32 clk_saved_sppll1_ctrl;
	u32 clk_saved_sppll1_coef;

	/* Phase 4 (1.0.2): decoded VBIOS voltage tables */
	struct nv_vmap_table vmap;
	struct nv_volt_table volt_table;
	bool volt_tables_parsed;
	u8 vid_mask;
	bool volt_ready;
	bool volt_gpio_writable;
	bool volt_gpio_modified;
	u8 volt_saved_bank_mask;
	u32 volt_saved_bank_val[4];
	u32 volt_vid_bank_bits[4];
	int volt_saved_vid;
	/* Chip speedo value read from the fuse block (0x1cc); -1 = unknown. */
	int speedo;
	/* PWM voltage regulator (voltage table type PWM), read-only view */
	bool volt_is_pwm;
	int pwm_line;
	u32 pwm_ctrl;
	u32 pwm_bit;
	u32 pwm_idx;
	u32 pwm_divs;
	u32 pwm_lo_uv;
	u32 pwm_hi_uv;

	/* Phase 4 (1.0.2): thermal monitor & Phase 4b PWM fan control */
	bool therm_fused;
	bool therm_ready;
	int temp_c;
	u32 therm_last_raw;
	u32 therm_reads;
	u32 therm_errors;
	int therm_last_error;
	struct nv_fan_table fan_table;
	bool fan_pwm_valid;
	bool fan_pwm_inverted;
	bool fan_pwm_modified;
	u8 fan_pwm_line;
	u32 fan_pwm_ctrl;
	u32 fan_pwm_bit;
	u32 fan_pwm_idx;
	u32 fan_saved_e100;
	u32 fan_saved_ctrl;
	u32 fan_saved_divs;
	u32 fan_saved_duty;
	u32 fan_saved_gpio_reg;
	u32 fan_saved_gpio_val;

	/* Phase 4b: PPWR hardware busyness counters (0x10a504..0x10a54c) */
	bool pmu_ready;
	bool pmu_primed;
	u32 pmu_last_ref;
	u32 pmu_last_cnt[NV_PMU_SLOT_COUNT];

	/* Phase 5a: in-kernel auto governor (P-states + fan curve) */
	bool gov_inited;
	bool gov_enable;          /* module parameter gov_enable */
	bool gov_manual;          /* governor_mode == manual */
	bool gov_running;         /* work is armed and may write hardware */
	bool gov_thermal_throttle;
	struct delayed_work gov_work;
	u8 gov_ids[NV_MAX_PSTATES]; /* P-state ids sorted by core clock, ascending */
	int gov_np;
	int gov_idx;              /* index into gov_ids of the active P-state, -1 unknown */
	int gov_up_cnt;
	int gov_down_cnt;
	int gov_busy_pct;
	bool gov_busy_valid;
	int gov_temp_c;
	bool gov_temp_valid;
	int gov_fan_pct;          /* last duty applied by the governor, -1 unknown */
	int gov_fan_ref_temp;
	bool gov_fan_ref_valid;
	bool gov_fan_ok;
	u32 gov_ticks;
	u32 gov_switches;

	/* Phase 4 (1.0.2): MMIO bounds fault (set by the register accessors
	 * when an access would leave BAR0; probe aborts if it is set) */
	bool mmio_fault;
	u32 mmio_fault_reg;

	/* Phase 4 (1.0.2): critical hardware fault.  A latched fault blocks
	 * every state-changing operation (-EHWPOISON) until the module is
	 * reloaded; the read-only monitor keeps working. */
	bool hw_fault;
	const char *hw_fault_reason;
	int hw_fault_err;
	int hw_fault_aux_err;

	/* Phase 4 (1.0.2): state-changing hardware writes are disabled by
	 * default.  The value is the boot default copied from the module
	 * parameter; 1.0.2 has no write implementation behind it. */
	bool hw_write_enable;
	/* Phase 4b: allow MCLK retuning in P-state switches (default off until
	 * DDR3 self-refresh + PDISP ISO pause exist). */
	bool mem_reclock_enable;
};

/* Record a critical hardware fault; the first fault wins.  The safe state is
 * "no state-changing writes at all": the write gate is closed as well. */
static inline void nv_fermi_hw_fault_set(struct nv_fermi_priv *priv,
					 const char *reason, int err, int aux_err) {
	if (!priv->hw_fault) {
		priv->hw_fault_reason = reason;
		priv->hw_fault_err = err;
		priv->hw_fault_aux_err = aux_err;
	}
	priv->hw_fault = true;
	priv->hw_write_enable = false;
}

/* True when reg is a GF108 (0xC1) forbidden register (causes PRIVRING fault). */
static inline bool nv_gf108_reg_forbidden(u32 reg) {
	return reg == 0x10fe20u || reg == 0x10fe24u ||
	       reg == 0x132020u || reg == 0x132024u ||
	       (reg >= 0x10f918u && reg <= 0x10f96cu);
}

/* True when [reg, reg + 4) lies completely inside the mapped BAR0. */
static inline bool nv_bar0_range_ok(struct nv_fermi_priv *priv, u32 reg) {
	return priv->bar0 && (u64)reg + 4ull <= (u64)priv->bar0_len;
}

static inline void nv_bar0_bad_access(struct nv_fermi_priv *priv, u32 reg,
				      const char *op) {
	if (!priv->mmio_fault) {
		priv->mmio_fault = true;
		priv->mmio_fault_reg = reg;
	}
	/* An out-of-range access is not just a log line: the value returned
	 * to the caller is not hardware data, so the fault is latched and
	 * the state is treated as critical until the module is reloaded. */
	nv_fermi_hw_fault_set(priv, "mmio_out_of_bounds", -EIO, (int)reg);
	pr_err_ratelimited(DRV_NAME ": %s: register 0x%06x (+4) is outside "
			   "BAR0 (%llu bytes)\n", op, reg,
			   (unsigned long long)priv->bar0_len);
}

static inline void nv_hal_missing_mmio(struct nv_fermi_priv *priv, u32 reg,
				       const char *op) {
	nv_fermi_hw_fault_set(priv, "hal_missing_mmio", -EOPNOTSUPP, (int)reg);
	pr_err_ratelimited(DRV_NAME ": %s: no MMIO callback for register "
			   "0x%06x\n", op, reg);
}

/* Every register access goes through the active nv_hw_ops table.  There is
 * deliberately no direct-ioread/iowrite fallback. */
static inline u32 nv_rd32(struct nv_fermi_priv *priv, u32 reg) {
	if (!priv->hw || !priv->hw->read32) {
		nv_hal_missing_mmio(priv, reg, "read");
		return 0;
	}
	return priv->hw->read32(priv, reg);
}

static inline void nv_wr32(struct nv_fermi_priv *priv, u32 reg, u32 val) {
	if (!priv->hw || !priv->hw->write32) {
		nv_hal_missing_mmio(priv, reg, "write");
		return;
	}
	priv->hw->write32(priv, reg, val);
}

static inline void nv_mask32(struct nv_fermi_priv *priv, u32 reg, u32 mask,
			     u32 val) {
	if (!priv->hw || !priv->hw->mask32) {
		nv_hal_missing_mmio(priv, reg, "mask-write");
		return;
	}
	priv->hw->mask32(priv, reg, mask, val);
}

/* Bounds-checked little-endian VBIOS readers */
static inline u8 nv_bios_u8(struct nv_fermi_priv *priv, size_t off) {
	return off < priv->vbios_len ? priv->vbios[off] : 0;
}

static inline u16 nv_bios_u16(struct nv_fermi_priv *priv, size_t off) {
	if (priv->vbios_len < 2 || off > priv->vbios_len - 2)
		return 0;
	return (u16)priv->vbios[off] | ((u16)priv->vbios[off + 1] << 8);
}

static inline u32 nv_bios_u32(struct nv_fermi_priv *priv, size_t off) {
	if (priv->vbios_len < 4 || off > priv->vbios_len - 4)
		return 0;
	return (u32)priv->vbios[off] | ((u32)priv->vbios[off + 1] << 8) |
	       ((u32)priv->vbios[off + 2] << 16) |
	       ((u32)priv->vbios[off + 3] << 24);
}

/* vbios.c */
int nv_fermi_read_vbios(struct nv_fermi_priv *priv);
int nv_fermi_parse_dcb(struct nv_fermi_priv *priv, struct nv_dcb_header *dcb);
int nv_fermi_bit_find(struct nv_fermi_priv *priv, u8 id,
		      struct nv_bit_token *out);

/* gpio.c */
int nv_fermi_parse_gpio(struct nv_fermi_priv *priv);
const struct nv_gpio_entry *nv_fermi_gpio_find(struct nv_fermi_priv *priv,
					       u8 func);
int nv_fermi_gpio_location(u8 line, u32 *reg, u32 *shift, int *bank);
int nv_fermi_gpio_sense(struct nv_fermi_priv *priv, u8 line);
int nv_fermi_gpio_get(struct nv_fermi_priv *priv, u8 func);
int nv_fermi_volt_vid_get(struct nv_fermi_priv *priv);

/* Shared lock protecting every read-modify-write of the NV50/G94 GPIO bank
 * and pad registers (0x00e104/0x00e108/0x00e280/0x00e284 and the shared-pad
 * mux at 0x00e500). Module-global: the registers belong to the GPU, so the
 * I2C shared-pad switching and any other in-kernel user serialize through
 * this one lock. */
void nv_fermi_gpio_lock(struct nv_fermi_priv *priv);
void nv_fermi_gpio_unlock(struct nv_fermi_priv *priv);

/* i2c.c */
int nv_fermi_i2c_init(struct nv_fermi_priv *priv);
void nv_fermi_i2c_fini(struct nv_fermi_priv *priv);
void nv_fermi_i2c_resume(struct nv_fermi_priv *priv);
struct nv_i2c_bus *nv_fermi_i2c_bus_get(struct nv_fermi_priv *priv, int idx);
struct nv_i2c_bus *nv_fermi_i2c_bus_by_ccb(struct nv_fermi_priv *priv,
					   u8 ccb_idx);
int nv_fermi_i2c_xfer(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
		      struct i2c_msg *msgs, int num);
int nv_fermi_i2c_read_regs(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
			   u8 addr, u8 reg, u8 *buf, int len);

/* nv_hw.c - hardware abstraction layer */
int nv_fermi_hw_init(struct nv_fermi_priv *priv);
const struct nv_hw_ops *nv_fermi_hw_gf108(void);

int nv_hal_read_clock(struct nv_fermi_priv *priv, u32 *core_khz,
		      u32 *mem_khz);
int nv_hal_domain_khz(struct nv_fermi_priv *priv, int dom, u32 *khz);
int nv_hal_domain_engine(struct nv_fermi_priv *priv, int dom);
int nv_hal_clock_status(struct nv_fermi_priv *priv,
			struct nv_clk_status *out);
int nv_hal_read_voltage(struct nv_fermi_priv *priv, u32 *uv);
int nv_hal_voltage_capabilities(struct nv_fermi_priv *priv,
				struct nv_volt_caps *out);
int nv_hal_read_temperature(struct nv_fermi_priv *priv, int *temp_c);
int nv_hal_thermal_status(struct nv_fermi_priv *priv,
			  struct nv_therm_status *out);
/* Write gate: -EPERM while hardware writes are disabled (the default),
 * -EHWPOISON after a latched hardware fault, -EIO after an MMIO fault. */
int nv_hal_write_gate(struct nv_fermi_priv *priv, const char *what);
int nv_hal_set_clock(struct nv_fermi_priv *priv, int dom, u32 target_khz,
		     u32 *actual_khz);
int nv_hal_set_voltage(struct nv_fermi_priv *priv, u32 uv);
int nv_hal_set_fan(struct nv_fermi_priv *priv, int percent);
/* Hardware readback: read a register and compare the masked value with
 * what was expected.  Returns 0 on a match, -EIO on a mismatch or MMIO
 * fault, and stores the value actually read in *actual. */
int nv_hal_readback(struct nv_fermi_priv *priv, u32 reg, u32 mask, u32 expect,
		    u32 *actual);

/* pstate.c - PERF/PSTATE table parser and gated P-state switching */
int nv_fermi_parse_perf(struct nv_fermi_priv *priv);
const char *nv_fermi_clk_domain_name(int dom);
const struct nv_pstate *nv_fermi_pstate_find(struct nv_fermi_priv *priv,
					     u8 id);
int nv_fermi_pstate_get_active(struct nv_fermi_priv *priv, u8 *out_id);
int nv_fermi_pstate_set(struct nv_fermi_priv *priv, u8 pstate_id);

/* clk.c - clock monitor and gated GF108 clock switching */
int nv_fermi_clk_init(struct nv_fermi_priv *priv);
void nv_fermi_clk_restore(struct nv_fermi_priv *priv);
int nv_fermi_clk_set(struct nv_fermi_priv *priv, int dom, u32 target_khz,
		     u32 *actual_khz);
void nv_fermi_log_clocks(struct nv_fermi_priv *priv);
u32 nv_fermi_clk_core_khz(struct nv_fermi_priv *priv);
u32 nv_fermi_clk_mem_khz(struct nv_fermi_priv *priv);
u32 nv_fermi_clk_domain_khz(struct nv_fermi_priv *priv, int dom);
int nv_fermi_clk_domain_engine(int dom);
int nv_fermi_clk_status(struct nv_fermi_priv *priv,
			struct nv_clk_status *out);
int nv_fermi_clk_pll_lock(struct nv_fermi_priv *priv, u32 pll_reg,
			  u32 timeout_us, bool *locked);

/* voltbios.c - VBIOS voltage table / vmap parsers (read-only) */
int nv_fermi_parse_volt_tables(struct nv_fermi_priv *priv);
int nv_fermi_volt_table_lookup_uv(struct nv_fermi_priv *priv, u8 vid,
				  u32 *uv);
int nv_fermi_volt_table_lookup_vid(struct nv_fermi_priv *priv, u32 uv,
				   u8 *vid);
int nv_fermi_voltage_resolve(struct nv_fermi_priv *priv, u8 voltage_id,
			     enum nv_volt_ref ref, u32 *out_uv);
int nv_fermi_voltage_resolve_range(struct nv_fermi_priv *priv, u8 voltage_id,
				   enum nv_volt_ref ref, u32 *out_uv,
				   u32 *out_min, u32 *out_max);
int nv_fermi_voltage_resolve_pstate(struct nv_fermi_priv *priv,
				    const struct nv_pstate *ps, u32 *out_uv);
int nv_fermi_voltage_capabilities(struct nv_fermi_priv *priv,
				  struct nv_volt_caps *out);

/* volt.c - voltage monitor and gated GPIO VID control */
int nv_fermi_volt_init(struct nv_fermi_priv *priv);
void nv_fermi_volt_restore(struct nv_fermi_priv *priv);
int nv_fermi_volt_get(struct nv_fermi_priv *priv);
int nv_fermi_voltage_get_uv(struct nv_fermi_priv *priv, u32 *out_uv);
int nv_fermi_voltage_set_uv(struct nv_fermi_priv *priv, u32 target_uv);
int nv_fermi_pwm_volt_get_duty(struct nv_fermi_priv *priv, u32 *duty,
			       u32 *divs);

/* therm.c - thermal monitor, fan table decode, and gated PWM fan control */
int nv_fermi_fuse_read(struct nv_fermi_priv *priv, u32 addr, u32 *out);
int nv_fermi_therm_init(struct nv_fermi_priv *priv);
int nv_fermi_temp_c(struct nv_fermi_priv *priv);
int nv_fermi_therm_status(struct nv_fermi_priv *priv,
			  struct nv_therm_status *out);
int nv_fermi_parse_fan_table(struct nv_fermi_priv *priv);
int nv_fermi_fan_init(struct nv_fermi_priv *priv);
void nv_fermi_fan_restore(struct nv_fermi_priv *priv);
int nv_fermi_fan_get_percent(struct nv_fermi_priv *priv, int *percent);
int nv_fermi_fan_set_percent(struct nv_fermi_priv *priv, int percent);
int nv_fermi_pwm_info(u8 line, u32 *ctrl, u32 *bit, u32 *idx);
u32 nv_fermi_pwm_clock(struct nv_fermi_priv *priv);

/* gov.c - Phase 5a auto governor (P-states + fan curve) */
void nv_fermi_gov_init(struct nv_fermi_priv *priv);
int nv_fermi_gov_start(struct nv_fermi_priv *priv);
void nv_fermi_gov_stop(struct nv_fermi_priv *priv);
void nv_fermi_gov_tick(struct nv_fermi_priv *priv);
int nv_fermi_gov_set_auto(struct nv_fermi_priv *priv);
void nv_fermi_gov_set_manual(struct nv_fermi_priv *priv);
int nv_fermi_gov_fan_curve(int temp_c, int min_duty, int max_duty, int warn_c,
			   int max_c);
void nv_fermi_therm_limits(int *warn_c, int *max_c);

/* pmu.c - PPWR hardware busyness counters */
int nv_fermi_pmu_init(struct nv_fermi_priv *priv);
int nv_fermi_pmu_sample(struct nv_fermi_priv *priv, struct nv_pmu_busy *out);

/* disp.c - Phase 5b.1/5b.2 DCB 0x40 parser, VPLL & PDISP control */
int nv_fermi_parse_disp(struct nv_fermi_priv *priv);
const struct nv_disp_conn *nv_fermi_disp_conn_find(struct nv_fermi_priv *priv,
						   u8 conn_idx);
const char *nv_fermi_dcb_out_type_name(u8 type);
const char *nv_fermi_dcb_conn_type_name(u8 type);
int nv_fermi_vpll_calc(u32 target_khz, struct nv_vpll_coefs *out);
void nv_fermi_disp_hw_init(struct nv_fermi_priv *priv);
void nv_fermi_disp_hw_restore(struct nv_fermi_priv *priv);
int nv_fermi_vpll_set(struct nv_fermi_priv *priv, int head, u32 target_khz);
int nv_fermi_dac_enable(struct nv_fermi_priv *priv, int dac_id, bool enable);
int nv_fermi_sor_enable(struct nv_fermi_priv *priv, int sor_id, bool enable);
bool nv_fermi_ddc_probe_bus(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus);

/* drm.c - Phase 5b.1 DRM/KMS skeleton & EDID DDC */
#ifndef NV_FERMI_HOST_TEST
extern const struct drm_driver nv_fermi_drm_driver;
#endif
int nv_fermi_drm_init(struct nv_fermi_priv *priv);
int nv_fermi_drm_register(struct nv_fermi_priv *priv);
void nv_fermi_drm_unregister(struct nv_fermi_priv *priv);

/* sysfs.c - read-only telemetry interface */
extern const struct attribute_group nv_fermi_attr_group;
extern const struct attribute_group *nv_fermi_attr_groups[];

#endif /* NV_FERMI_DRV_H */

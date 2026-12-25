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

#define DRV_NAME "nv_fermi_drv"
#define NV_FERMI_VERSION "1.0.1"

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

/* Phase 3 register window.  The I2C engine touches the NV50-style I2C data
 * registers (0x00e138 + drive * 0x18) and the shared-pad mux (0x00e500 +
 * share * 0x50); the GPIO sensing registers (0x00e104, 0x00e108, 0x00e280,
 * 0x00e284) and the DCB tables live far below this.  NV_BAR0_MIN_SIZE is the
 * BAR0 size the probe requires so every access is inside the mapping. */
#define NV_BAR0_MIN_SIZE 0x138000u

/* ------------------------------------------------------------------ */
/*  VBIOS table limits                                                 */
/* ------------------------------------------------------------------ */
#define NV_MAX_I2C_ENTRIES 32
#define NV_MAX_GPIO_ENTRIES 64
#define NV_MAX_I2C_BUSES 10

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
};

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
};

/* Bit fields of a BIT (BIOS Information Table) token */
struct nv_bit_token {
	u8 id;
	u8 version;
	u16 length;
	u16 offset;
};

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

struct nv_fermi_priv {
	struct pci_dev *pdev;
	void __iomem *bar0;
	resource_size_t bar0_len;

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

	/* MMIO bounds fault (set by nv_rd32/nv_wr32/nv_mask32 when a register
	 * access would leave BAR0; probe aborts if it is set) */
	bool mmio_fault;
	u32 mmio_fault_reg;
};

/* Bounds-checked MMIO access.  Every register access goes through these
 * helpers; an access that would leave BAR0 does not touch the hardware and
 * latches mmio_fault. */
static inline bool nv_bar0_range_ok(struct nv_fermi_priv *priv, u32 reg) {
	return priv->bar0 && (u64)reg + 4ull <= (u64)priv->bar0_len;
}

static inline void nv_bar0_bad_access(struct nv_fermi_priv *priv, u32 reg,
				      const char *op) {
	if (!priv->mmio_fault) {
		priv->mmio_fault = true;
		priv->mmio_fault_reg = reg;
	}
	pr_err_ratelimited(DRV_NAME ": %s: register 0x%06x (+4) is outside "
			   "BAR0 (%llu bytes)\n", op, reg,
			   (unsigned long long)priv->bar0_len);
}

static inline u32 nv_rd32(struct nv_fermi_priv *priv, u32 reg) {
	if (!nv_bar0_range_ok(priv, reg)) {
		nv_bar0_bad_access(priv, reg, "read");
		return 0;
	}
	return ioread32(priv->bar0 + reg);
}

static inline void nv_wr32(struct nv_fermi_priv *priv, u32 reg, u32 val) {
	if (!nv_bar0_range_ok(priv, reg)) {
		nv_bar0_bad_access(priv, reg, "write");
		return;
	}
	iowrite32(val, priv->bar0 + reg);
}

static inline void nv_mask32(struct nv_fermi_priv *priv, u32 reg, u32 mask,
			     u32 val) {
	u32 tmp;

	if (!nv_bar0_range_ok(priv, reg)) {
		nv_bar0_bad_access(priv, reg, "mask-write");
		return;
	}
	tmp = ioread32(priv->bar0 + reg);
	iowrite32((tmp & ~mask) | (mask & val), priv->bar0 + reg);
}

/* Bounds-checked little-endian VBIOS readers */
static inline u8 nv_bios_u8(struct nv_fermi_priv *priv, size_t off) {
	return off < priv->vbios_len ? priv->vbios[off] : 0;
}

static inline u16 nv_bios_u16(struct nv_fermi_priv *priv, size_t off) {
	if (off + 1 >= priv->vbios_len)
		return 0;
	return (u16)priv->vbios[off] | ((u16)priv->vbios[off + 1] << 8);
}

static inline u32 nv_bios_u32(struct nv_fermi_priv *priv, size_t off) {
	if (off + 3 >= priv->vbios_len)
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
int nv_fermi_i2c_xfer(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
		      struct i2c_msg *msgs, int num);
int nv_fermi_i2c_read_regs(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
			   u8 addr, u8 reg, u8 *buf, int len);

#endif /* NV_FERMI_DRV_H */

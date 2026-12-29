// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - I2C engine (Phase 3)
 *
 * Implements the bit-banged I2C/SMBus master used on G94/GT215/GF10x boards.
 * Two pieces live here:
 *
 *  1. Decoding of the DCB I2C (a.k.a. CCB) table and the "i2c devices" table.
 *  2. The bit-bang engine itself: NV50-style I2C data registers at
 *     0x00e138 + drive * 0x18, with bit0 = SCL and bit1 = SDA. On Fermi the
 *     I2C pads are the G94/MCP7x style pads, so shared (hybrid) pads also
 *     need their pad mux switched to I2C mode (0x00e500 + share * 0x50).
 *
 * Each usable bus is registered with the kernel I2C core, so standard
 * tools (i2cdetect, i2cget, edid-decode via /dev/i2c-N) work on it.
 * All accesses are reads/bit-bang only; no GPU configuration register is
 * modified except the I2C pad/bit registers themselves.
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/ktime.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

/* NV50-style I2C data register map, indexed by the CCB "drive" field */
static const u32 nv_fermi_i2c_reg[NV_MAX_I2C_BUSES] = {
    0x00e138, 0x00e150, 0x00e168, 0x00e180, 0x00e254,
    0x00e274, 0x00e764, 0x00e780, 0x00e79c, 0x00e7b8,
};

/* DCB 4.1+ encodes the I2C port as a 5 bit index instead of a "drive"
 * field. On GF10x ports 0..9 address the same NV50-style data register
 * blocks the older CCB entries name directly; the remaining indices have
 * no register block behind them and are reported as no bus (0xff). */
static const u8 nv_dcb41_port_to_drive[32] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

/* G94 shared-pad mux registers */
#define NV_I2C_PAD_BASE 0x00e500
#define NV_I2C_PAD_CTL 0x00e50c
#define NV_I2C_PAD_STRIDE 0x50
#define NV_I2C_MAX_SHARED_PADS 8

/* Bit positions inside the I2C data register */
#define NV_I2C_BIT_SCL 0x00000001
#define NV_I2C_BIT_SDA 0x00000002
/* Idle state: bus released, internal pull-ups enabled (matches nouveau) */
#define NV_I2C_IDLE 0x00000007

/* Timing (nanoseconds), same ballpark as nouveau's bit-bang algo */
#define NV_I2C_T_TIMEOUT_NS 2200000
/* O6: a single bit-banged transfer is bounded in total, not just per bit:
 * an EDID read (1024 bits) at the per-bit timeout would otherwise hold
 * priv->i2c_lock for over two seconds. */
#define NV_I2C_XFER_TIMEOUT_MS 300
#define NV_I2C_T_RISEFALL_NS 1000
#define NV_I2C_T_HOLD_NS 5000

static bool nv_fermi_i2c_enable = true;
static bool nv_fermi_i2c_probe = false;

module_param_named(i2c_enable, nv_fermi_i2c_enable, bool, 0444);
MODULE_PARM_DESC(i2c_enable, "Enable the bit-banged I2C engine (default: true)");
module_param_named(i2c_probe, nv_fermi_i2c_probe, bool, 0444);
MODULE_PARM_DESC(i2c_probe,
                 "Read the EDID at 0x50 on every bus at probe time (default: false; no address scan is ever done)");

/* ------------------------------------------------------------------ */
/*  DCB I2C (CCB) table                                                */
/* ------------------------------------------------------------------ */

static void nv_fermi_ccb_entry_log(struct nv_fermi_priv *priv, int idx,
                                   const struct nv_i2c_entry *e) {
  switch (e->type) {
  case NV_I2C_NVIO_BIT:
    pr_info(DRV_NAME ": CCB[%d]: NVIO_BIT drive=%u (reg 0x%04x) share=%s "
                     "(raw %02x %02x %02x %02x)\n",
            idx, e->drive,
            e->drive < NV_MAX_I2C_BUSES ? nv_fermi_i2c_reg[e->drive] : 0,
            e->share == 0xff ? "none" : "yes", e->raw[0], e->raw[1],
            e->raw[2], e->raw[3]);
    break;
  case NV_I2C_NVIO_AUX:
    pr_info(DRV_NAME ": CCB[%d]: DP-AUX auxch=%u share=%s (raw %02x %02x "
                     "%02x %02x)\n",
            idx, e->auxch, e->share == 0xff ? "none" : "yes", e->raw[0],
            e->raw[1], e->raw[2], e->raw[3]);
    break;
  case NV_I2C_PMGR:
    pr_info(DRV_NAME ": CCB[%d]: PMGR i2c_port=%u dpaux_port=%u (raw %02x "
                     "%02x %02x %02x)\n",
            idx, e->drive, e->auxch, e->raw[0], e->raw[1], e->raw[2],
            e->raw[3]);
    break;
  case NV_I2C_NV04_BIT:
    pr_info(DRV_NAME ": CCB[%d]: NV04_BIT drive=%u sense=%u (legacy, "
                     "unsupported on Fermi)\n",
            idx, e->drive, e->sense);
    break;
  case NV_I2C_NV4E_BIT:
    pr_info(DRV_NAME ": CCB[%d]: NV4E_BIT drive=%u (raw %02x %02x %02x %02x)\n",
            idx, e->drive, e->raw[0], e->raw[1], e->raw[2], e->raw[3]);
    break;
  case NV_I2C_UNUSED:
    pr_info(DRV_NAME ": CCB[%d]: unused (raw %02x %02x %02x %02x)\n", idx,
            e->raw[0], e->raw[1], e->raw[2], e->raw[3]);
    break;
  default:
    pr_warn(DRV_NAME ": CCB[%d]: unknown type 0x%02x (raw %02x %02x %02x "
                     "%02x)\n",
            idx, e->type, e->raw[0], e->raw[1], e->raw[2], e->raw[3]);
    break;
  }
  (void)priv;
}

static int nv_fermi_ccb_parse(struct nv_fermi_priv *priv) {
  u16 off = priv->dcb.i2c_table_off;
  const u8 *p;
  u8 version, header_len, entry_count, entry_len;
  int i, stored = 0;

  priv->i2c_entry_count = 0;

  if (!off || (size_t)off + 4 > priv->vbios_len) {
    pr_warn(DRV_NAME ": CCB table offset invalid (0x%04x), cannot parse\n",
            off);
    return -ENODEV;
  }

  p = priv->vbios + off;
  version = p[0];
  header_len = p[1];
  entry_count = p[2];
  entry_len = p[3];

  if (header_len < 4 || entry_len < 4) {
    pr_warn(DRV_NAME ": CCB table header invalid (hdr=%u len=%u)\n",
            header_len, entry_len);
    return -EINVAL;
  }

  if ((size_t)off + header_len + (size_t)entry_count * entry_len >
      priv->vbios_len) {
    pr_warn(DRV_NAME ": CCB table runs past the end of the VBIOS\n");
    return -EINVAL;
  }

  priv->ccb_version = version;
  pr_info(DRV_NAME ": CCB table at 0x%04x: version=0x%02x header_len=%u "
                   "entry_count=%u entry_len=%u\n",
          off, version, header_len, entry_count, entry_len);

  for (i = 0; i < entry_count && i < NV_MAX_I2C_ENTRIES; i++) {
    const u8 *e = p + header_len + (size_t)i * entry_len;
    struct nv_i2c_entry ent;
    u32 raw32 = (u32)e[0] | ((u32)e[1] << 8) | ((u32)e[2] << 16) |
                ((u32)e[3] << 24);

    memset(&ent, 0, sizeof(ent));
    memcpy(ent.raw, e, 4);
    ent.share = 0xff;
    ent.sense = 0xff;

    if (version >= 0x41) {
      /* DCB 4.1+ encodes both ports in one 32-bit word */
      u8 i2c_port = (raw32 >> 0) & 0x1f;
      u8 dpaux_port = (raw32 >> 5) & 0x1f;

      if (i2c_port == 0x1f && dpaux_port == 0x1f) {
        ent.type = NV_I2C_UNUSED;
      } else {
        ent.type = NV_I2C_PMGR;
        /* Port index -> NV50-style drive block (see the table above). */
        ent.drive = nv_dcb41_port_to_drive[i2c_port & 0x1f];
        ent.auxch = dpaux_port;
        /* O3: the shared pad is the aux channel of the port pair, exactly
         * as nouveau sets it (share = auxch). 0x1f means no DP-AUX port is
         * paired, so keep share = 0xff to avoid writing unrelated registers. */
        ent.share = (dpaux_port == 0x1f) ? 0xff : dpaux_port;
      }
    } else {
      u8 type = e[3];

      if (version < 0x30) {
        type &= 0x07;
        if (type == 0x07)
          type = NV_I2C_UNUSED;
      }
      ent.type = type;

      switch (type) {
      case NV_I2C_NV04_BIT:
        ent.drive = e[0];
        ent.sense = e[1];
        break;
      case NV_I2C_NV4E_BIT:
        ent.drive = e[1];
        break;
      case NV_I2C_NVIO_BIT:
        ent.drive = e[0] & 0x0f;
        if (e[1] & 0x01)
          ent.share = e[1] >> 1;
        break;
      case NV_I2C_NVIO_AUX:
        ent.auxch = e[0] & 0x0f;
        if (e[1] & 0x01)
          ent.share = e[1] >> 1;
        break;
      case NV_I2C_UNUSED:
        break;
      default:
        pr_warn(DRV_NAME ": CCB[%d]: unknown access type 0x%02x\n", i, type);
        ent.type = NV_I2C_UNUSED;
        break;
      }
    }

    nv_fermi_ccb_entry_log(priv, i, &ent);
    priv->i2c_entries[stored++] = ent;
  }

  if (entry_count > stored)
    pr_warn(DRV_NAME ": CCB table has %u entries, only the first %d fit "
                     "(%d entries dropped)\n", entry_count, stored,
            entry_count - stored);

  priv->i2c_entry_count = stored;
  return 0;
}

static void nv_fermi_i2c_devices_parse(struct nv_fermi_priv *priv) {
  u16 off = priv->dcb.i2c_devices_table_off;
  const u8 *p;
  u8 header_len, entry_count, entry_len;
  int i;

  if (!off || (size_t)off + 4 > priv->vbios_len) {
    pr_info(DRV_NAME ": I2C devices table not present, skipping\n");
    return;
  }

  p = priv->vbios + off;
  header_len = p[1];
  entry_count = p[2];
  entry_len = p[3];

  if (header_len < 4 || entry_len < 2 ||
      (size_t)off + header_len + (size_t)entry_count * entry_len >
          priv->vbios_len) {
    pr_warn(DRV_NAME ": I2C devices table header invalid, skipping\n");
    return;
  }

  pr_info(DRV_NAME ": I2C devices table at 0x%04x: entry_count=%u entry_len=%u\n",
          off, entry_count, entry_len);

  for (i = 0; i < entry_count; i++) {
    const u8 *e = p + header_len + (size_t)i * entry_len;
    u8 type = e[0];
    u8 addr = e[1];
    /* entry_len may be 2: never read past the entry for the log line. */
    u8 r2 = entry_len > 2 ? e[2] : 0;
    u8 r3 = entry_len > 3 ? e[3] : 0;

    if (type == 0xff) {
      pr_info(DRV_NAME ": I2C device[%d]: unused\n", i);
      continue;
    }

    pr_info(DRV_NAME ": I2C device[%d]: type=0x%02x i2c_addr=0x%02x "
                     "(raw %02x %02x %02x %02x)\n",
            i, type, addr, e[0], e[1], r2, r3);
  }
}

/* ------------------------------------------------------------------ */
/*  Bit-bang engine                                                    */
/* ------------------------------------------------------------------ */

static inline void nv_i2c_write(struct nv_i2c_bus *bus) {
  nv_wr32(bus->priv, bus->reg, bus->data);
}

static void nv_i2c_drive_scl(struct nv_i2c_bus *bus, int state) {
  if (state)
    bus->data |= NV_I2C_BIT_SCL;
  else
    bus->data &= ~NV_I2C_BIT_SCL;
  nv_i2c_write(bus);
}

static void nv_i2c_drive_sda(struct nv_i2c_bus *bus, int state) {
  if (state)
    bus->data |= NV_I2C_BIT_SDA;
  else
    bus->data &= ~NV_I2C_BIT_SDA;
  nv_i2c_write(bus);
}

static int nv_i2c_sense_scl(struct nv_i2c_bus *bus) {
  return !!(nv_rd32(bus->priv, bus->reg) & NV_I2C_BIT_SCL);
}

static int nv_i2c_sense_sda(struct nv_i2c_bus *bus) {
  return !!(nv_rd32(bus->priv, bus->reg) & NV_I2C_BIT_SDA);
}

static void nv_i2c_delay(u32 nsec) { udelay((nsec + 500) / 1000); }

static bool nv_i2c_raise_scl(struct nv_i2c_bus *bus) {
  u32 timeout = NV_I2C_T_TIMEOUT_NS / NV_I2C_T_RISEFALL_NS;

  nv_i2c_drive_scl(bus, 1);
  do {
    nv_i2c_delay(NV_I2C_T_RISEFALL_NS);
  } while (!nv_i2c_sense_scl(bus) && !bus->priv->mmio_fault && --timeout);

  /* An out-of-range register read returns 0 (lines look stuck low): stop
   * instead of spending the whole timeout on every bit. */
  return timeout != 0 && !bus->priv->mmio_fault;
}

static int nv_i2c_start(struct nv_i2c_bus *bus) {
  int ret = 0;

  if (!nv_i2c_sense_scl(bus) || !nv_i2c_sense_sda(bus)) {
    nv_i2c_drive_scl(bus, 0);
    nv_i2c_drive_sda(bus, 1);
    if (!nv_i2c_raise_scl(bus))
      ret = -EBUSY;
  }

  nv_i2c_drive_sda(bus, 0);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
  nv_i2c_drive_scl(bus, 0);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
  return ret;
}

static void nv_i2c_stop(struct nv_i2c_bus *bus) {
  nv_i2c_drive_scl(bus, 0);
  nv_i2c_drive_sda(bus, 0);
  nv_i2c_delay(NV_I2C_T_RISEFALL_NS);

  nv_i2c_drive_scl(bus, 1);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
  nv_i2c_drive_sda(bus, 1);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
}

static int nv_i2c_bitw(struct nv_i2c_bus *bus, int sda) {
  nv_i2c_drive_sda(bus, sda);
  nv_i2c_delay(NV_I2C_T_RISEFALL_NS);

  if (!nv_i2c_raise_scl(bus))
    return -ETIMEDOUT;
  nv_i2c_delay(NV_I2C_T_HOLD_NS);

  nv_i2c_drive_scl(bus, 0);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
  return 0;
}

static int nv_i2c_bitr(struct nv_i2c_bus *bus) {
  int sda;

  nv_i2c_drive_sda(bus, 1);
  nv_i2c_delay(NV_I2C_T_RISEFALL_NS);

  if (!nv_i2c_raise_scl(bus))
    return -ETIMEDOUT;
  nv_i2c_delay(NV_I2C_T_HOLD_NS);

  sda = nv_i2c_sense_sda(bus);

  nv_i2c_drive_scl(bus, 0);
  nv_i2c_delay(NV_I2C_T_HOLD_NS);
  return sda;
}

static int nv_i2c_put_byte(struct nv_i2c_bus *bus, u8 byte) {
  int i, ret;

  for (i = 7; i >= 0; i--) {
    ret = nv_i2c_bitw(bus, !!(byte & (1 << i)));
    if (ret < 0)
      return ret;
  }

  ret = nv_i2c_bitr(bus); /* ACK (0) / NACK (1) */
  if (ret == 1)
    ret = -EIO;
  return ret;
}

static int nv_i2c_get_byte(struct nv_i2c_bus *bus, u8 *byte, bool last) {
  int i, bit;

  *byte = 0;
  for (i = 7; i >= 0; i--) {
    bit = nv_i2c_bitr(bus);
    if (bit < 0)
      return bit;
    *byte |= bit << i;
  }

  return nv_i2c_bitw(bus, last ? 1 : 0);
}

static int nv_i2c_addr(struct nv_i2c_bus *bus, struct i2c_msg *msg) {
  u32 addr = msg->addr << 1;

  if (msg->flags & I2C_M_RD)
    addr |= 1;
  return nv_i2c_put_byte(bus, addr);
}

/* Core transfer routine, must be called with priv->i2c_lock held. */
static int nv_i2c_bit_xfer(struct nv_i2c_bus *bus, struct i2c_msg *msgs,
                           int num) {
  struct i2c_msg *msg = msgs;
  ktime_t deadline = ktime_add_ms(ktime_get(), NV_I2C_XFER_TIMEOUT_MS);
  int ret = 0, mcnt = num;

  while (!ret && mcnt--) {
    u16 remaining = msg->len;
    u8 *ptr = msg->buf;

    if (ktime_after(ktime_get(), deadline)) {
      ret = -ETIMEDOUT;
      break;
    }
    ret = nv_i2c_start(bus);
    if (!ret)
      ret = nv_i2c_addr(bus, msg);

    if (msg->flags & I2C_M_RD) {
      while (!ret && remaining--) {
        if (ktime_after(ktime_get(), deadline)) {
          ret = -ETIMEDOUT;
          break;
        }
        ret = nv_i2c_get_byte(bus, ptr++, !remaining);
      }
    } else {
      while (!ret && remaining--) {
        if (ktime_after(ktime_get(), deadline)) {
          ret = -ETIMEDOUT;
          break;
        }
        ret = nv_i2c_put_byte(bus, *ptr++);
      }
    }

    msg++;
  }

  nv_i2c_stop(bus);
  return ret < 0 ? ret : num;
}

int nv_fermi_i2c_xfer(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
                      struct i2c_msg *msgs, int num) {
  int ret;

  if (!priv || !bus || !msgs || num <= 0)
    return -EINVAL;
  /* An out-of-range MMIO access or a latched hardware fault means the
   * values read back are not hardware data: talking to the bus would just
   * misinterpret them (and the bit-bang loop would spend seconds waiting
   * for a line that never returns). */
  if (priv->mmio_fault)
    return -EIO;
  /* O3: hw_fault blocks clock/voltage writes, not the DDC/EDID read path:
   * reading a display's EDID cannot change the GPU state. */
  if (!priv->i2c_ready)
    return -ENODEV;

  mutex_lock(&priv->i2c_lock);
  ret = nv_i2c_bit_xfer(bus, msgs, num);
  mutex_unlock(&priv->i2c_lock);
  return ret;
}

int nv_fermi_i2c_read_regs(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus,
                           u8 addr, u8 reg, u8 *buf, int len) {
  struct i2c_msg msgs[2] = {
      {.addr = addr, .flags = 0, .len = 1, .buf = &reg},
      {.addr = addr, .flags = I2C_M_RD, .len = len, .buf = buf},
  };
  int ret;

  ret = nv_fermi_i2c_xfer(priv, bus, msgs, 2);
  return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

/* ------------------------------------------------------------------ */
/*  Kernel I2C adapter glue                                            */
/* ------------------------------------------------------------------ */

static int nv_fermi_i2c_adapter_xfer(struct i2c_adapter *adap,
                                     struct i2c_msg *msgs, int num) {
  struct nv_i2c_bus *bus = i2c_get_adapdata(adap);

  return nv_fermi_i2c_xfer(bus->priv, bus, msgs, num);
}

static u32 nv_fermi_i2c_adapter_func(struct i2c_adapter *adap) {
  (void)adap;
  return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm nv_fermi_i2c_algo = {
    .master_xfer = nv_fermi_i2c_adapter_xfer,
    .functionality = nv_fermi_i2c_adapter_func,
};

/* Switch a shared/hybrid G94 pad into I2C mode. */
static void nv_i2c_pad_use_i2c(struct nv_fermi_priv *priv,
                               const struct nv_i2c_bus *bus) {
  u32 base;

  if (bus->share == 0xff)
    return;
  if (bus->share >= NV_I2C_MAX_SHARED_PADS) {
    pr_warn(DRV_NAME ": %s: shared pad %u out of range (max %u), skipping\n",
            bus->name, bus->share, NV_I2C_MAX_SHARED_PADS - 1);
    return;
  }

  base = (u32)bus->share * NV_I2C_PAD_STRIDE;
  /* Shared-pad mux lives next to the GPIO bank registers: serialize with
   * every other user through the same GPIO lock. */
  nv_fermi_gpio_lock(priv);
  nv_mask32(priv, NV_I2C_PAD_BASE + base, 0x0000c003, 0x0000c001);
  nv_mask32(priv, NV_I2C_PAD_CTL + base, 0x00000001, 0x00000000);
  nv_fermi_gpio_unlock(priv);
  pr_info(DRV_NAME ": %s: shared pad %u switched to I2C mode\n", bus->name,
          bus->share);
}

static int nv_fermi_i2c_bus_create(struct nv_fermi_priv *priv,
                                   const struct nv_i2c_entry *entry, int idx) {
  struct nv_i2c_bus *bus;
  int ret;

  /* NVIO_BIT is the classic CCB 3.0..4.0 entry; DCB 4.1+ encodes the
   * same bit-banged bus as a PMGR port pair, which maps to a drive block
   * above. Both get an adapter, otherwise 4.1 boards expose no /dev/i2c-N. */
  if (entry->type != NV_I2C_NVIO_BIT &&
      !(entry->type == NV_I2C_PMGR && entry->drive != 0xff))
    return 0;

  if (entry->drive >= NV_MAX_I2C_BUSES) {
    pr_warn(DRV_NAME ": CCB[%d]: drive index %u out of range, ignoring\n", idx,
            entry->drive);
    return 0;
  }

  if (priv->i2c_bus_count >= NV_MAX_I2C_BUSES)
    return 0;

  bus = &priv->i2c_buses[priv->i2c_bus_count];
  memset(bus, 0, sizeof(*bus));
  bus->priv = priv;
  bus->ccb_index = idx;
  bus->drive = entry->drive;
  bus->share = entry->share;
  bus->reg = nv_fermi_i2c_reg[entry->drive];

  snprintf(bus->name, sizeof(bus->name), "nv_fermi_i2c_%d",
           priv->i2c_bus_count);

  pr_info(DRV_NAME ": I2C bus %s: CCB[%d] drive=%u reg=0x%04x share=%s\n",
          bus->name, idx, bus->drive, bus->reg,
          bus->share == 0xff ? "none" : "hybrid");

  nv_i2c_pad_use_i2c(priv, bus);

  bus->data = NV_I2C_IDLE;
  nv_i2c_write(bus);

  bus->adap.owner = THIS_MODULE;
  bus->adap.algo = &nv_fermi_i2c_algo;
  /* Only the HWMON class is set; I2C_CLASS_DDC was removed in newer kernels
   * and class-based auto-probing is deprecated anyway. */
  bus->adap.class = I2C_CLASS_HWMON;
  bus->adap.dev.parent = &priv->pdev->dev;
  /* O6: the core also enforces the per-transfer bound set in
   * nv_i2c_bit_xfer(). */
  bus->adap.timeout = msecs_to_jiffies(NV_I2C_XFER_TIMEOUT_MS);
  strscpy(bus->adap.name, bus->name, sizeof(bus->adap.name));
  i2c_set_adapdata(&bus->adap, bus);

  ret = i2c_add_adapter(&bus->adap);
  if (ret) {
    pr_warn(DRV_NAME ": %s: i2c_add_adapter() failed (%d)\n", bus->name, ret);
  } else {
    bus->adapter_added = true;
    pr_info(DRV_NAME ": %s: registered as i2c adapter '%s'\n", bus->name,
            bus->adap.name);
  }

  priv->i2c_bus_count++;
  return 0;
}

/* Read the first 128 bytes of EDID from a DDC-capable bus. */
static void nv_fermi_i2c_read_edid(struct nv_fermi_priv *priv,
                                   struct nv_i2c_bus *bus) {
  static const u8 edid_header[8] = {0x00, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0x00};
  u8 edid[128];
  u16 mfg, product;
  char vendor[4];
  int ret;

  ret = nv_fermi_i2c_read_regs(priv, bus, 0x50, 0x00, edid, sizeof(edid));
  if (ret)
    return;

  if (memcmp(edid, edid_header, sizeof(edid_header)) != 0) {
    pr_info(DRV_NAME ": %s: device at 0x50 is not an EDID display\n",
            bus->name);
    return;
  }

  mfg = ((u16)edid[8] << 8) | edid[9];
  vendor[0] = ((mfg >> 10) & 0x1f) + '@';
  vendor[1] = ((mfg >> 5) & 0x1f) + '@';
  vendor[2] = (mfg & 0x1f) + '@';
  vendor[3] = '\0';
  product = (u16)edid[10] | ((u16)edid[11] << 8);

  pr_info(DRV_NAME ": %s: EDID found: manufacturer=%s product=0x%04x "
                   "version=%u.%u\n",
          bus->name, vendor, product, edid[18], edid[19]);
}

void nv_fermi_i2c_fini(struct nv_fermi_priv *priv) {
  int i;

  for (i = 0; i < priv->i2c_bus_count; i++) {
    struct nv_i2c_bus *bus = &priv->i2c_buses[i];

    if (bus->adapter_added) {
      i2c_del_adapter(&bus->adap);
      bus->adapter_added = false;
    }
  }

  priv->i2c_ready = false;
  priv->i2c_bus_count = 0;
}

int nv_fermi_i2c_init(struct nv_fermi_priv *priv) {
  int i, ret;

  priv->crystal_khz = NV_FERMI_CRYSTAL_KHZ;
  priv->i2c_bus_count = 0;

  if (!nv_fermi_i2c_enable) {
    pr_info(DRV_NAME ": I2C engine disabled by module parameter\n");
    return 0;
  }

  if (!priv->dcb_valid) {
    pr_warn(DRV_NAME ": DCB not parsed, skipping I2C init\n");
    return -ENODEV;
  }

  ret = nv_fermi_ccb_parse(priv);
  if (ret)
    pr_warn(DRV_NAME ": CCB table parse failed (%d)\n", ret);

  nv_fermi_i2c_devices_parse(priv);

  priv->i2c_ready = true;

  for (i = 0; i < priv->i2c_entry_count; i++)
    nv_fermi_i2c_bus_create(priv, &priv->i2c_entries[i], i);

  if (!priv->i2c_bus_count) {
    pr_warn(DRV_NAME ": no usable I2C bus found in the CCB table\n");
    return 0;
  }

  pr_info(DRV_NAME ": I2C engine ready, %d bus(es)\n", priv->i2c_bus_count);

  /* O3: probing never scans the bus (a zero-length write to every address
   * upsets some devices); only the EDID address 0x50 is read, and only when
   * the user asked for it with i2c_probe=1. */
  if (nv_fermi_i2c_probe) {
    for (i = 0; i < priv->i2c_bus_count; i++)
      nv_fermi_i2c_read_edid(priv, &priv->i2c_buses[i]);
  }

  return 0;
}

/* Y8: resume keeps the registered adapters; only the pad mux and the bus
 * latch, which the GPU reset cleared, are rewritten.  No rescan. */
void nv_fermi_i2c_resume(struct nv_fermi_priv *priv) {
  int i;

  if (!priv || !priv->i2c_ready)
    return;
  for (i = 0; i < priv->i2c_bus_count; i++) {
    struct nv_i2c_bus *bus = &priv->i2c_buses[i];

    nv_i2c_pad_use_i2c(priv, bus);
    bus->data = NV_I2C_IDLE;
    nv_i2c_write(bus);
  }
}

struct nv_i2c_bus *nv_fermi_i2c_bus_get(struct nv_fermi_priv *priv, int idx) {
  if (idx < 0 || idx >= priv->i2c_bus_count)
    return NULL;
  return &priv->i2c_buses[idx];
}

struct nv_i2c_bus *nv_fermi_i2c_bus_by_ccb(struct nv_fermi_priv *priv,
                                           u8 ccb_idx) {
  int i;

  if (!priv || !priv->i2c_ready)
    return NULL;
  for (i = 0; i < priv->i2c_bus_count; i++) {
    if (priv->i2c_buses[i].ccb_index == (int)ccb_idx)
      return &priv->i2c_buses[i];
  }
  return NULL;
}

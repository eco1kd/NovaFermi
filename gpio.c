// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - DCB GPIO table parser (Phase 3)
 *
 * Decodes the GPIO configuration table pointed to by the DCB header.
 * Layout (verified against nouveau's dcb_gpio_parse()):
 *
 *   header (version >= 0x30): ver, hdr_len, entry_count, entry_len
 *   header (version <  0x30): ver, entry_len, entry_count, 3 byte header
 *
 *   entry (version <  0x40): u16 info
 *       info[ 0.. 4] line
 *       info[ 5..10] function
 *       info[11..12] logical level 0
 *       info[13..14] logical level 1
 *       info[15]     param (hardware PWM capable, etc.)
 *   entry (version == 0x40): u32 info
 *       info[ 0.. 4] line
 *       info[ 8..15] function
 *       info[27..28] logical level 0
 *       info[29..30] logical level 1
 *       info[31]     param
 *   entry (version == 0x41): u32 info + one extra byte
 *       info[ 0.. 5] line
 *       info[ 8..15] function
 *       extra[4..5]  logical level 0
 *       extra[6..7]  logical level 1
 *       info[31]     param
 *
 * Nothing here writes to the GPU: the table is decoded and the GPIO lines
 * are sensed read-only.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

/* Byte i of a table entry, or 0 when the entry is shorter: log lines must
 * never read past the end of the last entry. */
static u8 nv_gpio_raw_byte(const u8 *e, int i, int len) {
  return i < len ? e[i] : 0;
}

static const char *nv_gpio_func_name(u8 func) {
  switch (func) {
  case NV_GPIO_FAN:
    return "fan";
  case NV_GPIO_POWER_ALERT:
    return "power-alert";
  case NV_GPIO_VID_PWM:
    return "vid-pwm";
  case NV_GPIO_LOGO_LED_PWM:
    return "led-pwm";
  case 0x0c:
    return "tvdac0";
  case 0x2d:
    return "tvdac1";
  case 0x3d:
    return "fan-sense";
  case 0x79:
    return "ext-power-low";
  case 0x01:
    return "panel-power";
  default:
    return "unknown";
  }
}

static int nv_fermi_gpio_decode(const u8 *e, int ver, int entry_len,
                                struct nv_gpio_entry *out) {
  if (ver < 0x40) {
    u16 info = (u16)e[0] | ((u16)e[1] << 8);

    out->line = info & 0x001f;
    out->func = (info & 0x07e0) >> 5;
    out->log[0] = (info & 0x1800) >> 11;
    out->log[1] = (info & 0x6000) >> 13;
    out->param = !!(info & 0x8000);
    return 0;
  }

  if (ver == 0x40) {
    u32 info = (u32)e[0] | ((u32)e[1] << 8) | ((u32)e[2] << 16) |
               ((u32)e[3] << 24);

    out->line = info & 0x0000001f;
    out->func = (info & 0x0000ff00) >> 8;
    out->open_drain = !!(info & 0x01000000);
    out->log[0] = (info & 0x18000000) >> 27;
    out->log[1] = (info & 0x60000000) >> 29;
    out->param = !!(info & 0x80000000);
    return 0;
  }

  if (ver == 0x41) {
    u32 info = (u32)e[0] | ((u32)e[1] << 8) | ((u32)e[2] << 16) |
               ((u32)e[3] << 24);
    u8 info1 = entry_len > 4 ? e[4] : 0;

    out->line = info & 0x0000003f;
    out->func = (info & 0x0000ff00) >> 8;
    out->open_drain = !!(info & 0x01000000);
    out->log[0] = (info1 & 0x30) >> 4;
    out->log[1] = (info1 & 0xc0) >> 6;
    out->param = !!(info & 0x80000000);
    return 0;
  }

  pr_warn(DRV_NAME ": GPIO table version 0x%02x is not supported\n", ver);
  return -EINVAL;
}

int nv_fermi_parse_gpio(struct nv_fermi_priv *priv) {
  u16 off = priv->dcb.gpio_table_off;
  const u8 *p;
  int ver, header_len, entry_count, entry_len;
  int i, stored = 0, dropped = 0;

  priv->gpio_valid = false;
  priv->gpio_entry_count = 0;

  if (!priv->dcb_valid || !off) {
    pr_warn(DRV_NAME ": GPIO table offset unavailable, skipping\n");
    return -ENODEV;
  }

  if ((size_t)off + 4 > priv->vbios_len) {
    pr_warn(DRV_NAME ": GPIO table offset 0x%04x out of bounds\n", off);
    return -EINVAL;
  }

  p = priv->vbios + off;
  ver = p[0];

  if (ver < 0x30) {
    header_len = 3;
    entry_len = p[1];
    entry_count = p[2];
  } else if (ver <= 0x41) {
    header_len = p[1];
    entry_count = p[2];
    entry_len = p[3];
  } else {
    pr_warn(DRV_NAME ": GPIO table version 0x%02x is newer than supported (0x41)\n",
            ver);
    return -EINVAL;
  }

  if (header_len < 3 || entry_len < (ver >= 0x40 ? 4 : 2) ||
      entry_count < 0 || entry_count > 128) {
    pr_warn(DRV_NAME ": GPIO table header looks corrupted (hdr=%d cnt=%d len=%d)\n",
            header_len, entry_count, entry_len);
    return -EINVAL;
  }

  if ((size_t)off + header_len + (size_t)entry_count * entry_len >
      priv->vbios_len) {
    pr_warn(DRV_NAME ": GPIO table entries run past the end of the VBIOS\n");
    return -EINVAL;
  }

  priv->gpio_version = ver;
  pr_info(DRV_NAME ": GPIO table at 0x%04x: version=0x%02x header_len=%d "
                   "entry_count=%d entry_len=%d\n",
          off, ver, header_len, entry_count, entry_len);

  for (i = 0; i < entry_count; i++) {
    const u8 *e = p + header_len + (size_t)i * entry_len;
    struct nv_gpio_entry ent;

    memset(&ent, 0, sizeof(ent));
    if (nv_fermi_gpio_decode(e, ver, entry_len, &ent))
      break;

    if (ent.func == NV_GPIO_UNUSED) {
      pr_info(DRV_NAME ": GPIO[%d]: unused (raw %02x %02x %02x %02x)\n", i,
              nv_gpio_raw_byte(e, 0, entry_len),
              nv_gpio_raw_byte(e, 1, entry_len),
              nv_gpio_raw_byte(e, 2, entry_len),
              nv_gpio_raw_byte(e, 3, entry_len));
      continue;
    }

    pr_info(DRV_NAME ": GPIO[%d]: line=%u func=0x%02x (%s) log=[%u,%u] "
                     "param=%u od=%u (raw %02x %02x %02x %02x)\n",
            i, ent.line, ent.func, nv_gpio_func_name(ent.func), ent.log[0],
            ent.log[1], ent.param, ent.open_drain ? 1 : 0,
            nv_gpio_raw_byte(e, 0, entry_len),
            nv_gpio_raw_byte(e, 1, entry_len),
            nv_gpio_raw_byte(e, 2, entry_len),
            nv_gpio_raw_byte(e, 3, entry_len));

    if (stored < NV_MAX_GPIO_ENTRIES)
      priv->gpio_entries[stored++] = ent;
    else
      dropped++;
  }

  if (dropped)
    pr_warn(DRV_NAME ": GPIO table has %d entries more than the %d slots "
                     "this driver keeps: %d entries ignored\n", dropped,
            NV_MAX_GPIO_ENTRIES, dropped);

  priv->gpio_entry_count = stored;
  priv->gpio_valid = true;
  pr_info(DRV_NAME ": GPIO table decoded, %d entries stored\n", stored);
  return 0;
}

const struct nv_gpio_entry *nv_fermi_gpio_find(struct nv_fermi_priv *priv,
                                               u8 func) {
  int i;

  if (!priv->gpio_valid)
    return NULL;

  for (i = 0; i < priv->gpio_entry_count; i++) {
    if (priv->gpio_entries[i].func == func)
      return &priv->gpio_entries[i];
  }

  return NULL;
}

/* Shared lock for the NV50/G94 GPIO bank and pad registers. Module-global
 * because the registers belong to the GPU: the I2C shared-pad mux and any
 * other in-kernel user of these registers must serialize through this single
 * lock. */
static DEFINE_MUTEX(nv_fermi_gpio_mtx);

void nv_fermi_gpio_lock(struct nv_fermi_priv *priv) {
  (void)priv;
  mutex_lock(&nv_fermi_gpio_mtx);
}

void nv_fermi_gpio_unlock(struct nv_fermi_priv *priv) {
  (void)priv;
  mutex_unlock(&nv_fermi_gpio_mtx);
}

/* NV50/G94 GPIO lines live in four registers, 4 bits per line:
 * bits 0..1 = direction/value (0=input/Hi-Z, 1=drive low, 3=drive high),
 * bit 2 = sensed input level. */
int nv_fermi_gpio_location(u8 line, u32 *reg, u32 *shift, int *bank) {
  static const u32 regs[4] = {0x00e104, 0x00e108, 0x00e280, 0x00e284};
  int b;

  if (line >= 32)
    return -EINVAL;
  b = line >> 3;
  if (reg)
    *reg = regs[b];
  if (shift)
    *shift = (line & 7) << 2;
  if (bank)
    *bank = b;
  return 0;
}

/* Read the logical input level of a GPIO line (read-only). */
int nv_fermi_gpio_sense(struct nv_fermi_priv *priv, u8 line) {
  u32 reg, shift;

  if (nv_fermi_gpio_location(line, &reg, &shift, NULL))
    return -EINVAL;
  return !!(nv_rd32(priv, reg) & (4u << shift));
}

/* DCB logical-level encoding of one state: bit 1 set = the line is an input
 * (released), clear = output; bit 0 = level. */
static bool nv_gpio_state_drives(const struct nv_gpio_entry *g, int state) {
  return !(g->log[state] & 0x02);
}

/* Read a GPIO function's logical state (0/1) or a negative error. */
int nv_fermi_gpio_get(struct nv_fermi_priv *priv, u8 func) {
  const struct nv_gpio_entry *g = nv_fermi_gpio_find(priv, func);
  bool d0, d1;
  int sense;

  if (!g)
    return -ENOENT;

  sense = nv_fermi_gpio_sense(priv, g->line);
  if (sense < 0)
    return sense;

  /* Open drain: only the driven state has a defined level. */
  d0 = nv_gpio_state_drives(g, 0);
  d1 = nv_gpio_state_drives(g, 1);
  if (d0 && !d1)
    return sense != (g->log[0] & 0x01);
  return sense == (g->log[1] & 0x01);
}

/* VID0..VID7 GPIO function ids (voltage identification bits) */
static const u8 nv_vid_gpio_funcs[8] = {
    0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75, 0x76,
};

/* Assemble the current voltage ID from the VID GPIO lines (read-only).
 * Returns the raw VID byte, or a negative error when no VID lines exist. */
int nv_fermi_volt_vid_get(struct nv_fermi_priv *priv) {
  int i, bits = 0;
  u8 vid = 0;

  if (!priv->gpio_valid)
    return -ENODEV;

  for (i = 0; i < 8; i++) {
    const struct nv_gpio_entry *g =
        nv_fermi_gpio_find(priv, nv_vid_gpio_funcs[i]);
    int level;

    if (!g)
      continue;

    level = nv_fermi_gpio_get(priv, nv_vid_gpio_funcs[i]);
    if (level < 0)
      return level;
    bits++;
    if (level)
      vid |= 1 << i;
  }

  if (!bits)
    return -ENOENT;
  if (bits != 8) {
    pr_warn(DRV_NAME ": VID bus incomplete: %d of 8 lines have a GPIO "
                     "entry; not reporting a VID\n", bits);
    return -ENODATA;
  }
  return vid;
}

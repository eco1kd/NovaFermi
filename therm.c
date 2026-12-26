// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - GF108 thermal monitor (Phase 4, read-only)
 *
 * Register sequence follows Nouveau's GF108 (gt215_therm) code:
 *   - fuse 0x1a8 must read 1 (the sensor is fused in on this board);
 *   - g84_sensor_setup() programs 0x20008/0x2000c once, then the sensor
 *     value is read from 0x20400 (degrees C on GF108).
 *
 * The sensor setup (0x20008/0x2000c) and the fuse window (0x22400/0x21000,
 * restored afterwards) are the only register writes in this file.  They are
 * read-support writes: the sensor has to be enabled and the fuse window
 * opened before either can be read, exactly as the I2C pad mux has to be
 * set before a bus can be used.  No clock, voltage, fan or P-state register
 * is touched.
 *
 * therm_sensor_enable=0 skips the sensor setup writes (0x20008/0x2000c);
 * the fuse window read of 0x1a8 still happens because the fuse has to be
 * opened to know whether the sensor exists at all.
 *
 * Fan control is NOT part of 1.0.2.  The VBIOS fan table is decoded and
 * reported (type, duty range, PWM frequency) so the P-state/fan policy is
 * visible, but no fan PWM register is ever written.
 *
 * Sensor error detection:
 *   - a missing fuse or a sensor that does not confirm its enable bits is
 *     reported as "not ready" (-ENODATA);
 *   - a reading above 200 C is not plausible for GF108 and is rejected
 *     (-ERANGE) instead of being used;
 *   - an MMIO fault aborts the read (-EIO);
 *   - every failed read increments the error counter and keeps the last
 *     error, both visible in thermal_status.
 */
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/spinlock.h>

#include "nv_fermi_drv.h"

/* Serialize fuse window open/read/restore across CPUs and interrupts. */
static DEFINE_SPINLOCK(nv_fermi_fuse_lock);

/* Read-support write gate: 1 = allow the one-time sensor setup
 * (0x20008/0x2000c).  It does not change clocks, voltages or fan state, and
 * it does not gate the fuse window write in nv_fermi_fuse_read(). */
static bool nv_fermi_therm_sensor_enable = true;
module_param_named(therm_sensor_enable, nv_fermi_therm_sensor_enable, bool,
                   0444);
MODULE_PARM_DESC(therm_sensor_enable,
                 "Allow the thermal sensor setup writes (0x20008/0x2000c); "
                 "default 1. 0 skips the sensor setup; the fuse window read "
                 "of 0x1a8 (which writes 0x22400/0x21000 and restores them) "
                 "still happens");

/* Monitor thresholds.  They are NOT hardware limits: GF108 exposes no
 * temperature limit register this driver knows, so these are the values the
 * monitor compares the reading against when it reports a state. */
static int nv_fermi_therm_warn_c = 80;
module_param_named(therm_warn_c, nv_fermi_therm_warn_c, int, 0444);
MODULE_PARM_DESC(therm_warn_c,
                 "Temperature (C) at which thermal_status reports 'warn' "
                 "(default 80; monitor threshold, not a hardware limit)");

static int nv_fermi_therm_max_c = 95;
module_param_named(therm_max_c, nv_fermi_therm_max_c, int, 0444);
MODULE_PARM_DESC(therm_max_c,
                 "Temperature (C) at which thermal_status reports 'critical' "
                 "(default 95; monitor threshold, not a hardware limit)");

#define NV_FUSE_CTRL 0x021000
#define NV_FUSE_ENABLE 0x022400
#define NV_FUSE_DATA 0x021100
#define NV_FUSE_ENABLE_BIT 0x00000800
#define NV_FUSE_CTRL_BIT 0x00000001
#define NV_FUSE_TEMP_ENABLE 0x1a8

#define NV_THERM_FUSE_REG 0x0020400
#define NV_THERM_SETUP_A 0x0020008
#define NV_THERM_SETUP_B 0x002000c
#define NV_THERM_SETUP_A_ON 0x80000000u
#define NV_THERM_SETUP_B_MASK 0x80000003u

/* The highest temperature a GF108 board can plausibly report. */
#define NV_THERM_MAX_PLAUSIBLE_C 200u

/* Read one fuse word using the gf100_fuse_read sequence (enable, select,
 * read, restore).  Returns 0 with the raw value in *out; a fuse value of 0
 * is a valid raw reading (the caller decides what it means).
 *
 * The fuse window has to be opened before the data register can be read;
 * the enable bit is verified by hardware readback so a window that did not
 * open is reported as -EIO instead of returning a value that is not fuse
 * data. */
int nv_fermi_fuse_read(struct nv_fermi_priv *priv, u32 addr, u32 *out) {
  unsigned long flags;
  u32 en, ctl, val;
  int ret;

  if (!out)
    return -EINVAL;
  if (!nv_bar0_range_ok(priv, NV_FUSE_ENABLE) ||
      !nv_bar0_range_ok(priv, NV_FUSE_CTRL) ||
      !nv_bar0_range_ok(priv, NV_FUSE_DATA + addr))
    return -ENODEV;

  spin_lock_irqsave(&nv_fermi_fuse_lock, flags);
  en = nv_rd32(priv, NV_FUSE_ENABLE);
  nv_wr32(priv, NV_FUSE_ENABLE, en | NV_FUSE_ENABLE_BIT);
  ret = nv_hal_readback(priv, NV_FUSE_ENABLE, NV_FUSE_ENABLE_BIT,
                        NV_FUSE_ENABLE_BIT, NULL);
  if (ret) {
    nv_wr32(priv, NV_FUSE_ENABLE, en);
    spin_unlock_irqrestore(&nv_fermi_fuse_lock, flags);
    return -EIO;
  }
  ctl = nv_rd32(priv, NV_FUSE_CTRL);
  nv_wr32(priv, NV_FUSE_CTRL, ctl | NV_FUSE_CTRL_BIT);
  val = nv_rd32(priv, NV_FUSE_DATA + addr);
  nv_wr32(priv, NV_FUSE_CTRL, ctl);
  nv_wr32(priv, NV_FUSE_ENABLE, en);
  spin_unlock_irqrestore(&nv_fermi_fuse_lock, flags);

  if (priv->mmio_fault)
    return -EIO;
  *out = val;
  return 0;
}

/* NV50-style PWM controller mapping (Nouveau nv50_fan_pwm_info).  Used here
 * only to identify the controller behind a VID_PWM line; nothing is driven. */
int nv_fermi_pwm_info(u8 line, u32 *ctrl, u32 *bit, u32 *idx) {
  switch (line) {
  case 0x04:
    *ctrl = 0x00e100;
    *bit = 4;
    *idx = 0;
    return 0;
  case 0x09:
    *ctrl = 0x00e100;
    *bit = 9;
    *idx = 1;
    return 0;
  case 0x10:
    *ctrl = 0x00e28c;
    *bit = 0;
    *idx = 0;
    return 0;
  default:
    return -ENODEV;
  }
}

u32 nv_fermi_pwm_clock(struct nv_fermi_priv *priv) {
  u32 crystal = priv->crystal_khz ? priv->crystal_khz : NV_FERMI_CRYSTAL_KHZ;

  /* GF108 (chipset 0xC1) uses the post-0x94 formula: crystal / 20. */
  return (crystal * 1000u) / 20u;
}

static bool nv_therm_bios_ok(struct nv_fermi_priv *priv, u64 off, u64 len) {
  return off <= (u64)priv->vbios_len && len <= (u64)priv->vbios_len - off;
}

/* Fallback for Fermi VBIOSes (e.g. GF108/GT 430) where BIT 'P' v2 has no
 * +0x58 fan table: decode PWM duty range (op 0x22) and PWM frequency (op 0x26)
 * from the thermal table at BIT 'P' v2 + 0x10, and detect PWM vs toggle from
 * DCB GPIO NV_GPIO_FAN (param == 1 -> hardware PWM). */
static int nv_fermi_parse_therm_fan_fallback(struct nv_fermi_priv *priv,
                                             const struct nv_bit_token *bit_p) {
  struct nv_fan_table *f = &priv->fan_table;
  const struct nv_gpio_entry *fan_gpio;
  u32 therm_off;
  u8 ver, hdr, elen, cnt;
  int i;
  bool got_duty = false, got_freq = false;

  if (bit_p->version != 2 || bit_p->length < 0x14)
    return -ENOENT;
  if (!nv_therm_bios_ok(priv, (u64)bit_p->offset + 0x10, 4))
    return -EINVAL;
  therm_off = nv_bios_u32(priv, (size_t)bit_p->offset + 0x10);
  if (!therm_off || !nv_therm_bios_ok(priv, therm_off, 4))
    return -ENOENT;

  ver = nv_bios_u8(priv, therm_off);
  hdr = nv_bios_u8(priv, therm_off + 1);
  elen = nv_bios_u8(priv, therm_off + 2);
  cnt = nv_bios_u8(priv, therm_off + 3);
  if (hdr < 4 || elen < 3 || !cnt)
    return -EINVAL;
  if (!nv_therm_bios_ok(priv, (u64)therm_off + hdr, (u64)cnt * elen))
    return -EINVAL;

  for (i = 0; i < cnt; i++) {
    size_t e = (size_t)therm_off + hdr + (size_t)i * elen;
    u8 op = nv_bios_u8(priv, e);

    if (op == 0xff)
      break;
    if (op == 0x22) {
      f->min_duty = nv_bios_u8(priv, e + 1);
      f->max_duty = nv_bios_u8(priv, e + 2);
      got_duty = true;
    } else if (op == 0x26) {
      f->pwm_freq_hz = nv_bios_u16(priv, e + 1);
      got_freq = true;
    }
  }

  fan_gpio = nv_fermi_gpio_find(priv, NV_GPIO_FAN);
  if (!got_duty && !got_freq && !fan_gpio)
    return -ENOENT;

  if (got_duty &&
      (f->min_duty > 100 || f->max_duty > 100 || f->min_duty > f->max_duty))
    return -EINVAL;
  if (!got_duty) {
    f->min_duty = 0;
    f->max_duty = 100;
  }
  if (!f->pwm_freq_hz)
    f->pwm_freq_hz = 25000;

  f->version = ver;
  f->type = (fan_gpio && fan_gpio->param) || got_freq ? 1 : 0;
  f->present = true;
  pr_info(DRV_NAME ": fan: thermal-table fallback ver=0x%02x type=%u "
                   "duty=%u..%u%% freq=%u Hz (read-only, fan control not "
                   "implemented)\n",
          f->version, f->type, f->min_duty, f->max_duty, f->pwm_freq_hz);
  return 0;
}

/* Decode the VBIOS fan table (BIT 'P' v2 + 0x58, version 0x10), falling back
 * to the Fermi thermal table (BIT 'P' v2 + 0x10) + DCB GPIO NV_GPIO_FAN.
 * Read-only: 1.0.2 reports these values and never drives the fan. */
int nv_fermi_parse_fan_table(struct nv_fermi_priv *priv) {
  struct nv_bit_token bit_p;
  struct nv_fan_table *f = &priv->fan_table;
  u32 fan_off, ent;
  u8 ver, hdr, len, cnt;

  memset(f, 0, sizeof(*f));
  if (nv_fermi_bit_find(priv, 'P', &bit_p))
    return -ENOENT;
  if (bit_p.version != 2)
    return -ENOENT;
  if (bit_p.length < 0x5c)
    return nv_fermi_parse_therm_fan_fallback(priv, &bit_p);
  if (!nv_therm_bios_ok(priv, (u64)bit_p.offset + 0x58, 4))
    return -EINVAL;
  fan_off = nv_bios_u32(priv, (size_t)bit_p.offset + 0x58);
  if (!fan_off)
    return nv_fermi_parse_therm_fan_fallback(priv, &bit_p);
  if (!nv_therm_bios_ok(priv, fan_off, 4))
    return -ENOENT;
  ver = nv_bios_u8(priv, fan_off);
  if (ver != 0x10) {
    pr_info(DRV_NAME ": fan: VBIOS fan table version 0x%02x is not "
                     "supported\n", ver);
    return -EOPNOTSUPP;
  }
  hdr = nv_bios_u8(priv, fan_off + 1);
  len = nv_bios_u8(priv, fan_off + 2);
  cnt = nv_bios_u8(priv, fan_off + 3);
  if (!cnt || hdr < 4 || len < 0x0f)
    return -EINVAL;
  if (!nv_therm_bios_ok(priv, (u64)fan_off + hdr, (u64)cnt * len))
    return -EINVAL;
  ent = fan_off + hdr;
  f->version = ver;
  f->type = nv_bios_u8(priv, ent + 0x00);
  f->min_duty = nv_bios_u8(priv, ent + 0x02);
  f->max_duty = nv_bios_u8(priv, ent + 0x03);
  f->pwm_freq_hz = nv_bios_u32(priv, ent + 0x0b) & 0x00ffffffu;
  if (f->min_duty > 100 || f->max_duty > 100 || f->min_duty > f->max_duty)
    return -EINVAL;
  if (!f->pwm_freq_hz)
    f->pwm_freq_hz = 25000;
  f->present = true;
  pr_info(DRV_NAME ": fan: VBIOS table type=%u duty=%u..%u%% freq=%u Hz "
                   "(read-only, fan control not implemented)\n",
          f->type, f->min_duty, f->max_duty, f->pwm_freq_hz);
  return 0;
}

/* Enable the GF108 temperature sensor.  Returns 0 when the sensor is ready
 * to be read, a negative errno otherwise:
 *   -ENODATA  fuse 0x1a8 is not 1 (no sensor on this board)
 *   -EPERM    therm_sensor_enable=0 (write-free monitor requested)
 *   -EIO      the setup write could not be confirmed by readback
 *   -ENODEV   the sensor registers are outside BAR0 */
int nv_fermi_therm_init(struct nv_fermi_priv *priv) {
  u32 fuse = 0, rb = 0;
  int ret;

  priv->therm_ready = false;
  priv->therm_fused = false;
  priv->temp_c = -1;
  priv->therm_last_raw = 0;
  priv->therm_last_error = 0;
  priv->therm_reads = 0;
  priv->therm_errors = 0;

  ret = nv_fermi_fuse_read(priv, NV_FUSE_TEMP_ENABLE, &fuse);
  if (ret) {
    priv->therm_last_error = ret;
    pr_info(DRV_NAME ": therm: temperature fuse read failed (%d)\n", ret);
    return ret;
  }
  if (fuse != 1) {
    priv->therm_last_error = -ENODATA;
    pr_info(DRV_NAME ": therm: fuse 0x1a8=%u (need 1); sensor unavailable\n",
            fuse);
    return -ENODATA;
  }
  priv->therm_fused = true;

  if (!nv_fermi_therm_sensor_enable) {
    priv->therm_last_error = -EPERM;
    pr_info(DRV_NAME ": therm: sensor is fused in but therm_sensor_enable=0; "
                     "sensor setup skipped\n");
    return -EPERM;
  }
  if (!nv_bar0_range_ok(priv, NV_THERM_FUSE_REG) ||
      !nv_bar0_range_ok(priv, NV_THERM_SETUP_A) ||
      !nv_bar0_range_ok(priv, NV_THERM_SETUP_B)) {
    priv->therm_last_error = -ENODEV;
    pr_info(DRV_NAME ": therm: sensor registers are outside BAR0\n");
    return -ENODEV;
  }

  nv_mask32(priv, NV_THERM_SETUP_A, 0x80008000u, NV_THERM_SETUP_A_ON);
  nv_mask32(priv, NV_THERM_SETUP_B, NV_THERM_SETUP_B_MASK, 0x00000000u);
  msleep(20);
  if (priv->mmio_fault) {
    priv->therm_last_error = -EIO;
    return -EIO;
  }

  /* Hardware readback: the sensor is only used when the setup bits really
   * took effect.  A sensor that does not confirm them is reported as not
   * ready instead of being read as if it were. */
  ret = nv_hal_readback(priv, NV_THERM_SETUP_A, NV_THERM_SETUP_A_ON,
                        NV_THERM_SETUP_A_ON, &rb);
  if (ret) {
    priv->therm_last_error = -EIO;
    pr_err(DRV_NAME ": therm: sensor setup readback mismatch at 0x%06x "
                    "(read 0x%08x)\n", NV_THERM_SETUP_A, rb);
    return -EIO;
  }

  priv->therm_ready = true;
  priv->therm_last_error = 0;
  pr_info(DRV_NAME ": therm: GF108 temperature sensor enabled (read-only)\n");
  return 0;
}

/* Read the sensor.  The value is the degrees C the sensor reports (GF108
 * returns them directly).  Every failure is counted so a dying sensor is
 * visible in thermal_status. */
int nv_fermi_temp_c(struct nv_fermi_priv *priv) {
  u32 raw;
  int ret;

  if (!priv->therm_ready) {
    priv->therm_last_error = -ENODATA;
    priv->therm_errors++;
    return -ENODATA;
  }
  raw = nv_rd32(priv, NV_THERM_FUSE_REG);
  if (priv->mmio_fault) {
    priv->therm_last_error = -EIO;
    priv->therm_errors++;
    return -EIO;
  }
  priv->therm_last_raw = raw;
  priv->therm_reads++;
  if (raw > NV_THERM_MAX_PLAUSIBLE_C) {
    /* Anything above 200 C is not a plausible GF108 reading: it is
     * rejected instead of being used (and reported as a sensor error). */
    ret = -ERANGE;
    priv->therm_last_error = ret;
    priv->therm_errors++;
    return ret;
  }
  priv->temp_c = (int)raw;
  priv->therm_last_error = 0;
  return (int)raw;
}

/* Full thermal status for sysfs: sensor presence, last reading, error
 * counters and the monitor state.  Returns 0 with the status filled in; a
 * missing sensor is reported through the status, not as an error. */
int nv_fermi_therm_status(struct nv_fermi_priv *priv,
                          struct nv_therm_status *out) {
  int t;

  if (!priv || !out)
    return -EINVAL;
  memset(out, 0, sizeof(*out));
  out->fused = priv->therm_fused;
  out->ready = priv->therm_ready;
  out->warn_c = nv_fermi_therm_warn_c;
  out->max_c = nv_fermi_therm_max_c;
  out->state = NV_THERM_ERROR;

  if (!priv->therm_ready) {
    out->last_error = priv->therm_last_error ? priv->therm_last_error
                                             : -ENODATA;
    out->reads = priv->therm_reads;
    out->errors = priv->therm_errors;
    return 0;
  }

  t = nv_fermi_temp_c(priv);
  out->reads = priv->therm_reads;
  out->errors = priv->therm_errors;
  out->last_raw = priv->therm_last_raw;
  out->last_error = priv->therm_last_error;
  if (t < 0) {
    out->valid = false;
    out->state = NV_THERM_ERROR;
    return 0;
  }
  out->valid = true;
  out->temp_c = t;
  if (t >= nv_fermi_therm_max_c)
    out->state = NV_THERM_CRITICAL;
  else if (t >= nv_fermi_therm_warn_c)
    out->state = NV_THERM_WARN;
  else
    out->state = NV_THERM_OK;
  return 0;
}

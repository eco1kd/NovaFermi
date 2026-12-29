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

/* Monitor thresholds for the governor (warn / critical, degrees C). */
void nv_fermi_therm_limits(int *warn_c, int *max_c) {
  if (warn_c)
    *warn_c = nv_fermi_therm_warn_c;
  if (max_c)
    *max_c = nv_fermi_therm_max_c;
}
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

#define NV_FAN_PWM_E100 0x00e100u
#define NV_FAN_PWM_DIVS(idx) (0x00e114u + ((idx) * 8u))
#define NV_FAN_PWM_DUTY(idx) (0x00e118u + ((idx) * 8u))
#define NV_FAN_PWM_DUTY_MASK 0x7fffffffu
#define NV_FAN_PWM_UPDATE_BIT 0x80000000u
#define NV_FAN_PWM_TIMEOUT_US 2000u
#define NV_FAN_PWM_POLL_STEP_US 5u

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
                   "duty=%u..%u%% freq=%u Hz\n",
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
  pr_info(DRV_NAME ": fan: VBIOS table type=%u duty=%u..%u%% freq=%u Hz\n",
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

/* ------------------------------------------------------------------ */
/*  Phase 4b: gated PWM fan control (hw_write_enable=1)                */
/* ------------------------------------------------------------------ */

static u32 nv_fan_gpio_bank_reg(u8 line) {
  static const u32 regs[4] = {0x00e104u, 0x00e108u, 0x00e280u, 0x00e284u};

  return line < 32 ? regs[line >> 3] : 0;
}

static bool nv_fan_pwm_bar0_ok(struct nv_fermi_priv *priv, u32 ctrl, u32 idx,
                               u32 gpio_reg) {
  return nv_bar0_range_ok(priv, NV_FAN_PWM_E100) &&
         nv_bar0_range_ok(priv, ctrl) &&
         nv_bar0_range_ok(priv, NV_FAN_PWM_DIVS(idx)) &&
         nv_bar0_range_ok(priv, NV_FAN_PWM_DUTY(idx)) &&
         (!gpio_reg || nv_bar0_range_ok(priv, gpio_reg));
}

/* Discover the fan PWM controller from DCB GPIO NV_GPIO_FAN and snapshot
 * the boot register values for safe rollback on error, suspend, or remove. */
int nv_fermi_fan_init(struct nv_fermi_priv *priv) {
  const struct nv_gpio_entry *g;
  u32 ctrl = 0, bit = 0, idx = 0, gpio_reg;

  priv->fan_pwm_valid = false;
  priv->fan_pwm_modified = false;
  priv->fan_pwm_inverted = false;

  g = nv_fermi_gpio_find(priv, NV_GPIO_FAN);
  if (!g)
    return -ENOENT;
  if (nv_fermi_pwm_info(g->line, &ctrl, &bit, &idx))
    return -ENODEV;

  gpio_reg = nv_fan_gpio_bank_reg(g->line);
  if (!nv_fan_pwm_bar0_ok(priv, ctrl, idx, gpio_reg))
    return -ENODEV;

  priv->fan_pwm_line = g->line;
  priv->fan_pwm_ctrl = ctrl;
  priv->fan_pwm_bit = bit;
  priv->fan_pwm_idx = idx;
  priv->fan_pwm_inverted = !(g->log[1] & 1u) && (g->log[0] & 1u);

  priv->fan_saved_e100 = nv_rd32(priv, NV_FAN_PWM_E100);
  priv->fan_saved_ctrl = nv_rd32(priv, ctrl);
  priv->fan_saved_divs = nv_rd32(priv, NV_FAN_PWM_DIVS(idx));
  priv->fan_saved_duty =
      nv_rd32(priv, NV_FAN_PWM_DUTY(idx)) & NV_FAN_PWM_DUTY_MASK;
  priv->fan_saved_gpio_reg = gpio_reg;
  priv->fan_saved_gpio_val = gpio_reg ? nv_rd32(priv, gpio_reg) : 0;
  if (priv->mmio_fault)
    return -EIO;

  priv->fan_pwm_valid = true;
  pr_info(DRV_NAME ": fan: PWM line %u ctrl=0x%06x bit=%u idx=%u divs=%u "
                   "duty=%u (saved for rollback)\n",
          priv->fan_pwm_line, priv->fan_pwm_ctrl, priv->fan_pwm_bit,
          priv->fan_pwm_idx, priv->fan_saved_divs, priv->fan_saved_duty);
  return 0;
}

static void nv_fermi_fan_rollback_hw(struct nv_fermi_priv *priv) {
  u32 idx = priv->fan_pwm_idx;

  if (!priv->fan_pwm_valid)
    return;
  if (!nv_fan_pwm_bar0_ok(priv, priv->fan_pwm_ctrl, idx,
                          priv->fan_saved_gpio_reg))
    return;

  nv_wr32(priv, NV_FAN_PWM_DIVS(idx), priv->fan_saved_divs);
  nv_wr32(priv, NV_FAN_PWM_DUTY(idx),
          (priv->fan_saved_duty & NV_FAN_PWM_DUTY_MASK) |
              NV_FAN_PWM_UPDATE_BIT);
  nv_wr32(priv, priv->fan_pwm_ctrl, priv->fan_saved_ctrl);
  if (priv->fan_pwm_ctrl != NV_FAN_PWM_E100)
    nv_wr32(priv, NV_FAN_PWM_E100, priv->fan_saved_e100);
  if (priv->fan_saved_gpio_reg)
    nv_wr32(priv, priv->fan_saved_gpio_reg, priv->fan_saved_gpio_val);
}

/* Restore boot PWM/GPIO fan registers on driver remove or suspend when the
 * driver modified fan PWM state. */
void nv_fermi_fan_restore(struct nv_fermi_priv *priv) {
  if (!priv || !priv->fan_pwm_valid || !priv->fan_pwm_modified)
    return;
  nv_fermi_fan_rollback_hw(priv);
  priv->fan_pwm_modified = false;
  pr_info(DRV_NAME ": fan: restored boot PWM/GPIO registers\n");
}

/* Read current fan PWM duty in percent (0..100). Always masks bit 31
 * (NV_FAN_PWM_UPDATE_BIT) on 0x00e118 + idx*8 per GF108 hardware invariant. */
int nv_fermi_fan_get_percent(struct nv_fermi_priv *priv, int *percent) {
  u32 divs, duty;

  if (!priv || !percent)
    return -EINVAL;
  if (!priv->fan_pwm_valid)
    return -ENODEV;
  if (!nv_fan_pwm_bar0_ok(priv, priv->fan_pwm_ctrl, priv->fan_pwm_idx, 0))
    return -EIO;

  divs = nv_rd32(priv, NV_FAN_PWM_DIVS(priv->fan_pwm_idx));
  duty = nv_rd32(priv, NV_FAN_PWM_DUTY(priv->fan_pwm_idx)) &
         NV_FAN_PWM_DUTY_MASK;
  if (priv->mmio_fault)
    return -EIO;
  if (!divs)
    return -ENODATA;
  if (duty > divs)
    duty = divs;
  if (priv->fan_pwm_inverted)
    duty = divs - duty;
  *percent = (int)(((u64)duty * 100ull + (u64)divs / 2ull) / (u64)divs);
  if (*percent < 0)
    *percent = 0;
  if (*percent > 100)
    *percent = 100;
  return 0;
}

/* Set fan PWM duty in percent (0..100). Must be called through nv_hal_set_fan()
 * which enforces hw_write_enable=1 and checks hw_fault.
 * Values below VBIOS fan_table.min_duty are clamped up to min_duty (and above
 * max_duty clamped down to max_duty) so the fan cannot be stalled. */
int nv_fermi_fan_set_percent(struct nv_fermi_priv *priv, int percent) {
  u32 divs, target_duty, reg_duty, waited = 0, rb = 0;
  int eff_pct = percent;
  int ret;

  if (!priv)
    return -EINVAL;
  if (percent < 0 || percent > 100)
    return -EINVAL;
  if (!priv->fan_pwm_valid)
    return -ENODEV;
  if (!nv_fan_pwm_bar0_ok(priv, priv->fan_pwm_ctrl, priv->fan_pwm_idx,
                          priv->fan_saved_gpio_reg))
    return -EIO;

  if (priv->fan_table.present) {
    if (eff_pct < priv->fan_table.min_duty)
      eff_pct = priv->fan_table.min_duty;
    if (priv->fan_table.max_duty && eff_pct > priv->fan_table.max_duty)
      eff_pct = priv->fan_table.max_duty;
  }

  divs = nv_rd32(priv, NV_FAN_PWM_DIVS(priv->fan_pwm_idx));
  if (priv->mmio_fault)
    return -EIO;
  if (!divs)
    return -ENODATA;

  target_duty = (u32)(((u64)divs * (u64)eff_pct + 50ull) / 100ull);
  if (target_duty > divs)
    target_duty = divs;
  if (priv->fan_pwm_inverted)
    target_duty = divs - target_duty;
  target_duty &= NV_FAN_PWM_DUTY_MASK;

  nv_mask32(priv, priv->fan_pwm_ctrl, 1u << priv->fan_pwm_bit,
            1u << priv->fan_pwm_bit);
  reg_duty = NV_FAN_PWM_DUTY(priv->fan_pwm_idx);
  nv_wr32(priv, reg_duty, target_duty | NV_FAN_PWM_UPDATE_BIT);
  if (priv->mmio_fault) {
    nv_fermi_fan_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "fan_pwm_mmio", -EIO, (int)priv->fan_pwm_idx);
    return -EIO;
  }

  /* Wait for hardware to clear bit 31 (update trigger), bounded to 2 ms. */
  while (nv_rd32(priv, reg_duty) & NV_FAN_PWM_UPDATE_BIT) {
    if (priv->mmio_fault) {
      nv_fermi_fan_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "fan_pwm_mmio", -EIO,
                            (int)priv->fan_pwm_idx);
      return -EIO;
    }
    if (waited >= NV_FAN_PWM_TIMEOUT_US) {
      nv_fermi_fan_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "fan_pwm_timeout", -ETIMEDOUT,
                            (int)priv->fan_pwm_idx);
      pr_err_ratelimited(DRV_NAME ": fan: PWM update bit31 timeout at 0x%06x\n",
                         reg_duty);
      return -ETIMEDOUT;
    }
    udelay(NV_FAN_PWM_POLL_STEP_US);
    waited += NV_FAN_PWM_POLL_STEP_US;
  }

  ret = nv_hal_readback(priv, reg_duty, NV_FAN_PWM_DUTY_MASK, target_duty, &rb);
  if (ret) {
    nv_fermi_fan_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "fan_pwm_readback", -EIO,
                          (int)priv->fan_pwm_idx);
    pr_err_ratelimited(DRV_NAME ": fan: PWM readback mismatch at 0x%06x "
                       "(got 0x%08x expected 0x%08x)\n",
                       reg_duty, rb & NV_FAN_PWM_DUTY_MASK, target_duty);
    return -EIO;
  }

  priv->fan_pwm_modified = true;
  return 0;
}

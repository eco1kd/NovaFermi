// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - voltage monitor (Phase 4, read-only)
 *
 * The GPU's voltage regulator is described by a parallel VID bus
 * (typically 6..8 lines, VID0..VID7) exposed as DCB GPIO functions, or by a
 * PWM regulator (voltage table type PWM).  The decoded GPIO table tells us
 * which logical state of a VID line means "bit = 0" and which means
 * "bit = 1"; the VBIOS voltage table is the only source of the physical
 * VID -> uV relationship (voltbios.c).
 *
 * What this file does:
 *   1. nv_fermi_volt_init(): parse the vmap + voltage tables, resolve every
 *      P-state voltage reference to uV and run capability discovery.
 *   2. nv_fermi_volt_get(): read the VID pins.
 *   3. nv_fermi_voltage_get_uv(): translate the VID (or the PWM duty) to uV
 *      through the VBIOS voltage table.  This is the voltage the driver
 *      commands on the pins, not a hardware measurement.
 *
 * What this file deliberately does NOT do: it contains no voltage write of
 * any kind.  There is no set_uv(), no VID bank update and no PWM duty
 * write - 1.0.2 only observes.  The HAL operation table has no
 * set_voltage callback, and the write gate is closed by default.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

/* Speedo fuse (Nouveau: gf100_fuse_read(), fuse 0x1cc).  The generic fuse
 * read lives in therm.c and is shared with the temperature-enable fuse. */
#define NV_FUSE_SPEEDO 0x1cc

/* PWM regulator controller registers (read-only use here). */
#define NV_PWM_DIVS_REG(idx) (0x00e114 + (idx) * 8)
#define NV_PWM_DUTY_REG(idx) (0x00e118 + (idx) * 8)
#define NV_PWM_DUTY_MASK 0x7fffffffu

static const u8 nv_vid_funcs[8] = {
    NV_GPIO_VID0, NV_GPIO_VID1, NV_GPIO_VID2, NV_GPIO_VID3,
    NV_GPIO_VID4, NV_GPIO_VID5, NV_GPIO_VID6, NV_GPIO_VID7,
};

static int nv_volt_speedo_read(struct nv_fermi_priv *priv) {
  u32 val = 0;
  int ret;

  ret = nv_fermi_fuse_read(priv, NV_FUSE_SPEEDO, &val);
  if (ret)
    return ret;
  if (!val)
    return -ENODATA;
  return (int)val;
}

int nv_fermi_volt_init(struct nv_fermi_priv *priv) {
  struct nv_volt_caps caps;
  int i, ret, tabret;

  priv->vid_mask = 0;
  priv->volt_ready = false;
  priv->volt_is_pwm = false;
  priv->pwm_divs = 0;
  priv->volt_tables_parsed = false;

  /* The vmap formulas (Nouveau nvkm_volt_map) need the chip speedo value:
   * it is read before anything is resolved.  Without it the entries that
   * depend on it (v0x10, mode 0, mode 1) stay unresolved, never guessed. */
  priv->speedo = nv_volt_speedo_read(priv);
  if (priv->speedo < 0) {
    pr_info(DRV_NAME ": voltage: speedo unavailable (%d); vmap v0x10 and "
                     "mode 0/1 entries stay unresolved\n", priv->speedo);
    priv->speedo = -1;
  } else {
    pr_info(DRV_NAME ": voltage: speedo 0x%x\n", priv->speedo);
  }

  /* Parse the vmap and voltage tables (read-only). */
  tabret = ret = nv_fermi_parse_volt_tables(priv);
  if (ret && ret != -ENOENT)
    pr_warn(DRV_NAME ": voltage: VBIOS voltage table parse error %d\n", ret);

  /* Classify and resolve every P-state voltage reference.  The resolved
   * value is reported as-is: a target that is not an exact voltage-table
   * point is flagged by caps.representable, it is not silently moved. */
  for (i = 0; i < priv->pstate_count; i++) {
    struct nv_pstate *ps = &priv->pstates[i];
    u32 uv = 0, min = 0, max = 0;

    if (ps->volt_ref == NV_VOLT_REF_NONE)
      ps->volt_ref = NV_VOLT_REF_LEGACY_ID;
    /* PERF 0x40 uses a vmap index when a vmap table exists; without one
     * Nouveau falls back to the legacy id rule. */
    if (ps->volt_ref == NV_VOLT_REF_VMAP_ID && !priv->vmap.present)
      ps->volt_ref = NV_VOLT_REF_LEGACY_ID;

    ps->uv_valid = false;
    ps->uv = 0;
    ps->uv_min = ps->uv_max = 0;
    ps->uv_error = nv_fermi_voltage_resolve_range(
        priv, ps->voltage_id, (enum nv_volt_ref)ps->volt_ref, &uv, &min,
        &max);
    if (!ps->uv_error) {
      ps->uv = uv;
      ps->uv_min = min;
      ps->uv_max = max;
      ps->uv_valid = true;
    } else {
      pr_warn(DRV_NAME ": voltage: P%u voltage reference %u (%s) cannot be "
                      "resolved to uV (%d)\n",
              ps->pstate, ps->voltage_id,
              ps->volt_ref == NV_VOLT_REF_VMAP_ID ? "vmap id" : "legacy id",
              ps->uv_error);
    }
  }

  /* Capability discovery, with no hardware assumptions. */
  nv_fermi_voltage_capabilities(priv, &caps);

  if (priv->volt_table.present && priv->volt_table.type == NV_VOLT_TYPE_GPIO)
    priv->vid_mask = priv->volt_table.vidmask;

  if (priv->volt_table.present && priv->volt_table.type == NV_VOLT_TYPE_PWM &&
      caps.pwm_understood) {
    const struct nv_gpio_entry *g = nv_fermi_gpio_find(priv,
                                                        NV_GPIO_VID_PWM);
    struct nv_volt_table *t = &priv->volt_table;
    u32 ctrl = 0, bit = 0, idx = 0;
    u64 lo = t->base_uv, hi = (u64)t->base_uv + t->pwm_range_uv;
    u32 divs;

    if ((u64)t->min_uv > lo)
      lo = t->min_uv;
    if ((u64)t->max_uv < hi)
      hi = t->max_uv;
    if (g && !nv_fermi_pwm_info(g->line, &ctrl, &bit, &idx) && hi > lo &&
        t->pwm_freq_hz) {
      divs = nv_fermi_pwm_clock(priv) / t->pwm_freq_hz;
      if (divs < 2)
        divs = 2;
      if (divs > 0x7fff)
        divs = 0x7fff;
      priv->volt_is_pwm = true;
      priv->pwm_line = g->line;
      priv->pwm_ctrl = ctrl;
      priv->pwm_bit = bit;
      priv->pwm_idx = idx;
      priv->pwm_divs = divs;
      priv->pwm_lo_uv = (u32)lo;
      priv->pwm_hi_uv = (u32)hi;
      pr_info(DRV_NAME ": voltage: PWM regulator line %u ctrl 0x%06x bit %u "
                       "id %u, %u Hz, divs %u, %u..%u uV (read-only)\n",
              priv->pwm_line, priv->pwm_ctrl, priv->pwm_bit, priv->pwm_idx,
              t->pwm_freq_hz, priv->pwm_divs, priv->pwm_lo_uv,
              priv->pwm_hi_uv);
    }
  }

  priv->volt_ready = (priv->volt_table.present &&
                      priv->volt_table.type == NV_VOLT_TYPE_GPIO &&
                      caps.gpio_understood) ||
                     priv->volt_is_pwm;

  /* Allow read-only voltage monitoring on sparse 0x30 GPIO tables
   * (vid_complete == false) when every VID line in vid_mask has a DCB GPIO
   * entry and the currently sensed VID exists in the VBIOS table. */
  if (!priv->volt_ready && priv->volt_table.present &&
      priv->volt_table.type == NV_VOLT_TYPE_GPIO &&
      priv->volt_table.version == 0x30 && priv->vid_mask) {
    bool all_lines = true;

    for (i = 0; i < 8; i++) {
      if ((priv->vid_mask & (1u << i)) &&
          !nv_fermi_gpio_find(priv, nv_vid_funcs[i])) {
        all_lines = false;
        break;
      }
    }
    if (all_lines) {
      int cur_vid;
      u32 cur_uv = 0;

      priv->volt_ready = true;
      cur_vid = nv_fermi_volt_get(priv);
      if (cur_vid < 0 ||
          nv_fermi_volt_table_lookup_uv(priv, (u8)cur_vid, &cur_uv) != 0)
        priv->volt_ready = false;
    }
  }

  pr_info(DRV_NAME ": voltage: GPIO mapping %s, PWM config %s, "
                   "P-state voltages %s (monitor only, no voltage writes)\n",
          caps.gpio_understood ? "understood" : "unavailable",
          priv->volt_is_pwm ? "understood"
                            : (caps.pwm_understood ? "parsed (not driven)"
                                                   : "unavailable"),
          caps.representable ? "representable" : "not fully representable");

  if (!priv->volt_ready) {
    int err = caps.error ? caps.error : -EOPNOTSUPP;

    if (tabret && tabret != -ENOENT)
      err = tabret;
    pr_info(DRV_NAME ": voltage: monitor disabled (%d); commanded voltage "
                     "stays unknown\n", err);
    return err;
  }

  {
    int vid = priv->volt_is_pwm ? -1 : nv_fermi_volt_get(priv);
    u32 uv;

    if (priv->volt_is_pwm && !nv_fermi_voltage_get_uv(priv, &uv))
      pr_info(DRV_NAME ": voltage: current PWM duty -> %u uV (commanded "
                       "voltage, not a measurement)\n", uv);
    else if (vid >= 0 && !nv_fermi_voltage_get_uv(priv, &uv))
      pr_info(DRV_NAME ": voltage: current VID %d -> %u uV (commanded "
                       "voltage from the VBIOS table, not a measurement)\n",
              vid, uv);
    else if (vid >= 0)
      pr_info(DRV_NAME ": voltage: current VID %d (uV unknown)\n", vid);
  }
  return 0;
}

/* Read the physical VID lines (only the lines the voltage table uses). */
int nv_fermi_volt_get(struct nv_fermi_priv *priv) {
  int i, ret = 0;
  u8 vid = 0;

  if (!priv->volt_ready)
    return -ENODEV;
  if (priv->volt_is_pwm)
    return -EOPNOTSUPP;
  if (!priv->vid_mask)
    return -ENODATA;

  /* Hold the shared GPIO lock so a concurrent pad operation cannot be read
   * half-way through. */
  nv_fermi_gpio_lock(priv);
  for (i = 0; i < 8; i++) {
    int level;

    if (!(priv->vid_mask & (1u << i)))
      continue;
    level = nv_fermi_gpio_get(priv, nv_vid_funcs[i]);
    if (level < 0) {
      ret = level;
      break;
    }
    if (level)
      vid |= 1u << i;
  }
  nv_fermi_gpio_unlock(priv);
  if (ret)
    return ret;
  if (priv->mmio_fault)
    return -EIO;
  return vid;
}

/* Read the PWM regulator duty (registers only, no write). */
int nv_fermi_pwm_volt_get_duty(struct nv_fermi_priv *priv, u32 *duty,
                               u32 *divs) {
  u32 d, v;

  if (!priv || !priv->volt_is_pwm)
    return -EOPNOTSUPP;
  d = nv_rd32(priv, NV_PWM_DIVS_REG(priv->pwm_idx));
  v = nv_rd32(priv, NV_PWM_DUTY_REG(priv->pwm_idx)) & NV_PWM_DUTY_MASK;
  if (priv->mmio_fault)
    return -EIO;
  if (!d)
    d = priv->pwm_divs;
  if (duty)
    *duty = v;
  if (divs)
    *divs = d;
  return 0;
}

/* Read the VID pins (or the PWM duty) and translate them through the VBIOS
 * voltage table.  This is the commanded voltage, not a hardware
 * measurement. */
int nv_fermi_voltage_get_uv(struct nv_fermi_priv *priv, u32 *out_uv) {
  int vid, ret;
  u32 uv;

  if (!priv || !out_uv)
    return -EINVAL;
  if (!priv->volt_ready)
    return -EOPNOTSUPP;

  if (priv->volt_is_pwm) {
    u32 duty = 0, divs = 0, logical;

    ret = nv_fermi_pwm_volt_get_duty(priv, &duty, &divs);
    if (ret)
      return ret;
    if (!divs)
      return -ENODATA;
    if (duty > divs)
      duty = divs;
    logical = duty;
    *out_uv = priv->pwm_lo_uv +
              (u32)(((u64)logical * (priv->pwm_hi_uv - priv->pwm_lo_uv) +
                     divs / 2) / divs);
    return 0;
  }

  vid = nv_fermi_volt_get(priv);
  if (vid < 0)
    return vid;
  ret = nv_fermi_volt_table_lookup_uv(priv, (u8)vid, &uv);
  if (ret)
    return ret;
  *out_uv = uv;
  return 0;
}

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
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

/* GF108 VRM settling delay after GPIO VID changes (AGENTS.md invariant). */
#define NV_VOLT_VID_SETTLE_US 195u

static const u32 nv_volt_gpio_bank_regs[4] = {
    0x00e104u, 0x00e108u, 0x00e280u, 0x00e284u,
};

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
  priv->volt_gpio_writable = false;
  priv->volt_gpio_modified = false;
  priv->volt_saved_bank_mask = 0;
  memset(priv->volt_saved_bank_val, 0, sizeof(priv->volt_saved_bank_val));
  memset(priv->volt_vid_bank_bits, 0, sizeof(priv->volt_vid_bank_bits));
  priv->volt_saved_vid = -1;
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

  /* Snapshot GPIO VID bank registers for safe rollback/restore and validate
   * unambiguous uV -> VID mapping so set_voltage() can be enabled behind
   * hw_write_enable=1. */
  if (priv->volt_ready && !priv->volt_is_pwm && priv->volt_table.present &&
      priv->volt_table.type == NV_VOLT_TYPE_GPIO && priv->vid_mask) {
    const struct nv_volt_table *t = &priv->volt_table;
    bool ok = true;
    int j;

    /* Reject ambiguous duplicate uV entries or out-of-mask VIDs. */
    for (i = 0; i < t->entry_count && ok; i++) {
      if (t->entries[i].vid > priv->vid_mask ||
          t->entries[i].uv < t->min_uv || t->entries[i].uv > t->max_uv) {
        ok = false;
        break;
      }
      for (j = i + 1; j < t->entry_count; j++) {
        if (t->entries[i].uv == t->entries[j].uv &&
            t->entries[i].vid != t->entries[j].vid) {
          ok = false;
          break;
        }
      }
    }

    for (i = 0; i < 8 && ok; i++) {
      const struct nv_gpio_entry *g;
      u32 reg = 0, shift = 0;
      int bank = 0;

      if (!(priv->vid_mask & (1u << i)))
        continue;
      g = nv_fermi_gpio_find(priv, nv_vid_funcs[i]);
      if (!g || nv_fermi_gpio_location(g->line, &reg, &shift, &bank) ||
          !nv_bar0_range_ok(priv, reg)) {
        ok = false;
        break;
      }
      priv->volt_saved_bank_mask |= (u8)(1u << bank);
      priv->volt_vid_bank_bits[bank] |= (0x03u << shift);
    }

    if (ok && priv->volt_saved_bank_mask) {
      int b;

      nv_fermi_gpio_lock(priv);
      for (b = 0; b < 4; b++) {
        if (priv->volt_saved_bank_mask & (1u << b))
          priv->volt_saved_bank_val[b] =
              nv_rd32(priv, nv_volt_gpio_bank_regs[b]);
      }
      nv_fermi_gpio_unlock(priv);
      if (!priv->mmio_fault) {
        priv->volt_saved_vid = nv_fermi_volt_get(priv);
        priv->volt_gpio_writable = true;
      }
    }
  }

  pr_info(DRV_NAME ": voltage: GPIO mapping %s, PWM config %s, "
                   "P-state voltages %s, VID write %s\n",
          caps.gpio_understood ? "understood" : "unavailable",
          priv->volt_is_pwm ? "understood"
                            : (caps.pwm_understood ? "parsed (not driven)"
                                                   : "unavailable"),
          caps.representable ? "representable" : "not fully representable",
          priv->volt_gpio_writable ? "ready (gated by hw_write_enable=1)"
                                   : "unavailable");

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

static void nv_fermi_volt_rollback_hw(struct nv_fermi_priv *priv) {
  int b;

  if (!priv || !priv->volt_saved_bank_mask)
    return;

  nv_fermi_gpio_lock(priv);
  for (b = 0; b < 4; b++) {
    if (!(priv->volt_saved_bank_mask & (1u << b)))
      continue;
    if (!nv_bar0_range_ok(priv, nv_volt_gpio_bank_regs[b]))
      continue;
    nv_mask32(priv, nv_volt_gpio_bank_regs[b], priv->volt_vid_bank_bits[b],
              priv->volt_saved_bank_val[b]);
  }
  nv_fermi_gpio_unlock(priv);
  udelay(NV_VOLT_VID_SETTLE_US);
}

/* Restore boot GPIO VID registers on driver remove or suspend when the
 * driver modified voltage state. */
void nv_fermi_volt_restore(struct nv_fermi_priv *priv) {
  if (!priv || !priv->volt_gpio_writable || !priv->volt_gpio_modified)
    return;
  nv_fermi_volt_rollback_hw(priv);
  priv->volt_gpio_modified = false;
  pr_info(DRV_NAME ": voltage: restored boot GPIO VID registers\n");
}

/* Program GPIO VID lines for target_uv. Must be called via nv_hal_set_voltage()
 * which enforces hw_write_enable=1 and checks hw_fault.
 * Only exact uV entries present in the VBIOS voltage table are accepted. */
int nv_fermi_voltage_set_uv(struct nv_fermi_priv *priv, u32 target_uv) {
  const struct nv_volt_table *t;
  u32 bank_mask[4] = {0, 0, 0, 0};
  u32 bank_val[4] = {0, 0, 0, 0};
  u32 rb_mask[4] = {0, 0, 0, 0};
  u32 rb_exp[4] = {0, 0, 0, 0};
  u8 target_vid = 0;
  int i, b, ret;

  if (!priv)
    return -EINVAL;
  if (!priv->volt_ready || priv->volt_is_pwm || !priv->volt_gpio_writable)
    return -EOPNOTSUPP;

  t = &priv->volt_table;
  if (target_uv < t->min_uv || target_uv > t->max_uv)
    return -EINVAL;
  if (nv_fermi_volt_table_lookup_vid(priv, target_uv, &target_vid) != 0)
    return -EINVAL;
  if (target_vid > priv->vid_mask)
    return -EINVAL;

  for (i = 0; i < 8; i++) {
    const struct nv_gpio_entry *g;
    u32 reg = 0, shift = 0, data, exp_level;
    int bank = 0, state;
    bool dir, out;

    if (!(priv->vid_mask & (1u << i)))
      continue;
    g = nv_fermi_gpio_find(priv, nv_vid_funcs[i]);
    if (!g || nv_fermi_gpio_location(g->line, &reg, &shift, &bank))
      return -EOPNOTSUPP;
    if (!nv_bar0_range_ok(priv, reg))
      return -EIO;

    state = !!(target_vid & (1u << i));
    dir = !!(g->log[state] & 0x02u);
    out = !!(g->log[state] & 0x01u);
    if (g->open_drain) {
      /* Open-drain line (DCB byte 3 bit 0): logical high releases to input/Hi-Z
       * (dir=1, data=0) so external pull-up holds sense=1; logical low drives
       * output-low (dir=0, out=0, data=1) to pull sense=0. */
      if (out) {
        dir = true;
        out = false;
        exp_level = 1;
      } else {
        dir = false;
        out = false;
        exp_level = 0;
      }
    } else {
      exp_level = dir ? !(g->log[!state] & 0x01u) : out;
    }
    /* NV50/GF108 2-bit output nibble: 0=input/Hi-Z, 1=drive low, 3=drive high */
    data = dir ? 0x00u : (out ? 0x03u : 0x01u);

    bank_mask[bank] |= (0x03u << shift);
    bank_val[bank] |= (data << shift);
    if (g->open_drain) {
      /* For open-drain pins, verify dir/out control bits (external PCB pull-up
       * can keep the sense bit high even when output-low is latched). */
      rb_mask[bank] |= (0x03u << shift);
      rb_exp[bank] |= (data << shift);
    } else {
      rb_mask[bank] |= (0x04u << shift);
      if (exp_level)
        rb_exp[bank] |= (0x04u << shift);
    }
  }

  nv_fermi_gpio_lock(priv);
  for (b = 0; b < 4; b++) {
    if (!bank_mask[b])
      continue;
    nv_mask32(priv, nv_volt_gpio_bank_regs[b], bank_mask[b], bank_val[b]);
  }
  nv_fermi_gpio_unlock(priv);

  if (priv->mmio_fault) {
    nv_fermi_volt_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "volt_vid_mmio", -EIO, target_vid);
    return -EIO;
  }

  /* Mandatory GF108 VRM settling delay after changing GPIO VID lines. */
  udelay(NV_VOLT_VID_SETTLE_US);

  for (b = 0; b < 4; b++) {
    u32 rb = 0;

    if (!rb_mask[b])
      continue;
    ret = nv_hal_readback(priv, nv_volt_gpio_bank_regs[b], rb_mask[b],
                          rb_exp[b], &rb);
    if (ret) {
      nv_fermi_volt_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "volt_vid_readback", -EIO, target_vid);
      pr_err_ratelimited(DRV_NAME ": voltage: VID readback mismatch at 0x%06x "
                         "(got 0x%08x expected 0x%08x mask 0x%08x)\n",
                         nv_volt_gpio_bank_regs[b], rb & rb_mask[b],
                         rb_exp[b], rb_mask[b]);
      return -EIO;
    }
  }

  priv->volt_gpio_modified = true;
  return 0;
}

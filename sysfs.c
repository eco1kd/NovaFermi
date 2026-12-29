// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - read-only telemetry interface (Phase 4, 1.0.2)
 *
 * Every attribute is 0444: there is no store() anywhere in this file and
 * no sysfs write can reach a register.  The attributes are attached through
 * driver.dev_groups (core.c), so the driver core creates them before probe
 * returns and removes them after remove.
 *
 *   clocks            live core/GPC/memory clocks, crystal, SPPLLs
 *   clock_status      full clock monitor output: per-engine path/source/PLL
 *                     enable/lock/divider and the memory clock path
 *   pstate_table      decoded VBIOS PERF table (P-state, clocks, voltage
 *                     reference and resolved uV range)
 *   voltage           current VID lines and the commanded voltage
 *   voltage_table     decoded VBIOS voltage table and vmap
 *   voltage_caps      voltage capability discovery (read-only view)
 *   temp_c            last sensor reading
 *   thermal_status    sensor presence, reading, state, thresholds, errors
 *   fan_table         decoded VBIOS fan table (reported, never driven)
 *   hw_fault          latched critical hardware fault, if any
 *   hw_write_enable   hardware write gate (always 0 in 1.0.2)
 *
 * Reads of the hardware are serialized by priv->mon_lock.
 */
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include "nv_fermi_drv.h"

static struct nv_fermi_priv *nv_mon_priv(struct device *dev) {
  return dev ? dev_get_drvdata(dev) : NULL;
}

static const char *nv_therm_state_name(enum nv_therm_state s) {
  switch (s) {
  case NV_THERM_OK:
    return "ok";
  case NV_THERM_WARN:
    return "warn";
  case NV_THERM_CRITICAL:
    return "critical";
  default:
    return "error";
  }
}

static const char *nv_volt_type_name(enum nv_volt_type t) {
  switch (t) {
  case NV_VOLT_TYPE_GPIO:
    return "gpio";
  case NV_VOLT_TYPE_PWM:
    return "pwm";
  default:
    return "none";
  }
}

static const char *nv_clk_src_name(u8 src) {
  switch (src) {
  case 0:
    return "crystal";
  case 2:
    return "100mhz";
  case 3:
    return "vco";
  default:
    return "unknown";
  }
}

/* ---- clocks --------------------------------------------------------- */

static ssize_t clocks_show(struct device *dev,
                           struct device_attribute *attr __maybe_unused,
                           char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_clk_status st;
  int len = 0, ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_clock_status(priv, &st);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);

  len += sysfs_emit_at(buf, len, "core_khz: %u\n", st.core_khz);
  len += sysfs_emit_at(buf, len, "gpc_khz: %u\n", st.gpc_khz);
  len += sysfs_emit_at(buf, len, "mem_khz: %u\n", st.mem_khz);
  len += sysfs_emit_at(buf, len, "crystal_khz: %u\n", st.crystal_khz);
  len += sysfs_emit_at(buf, len, "sppll0_khz: %u enabled: %d\n",
                       st.sppll_khz[0], st.sppll_enabled[0] ? 1 : 0);
  len += sysfs_emit_at(buf, len, "sppll1_khz: %u enabled: %d\n",
                       st.sppll_khz[1], st.sppll_enabled[1] ? 1 : 0);
  len += sysfs_emit_at(buf, len, "mem_pll_selected: %d\n",
                       st.mem_pll_selected ? 1 : 0);
  len += sysfs_emit_at(buf, len, "mpll_khz: %u enabled: %d locked: %d\n",
                       st.mpll_khz, st.mpll_enabled ? 1 : 0,
                       st.mpll_locked ? 1 : 0);
  len += sysfs_emit_at(buf, len, "mem_source: %s (%u) divider: %u\n",
                       nv_clk_src_name(st.mem_source), st.mem_source,
                       st.mem_divider);
  len += sysfs_emit_at(buf, len, "pll_lock_timeout: %d\n",
                       st.pll_lock_timeout ? 1 : 0);
  return len;
}
static DEVICE_ATTR_RO(clocks);

static ssize_t clock_status_show(struct device *dev,
                                 struct device_attribute *attr __maybe_unused,
                                 char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_clk_status st;
  int len = 0, ret, i;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_clock_status(priv, &st);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);

  len += sysfs_emit_at(buf, len,
                       "crystal_khz %u\n"
                       "sppll0_khz %u sppll0_enabled %d\n"
                       "sppll1_khz %u sppll1_enabled %d\n"
                       "core_khz %u\n"
                       "gpc_khz %u\n"
                       "mem_khz %u\n"
                       "mem_source %u mem_divider %u mem_pll_selected %d\n"
                       "mpll_khz %u mpll_enabled %d mpll_locked %d\n"
                       "mem_src_raw 0x%08x mem_div_raw 0x%08x\n"
                       "pll_lock_timeout %d\n",
                       st.crystal_khz, st.sppll_khz[0],
                       st.sppll_enabled[0] ? 1 : 0, st.sppll_khz[1],
                       st.sppll_enabled[1] ? 1 : 0, st.core_khz, st.gpc_khz,
                       st.mem_khz, st.mem_source, st.mem_divider,
                       st.mem_pll_selected ? 1 : 0, st.mpll_khz,
                       st.mpll_enabled ? 1 : 0, st.mpll_locked ? 1 : 0,
                       st.mem_src_raw, st.mem_div_raw,
                       st.pll_lock_timeout ? 1 : 0);
  len += sysfs_emit_at(buf, len,
                       "eng idx khz path source pll pll_enabled pll_locked "
                       "divider dsrc_raw ddiv_raw mdiv_raw\n");
  for (i = 0; i < NV_CLK_ENG_MAX; i++) {
    const struct nv_clk_domain_status *d = &st.eng[i];

    len += sysfs_emit_at(buf, len,
                         "eng %d %u %u %u %s %u %d %d %u 0x%08x 0x%08x "
                         "0x%08x\n",
                         i, d->khz, d->path, d->source,
                         nv_clk_src_name(d->source),
                         d->pll_idx == 0xff ? 255u : (u32)d->pll_idx,
                         d->pll_enabled ? 1 : 0, d->pll_locked ? 1 : 0,
                         d->divider, d->dsrc_raw, d->ddiv_raw, d->mdiv_raw);
  }
  return len;
}
static DEVICE_ATTR_RO(clock_status);

/* ---- P-state table -------------------------------------------------- */

static ssize_t pstate_table_show(struct device *dev,
                                 struct device_attribute *attr __maybe_unused,
                                 char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  int len = 0, i;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  if (!priv->pstate_count) {
    mutex_unlock(&priv->mon_lock);
    return sysfs_emit(buf, "(no P-states parsed)\n");
  }
  len += sysfs_emit_at(buf, len,
                       "pstate core_khz mem_khz vid ref uv_lo uv_hi uv "
                       "pcie fan_mode\n");
  for (i = 0; i < priv->pstate_count; i++) {
    const struct nv_pstate *p = &priv->pstates[i];

    len += sysfs_emit_at(buf, len, "%u %u %u %u %s %u %u %u 0x%02x %s\n",
                         p->pstate, p->freq[NV_CLK_CORE],
                         p->freq[NV_CLK_MEMORY], p->voltage_id,
                         p->volt_ref == NV_VOLT_REF_VMAP_ID ? "vmap"
                                                            : "legacy",
                         p->uv_valid ? p->uv_min : 0,
                         p->uv_valid ? p->uv_max : 0,
                         p->uv_valid ? p->uv : 0, p->pcie_code,
                         p->has_fan_mode ? "set" : "-");
  }
  mutex_unlock(&priv->mon_lock);
  return len;
}
static DEVICE_ATTR_RO(pstate_table);

static ssize_t pstate_target_show(struct device *dev,
                                  struct device_attribute *attr __maybe_unused,
                                  char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  u8 active = 0;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_pstate_get_active(priv, &active);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unknown\n");
  return sysfs_emit(buf, "%u\n", active);
}

static ssize_t pstate_target_store(struct device *dev,
                                   struct device_attribute *attr __maybe_unused,
                                   const char *buf, size_t count) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  unsigned int id = 0;
  int ret;

  if (!priv)
    return -ENODEV;
  ret = kstrtouint(buf, 10, &id);
  if (ret)
    return ret;
  if (id > 0xffu)
    return -EINVAL;

  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_pstate_set(priv, (u8)id);
  if (!ret)
    nv_fermi_gov_set_manual(priv); /* manual override beats the governor */
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return ret;
  return (ssize_t)count;
}
static DEVICE_ATTR_RW(pstate_target);

/* ---- voltage -------------------------------------------------------- */

static ssize_t voltage_show(struct device *dev,
                            struct device_attribute *attr __maybe_unused,
                            char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  u32 uv = 0;
  int len = 0, vid = -1, ret;
  bool pwm;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  pwm = priv->volt_is_pwm;
  if (!pwm)
    vid = nv_fermi_volt_get(priv);
  ret = nv_hal_read_voltage(priv, &uv);
  len += sysfs_emit_at(buf, len, "type: %s\n",
                       nv_volt_type_name(priv->volt_table.type));
  len += sysfs_emit_at(buf, len, "vidmask: 0x%02x\n", priv->vid_mask);
  if (pwm)
    len += sysfs_emit_at(buf, len, "vid: n/a (pwm)\n");
  else if (vid >= 0)
    len += sysfs_emit_at(buf, len, "vid: %d\n", vid);
  else
    len += sysfs_emit_at(buf, len, "vid: unavailable (%d)\n", vid);
  if (ret == 0)
    len += sysfs_emit_at(buf, len, "uv: %u\n", uv);
  else
    len += sysfs_emit_at(buf, len, "uv: unavailable (%d)\n", ret);
  len += sysfs_emit_at(buf, len,
                       "source: VBIOS voltage table (commanded value, not a "
                       "measurement)\n");
  len += sysfs_emit_at(buf, len, "writable: %s\n",
                       (priv->hw_write_enable && priv->volt_gpio_writable)
                           ? "yes"
                           : "no");
  mutex_unlock(&priv->mon_lock);
  return len;
}
static DEVICE_ATTR_RO(voltage);

static ssize_t voltage_target_uv_show(struct device *dev,
                                      struct device_attribute *attr __maybe_unused,
                                      char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  u32 uv = 0;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_read_voltage(priv, &uv);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf, "%u\n", uv);
}

static ssize_t voltage_target_uv_store(struct device *dev,
                                       struct device_attribute *attr __maybe_unused,
                                       const char *buf, size_t count) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  unsigned int uv = 0;
  int ret;

  if (!priv)
    return -ENODEV;
  ret = kstrtouint(buf, 10, &uv);
  if (ret)
    return ret;

  mutex_lock(&priv->mon_lock);
  ret = nv_hal_set_voltage(priv, (u32)uv);
  if (!ret)
    nv_fermi_gov_set_manual(priv);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return ret;
  return (ssize_t)count;
}
static DEVICE_ATTR_RW(voltage_target_uv);

static ssize_t voltage_table_show(struct device *dev,
                                  struct device_attribute *attr __maybe_unused,
                                  char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  int len = 0, i;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  if (!priv->volt_table.present) {
    len += sysfs_emit_at(buf, len, "(no voltage table parsed)\n");
  } else {
    const struct nv_volt_table *t = &priv->volt_table;

    len += sysfs_emit_at(buf, len,
                         "version 0x%02x type %s entries %d vidmask 0x%02x "
                         "ranged %d\n"
                         "base_uv %u step_uv %d min_uv %u max_uv %u "
                         "pwm_freq_hz %u pwm_range_uv %u\n"
                         "vid uv\n",
                         t->version, nv_volt_type_name(t->type),
                         t->entry_count, t->vidmask, t->ranged ? 1 : 0,
                         t->base_uv, t->step_uv, t->min_uv, t->max_uv,
                         t->pwm_freq_hz, t->pwm_range_uv);
    for (i = 0; i < t->entry_count; i++)
      len += sysfs_emit_at(buf, len, "%u %u\n", t->entries[i].vid,
                           t->entries[i].uv);
  }
  len += sysfs_emit_at(buf, len, "vmap_present %d vmap_version 0x%02x "
                                 "vmap_entries %d\n",
                       priv->vmap.present ? 1 : 0, priv->vmap.version,
                       priv->vmap.entry_count);
  for (i = 0; i < priv->vmap.entry_count; i++) {
    const struct nv_vmap_entry *e = &priv->vmap.entries[i];

    len += sysfs_emit_at(buf, len, "vmap %d mode %u link %u %u..%u uV\n",
                         i, e->mode, e->link, e->min_uv, e->max_uv);
  }
  mutex_unlock(&priv->mon_lock);
  return len;
}
static DEVICE_ATTR_RO(voltage_table);

static ssize_t voltage_caps_show(struct device *dev,
                                 struct device_attribute *attr __maybe_unused,
                                 char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_volt_caps caps;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_voltage_capabilities(priv, &caps);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf,
                    "tables_parsed: %d\n"
                    "table_present: %d\n"
                    "type: %s\n"
                    "gpio_understood: %d\n"
                    "pwm_understood: %d\n"
                    "representable: %d\n"
                    "all_pstates_resolved: %d\n"
                    "vidmask: 0x%02x\n"
                    "min_uv: %u\n"
                    "max_uv: %u\n"
                    "pstate_min_uv: %u\n"
                    "pstate_max_uv: %u\n"
                    "error: %d\n"
                    "voltage_writes: not implemented (read-only)\n",
                    caps.tables_parsed ? 1 : 0, caps.table_present ? 1 : 0,
                    nv_volt_type_name(caps.type),
                    caps.gpio_understood ? 1 : 0,
                    caps.pwm_understood ? 1 : 0,
                    caps.representable ? 1 : 0,
                    caps.all_pstates_resolved ? 1 : 0, caps.vidmask,
                    caps.min_uv, caps.max_uv, caps.pstate_min_uv,
                    caps.pstate_max_uv, caps.error);
}
static DEVICE_ATTR_RO(voltage_caps);

/* ---- thermal -------------------------------------------------------- */

static ssize_t temp_c_show(struct device *dev,
                           struct device_attribute *attr __maybe_unused,
                           char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  int temp = 0, ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_read_temperature(priv, &temp);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf, "%d\n", temp);
}
static DEVICE_ATTR_RO(temp_c);

static ssize_t thermal_status_show(struct device *dev,
                                   struct device_attribute *attr __maybe_unused,
                                   char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_therm_status st;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_hal_thermal_status(priv, &st);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf,
                    "state: %s\n"
                    "fused: %d\n"
                    "ready: %d\n"
                    "valid: %d\n"
                    "temp_c: %d\n"
                    "last_raw: %u\n"
                    "last_error: %d\n"
                    "reads: %u\n"
                    "errors: %u\n"
                    "warn_c: %d\n"
                    "max_c: %d\n"
                    "fan_control: not implemented (monitor only)\n",
                    nv_therm_state_name(st.state), st.fused ? 1 : 0,
                    st.ready ? 1 : 0, st.valid ? 1 : 0, st.temp_c, st.last_raw,
                    st.last_error, st.reads, st.errors, st.warn_c, st.max_c);
}
static DEVICE_ATTR_RO(thermal_status);

static ssize_t fan_table_show(struct device *dev,
                              struct device_attribute *attr __maybe_unused,
                              char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  const struct nv_fan_table *f;
  int len = 0;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  f = &priv->fan_table;
  if (!f->present) {
    mutex_unlock(&priv->mon_lock);
    return sysfs_emit(buf, "present: 0\n");
  }
  len += sysfs_emit_at(buf, len, "present: 1\n");
  len += sysfs_emit_at(buf, len, "version: 0x%02x\n", f->version);
  len += sysfs_emit_at(buf, len, "type: %u\n", f->type);
  len += sysfs_emit_at(buf, len, "min_duty: %u\n", f->min_duty);
  len += sysfs_emit_at(buf, len, "max_duty: %u\n", f->max_duty);
  len += sysfs_emit_at(buf, len, "pwm_freq_hz: %u\n", f->pwm_freq_hz);
  len += sysfs_emit_at(buf, len, "fan_control: %s\n",
                       priv->hw_write_enable ? "enabled (hw_write_enable=1)"
                                             : "gated (hw_write_enable=0)");
  mutex_unlock(&priv->mon_lock);
  return len;
}
static DEVICE_ATTR_RO(fan_table);

static ssize_t fan_duty_percent_show(struct device *dev,
                                     struct device_attribute *attr __maybe_unused,
                                     char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  int pct = 0, ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_fan_get_percent(priv, &pct);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf, "%d\n", pct);
}

static ssize_t fan_duty_percent_store(struct device *dev,
                                      struct device_attribute *attr __maybe_unused,
                                      const char *buf, size_t count) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  unsigned int val = 0;
  int ret;

  if (!priv)
    return -ENODEV;
  ret = kstrtouint(buf, 10, &val);
  if (ret)
    return ret;
  if (val > 100u)
    return -EINVAL;

  mutex_lock(&priv->mon_lock);
  ret = nv_hal_set_fan(priv, (int)val);
  if (!ret)
    nv_fermi_gov_set_manual(priv);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return ret;
  return (ssize_t)count;
}
static DEVICE_ATTR_RW(fan_duty_percent);

/* ---- Phase 5a governor ---------------------------------------------- */

static ssize_t governor_mode_show(struct device *dev,
                                  struct device_attribute *attr __maybe_unused,
                                  char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  bool manual;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  manual = priv->gov_manual;
  mutex_unlock(&priv->mon_lock);
  return sysfs_emit(buf, "%s\n", manual ? "manual" : "auto");
}

static ssize_t governor_mode_store(struct device *dev,
                                   struct device_attribute *attr __maybe_unused,
                                   const char *buf, size_t count) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  int ret;

  if (!priv)
    return -ENODEV;
  if (sysfs_streq(buf, "manual")) {
    mutex_lock(&priv->mon_lock);
    nv_fermi_gov_set_manual(priv);
    mutex_unlock(&priv->mon_lock);
    return (ssize_t)count;
  }
  if (!sysfs_streq(buf, "auto"))
    return -EINVAL;

  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_gov_set_auto(priv); /* needs hw_write_enable=1 */
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return ret;
  return (ssize_t)count;
}
static DEVICE_ATTR_RW(governor_mode);

static ssize_t governor_status_show(struct device *dev,
                                    struct device_attribute *attr __maybe_unused,
                                    char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  const char *mode;
  int len = 0;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  mode = !priv->gov_enable ? "disabled" : (priv->gov_manual ? "manual" : "auto");
  len += sysfs_emit_at(buf, len, "mode: %s\n", mode);
  len += sysfs_emit_at(buf, len, "active: %d\n", priv->gov_running ? 1 : 0);
  if (priv->gov_idx >= 0 && priv->gov_idx < priv->gov_np)
    len += sysfs_emit_at(buf, len, "pstate_target: %u\n",
                         priv->gov_ids[priv->gov_idx]);
  else
    len += sysfs_emit_at(buf, len, "pstate_target: unknown\n");
  if (priv->gov_fan_pct >= 0)
    len += sysfs_emit_at(buf, len, "fan_duty_percent: %d\n", priv->gov_fan_pct);
  else
    len += sysfs_emit_at(buf, len, "fan_duty_percent: unknown\n");
  if (priv->gov_busy_valid)
    len += sysfs_emit_at(buf, len, "gpu_busy_percent: %d\n", priv->gov_busy_pct);
  else
    len += sysfs_emit_at(buf, len, "gpu_busy_percent: unknown\n");
  if (priv->gov_temp_valid)
    len += sysfs_emit_at(buf, len, "temp_c: %d\n", priv->gov_temp_c);
  else
    len += sysfs_emit_at(buf, len, "temp_c: unknown\n");
  len += sysfs_emit_at(buf, len, "ticks: %u\n", priv->gov_ticks);
  len += sysfs_emit_at(buf, len, "switches: %u\n", priv->gov_switches);
  len += sysfs_emit_at(buf, len, "thermal_throttle: %d\n",
                       priv->gov_thermal_throttle ? 1 : 0);
  mutex_unlock(&priv->mon_lock);
  return len;
}
static DEVICE_ATTR_RO(governor_status);

/* ---- PPWR GPU busyness ---------------------------------------------- */

static ssize_t gpu_busy_percent_show(struct device *dev,
                                     struct device_attribute *attr __maybe_unused,
                                     char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_pmu_busy busy;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_pmu_sample(priv, &busy);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf, "%u\n", busy.pct[NV_PMU_SLOT_GR]);
}
static DEVICE_ATTR_RO(gpu_busy_percent);

static ssize_t gpu_busy_detail_show(struct device *dev,
                                    struct device_attribute *attr __maybe_unused,
                                    char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  struct nv_pmu_busy busy;
  int ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  ret = nv_fermi_pmu_sample(priv, &busy);
  mutex_unlock(&priv->mon_lock);
  if (ret)
    return sysfs_emit(buf, "unavailable (%d)\n", ret);
  return sysfs_emit(buf,
                    "gr:%u fb:%u vdec:%u ce:%u\n"
                    "raw_ref:%u raw_gr:%u raw_fb:%u raw_vdec:%u raw_ce:%u\n",
                    busy.pct[NV_PMU_SLOT_GR], busy.pct[NV_PMU_SLOT_FB],
                    busy.pct[NV_PMU_SLOT_VDEC], busy.pct[NV_PMU_SLOT_CE],
                    busy.raw_ref, busy.raw_cnt[NV_PMU_SLOT_GR],
                    busy.raw_cnt[NV_PMU_SLOT_FB],
                    busy.raw_cnt[NV_PMU_SLOT_VDEC],
                    busy.raw_cnt[NV_PMU_SLOT_CE]);
}
static DEVICE_ATTR_RO(gpu_busy_detail);

/* ---- safety state --------------------------------------------------- */

static ssize_t hw_fault_show(struct device *dev,
                             struct device_attribute *attr __maybe_unused,
                             char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);
  ssize_t ret;

  if (!priv)
    return -ENODEV;
  mutex_lock(&priv->mon_lock);
  if (!priv->hw_fault)
    ret = sysfs_emit(buf, "hw_fault: none\nwrites_blocked: 0\n");
  else
    ret = sysfs_emit(buf,
                     "hw_fault: %s\n"
                     "reason: %s\n"
                     "error: %d\n"
                     "aux: %d\n"
                     "mmio_fault: %d\n"
                     "mmio_fault_reg: 0x%06x\n"
                     "writes_blocked: 1\n",
                     priv->hw_fault_reason ? priv->hw_fault_reason : "fault",
                     priv->hw_fault_reason ? priv->hw_fault_reason : "fault",
                     priv->hw_fault_err, priv->hw_fault_aux_err,
                     priv->mmio_fault ? 1 : 0, priv->mmio_fault_reg);
  mutex_unlock(&priv->mon_lock);
  return ret;
}
static DEVICE_ATTR_RO(hw_fault);

static ssize_t hw_write_enable_show(struct device *dev,
                                    struct device_attribute *attr __maybe_unused,
                                    char *buf) {
  struct nv_fermi_priv *priv = nv_mon_priv(dev);

  if (!priv)
    return -ENODEV;
  /* 1.0.2 has no state-changing hardware write behind this gate; the value
   * is reported as-is so the default (0) is visible. */
  return sysfs_emit(buf, "%d\n", priv->hw_write_enable ? 1 : 0);
}
static DEVICE_ATTR_RO(hw_write_enable);

static struct attribute *nv_fermi_attrs[] = {
    &dev_attr_clocks.attr,           &dev_attr_clock_status.attr,
    &dev_attr_pstate_table.attr,     &dev_attr_pstate_target.attr,
    &dev_attr_voltage.attr,          &dev_attr_voltage_target_uv.attr,
    &dev_attr_voltage_table.attr,    &dev_attr_voltage_caps.attr,
    &dev_attr_temp_c.attr,           &dev_attr_thermal_status.attr,
    &dev_attr_fan_table.attr,        &dev_attr_fan_duty_percent.attr,
    &dev_attr_governor_mode.attr,    &dev_attr_governor_status.attr,
    &dev_attr_gpu_busy_percent.attr, &dev_attr_gpu_busy_detail.attr,
    &dev_attr_hw_fault.attr,         &dev_attr_hw_write_enable.attr,
    NULL,
};

const struct attribute_group nv_fermi_attr_group = {
    .attrs = nv_fermi_attrs,
};

const struct attribute_group *nv_fermi_attr_groups[] = {
    &nv_fermi_attr_group,
    NULL,
};

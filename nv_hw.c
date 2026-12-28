// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - hardware abstraction layer (Phase 4, read-only)
 *
 * nv_hw_ops is the only path to registers and hardware operations.  The
 * monitor code calls nv_hal_*() and the register accessors nv_rd32()/
 * nv_wr32()/nv_mask32() dispatch to read32/write32/mask32; neither has a
 * direct-ioread fallback.  A missing callback is a capability error
 * (-EOPNOTSUPP), never permission to touch GF108 BAR0.
 *
 * The GF108 register semantics live in clk.c, volt.c, voltbios.c and
 * therm.c: they are the GF108 implementation behind this table, not generic
 * policy.  A future board supplies its own operation table and its own
 * low-level modules.
 *
 * 1.0.2 is read-only:
 *   - the read operations (clocks, clock status, voltage, temperature,
 *     thermal status, capabilities) are implemented;
 *   - the register accessors are implemented because the I2C engine and the
 *     thermal sensor's read-support writes (fuse select, sensor setup) need
 *     them;
 *   - set_clock / set_voltage / set_fan are NULL.  nv_hal_set_clock() and
 *     friends check the write gate first (hardware writes are disabled by
 *     default: -EPERM) and then report -EOPNOTSUPP, because no write path
 *     exists in this release.
 */
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>

#include "nv_fermi_drv.h"

/* ---- GF108 implementation behind the operation table --------------- */

static u32 nv_hw_gf108_read32(struct nv_fermi_priv *priv, u32 reg) {
  if (nv_gf108_reg_forbidden(reg) || !nv_bar0_range_ok(priv, reg)) {
    nv_bar0_bad_access(priv, reg, "hal-read");
    return 0;
  }
  return ioread32(priv->bar0 + reg);
}

static void nv_hw_gf108_write32(struct nv_fermi_priv *priv, u32 reg,
                                u32 val) {
  if (nv_gf108_reg_forbidden(reg) || !nv_bar0_range_ok(priv, reg)) {
    nv_bar0_bad_access(priv, reg, "hal-write");
    return;
  }
  iowrite32(val, priv->bar0 + reg);
}

static void nv_hw_gf108_mask32(struct nv_fermi_priv *priv, u32 reg, u32 mask,
                               u32 val) {
  u32 tmp;

  if (nv_gf108_reg_forbidden(reg) || !nv_bar0_range_ok(priv, reg)) {
    nv_bar0_bad_access(priv, reg, "hal-mask-write");
    return;
  }
  tmp = nv_hw_gf108_read32(priv, reg);
  nv_hw_gf108_write32(priv, reg, (tmp & ~mask) | (mask & val));
}

static int nv_hw_gf108_read_clock(struct nv_fermi_priv *priv, u32 *core_khz,
                                  u32 *mem_khz) {
  if (!priv || !core_khz || !mem_khz)
    return -EINVAL;
  *core_khz = nv_fermi_clk_core_khz(priv);
  *mem_khz = nv_fermi_clk_mem_khz(priv);
  return priv->mmio_fault ? -EIO : 0;
}

static u32 nv_hw_gf108_domain_khz(struct nv_fermi_priv *priv, int dom) {
  return nv_fermi_clk_domain_khz(priv, dom);
}

static int nv_hw_gf108_domain_engine(int dom) {
  return nv_fermi_clk_domain_engine(dom);
}

static int nv_hw_gf108_clock_status(struct nv_fermi_priv *priv,
                                    struct nv_clk_status *out) {
  return nv_fermi_clk_status(priv, out);
}

static int nv_hw_gf108_read_voltage(struct nv_fermi_priv *priv, u32 *uv) {
  if (!priv || !uv)
    return -EINVAL;
  return nv_fermi_voltage_get_uv(priv, uv);
}

static int nv_hw_gf108_voltage_capabilities(struct nv_fermi_priv *priv,
                                            struct nv_volt_caps *out) {
  return nv_fermi_voltage_capabilities(priv, out);
}

static int nv_hw_gf108_read_temperature(struct nv_fermi_priv *priv,
                                        int *temp_c) {
  int ret;

  if (!priv || !temp_c)
    return -EINVAL;
  ret = nv_fermi_temp_c(priv);
  if (ret < 0)
    return ret;
  *temp_c = ret;
  return 0;
}

static int nv_hw_gf108_thermal_status(struct nv_fermi_priv *priv,
                                      struct nv_therm_status *out) {
  return nv_fermi_therm_status(priv, out);
}

static int nv_hw_gf108_set_clock(struct nv_fermi_priv *priv, int dom,
                                 u32 target_khz, u32 *actual_khz) {
  return nv_fermi_clk_set(priv, dom, target_khz, actual_khz);
}

static int nv_hw_gf108_set_voltage(struct nv_fermi_priv *priv, u32 uv) {
  return nv_fermi_voltage_set_uv(priv, uv);
}

static int nv_hw_gf108_set_fan(struct nv_fermi_priv *priv, int percent) {
  return nv_fermi_fan_set_percent(priv, percent);
}

static const struct nv_hw_ops nv_hw_gf108_ops = {
    .name = "gf108",
    .read32 = nv_hw_gf108_read32,
    .write32 = nv_hw_gf108_write32,
    .mask32 = nv_hw_gf108_mask32,
    .read_clock = nv_hw_gf108_read_clock,
    .domain_khz = nv_hw_gf108_domain_khz,
    .domain_engine = nv_hw_gf108_domain_engine,
    .clock_status = nv_hw_gf108_clock_status,
    .read_voltage = nv_hw_gf108_read_voltage,
    .voltage_capabilities = nv_hw_gf108_voltage_capabilities,
    .read_temperature = nv_hw_gf108_read_temperature,
    .thermal_status = nv_hw_gf108_thermal_status,
    /* Phase 4b: set_clock, set_voltage, and set_fan behind hw_write_enable=1 */
    .set_clock = nv_hw_gf108_set_clock,
    .set_voltage = nv_hw_gf108_set_voltage,
    .set_fan = nv_hw_gf108_set_fan,
};

const struct nv_hw_ops *nv_fermi_hw_gf108(void) {
  return &nv_hw_gf108_ops;
}

int nv_fermi_hw_init(struct nv_fermi_priv *priv) {
  if (!priv)
    return -EINVAL;
  priv->hw = nv_fermi_hw_gf108();
  return 0;
}

/* ---- HAL dispatch --------------------------------------------------- */

/* Read-only dispatch.  A missing callback is a hard capability error: the
 * dispatch never falls back to the GF108 implementation, so an alternative
 * board profile stays in control of every runtime operation. */
int nv_hal_read_clock(struct nv_fermi_priv *priv, u32 *core_khz,
                      u32 *mem_khz) {
  if (!priv || !core_khz || !mem_khz)
    return -EINVAL;
  if (!priv->hw || !priv->hw->read_clock)
    return -EOPNOTSUPP;
  return priv->hw->read_clock(priv, core_khz, mem_khz);
}

int nv_hal_domain_khz(struct nv_fermi_priv *priv, int dom, u32 *khz) {
  if (!priv || !khz)
    return -EINVAL;
  if (!priv->hw || !priv->hw->domain_khz)
    return -EOPNOTSUPP;
  *khz = priv->hw->domain_khz(priv, dom);
  return priv->mmio_fault ? -EIO : 0;
}

int nv_hal_domain_engine(struct nv_fermi_priv *priv, int dom) {
  if (!priv)
    return -EINVAL;
  if (!priv->hw || !priv->hw->domain_engine)
    return -EOPNOTSUPP;
  return priv->hw->domain_engine(dom);
}

int nv_hal_clock_status(struct nv_fermi_priv *priv,
                        struct nv_clk_status *out) {
  if (!priv || !out)
    return -EINVAL;
  if (!priv->hw || !priv->hw->clock_status)
    return -EOPNOTSUPP;
  return priv->hw->clock_status(priv, out);
}

int nv_hal_read_voltage(struct nv_fermi_priv *priv, u32 *uv) {
  if (!priv || !uv)
    return -EINVAL;
  if (!priv->hw || !priv->hw->read_voltage)
    return -EOPNOTSUPP;
  return priv->hw->read_voltage(priv, uv);
}

int nv_hal_voltage_capabilities(struct nv_fermi_priv *priv,
                                struct nv_volt_caps *out) {
  if (!priv || !out)
    return -EINVAL;
  if (!priv->hw || !priv->hw->voltage_capabilities)
    return -EOPNOTSUPP;
  return priv->hw->voltage_capabilities(priv, out);
}

int nv_hal_read_temperature(struct nv_fermi_priv *priv, int *temp_c) {
  if (!priv || !temp_c)
    return -EINVAL;
  if (!priv->hw || !priv->hw->read_temperature)
    return -EOPNOTSUPP;
  return priv->hw->read_temperature(priv, temp_c);
}

int nv_hal_thermal_status(struct nv_fermi_priv *priv,
                          struct nv_therm_status *out) {
  if (!priv || !out)
    return -EINVAL;
  if (!priv->hw || !priv->hw->thermal_status)
    return -EOPNOTSUPP;
  return priv->hw->thermal_status(priv, out);
}

/* The write gate.  State-changing hardware writes are disabled by default
 * (hw_write_enable = 0); a latched hardware fault closes the gate for good
 * until the module is reloaded, and an MMIO fault stops every operation
 * because the values read back are not hardware data. */
int nv_hal_write_gate(struct nv_fermi_priv *priv, const char *what) {
  if (!priv)
    return -EINVAL;
  if (priv->hw_fault) {
    pr_warn_ratelimited(DRV_NAME ": %s: refused, hardware fault latched "
                        "(%s, %d)\n", what,
                        priv->hw_fault_reason ? priv->hw_fault_reason : "?",
                        priv->hw_fault_err);
    return -EHWPOISON;
  }
  if (priv->mmio_fault)
    return -EIO;
  if (!priv->hw_write_enable) {
    pr_warn_ratelimited(DRV_NAME ": %s: refused, hardware writes are "
                        "disabled (hw_write_enable=0)\n", what);
    return -EPERM;
  }
  return 0;
}

/* State-changing operations.  In 1.0.2 the gate is closed by default and no
 * operation table provides a callback, so these always fail: -EPERM while
 * writes are disabled, -EOPNOTSUPP even if the gate were opened. */
int nv_hal_set_clock(struct nv_fermi_priv *priv, int dom, u32 target_khz,
                     u32 *actual_khz) {
  int ret;

  if (!priv)
    return -EINVAL;
  ret = nv_hal_write_gate(priv, "set_clock");
  if (ret)
    return ret;
  if (!priv->hw || !priv->hw->set_clock)
    return -EOPNOTSUPP;
  return priv->hw->set_clock(priv, dom, target_khz, actual_khz);
}

int nv_hal_set_voltage(struct nv_fermi_priv *priv, u32 uv) {
  int ret;

  if (!priv)
    return -EINVAL;
  ret = nv_hal_write_gate(priv, "set_voltage");
  if (ret)
    return ret;
  if (!priv->hw || !priv->hw->set_voltage)
    return -EOPNOTSUPP;
  return priv->hw->set_voltage(priv, uv);
}

int nv_hal_set_fan(struct nv_fermi_priv *priv, int percent) {
  int ret;

  if (!priv)
    return -EINVAL;
  ret = nv_hal_write_gate(priv, "set_fan");
  if (ret)
    return ret;
  if (!priv->hw || !priv->hw->set_fan)
    return -EOPNOTSUPP;
  return priv->hw->set_fan(priv, percent);
}

/* Hardware readback: read a register and compare the masked value with the
 * value that was expected.  A short bounded retry covers a register that
 * needs a moment to settle; there is no unbounded wait. */
#define NV_READBACK_TRIES 3
int nv_hal_readback(struct nv_fermi_priv *priv, u32 reg, u32 mask, u32 expect,
                    u32 *actual) {
  u32 v = 0;
  int i;

  if (!priv)
    return -EINVAL;
  if (!nv_bar0_range_ok(priv, reg)) {
    nv_bar0_bad_access(priv, reg, "readback");
    return -EIO;
  }
  for (i = 0; i < NV_READBACK_TRIES; i++) {
    v = nv_rd32(priv, reg);
    if (priv->mmio_fault)
      return -EIO;
    if ((v & mask) == (expect & mask)) {
      if (actual)
        *actual = v;
      return 0;
    }
    if (i + 1 < NV_READBACK_TRIES)
      udelay(10);
  }
  if (actual)
    *actual = v;
  return -EIO;
}

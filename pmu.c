// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - PPWR hardware busyness counters (Phase 4b)
 *
 * Clean-room implementation for GF108 (0xC1) PPWR_IDLE slots 0..4:
 *   0x10a504 + i*0x10  IDLE_MASK(i)
 *   0x10a508 + i*0x10  IDLE_COUNT(i)  (31-bit counter, mask & 0x7fffffff)
 *   0x10a50c + i*0x10  IDLE_CTRL(i)   (bits 1:0: 3 = ALWAYS, 2 = BUSY)
 *
 * Slot allocation:
 *   Slot 0: mask = 0x00000000 (ALWAYS reference clock), ctrl |= 3
 *   Slot 1: mask = 0x00000001 (GR),                     ctrl |= 2
 *   Slot 2: mask = 0x00000080 (FB),                     ctrl |= 2
 *   Slot 3: mask = 0x00000070 (VDEC),                   ctrl |= 2
 *   Slot 4: mask = 0x00180000 (CE),                     ctrl |= 2
 *
 * Counter arming is read-support initialization (like the thermal sensor)
 * and does not change clocks, voltages, or fan state.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

#define NV_PPWR_IDLE_MASK(i)  (0x10a504u + ((i) * 0x10u))
#define NV_PPWR_IDLE_COUNT(i) (0x10a508u + ((i) * 0x10u))
#define NV_PPWR_IDLE_CTRL(i)  (0x10a50cu + ((i) * 0x10u))
#define NV_PPWR_COUNT_MASK    0x7fffffffu
#define NV_PPWR_COUNT_RESET   0x80000000u

static const u32 nv_ppwr_slot_masks[NV_PMU_SLOT_COUNT] = {
    [NV_PMU_SLOT_GR]   = 0x00000001u,
    [NV_PMU_SLOT_FB]   = 0x00000080u,
    [NV_PMU_SLOT_VDEC] = 0x00000070u,
    [NV_PMU_SLOT_CE]   = 0x00180000u,
};

static bool nv_pmu_bar0_ok(struct nv_fermi_priv *priv) {
  u32 i;

  for (i = 0; i <= NV_PMU_SLOT_COUNT; i++) {
    if (!nv_bar0_range_ok(priv, NV_PPWR_IDLE_MASK(i)) ||
        !nv_bar0_range_ok(priv, NV_PPWR_IDLE_COUNT(i)) ||
        !nv_bar0_range_ok(priv, NV_PPWR_IDLE_CTRL(i)))
      return false;
  }
  return true;
}

int nv_fermi_pmu_init(struct nv_fermi_priv *priv) {
  u32 i;
  int ret;

  if (!priv)
    return -EINVAL;
  priv->pmu_ready = false;
  priv->pmu_primed = false;

  if (!nv_pmu_bar0_ok(priv))
    return -ENODEV;

  /* Slot 0: free-running reference clock (mode 3 = ALWAYS) */
  nv_wr32(priv, NV_PPWR_IDLE_MASK(0), 0x00000000u);
  nv_mask32(priv, NV_PPWR_IDLE_CTRL(0), 0x3u, 0x3u);
  ret = nv_hal_readback(priv, NV_PPWR_IDLE_CTRL(0), 0x3u, 0x3u, NULL);
  if (ret) {
    pr_warn_ratelimited(DRV_NAME ": pmu: PPWR_IDLE slot 0 readback failed\n");
    return -EIO;
  }

  /* Slots 1..4: per-engine busy counters (mode 2 = BUSY) */
  for (i = 0; i < NV_PMU_SLOT_COUNT; i++) {
    u32 slot = i + 1u;

    nv_wr32(priv, NV_PPWR_IDLE_COUNT(slot), NV_PPWR_COUNT_RESET);
    nv_wr32(priv, NV_PPWR_IDLE_MASK(slot), nv_ppwr_slot_masks[i]);
    nv_mask32(priv, NV_PPWR_IDLE_CTRL(slot), 0x3u, 0x2u);
  }
  if (priv->mmio_fault)
    return -EIO;

  priv->pmu_ready = true;
  return 0;
}

int nv_fermi_pmu_sample(struct nv_fermi_priv *priv, struct nv_pmu_busy *out) {
  u32 ref, cnt[NV_PMU_SLOT_COUNT], delta_ref;
  u32 i;

  if (!priv || !out)
    return -EINVAL;
  memset(out, 0, sizeof(*out));
  if (!priv->pmu_ready)
    return -ENODEV;
  if (!nv_pmu_bar0_ok(priv))
    return -EIO;

  /* Re-arm if slot 0 stopped (e.g. GPU reset). */
  if ((nv_rd32(priv, NV_PPWR_IDLE_CTRL(0)) & 0x3u) != 0x3u) {
    int ret = nv_fermi_pmu_init(priv);

    if (ret)
      return ret;
  }

  ref = nv_rd32(priv, NV_PPWR_IDLE_COUNT(0)) & NV_PPWR_COUNT_MASK;
  for (i = 0; i < NV_PMU_SLOT_COUNT; i++)
    cnt[i] = nv_rd32(priv, NV_PPWR_IDLE_COUNT(i + 1u)) & NV_PPWR_COUNT_MASK;
  if (priv->mmio_fault)
    return -EIO;

  out->raw_ref = ref;
  for (i = 0; i < NV_PMU_SLOT_COUNT; i++)
    out->raw_cnt[i] = cnt[i];

  if (!priv->pmu_primed) {
    priv->pmu_last_ref = ref;
    for (i = 0; i < NV_PMU_SLOT_COUNT; i++)
      priv->pmu_last_cnt[i] = cnt[i];
    priv->pmu_primed = true;
    return 0;
  }

  delta_ref = (ref - priv->pmu_last_ref) & NV_PPWR_COUNT_MASK;
  priv->pmu_last_ref = ref;
  if (!delta_ref) {
    for (i = 0; i < NV_PMU_SLOT_COUNT; i++)
      priv->pmu_last_cnt[i] = cnt[i];
    return 0;
  }

  for (i = 0; i < NV_PMU_SLOT_COUNT; i++) {
    u32 delta_cnt = (cnt[i] - priv->pmu_last_cnt[i]) & NV_PPWR_COUNT_MASK;
    u32 pct = (u32)(((u64)delta_cnt * 100ull) / (u64)delta_ref);

    if (pct > 100u)
      pct = 100u;
    out->pct[i] = (u8)pct;
    priv->pmu_last_cnt[i] = cnt[i];
  }

  return 0;
}

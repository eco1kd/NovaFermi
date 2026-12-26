// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - clock monitor (Phase 4, read-only)
 *
 * Reads SPPLL0/SPPLL1, the memory PLL and the per-engine PLL/divider
 * registers and derives the frequency the card is running at.  Nothing in
 * this file writes a register: the clock monitor reports what the hardware
 * is doing and never changes it.
 *
 * Register map (GF100/GF108 class clock controller):
 *   0x137000 + idx*0x20  engine PLL idx: +0 ctrl (bit0 enable, bit2 sync,
 *                        bit17 lock), +4 coef (P<<16 | N<<8 | M)
 *   0x137100             engine clock source select (bit idx: 0 div, 1 PLL)
 *   0x137160 + idx*4     divider path source (0 crystal, 2 = 100 MHz,
 *                        3 = VCO; bit8 selects SPPLL1 instead of SPPLL0)
 *   0x1371d0 + idx*4     divider path input divider (bit31 enable,
 *                        bits 0..5 and 8..13 = div-2)
 *   0x137250 + idx*4     final divider: bits 0..5 = divider-path field,
 *                        8..13 = PLL-path field, bit31 = shared output
 *                        divider enable
 *   0x137300 / 0x137310  memory divider path source / divider
 *   0x132000 / 0x132004  memory PLL ctrl / coef (ref PLL at 0x132020)
 *   0x1373f0 bit1        memory clock source select (0 divider, 1 MPLL)
 *   0x00e800 / 0x00e820  SPPLL0 / SPPLL1
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

#define NV_CLK_SEL_REG 0x137100
#define NV_CLK_SRC_REG(idx) (0x137160 + (idx) * 4)
#define NV_CLK_DDIV_REG(idx) (0x1371d0 + (idx) * 4)
#define NV_CLK_MDIV_REG(idx) (0x137250 + (idx) * 4)
#define NV_CLK_PLL_REG(idx) (0x137000 + (idx) * 0x20)
#define NV_CLK_PLL_CTRL BIT(0)
#define NV_CLK_PLL_SYNC BIT(2)
#define NV_CLK_PLL_LOCK 0x00020000

#define NV_MEM_SRC_REG 0x137300
#define NV_MEM_DIV_REG 0x137310
#define NV_MEM_SEL_REG 0x1373f0
#define NV_MEM_SEL_PLL BIT(1)
#define NV_MPLL_REG 0x132000

/* 0x137250 fields.  bit31 enables the output divider for whichever path is
 * selected, bits 0..5 divide the divider path and bits 8..13 the PLL path. */
#define NV_CLK_MDIV_EN 0x80000000u
#define NV_CLK_MDIV_DIV_MASK 0x0000003fu
#define NV_CLK_MDIV_PLL_MASK 0x00003f00u

/* Engines with a private engine PLL: indices 0..7 (0x137000..0x1370e0). */
static inline bool nv_clk_has_pll(int idx) {
  return idx >= 0 && idx < NV_CLK_PLL_MAX;
}

/* ---- read side ------------------------------------------------------ */

static u32 nv_clk_read_div(struct nv_fermi_priv *priv, int doff, u32 dsrc,
                           u32 dctl);

/* SPPLL0 / SPPLL1: crystal * N / (M * P), P forced to 1 on these PLLs. */
static u32 nv_clk_sppll(struct nv_fermi_priv *priv, int which) {
  u32 pll = which ? 0x00e820 : 0x00e800;
  u32 ctrl = nv_rd32(priv, pll);
  u32 coef = nv_rd32(priv, pll + 0x04);
  u32 N = (coef & 0x0000ff00) >> 8;
  u32 M = coef & 0x000000ff;

  if (!(ctrl & 0x00000001))
    return 0;
  if (!M || !N)
    return 0;

  /* P is forced to 1 for the SPPLLs. */
  return (u32)(((u64)priv->crystal_khz * N) / M);
}

static u32 nv_clk_read_vco(struct nv_fermi_priv *priv, u32 dsrc) {
  u32 ssrc = nv_rd32(priv, dsrc);

  if (!(ssrc & 0x00000100))
    return nv_clk_sppll(priv, 0);
  return nv_clk_sppll(priv, 1);
}

static u32 nv_clk_read_pll(struct nv_fermi_priv *priv, u32 pll) {
  u32 ctrl = nv_rd32(priv, pll + 0x00);
  u32 coef = nv_rd32(priv, pll + 0x04);
  u32 P = (coef & 0x003f0000) >> 16;
  u32 N = (coef & 0x0000ff00) >> 8;
  u32 M = coef & 0x000000ff;
  u32 sclk;

  if (!(ctrl & 0x00000001))
    return 0;

  if (pll >= 0x137000 && pll < 0x137100) {
    /* every engine PLL (idx 0..7, 0x137000..0x1370e0) takes its reference
     * from the same input divider. */
    sclk = nv_clk_read_div(priv, (int)((pll - 0x137000) / 0x20), 0x137120,
                           0x137140);
  } else {
    switch (pll) {
    case 0x00e800:
    case 0x00e820:
      sclk = priv->crystal_khz;
      P = 1;
      break;
    case 0x132000:
      sclk = nv_clk_read_pll(priv, 0x132020);
      break;
    case 0x132020:
      sclk = nv_clk_read_div(priv, 0, 0x137320, 0x137330);
      break;
    default:
      return 0;
    }
  }

  if (!M || !P)
    return 0;

  return (u32)(((u64)sclk * N) / M / P);
}

static u32 nv_clk_read_div(struct nv_fermi_priv *priv, int doff, u32 dsrc,
                           u32 dctl) {
  u32 ssrc = nv_rd32(priv, dsrc + doff * 4);
  u32 sclk, sctl, sdiv = 2;

  switch (ssrc & 0x00000003) {
  case 0:
    if ((ssrc & 0x00030000) != 0x00030000)
      return priv->crystal_khz;
    return 108000;
  case 2:
    return 100000;
  case 3:
    sclk = nv_clk_read_vco(priv, dsrc + doff * 4);

    /* Memory clock sits at divider offset 0 despite its other location */
    if (doff <= 2) {
      sctl = nv_rd32(priv, dctl + doff * 4);
      if (sctl & 0x80000000) {
        if (ssrc & 0x100)
          sctl >>= 8;
        sdiv = (sctl & 0x3f) + 2;
      }
    }

    return (u32)(((u64)sclk * 2) / sdiv);
  default:
    return 0;
  }
}

/* Engine clock divider idx (0x00 = GPC/core) */
static u32 nv_clk_read_eng(struct nv_fermi_priv *priv, int idx) {
  u32 sctl = nv_rd32(priv, NV_CLK_MDIV_REG(idx));
  u32 ssel = nv_rd32(priv, NV_CLK_SEL_REG);
  u32 sclk, sdiv;

  if (ssel & (1u << idx)) {
    if (nv_clk_has_pll(idx))
      sclk = nv_clk_read_pll(priv, NV_CLK_PLL_REG(idx));
    else
      sclk = nv_clk_read_pll(priv, 0x1370e0);
    sdiv = ((sctl & NV_CLK_MDIV_PLL_MASK) >> 8) + 2;
  } else {
    sclk = nv_clk_read_div(priv, idx, 0x137160, 0x1371d0);
    sdiv = (sctl & NV_CLK_MDIV_DIV_MASK) + 2;
  }

  if (sctl & NV_CLK_MDIV_EN)
    return (u32)(((u64)sclk * 2) / sdiv);
  return sclk;
}

/* On GF108, engine 0 (GPC PLL) runs at the shader clock (2x core); real core
 * clock is half of the GPC PLL frequency. */
u32 nv_fermi_clk_core_khz(struct nv_fermi_priv *priv) {
  return nv_clk_read_eng(priv, NV_CLK_ENG_CORE) / 2u;
}

/* PERF clock domain -> engine clock index (the two enums use different
 * numbering: the PERF table orders the sub-entries, the clock controller is
 * addressed by engine index). */
int nv_fermi_clk_domain_engine(int dom) {
  switch (dom) {
  case NV_CLK_CORE:
    return NV_CLK_ENG_CORE;
  case NV_CLK_ROP:
    return NV_CLK_ENG_ROP;
  case NV_CLK_HUBK07:
    return NV_CLK_ENG_HUBK07;
  case NV_CLK_HUBK06:
    return NV_CLK_ENG_HUBK06;
  case NV_CLK_HUBK01:
    return NV_CLK_ENG_HUBK01;
  case NV_CLK_COPY:
    return NV_CLK_ENG_COPY;
  case NV_CLK_PMU:
    return NV_CLK_ENG_PMU;
  case NV_CLK_VDEC:
    return NV_CLK_ENG_VDEC;
  default:
    return -1;
  }
}

/* Live frequency of any PERF table domain (0 = cannot be determined). */
u32 nv_fermi_clk_domain_khz(struct nv_fermi_priv *priv, int dom) {
  int idx;

  if (dom == NV_CLK_CORE)
    return nv_fermi_clk_core_khz(priv);
  if (dom == NV_CLK_MEMORY)
    return nv_fermi_clk_mem_khz(priv);
  idx = nv_fermi_clk_domain_engine(dom);
  if (idx < 0)
    return 0;
  return nv_clk_read_eng(priv, idx);
}

u32 nv_fermi_clk_mem_khz(struct nv_fermi_priv *priv) {
  if (nv_rd32(priv, NV_MEM_SEL_REG) & NV_MEM_SEL_PLL)
    return nv_clk_read_pll(priv, NV_MPLL_REG);
  return nv_clk_read_div(priv, 0, NV_MEM_SRC_REG, NV_MEM_DIV_REG);
}

void nv_fermi_log_clocks(struct nv_fermi_priv *priv) {
  u32 sppll0 = nv_clk_sppll(priv, 0);
  u32 sppll1 = nv_clk_sppll(priv, 1);
  u32 core = nv_fermi_clk_core_khz(priv);
  u32 mem = nv_fermi_clk_mem_khz(priv);

  pr_info(DRV_NAME ": clocks (read-only): crystal=%u kHz SPPLL0=%u kHz "
                   "SPPLL1=%u kHz\n",
          priv->crystal_khz, sppll0, sppll1);
  pr_info(DRV_NAME ": clocks (read-only): core/GPC=%u kHz (%u MHz) "
                   "memory=%u kHz (%u MHz)\n",
          core, core / 1000, mem, mem / 1000);
}

/* ---- PLL lock check (bounded) --------------------------------------- */

/* Poll the lock bit of one PLL with a bounded timeout.  A PLL that is not
 * enabled has nothing to lock: *locked = false and 0 is returned.  The
 * timeout is short on purpose - the monitor checks a PLL it did not program,
 * it never waits for it to settle.  -ETIMEDOUT means "enabled but not
 * locked within timeout_us", -EIO an MMIO fault. */
int nv_fermi_clk_pll_lock(struct nv_fermi_priv *priv, u32 pll_reg,
                          u32 timeout_us, bool *locked) {
  u32 ctrl, waited = 0;

  if (!priv || !locked)
    return -EINVAL;
  *locked = false;
  ctrl = nv_rd32(priv, pll_reg);
  if (priv->mmio_fault)
    return -EIO;
  if (!(ctrl & NV_CLK_PLL_CTRL))
    return 0;
  for (;;) {
    if (ctrl & NV_CLK_PLL_LOCK) {
      *locked = true;
      return 0;
    }
    if (waited >= timeout_us)
      return -ETIMEDOUT;
    if (waited < 1000) {
      udelay(50);
      waited += 50;
    } else {
      usleep_range(150, 250);
      waited += 200;
    }
    ctrl = nv_rd32(priv, pll_reg);
    if (priv->mmio_fault)
      return -EIO;
  }
}

/* ---- full clock status (clock monitor output) ----------------------- */

int nv_fermi_clk_status(struct nv_fermi_priv *priv,
                        struct nv_clk_status *out) {
  bool pll_en[NV_CLK_PLL_MAX], pll_lock[NV_CLK_PLL_MAX];
  u32 ssel, mem_sel, mem_src, mem_div;
  int idx, i;

  if (!priv || !out)
    return -EINVAL;
  memset(out, 0, sizeof(*out));

  out->crystal_khz = priv->crystal_khz;
  out->sppll_khz[0] = nv_clk_sppll(priv, 0);
  out->sppll_khz[1] = nv_clk_sppll(priv, 1);
  out->sppll_enabled[0] = !!(nv_rd32(priv, 0x00e800) & 0x00000001);
  out->sppll_enabled[1] = !!(nv_rd32(priv, 0x00e820) & 0x00000001);

  /* PLL status: enable and lock bits of every engine PLL.  A PLL that is
   * enabled but does not report lock inside the bounded poll is reported as
   * unlocked and flagged (pll_lock_timeout); the read never hangs. */
  for (i = 0; i < NV_CLK_PLL_MAX; i++) {
    u32 ctrl = nv_rd32(priv, NV_CLK_PLL_REG(i));
    bool locked = false;

    if (priv->mmio_fault)
      return -EIO;
    pll_en[i] = !!(ctrl & NV_CLK_PLL_CTRL);
    pll_lock[i] = !!(ctrl & NV_CLK_PLL_LOCK);
    if (pll_en[i] && !pll_lock[i]) {
      int ret = nv_fermi_clk_pll_lock(priv, NV_CLK_PLL_REG(i),
                                      NV_CLK_PLL_LOCK_TIMEOUT_US, &locked);
      if (ret == -EIO)
        return -EIO;
      if (ret == -ETIMEDOUT)
        out->pll_lock_timeout = true;
      pll_lock[i] = locked;
    }
  }

  ssel = nv_rd32(priv, NV_CLK_SEL_REG);
  if (priv->mmio_fault)
    return -EIO;

  for (idx = 0; idx < NV_CLK_ENG_MAX; idx++) {
    struct nv_clk_domain_status *d = &out->eng[idx];
    u32 mdiv = nv_rd32(priv, NV_CLK_MDIV_REG(idx));
    u32 src = nv_rd32(priv, NV_CLK_SRC_REG(idx));
    u32 ddiv = nv_rd32(priv, NV_CLK_DDIV_REG(idx));
    int pidx;

    if (priv->mmio_fault)
      return -EIO;
    d->mdiv_raw = mdiv;
    d->dsrc_raw = src;
    d->ddiv_raw = ddiv;
    d->path = (ssel >> idx) & 1u;
    d->source = src & 0x00000003u;
    d->khz = nv_clk_read_eng(priv, idx);
    d->pll_idx = 0xff;
    if (d->path) {
      pidx = nv_clk_has_pll(idx) ? idx : NV_CLK_PLL_MAX - 1;
      d->pll_idx = (u8)pidx;
      d->pll_enabled = pll_en[pidx];
      d->pll_locked = pll_lock[pidx];
      d->divider = (mdiv & NV_CLK_MDIV_EN)
                       ? ((mdiv & NV_CLK_MDIV_PLL_MASK) >> 8) + 2
                       : 0;
    } else {
      d->divider = (mdiv & NV_CLK_MDIV_EN)
                       ? (mdiv & NV_CLK_MDIV_DIV_MASK) + 2
                       : 0;
    }
  }

  /* Memory clock path. On GF108, engine 0 (GPC PLL) is 2x core_khz. */
  out->gpc_khz = out->eng[NV_CLK_ENG_CORE].khz;
  out->core_khz = out->gpc_khz / 2u;
  out->mem_khz = nv_fermi_clk_mem_khz(priv);
  mem_sel = nv_rd32(priv, NV_MEM_SEL_REG);
  mem_src = nv_rd32(priv, NV_MEM_SRC_REG);
  mem_div = nv_rd32(priv, NV_MEM_DIV_REG);
  out->mpll_khz = nv_clk_read_pll(priv, NV_MPLL_REG);
  if (priv->mmio_fault)
    return -EIO;
  out->mem_pll_selected = !!(mem_sel & NV_MEM_SEL_PLL);
  {
    u32 ctrl = nv_rd32(priv, NV_MPLL_REG);
    bool locked = false;

    out->mpll_enabled = !!(ctrl & NV_CLK_PLL_CTRL);
    out->mpll_locked = !!(ctrl & NV_CLK_PLL_LOCK);
    if (out->mpll_enabled && !out->mpll_locked) {
      int ret = nv_fermi_clk_pll_lock(priv, NV_MPLL_REG,
                                      NV_CLK_PLL_LOCK_TIMEOUT_US, &locked);
      if (ret == -EIO)
        return -EIO;
      if (ret == -ETIMEDOUT)
        out->pll_lock_timeout = true;
      out->mpll_locked = locked;
    }
  }
  out->mem_src_raw = mem_src;
  out->mem_div_raw = mem_div;
  out->mem_source = mem_src & 0x00000003u;
  {
    /* The memory divider field moves to bits 8..13 when the memory clock
     * runs from SPPLL1 (dsrc bit8), exactly as nv_clk_read_div() decodes
     * it. */
    u32 d = (mem_src & 0x00000100) ? (mem_div >> 8) : mem_div;

    out->mem_divider = (mem_div & NV_CLK_MDIV_EN) ? (d & 0x3fu) + 2 : 0;
  }

  return priv->mmio_fault ? -EIO : 0;
}

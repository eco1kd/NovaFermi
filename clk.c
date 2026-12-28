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
#define NV_CLK_RSRC_REG(idx) (0x137120 + (idx) * 4)
#define NV_CLK_RDIV_REG(idx) (0x137140 + (idx) * 4)
#define NV_CLK_SRC_REG(idx) (0x137160 + (idx) * 4)
#define NV_CLK_DDIV_REG(idx) (0x1371d0 + (idx) * 4)
#define NV_CLK_MDIV_REG(idx) (0x137250 + (idx) * 4)
#define NV_CLK_PLL_REG(idx) (0x137000 + (idx) * 0x20)
#define NV_CLK_PLL_CTRL BIT(0)
#define NV_CLK_PLL_IDDQ BIT(1)
#define NV_CLK_PLL_SYNC BIT(2)
#define NV_CLK_PLL_ENB_LCKDET BIT(4)
#define NV_CLK_PLL_LOCK 0x00020000
#define NV_CLK_RDIV_XTAL_EN 0x81200000u

/* GF108 (0xC1) PTHERM DI/DT slowdown bracket registers for GPC (idx=0) */
#define NV_PTHERM_CTRL1 0x020004u
#define NV_PTHERM_DIDT_CFG 0x020130u
#define NV_PTHERM_GPC_FSRM2 0x020160u
#define NV_PTHERM_GPC_FSRM3 0x020180u
#define NV_PTHERM_GPC_FSRM4 0x0201a0u
#define NV_PTHERM_GF108_GPC_CODE 0x0eu
#define NV_PTHERM_GF108_GPC_FSRM2_VAL \
  ((NV_PTHERM_GF108_GPC_CODE << 16) | 0x80u | NV_PTHERM_GF108_GPC_CODE)
#define NV_PTHERM_GF108_GPC_FSRM4_VAL 0x00004040u

#define NV_MEM_SRC_REG 0x137300
#define NV_MEM_DIV_REG 0x137310
#define NV_MPLL_RSRC_REG 0x137320
#define NV_MPLL_RDIV_REG 0x137330
#define NV_MPLL_RDIV_GF108_VCO 0x81200606u
#define NV_MEM_MUX_REG 0x137360
#define NV_MEM_MUX_BYPASS BIT(0)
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
      /* GF108 (0xC1) has no REFPLL at 0x132020 (forbidden register); MPLL
       * takes its reference directly from the 0x137320/0x137330 divider. */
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

/* ---- Phase 4b: boot snapshot, safe clock switching & rollback -------- */

static bool nv_clk_core_regs_ok(struct nv_fermi_priv *priv) {
  return nv_bar0_range_ok(priv, NV_CLK_SEL_REG) &&
         nv_bar0_range_ok(priv, NV_CLK_PLL_REG(NV_CLK_ENG_CORE)) &&
         nv_bar0_range_ok(priv, NV_CLK_PLL_REG(NV_CLK_ENG_CORE) + 4u) &&
         nv_bar0_range_ok(priv, 0x137120u) &&
         nv_bar0_range_ok(priv, 0x137140u) &&
         nv_bar0_range_ok(priv, NV_CLK_SRC_REG(NV_CLK_ENG_CORE)) &&
         nv_bar0_range_ok(priv, NV_CLK_DDIV_REG(NV_CLK_ENG_CORE)) &&
         nv_bar0_range_ok(priv, NV_CLK_MDIV_REG(NV_CLK_ENG_CORE));
}

static bool nv_clk_mem_regs_ok(struct nv_fermi_priv *priv) {
  return nv_bar0_range_ok(priv, NV_MPLL_REG) &&
         nv_bar0_range_ok(priv, NV_MPLL_REG + 4u) &&
         nv_bar0_range_ok(priv, NV_MEM_SRC_REG) &&
         nv_bar0_range_ok(priv, NV_MEM_DIV_REG) &&
         nv_bar0_range_ok(priv, 0x137320u) &&
         nv_bar0_range_ok(priv, 0x137330u) &&
         nv_bar0_range_ok(priv, NV_MEM_MUX_REG) &&
         nv_bar0_range_ok(priv, NV_MEM_SEL_REG);
}

/* Snapshot safe boot clock registers at probe() for rollback/restore.
 * Never touches GF108 forbidden registers (0x10fe20/24, 0x132020/24,
 * 0x10f918..6c) or display hub clocks (hubk01/06/07). */
int nv_fermi_clk_init(struct nv_fermi_priv *priv) {
  if (!priv)
    return -EINVAL;
  priv->clk_saved = false;
  priv->clk_modified = false;

  if (!nv_clk_core_regs_ok(priv) || !nv_clk_mem_regs_ok(priv) ||
      !nv_bar0_range_ok(priv, 0x00e800u) ||
      !nv_bar0_range_ok(priv, 0x00e804u) ||
      !nv_bar0_range_ok(priv, 0x00e820u) ||
      !nv_bar0_range_ok(priv, 0x00e824u))
    return -ENODEV;

  priv->clk_saved_ssel = nv_rd32(priv, NV_CLK_SEL_REG);
  priv->clk_saved_core_pll_ctrl =
      nv_rd32(priv, NV_CLK_PLL_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_core_pll_coef =
      nv_rd32(priv, NV_CLK_PLL_REG(NV_CLK_ENG_CORE) + 4u);
  priv->clk_saved_core_rsrc = nv_rd32(priv, NV_CLK_RSRC_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_core_rdiv = nv_rd32(priv, NV_CLK_RDIV_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_core_dsrc = nv_rd32(priv, NV_CLK_SRC_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_core_ddiv = nv_rd32(priv, NV_CLK_DDIV_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_core_mdiv = nv_rd32(priv, NV_CLK_MDIV_REG(NV_CLK_ENG_CORE));
  priv->clk_saved_mem_sel = nv_rd32(priv, NV_MEM_SEL_REG);
  priv->clk_saved_mem_mux = nv_rd32(priv, NV_MEM_MUX_REG);
  priv->clk_saved_mem_src = nv_rd32(priv, NV_MEM_SRC_REG);
  priv->clk_saved_mem_div = nv_rd32(priv, NV_MEM_DIV_REG);
  priv->clk_saved_mpll_rsrc = nv_rd32(priv, NV_MPLL_RSRC_REG);
  priv->clk_saved_mpll_rdiv = nv_rd32(priv, NV_MPLL_RDIV_REG);
  priv->clk_saved_mpll_ctrl = nv_rd32(priv, NV_MPLL_REG);
  priv->clk_saved_mpll_coef = nv_rd32(priv, NV_MPLL_REG + 4u);
  priv->clk_saved_sppll0_ctrl = nv_rd32(priv, 0x00e800u);
  priv->clk_saved_sppll0_coef = nv_rd32(priv, 0x00e804u);
  priv->clk_saved_sppll1_ctrl = nv_rd32(priv, 0x00e820u);
  priv->clk_saved_sppll1_coef = nv_rd32(priv, 0x00e824u);

  if (priv->mmio_fault)
    return -EIO;
  priv->clk_saved = true;
  return 0;
}

struct nv_ptherm_didt_save {
  bool on;
  u32 ctrl1;
  u32 fsrm2;
  u32 fsrm3;
  u32 fsrm4;
};

static bool nv_clk_ptherm_regs_ok(struct nv_fermi_priv *priv) {
  return nv_bar0_range_ok(priv, NV_PTHERM_CTRL1) &&
         nv_bar0_range_ok(priv, NV_PTHERM_DIDT_CFG) &&
         nv_bar0_range_ok(priv, NV_PTHERM_GPC_FSRM2) &&
         nv_bar0_range_ok(priv, NV_PTHERM_GPC_FSRM3) &&
         nv_bar0_range_ok(priv, NV_PTHERM_GPC_FSRM4);
}

static void nv_clk_ptherm_leave(struct nv_fermi_priv *priv,
                                struct nv_ptherm_didt_save *sv) {
  if (!sv || !sv->on)
    return;
  nv_wr32(priv, NV_PTHERM_GPC_FSRM2, sv->fsrm2);
  nv_wr32(priv, NV_PTHERM_GPC_FSRM3, sv->fsrm3);
  nv_wr32(priv, NV_PTHERM_GPC_FSRM4, sv->fsrm4);
  nv_wr32(priv, NV_PTHERM_CTRL1, sv->ctrl1);
  sv->on = false;
}

/* Enter GF108 PTHERM DI/DT slowdown bracket before switching GPC (idx=0)
 * mux 0x137100 or post-divider 0x137250. Computes deterministic settle delay
 * from 0x020130 (never polls 0x0201e0). */
static int nv_clk_ptherm_enter(struct nv_fermi_priv *priv,
                               struct nv_ptherm_didt_save *sv) {
  u32 b1, wait_ns, wait_us;
  int ret;

  sv->on = false;
  if (!nv_clk_ptherm_regs_ok(priv))
    return -ENODEV;

  sv->ctrl1 = nv_rd32(priv, NV_PTHERM_CTRL1);
  sv->fsrm2 = nv_rd32(priv, NV_PTHERM_GPC_FSRM2);
  sv->fsrm3 = nv_rd32(priv, NV_PTHERM_GPC_FSRM3);
  sv->fsrm4 = nv_rd32(priv, NV_PTHERM_GPC_FSRM4);
  if (priv->mmio_fault)
    return -EIO;

  nv_wr32(priv, NV_PTHERM_GPC_FSRM2, NV_PTHERM_GF108_GPC_FSRM2_VAL);
  nv_wr32(priv, NV_PTHERM_GPC_FSRM3, NV_PTHERM_GF108_GPC_CODE);
  nv_wr32(priv, NV_PTHERM_GPC_FSRM4, NV_PTHERM_GF108_GPC_FSRM4_VAL);
  nv_wr32(priv, NV_PTHERM_CTRL1, sv->ctrl1 & ~0x1ffu);
  sv->on = true;

  ret = nv_hal_readback(priv, NV_PTHERM_CTRL1, 0x1ffu, 0u, NULL);
  if (ret) {
    nv_clk_ptherm_leave(priv, sv);
    return -EIO;
  }

  b1 = (nv_rd32(priv, NV_PTHERM_DIDT_CFG) >> 8) & 0xfu;
  wait_ns = (u32)(((1ull << (b1 + 6u)) * 1000ull) / 27ull);
  if (wait_ns < 2000u)
    wait_ns = 2000u;
  if (wait_ns > 300000u)
    wait_ns = 300000u;
  wait_us = (wait_ns + 999u) / 1000u;
  udelay(wait_us);
  return 0;
}

/* Switch GPC (idx=0) mux 0x137100 bit 0 inside the mandatory GF108 PTHERM
 * DI/DT bracket.  Ordering per the reference (gf100_clk_prog_1/3/4): the mux
 * is switched and confirmed FIRST; only afterwards (still inside the bracket)
 * the post-divider fields of 0x137250 are updated, by mask 0x00003f3f.  Bit 31
 * (output divider enable) is NEVER cleared: dropping it stops the GPC output
 * clock and the glitch-free mux can no longer switch. */
#define NV_CLK_MDIV_FIELDS 0x00003f3fu

static int nv_clk_gpc_mux_switch(struct nv_fermi_priv *priv, bool to_pll,
                                 bool update_mdiv, u32 mdiv_fields) {
  struct nv_ptherm_didt_save sv;
  u32 bit = 1u << NV_CLK_ENG_CORE;
  u32 want = to_pll ? bit : 0u;
  u32 waited = 0;
  int ret;

  ret = nv_clk_ptherm_enter(priv, &sv);
  if (ret)
    return ret;

  nv_mask32(priv, NV_CLK_SEL_REG, bit, want);

  while ((nv_rd32(priv, NV_CLK_SEL_REG) & bit) != want) {
    if (priv->mmio_fault) {
      nv_clk_ptherm_leave(priv, &sv);
      return -EIO;
    }
    if (waited >= NV_CLK_PLL_LOCK_TIMEOUT_US) {
      nv_clk_ptherm_leave(priv, &sv);
      return -ETIMEDOUT;
    }
    udelay(5);
    waited += 5;
  }

  ret = nv_hal_readback(priv, NV_CLK_SEL_REG, bit, want, NULL);
  if (!ret && update_mdiv) {
    mdiv_fields &= NV_CLK_MDIV_FIELDS;
    nv_mask32(priv, NV_CLK_MDIV_REG(NV_CLK_ENG_CORE), NV_CLK_MDIV_FIELDS,
              mdiv_fields);
    ret = nv_hal_readback(priv, NV_CLK_MDIV_REG(NV_CLK_ENG_CORE),
                          NV_CLK_MDIV_FIELDS, mdiv_fields, NULL);
  }
  nv_clk_ptherm_leave(priv, &sv);
  return ret;
}

static void nv_fermi_clk_rollback_hw(struct nv_fermi_priv *priv) {
  u32 pll_reg = NV_CLK_PLL_REG(NV_CLK_ENG_CORE);
  u32 saved_fields;

  if (!priv || !priv->clk_saved)
    return;
  if (!nv_clk_core_regs_ok(priv) || !nv_clk_mem_regs_ok(priv))
    return;

  /* Safe core rollback: park on divider path inside the PTHERM DI/DT bracket
   * (mux first, then post-divider fields only; bit 31 untouched), restore
   * ref & PLL with ENB_LCKDET=0, then restore the mux. */
  saved_fields = priv->clk_saved_core_mdiv & NV_CLK_MDIV_FIELDS;
  if (nv_clk_gpc_mux_switch(priv, false, true, saved_fields)) {
    nv_mask32(priv, NV_CLK_SEL_REG, 1u << NV_CLK_ENG_CORE, 0u);
    nv_mask32(priv, NV_CLK_MDIV_REG(NV_CLK_ENG_CORE), NV_CLK_MDIV_FIELDS,
              saved_fields);
  }
  nv_wr32(priv, NV_CLK_RSRC_REG(NV_CLK_ENG_CORE), priv->clk_saved_core_rsrc);
  nv_wr32(priv, NV_CLK_RDIV_REG(NV_CLK_ENG_CORE), priv->clk_saved_core_rdiv);
  nv_wr32(priv, NV_CLK_SRC_REG(NV_CLK_ENG_CORE), priv->clk_saved_core_dsrc);
  nv_wr32(priv, NV_CLK_DDIV_REG(NV_CLK_ENG_CORE), priv->clk_saved_core_ddiv);
  nv_wr32(priv, pll_reg + 4u, priv->clk_saved_core_pll_coef);
  nv_wr32(priv, pll_reg, priv->clk_saved_core_pll_ctrl & ~NV_CLK_PLL_ENB_LCKDET);
  if (priv->clk_saved_ssel & (1u << NV_CLK_ENG_CORE)) {
    bool locked = false;

    (void)nv_fermi_clk_pll_lock(priv, pll_reg, NV_CLK_PLL_LOCK_TIMEOUT_US,
                                &locked);
    nv_mask32(priv, pll_reg, NV_CLK_PLL_ENB_LCKDET, 0u);
    (void)nv_clk_gpc_mux_switch(priv, true, false, 0u);
  }

  /* Safe memory rollback: park on divider path, restore MPLL ref, MPLL & mux */
  nv_mask32(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, 0u);
  nv_mask32(priv, NV_MEM_MUX_REG, NV_MEM_MUX_BYPASS, NV_MEM_MUX_BYPASS);
  nv_wr32(priv, NV_MPLL_RSRC_REG, priv->clk_saved_mpll_rsrc);
  nv_wr32(priv, NV_MPLL_RDIV_REG, priv->clk_saved_mpll_rdiv);
  nv_wr32(priv, NV_MEM_SRC_REG, priv->clk_saved_mem_src);
  nv_wr32(priv, NV_MEM_DIV_REG, priv->clk_saved_mem_div);
  nv_wr32(priv, NV_MPLL_REG + 4u, priv->clk_saved_mpll_coef);
  nv_wr32(priv, NV_MPLL_REG, priv->clk_saved_mpll_ctrl & ~NV_CLK_PLL_ENB_LCKDET);
  if (priv->clk_saved_mem_sel & NV_MEM_SEL_PLL) {
    bool locked = false;

    (void)nv_fermi_clk_pll_lock(priv, NV_MPLL_REG, NV_CLK_PLL_LOCK_TIMEOUT_US,
                                &locked);
    nv_mask32(priv, NV_MEM_MUX_REG, NV_MEM_MUX_BYPASS, 0u);
    nv_mask32(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, NV_MEM_SEL_PLL);
  }
}

void nv_fermi_clk_restore(struct nv_fermi_priv *priv) {
  if (!priv || !priv->clk_saved || !priv->clk_modified)
    return;
  nv_fermi_clk_rollback_hw(priv);
  priv->clk_modified = false;
  pr_info(DRV_NAME ": clocks: restored boot core/memory clock registers\n");
}

/* Solve PLL coefficients (P<<16 | N<<8 | M) for target_khz from ref_khz.
 * Prefers largest M on exact ties per GF108 reference notes. */
static u32 nv_clk_solve_pll(u32 ref_khz, u32 target_khz) {
  u32 best_coef = 0, best_err = ~0u;
  u32 best_m = 0;
  u32 m, p;

  if (!ref_khz || !target_khz)
    return 0;
  for (m = 1; m <= 6; m++) {
    for (p = 1; p <= 6; p++) {
      u64 num = (u64)target_khz * m * p;
      u32 n = (u32)((num + ref_khz / 2u) / ref_khz);
      u32 freq, err;

      if (n < 8 || n > 255)
        continue;
      freq = (u32)(((u64)ref_khz * n) / m / p);
      err = freq > target_khz ? (freq - target_khz) : (target_khz - freq);
      if (err < best_err || (err == best_err && m > best_m)) {
        best_err = err;
        best_m = m;
        best_coef = (p << 16) | (n << 8) | m;
      }
    }
  }
  return best_coef;
}

static int nv_fermi_clk_set_core(struct nv_fermi_priv *priv, u32 target_core_khz,
                                 u32 *actual_khz) {
  const u32 pll_reg = NV_CLK_PLL_REG(NV_CLK_ENG_CORE);
  u32 target_gpc_khz = target_core_khz * 2u;
  u32 vco_khz, ref_khz, coef;
  bool locked = false;
  int ret;

  if (!target_core_khz || !nv_clk_core_regs_ok(priv))
    return -EINVAL;

  /* 1. Park engine 0 on divider bypass inside PTHERM DI/DT bracket. */
  ret = nv_clk_gpc_mux_switch(priv, false, false, 0u);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_mux_bypass", ret, 0);
    return ret;
  }

  /* Low/mid-band (e.g. P3=50.5 MHz, P7=405 MHz): if SPPLL0/1 VCO can produce
   * target_gpc_khz within +/-2%, use the divider path and disable unused PLL. */
  vco_khz = nv_clk_sppll(priv, 0);
  if (vco_khz && target_gpc_khz <= 810000u) {
    u32 div_val = (u32)(((u64)vco_khz * 2ull + target_gpc_khz / 2u) /
                        target_gpc_khz);

    if (div_val >= 2u && div_val <= 65u) {
      u32 got_gpc = (u32)(((u64)vco_khz * 2ull) / div_val);
      u32 err = got_gpc > target_gpc_khz ? (got_gpc - target_gpc_khz)
                                         : (target_gpc_khz - got_gpc);

      if (err <= target_gpc_khz / 50u) {
        u32 field = div_val - 2u;
        u32 ddiv_val = NV_CLK_MDIV_EN | field;

        nv_mask32(priv, NV_CLK_SRC_REG(NV_CLK_ENG_CORE), 0x103u, 0x003u);
        nv_mask32(priv, NV_CLK_DDIV_REG(NV_CLK_ENG_CORE),
                  NV_CLK_MDIV_EN | 0x3fu, ddiv_val);
        ret = nv_clk_gpc_mux_switch(priv, false, true, 0u);
        if (ret) {
          nv_fermi_clk_rollback_hw(priv);
          nv_fermi_hw_fault_set(priv, "clk_core_mdiv", ret, 0);
          return ret;
        }
        ret = nv_hal_readback(priv, NV_CLK_DDIV_REG(NV_CLK_ENG_CORE),
                              NV_CLK_MDIV_EN | 0x3fu, ddiv_val, NULL);
        if (ret) {
          nv_fermi_clk_rollback_hw(priv);
          nv_fermi_hw_fault_set(priv, "clk_core_div", -EIO, 0);
          return -EIO;
        }
        /* Power down unused core PLL cleanly (ENB_LCKDET=0). */
        nv_mask32(priv, pll_reg,
                  NV_CLK_PLL_CTRL | NV_CLK_PLL_SYNC | NV_CLK_PLL_ENB_LCKDET,
                  0u);
        priv->clk_modified = true;
        if (actual_khz)
          *actual_khz = nv_fermi_clk_core_khz(priv);
        return 0;
      }
    }
  }

  /* 2. High-band PLL path: arm crystal (27 MHz) reference on 0x137120/0x137140
   * before enabling 0x137000 (on GF108 boot, both may be 0/disabled). */
  nv_mask32(priv, NV_CLK_RSRC_REG(NV_CLK_ENG_CORE), 0x00030103u, 0x00000000u);
  ret = nv_hal_readback(priv, NV_CLK_RSRC_REG(NV_CLK_ENG_CORE), 0x00030103u,
                        0x00000000u, NULL);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_rsrc", -EIO, 0);
    return -EIO;
  }

  nv_wr32(priv, NV_CLK_RDIV_REG(NV_CLK_ENG_CORE), NV_CLK_RDIV_XTAL_EN);
  ret = nv_hal_readback(priv, NV_CLK_RDIV_REG(NV_CLK_ENG_CORE), 0x8000003fu,
                        NV_CLK_RDIV_XTAL_EN & 0x8000003fu, NULL);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_rdiv", -EIO, 0);
    return -EIO;
  }

  ref_khz = nv_clk_read_div(priv, NV_CLK_ENG_CORE, 0x137120u, 0x137140u);
  if (!ref_khz)
    ref_khz = priv->crystal_khz ? priv->crystal_khz : NV_FERMI_CRYSTAL_KHZ;

  coef = nv_clk_solve_pll(ref_khz, target_gpc_khz);
  if (!coef)
    return -EINVAL;

  /* 3. Disable SYNC/ENABLE/ENB_LCKDET, program coef, re-enable with ENB_LCKDET=0. */
  nv_mask32(priv, pll_reg,
            NV_CLK_PLL_CTRL | NV_CLK_PLL_SYNC | NV_CLK_PLL_ENB_LCKDET, 0u);
  nv_wr32(priv, pll_reg + 4u, coef);
  ret = nv_hal_readback(priv, pll_reg + 4u, 0x003fffffu, coef, NULL);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_pll_coef", -EIO, 0);
    return -EIO;
  }

  nv_mask32(priv, pll_reg, NV_CLK_PLL_CTRL | NV_CLK_PLL_IDDQ |
                               NV_CLK_PLL_ENB_LCKDET,
            NV_CLK_PLL_CTRL);

  /* 4. Bounded 2 ms PLL lock wait. */
  ret = nv_fermi_clk_pll_lock(priv, pll_reg, NV_CLK_PLL_LOCK_TIMEOUT_US,
                              &locked);
  if (ret || !locked) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_pll_lock",
                          ret ? ret : -ETIMEDOUT, 0);
    return ret ? ret : -ETIMEDOUT;
  }

  /* 5. GF108 invariant: ENB_LCKDET (0x10) MUST stay 0 after lock; set SYNC. */
  nv_mask32(priv, pll_reg, NV_CLK_PLL_ENB_LCKDET | NV_CLK_PLL_SYNC,
            NV_CLK_PLL_SYNC);
  ret = nv_hal_readback(priv, pll_reg,
                        NV_CLK_PLL_CTRL | NV_CLK_PLL_SYNC |
                            NV_CLK_PLL_ENB_LCKDET,
                        NV_CLK_PLL_CTRL | NV_CLK_PLL_SYNC, NULL);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_pll_ctrl", -EIO, 0);
    return -EIO;
  }

  /* 6. Clear output post-divider (/1) and switch engine 0 to PLL inside
   * the mandatory GF108 PTHERM DI/DT slowdown bracket. */
  ret = nv_clk_gpc_mux_switch(priv, true, true, 0u);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_core_mux_pll", ret, 0);
    return ret;
  }

  priv->clk_modified = true;
  if (actual_khz)
    *actual_khz = nv_fermi_clk_core_khz(priv);
  return 0;
}

/* Safe two-step memory clock switch (divider path <-> MPLL).
 * Never touches forbidden GF108 registers (0x10fe20/24, 0x132020/24). */
static int nv_fermi_clk_set_mem(struct nv_fermi_priv *priv, u32 target_mem_khz,
                                u32 *actual_khz) {
  int ret;

  if (!target_mem_khz || !nv_clk_mem_regs_ok(priv))
    return -EINVAL;

  /* Step 1: park memory clock on divider bypass path before retuning. */
  nv_mask32(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, 0u);
  nv_mask32(priv, NV_MEM_MUX_REG, NV_MEM_MUX_BYPASS, NV_MEM_MUX_BYPASS);
  ret = nv_hal_readback(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, 0u, NULL);
  if (ret) {
    nv_fermi_clk_rollback_hw(priv);
    nv_fermi_hw_fault_set(priv, "clk_mem_bypass", -EIO, 0);
    return -EIO;
  }

  if (target_mem_khz <= 450000u) {
    /* Low/mid-band (e.g. 135 MHz, 324 MHz): use VCO divider path. */
    u32 vco_khz = nv_clk_read_vco(priv, NV_MEM_SRC_REG);
    u32 ssrc = nv_rd32(priv, NV_MEM_SRC_REG);
    u32 div_val, field, div_mask, div_reg_val;

    if (!vco_khz)
      vco_khz = priv->crystal_khz ? priv->crystal_khz : NV_FERMI_CRYSTAL_KHZ;
    div_val = (u32)(((u64)vco_khz * 2ull + target_mem_khz / 2u) /
                    target_mem_khz);
    if (div_val < 2u)
      div_val = 2u;
    if (div_val > 65u)
      div_val = 65u;
    field = div_val - 2u;

    nv_mask32(priv, NV_MEM_SRC_REG, 0x3u, 0x3u); /* VCO source */
    if (ssrc & 0x100u) {
      div_mask = NV_CLK_MDIV_EN | (0x3fu << 8);
      div_reg_val = NV_CLK_MDIV_EN | (field << 8);
    } else {
      div_mask = NV_CLK_MDIV_EN | 0x3fu;
      div_reg_val = NV_CLK_MDIV_EN | field;
    }
    nv_mask32(priv, NV_MEM_DIV_REG, div_mask, div_reg_val);
    ret = nv_hal_readback(priv, NV_MEM_DIV_REG, div_mask, div_reg_val, NULL);
    if (ret) {
      nv_fermi_clk_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "clk_mem_div", -EIO, 0);
      return -EIO;
    }
    /* Power down unused MPLL cleanly while on divider path. */
    nv_mask32(priv, NV_MPLL_REG, NV_CLK_PLL_CTRL | NV_CLK_PLL_ENB_LCKDET, 0u);
  } else {
    /* High-band (>450 MHz, e.g. 535 MHz): arm MPLL ref path (0x137320/0x137330,
     * never touching forbidden 0x132020!), retune MPLL while parked on bypass,
     * then switch mux to MPLL (two-step transition). */
    u32 ref_khz, coef;
    bool locked = false;

    if (nv_clk_sppll(priv, 1)) {
      nv_wr32(priv, NV_MPLL_RSRC_REG, 0x00000103u);
      nv_wr32(priv, NV_MPLL_RDIV_REG, NV_MPLL_RDIV_GF108_VCO);
      ret = nv_hal_readback(priv, NV_MPLL_RDIV_REG, 0x80000000u, 0x80000000u,
                            NULL);
    } else {
      nv_wr32(priv, NV_MPLL_RSRC_REG, 0x00000000u);
      nv_wr32(priv, NV_MPLL_RDIV_REG, NV_CLK_RDIV_XTAL_EN);
      ret = nv_hal_readback(priv, NV_MPLL_RDIV_REG, 0x80000000u, 0x80000000u,
                            NULL);
    }
    if (ret) {
      nv_fermi_clk_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "clk_mpll_ref", -EIO, 0);
      return -EIO;
    }

    ref_khz = nv_clk_read_div(priv, 0, NV_MPLL_RSRC_REG, NV_MPLL_RDIV_REG);
    if (!ref_khz)
      ref_khz = priv->crystal_khz ? priv->crystal_khz : NV_FERMI_CRYSTAL_KHZ;
    coef = nv_clk_solve_pll(ref_khz, target_mem_khz);
    if (!coef)
      return -EINVAL;

    nv_mask32(priv, NV_MPLL_REG,
              NV_CLK_PLL_CTRL | NV_CLK_PLL_IDDQ | NV_CLK_PLL_ENB_LCKDET, 0u);
    nv_wr32(priv, NV_MPLL_REG + 4u, coef);
    ret = nv_hal_readback(priv, NV_MPLL_REG + 4u, 0x003fffffu, coef, NULL);
    if (ret) {
      nv_fermi_clk_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "clk_mpll_coef", -EIO, 0);
      return -EIO;
    }
    nv_mask32(priv, NV_MPLL_REG, NV_CLK_PLL_CTRL | NV_CLK_PLL_ENB_LCKDET,
              NV_CLK_PLL_CTRL);

    ret = nv_fermi_clk_pll_lock(priv, NV_MPLL_REG, NV_CLK_PLL_LOCK_TIMEOUT_US,
                                &locked);
    if (ret || !locked) {
      nv_fermi_clk_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "clk_mpll_lock",
                            ret ? ret : -ETIMEDOUT, 0);
      return ret ? ret : -ETIMEDOUT;
    }
    nv_mask32(priv, NV_MPLL_REG, NV_CLK_PLL_ENB_LCKDET, 0u);

    /* Step 2: switch memory clock source from divider bypass to MPLL. */
    nv_mask32(priv, NV_MEM_MUX_REG, NV_MEM_MUX_BYPASS, 0u);
    nv_mask32(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, NV_MEM_SEL_PLL);
    ret = nv_hal_readback(priv, NV_MEM_SEL_REG, NV_MEM_SEL_PLL, NV_MEM_SEL_PLL,
                          NULL);
    if (ret) {
      nv_fermi_clk_rollback_hw(priv);
      nv_fermi_hw_fault_set(priv, "clk_mem_sel_pll", -EIO, 0);
      return -EIO;
    }
  }

  priv->clk_modified = true;
  if (actual_khz)
    *actual_khz = nv_fermi_clk_mem_khz(priv);
  return 0;
}

/* HAL set_clock implementation for GF108. Refuses display hub domains
 * (hubk01, hubk06, hubk07) unconditionally per AGENTS.md invariant. */
int nv_fermi_clk_set(struct nv_fermi_priv *priv, int dom, u32 target_khz,
                     u32 *actual_khz) {
  if (!priv)
    return -EINVAL;
  if (dom == NV_CLK_HUBK01 || dom == NV_CLK_HUBK06 || dom == NV_CLK_HUBK07)
    return -EOPNOTSUPP;
  if (dom == NV_CLK_CORE)
    return nv_fermi_clk_set_core(priv, target_khz, actual_khz);
  if (dom == NV_CLK_MEMORY) {
    if (!priv->mem_reclock_enable)
      return -EOPNOTSUPP;
    return nv_fermi_clk_set_mem(priv, target_khz, actual_khz);
  }
  return -EOPNOTSUPP;
}

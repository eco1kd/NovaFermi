// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - PERF (PSTATE) table parser (Phase 4, read-only)
 *
 * Parses the performance table pointed to by BIT token 'P'.  On Fermi the
 * table is version 0x40:
 *
 *   header:  ver, hdr_len, entry_len, sub_entry_len, sub_entry_count,
 *            entry_count
 *   entry (ver 0x40):
 *     +0x00  pstate index (0xff = end)
 *     +0x02  voltage reference (vmap index, or 10 mV units without a vmap)
 *     +0x0b  PCIe link code (bit0..1)
 *     +entry_len .. sub-entries, each sub_entry_len bytes:
 *            u16 freq = (raw & 0x3fff) * 1000 kHz
 *
 *   Sub-entry index to clock domain mapping on GF100/GF108:
 *     0x00 hubk06, 0x01 hubk01, 0x02 copy, 0x03 core (GPC),
 *     0x04 rop, 0x05 memory, 0x06 vdec, 0x0a pmu, 0x0b hubk07
 *
 * The older layouts (0x25, 0x30, 0x35) carry the fan mode and the voltage
 * byte inside the entry; PERF 4.0 has no fan byte (the fan policy lives in
 * the separate fan table, decoded read-only by therm.c) and is reported
 * with has_fan_mode = false.
 *
 * The parser is strictly read-only: it only decodes the VBIOS image that is
 * already in memory and never touches GPU registers.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

static int nv_perf_subentry_domain(int j) {
  switch (j) {
  case 0x00:
    return NV_CLK_HUBK06;
  case 0x01:
    return NV_CLK_HUBK01;
  case 0x02:
    return NV_CLK_COPY;
  case 0x03:
    return NV_CLK_CORE;
  case 0x04:
    return NV_CLK_ROP;
  case 0x05:
    return NV_CLK_MEMORY;
  case 0x06:
    return NV_CLK_VDEC;
  case 0x0a:
    return NV_CLK_PMU;
  case 0x0b:
    return NV_CLK_HUBK07;
  default:
    return -1;
  }
}

const char *nv_fermi_clk_domain_name(int dom) {
  switch (dom) {
  case NV_CLK_HUBK06:
    return "hubk06";
  case NV_CLK_HUBK01:
    return "hubk01";
  case NV_CLK_COPY:
    return "copy";
  case NV_CLK_CORE:
    return "core";
  case NV_CLK_ROP:
    return "rop";
  case NV_CLK_MEMORY:
    return "memory";
  case NV_CLK_VDEC:
    return "vdec";
  case NV_CLK_PMU:
    return "pmu";
  case NV_CLK_HUBK07:
    return "hubk07";
  default:
    return "?";
  }
}

static void nv_fermi_log_pstate(struct nv_fermi_priv *priv,
                                const struct nv_pstate *ps) {
  int d;
  char buf[192];
  int off = 0;

  buf[0] = '\0';
  for (d = 0; d < NV_CLK_DOMAIN_MAX; d++) {
    if (!ps->freq[d])
      continue;
    off += scnprintf(buf + off, sizeof(buf) - off, " %s=%u",
                     nv_fermi_clk_domain_name(d), ps->freq[d] / 1000);
  }

  pr_info(DRV_NAME ": PSTATE %u: voltage_ref=%u (%s) fan_mode=%s pcie_code=%u "
                   "freq(MHz):%s\n",
          ps->pstate, ps->voltage_id,
          ps->volt_ref == NV_VOLT_REF_VMAP_ID ? "vmap id" : "10 mV units",
          ps->has_fan_mode ? "table" : "n/a (PERF 4.0: fan table)",
          ps->pcie_code, buf);
  (void)priv;
}

int nv_fermi_parse_perf(struct nv_fermi_priv *priv) {
  struct nv_bit_token bit_p;
  u32 perf;
  u8 ver, hdr, cnt, len, snr, ssz;
  size_t entry_size;
  int i, j, stored = 0;

  priv->pstate_count = 0;

  if (nv_fermi_bit_find(priv, 'P', &bit_p)) {
    pr_info(DRV_NAME ": PERF: BIT token 'P' not found, no pstate data\n");
    return -ENOENT;
  }

  if (bit_p.version > 2) {
    pr_warn(DRV_NAME ": PERF: unexpected BIT 'P' version %u\n", bit_p.version);
    return -EINVAL;
  }

  perf = nv_bios_u32(priv, bit_p.offset);
  if (!perf || (u64)perf + 8 > (u64)priv->vbios_len) {
    pr_warn(DRV_NAME ": PERF: pointer 0x%08x out of bounds\n", perf);
    return -EINVAL;
  }

  ver = nv_bios_u8(priv, perf);
  hdr = nv_bios_u8(priv, perf + 1);

  if (ver >= 0x40 && ver < 0x41) {
    len = nv_bios_u8(priv, perf + 2);
    ssz = nv_bios_u8(priv, perf + 3);
    snr = nv_bios_u8(priv, perf + 4);
    cnt = nv_bios_u8(priv, perf + 5);
  } else if (ver >= 0x20 && ver < 0x40) {
    cnt = nv_bios_u8(priv, perf + 2);
    len = nv_bios_u8(priv, perf + 3);
    snr = nv_bios_u8(priv, perf + 4);
    ssz = nv_bios_u8(priv, perf + 5);
  } else {
    pr_warn(DRV_NAME ": PERF: version 0x%02x is not supported\n", ver);
    return -EINVAL;
  }

  entry_size = (size_t)len + (size_t)snr * ssz;
  if (hdr < 6 || !len || !cnt || !entry_size) {
    pr_warn(DRV_NAME ": PERF: header looks corrupted (hdr=%u len=%u cnt=%u "
                     "snr=%u ssz=%u)\n",
            hdr, len, cnt, snr, ssz);
    return -EINVAL;
  }
  if ((ver == 0x40 && len < 0x0c) ||
      ((ver == 0x30 || ver == 0x35) && len < 0x12) ||
      (ver == 0x25 && len < 0x0e)) {
    pr_warn(DRV_NAME ": PERF: entry_len=%u too small for version 0x%02x\n",
            len, ver);
    return -EINVAL;
  }

  pr_info(DRV_NAME ": PERF table at 0x%04x: version=0x%02x hdr_len=%u "
                   "entry_count=%u entry_len=%u sub_count=%u sub_len=%u\n",
          perf, ver, hdr, cnt, len, snr, ssz);

  for (i = 0; i < cnt && stored < NV_MAX_PSTATES; i++) {
    size_t e = (size_t)perf + hdr + (size_t)i * entry_size;
    struct nv_pstate ps;

    if (e + len > priv->vbios_len) {
      pr_warn(DRV_NAME ": PERF: entry %d runs past the VBIOS end\n", i);
      break;
    }

    memset(&ps, 0, sizeof(ps));
    ps.pstate = nv_bios_u8(priv, e);
    if (ps.pstate == 0xff)
      continue;

    if (ver == 0x40) {
      ps.voltage_id = nv_bios_u8(priv, e + 0x02);
      /* On PERF 0x40 this byte is a vmap reference; volt_init falls back
       * to the legacy id rule if the VBIOS has no vmap. */
      ps.volt_ref = NV_VOLT_REF_VMAP_ID;
      ps.pcie_code = nv_bios_u8(priv, e + 0x0b) & 0x03;
      ps.has_fan_mode = false;

      for (j = 0; j < snr && ssz >= 2; j++) {
        size_t sub = e + len + (size_t)j * ssz;
        u32 freq;
        int dom;

        if (sub + 2 > priv->vbios_len)
          break;

        freq = (u32)(nv_bios_u16(priv, sub) & 0x3fff) * 1000;
        dom = nv_perf_subentry_domain(j);
        if (dom >= 0)
          ps.freq[dom] = freq;
      }
    } else if (ver == 0x30 || ver == 0x35) {
      ps.has_fan_mode = true;
      ps.fan_mode = nv_bios_u8(priv, e + 0x06);
      ps.voltage_id = nv_bios_u8(priv, e + 0x07);
      ps.volt_ref = NV_VOLT_REF_LEGACY_ID;
      ps.freq[NV_CLK_CORE] = (u32)nv_bios_u16(priv, e + 0x08) * 1000;
      ps.freq[NV_CLK_MEMORY] = (u32)nv_bios_u16(priv, e + 0x0c) * 1000;
      ps.freq[NV_CLK_VDEC] = (u32)nv_bios_u16(priv, e + 0x10) * 1000;
    } else if (ver == 0x25) {
      ps.has_fan_mode = true;
      ps.fan_mode = nv_bios_u8(priv, e + 0x04);
      ps.voltage_id = nv_bios_u8(priv, e + 0x05);
      ps.volt_ref = NV_VOLT_REF_LEGACY_ID;
      ps.freq[NV_CLK_CORE] = (u32)nv_bios_u16(priv, e + 0x06) * 1000;
      ps.freq[NV_CLK_MEMORY] = (u32)nv_bios_u16(priv, e + 0x0c) * 1000;
    }

    nv_fermi_log_pstate(priv, &ps);
    priv->pstates[stored++] = ps;
  }

  priv->pstate_count = stored;
  pr_info(DRV_NAME ": PERF: %d pstate profile(s) parsed (read-only)\n",
          stored);
  return 0;
}

/* The Fermi PERF table repeats one P-state id for different PCIe link
 * speeds (pcie_code).  Among the rows with this id the one with the highest
 * core clock is returned (the link speed itself is not programmed, so the
 * fastest variant is the one the chip can actually run). */
const struct nv_pstate *nv_fermi_pstate_find(struct nv_fermi_priv *priv,
                                             u8 id) {
  const struct nv_pstate *best = NULL;
  int i, dups = 0;

  for (i = 0; i < priv->pstate_count; i++) {
    const struct nv_pstate *p = &priv->pstates[i];

    if (p->pstate != id)
      continue;
    dups++;
    if (!best || p->freq[NV_CLK_CORE] > best->freq[NV_CLK_CORE])
      best = p;
  }
  if (dups > 1)
    pr_info_ratelimited(DRV_NAME ": PERF: %d rows share P-state id %u; using "
                                   "the highest core clock (%u kHz, pcie "
                                   "code %u)\n", dups, id,
                        best->freq[NV_CLK_CORE], best->pcie_code);
  return best;
}

static bool nv_khz_close(u32 a, u32 b) {
  u32 diff = a > b ? (a - b) : (b - a);
  u32 tol = b / 20u; /* +/- 5% tolerance */

  if (tol < 5000u)
    tol = 5000u;
  return diff <= tol;
}

static int nv_fermi_pstate_mem_enabled(struct nv_fermi_priv *priv) {
  return priv->mem_reclock_enable;
}

/* Match current live core & memory clocks against parsed VBIOS P-states.
 * With mem_reclock_enable=0 the memory clock never changes, so only the core
 * clock identifies the P-state. */
int nv_fermi_pstate_get_active(struct nv_fermi_priv *priv, u8 *out_id) {
  u32 cur_core = 0, cur_mem = 0;
  int i, ret;

  if (!priv || !out_id)
    return -EINVAL;
  ret = nv_hal_read_clock(priv, &cur_core, &cur_mem);
  if (ret)
    return ret;

  for (i = 0; i < priv->pstate_count; i++) {
    const struct nv_pstate *p = &priv->pstates[i];
    u32 target_core = p->freq[NV_CLK_CORE] / 2u;
    u32 target_mem = p->freq[NV_CLK_MEMORY];

    if (target_core && !nv_khz_close(cur_core, target_core))
      continue;
    if (nv_fermi_pstate_mem_enabled(priv) && target_mem &&
        !nv_khz_close(cur_mem, target_mem))
      continue;
    *out_id = p->pstate;
    return 0;
  }
  return -ENOENT;
}

/* Switch to a VBIOS-defined P-state behind hw_write_enable=1.
 * Strict ordering invariants:
 *   - Rising  (target > current): voltage UP first (udelay(195)), then clocks.
 *   - Falling (target < current): clocks DOWN first, then voltage DOWN.
 *   - Memory clock (MCLK) transitions stay wrapped inside core/XBAR transitions.
 *   - MCLK is only touched when mem_reclock_enable=1: until DDR3 self-refresh
 *     (Falcon fexec) and the PDISP ISO pause exist, retuning MCLK under an
 *     active framebuffer produces screen artifacts, so by default MCLK stays on
 *     its boot frequency.
 *   - Display hub clocks (hubk01/06/07) are never modified. */
int nv_fermi_pstate_set(struct nv_fermi_priv *priv, u8 pstate_id) {
  const struct nv_pstate *ps;
  u32 cur_core = 0, cur_mem = 0;
  u32 target_core, target_mem;
  bool rising, mem = false;
  int ret;

  if (!priv)
    return -EINVAL;
  ret = nv_hal_write_gate(priv, "set_pstate");
  if (ret)
    return ret;

  ps = nv_fermi_pstate_find(priv, pstate_id);
  if (!ps)
    return -EINVAL;

  mem = nv_fermi_pstate_mem_enabled(priv);
  target_core = ps->freq[NV_CLK_CORE] / 2u;
  target_mem = ps->freq[NV_CLK_MEMORY];
  if (!target_core || (mem && !target_mem))
    return -EINVAL;

  if (!mem)
    pr_warn_once(DRV_NAME ": mem_reclock_enable=0: MCLK stays at its boot "
                          "frequency until DDR3 self-refresh / ISO pause are "
                          "implemented\n");

  ret = nv_hal_read_clock(priv, &cur_core, &cur_mem);
  if (ret)
    return ret;

  rising = (target_core > cur_core) || (mem && target_mem > cur_mem);

  if (rising) {
    /* 1. Raise voltage FIRST (with udelay(195) settle + readback). */
    if (ps->uv_valid && priv->volt_gpio_writable) {
      ret = nv_hal_set_voltage(priv, ps->uv);
      if (ret)
        return ret;
    }
    /* 2. Raise core/GPC before MCLK. */
    ret = nv_hal_set_clock(priv, NV_CLK_CORE, target_core, NULL);
    if (ret)
      return ret;
    if (mem) {
      ret = nv_hal_set_clock(priv, NV_CLK_MEMORY, target_mem, NULL);
      if (ret)
        return ret;
    }
  } else {
    /* 1. Lower MCLK then core/GPC FIRST. */
    if (mem) {
      ret = nv_hal_set_clock(priv, NV_CLK_MEMORY, target_mem, NULL);
      if (ret)
        return ret;
    }
    ret = nv_hal_set_clock(priv, NV_CLK_CORE, target_core, NULL);
    if (ret)
      return ret;
    /* 2. Lower voltage ONLY after clocks succeeded. */
    if (ps->uv_valid && priv->volt_gpio_writable) {
      ret = nv_hal_set_voltage(priv, ps->uv);
      if (ret)
        return ret;
    }
  }

  return 0;
}

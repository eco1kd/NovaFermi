// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - VBIOS voltage tables and normalised uV voltage model
 * (Phase 4, read-only)
 *
 * This file parses the VBIOS voltage description; it never touches GPU
 * registers and never writes a voltage.  The structures and versions follow
 * Nouveau:
 *
 *   - vmap table   (Nouveau nvbios_vmap,  versions 0x10/0x20)
 *   - voltage table (Nouveau nvbios_volt, versions 0x12/0x20/0x30/0x40/0x50)
 *   - the PERF voltage reference (legacy id vs vmap id)
 *   - the board GPIO/PWM control configuration described by the voltage
 *     table and the DCB GPIO table.
 *   Unknown versions, truncated tables and out-of-range values are rejected
 *   instead of being guessed at.
 *
 * Every voltage is normalised to microvolts (uV) with explicit min/max
 * bounds.  Raw VBIOS identifiers (PERF voltage byte, vmap index) are kept
 * separate from the physical VID that is driven on the board's VID GPIO
 * lines.  The only VID <-> uV relationship comes from the VBIOS voltage
 * table.
 *
 * Capability discovery reports what the tables prove:
 *   - GPIO control is "understood" when the voltage table is complete and
 *     every VID line has a DCB GPIO entry;
 *   - PWM config is reported as parsed but is never driven;
 *   - a target voltage is "representable" only if it is an exact point of
 *     the parsed voltage table.
 * 1.0.2 only reports these facts; the hardware I/O (reading the VID lines
 * and translating them through the table) lives in volt.c.
 *
 * Resolution never invents a VID->uV formula: vmap modes that need the chip
 * speedo/temperature are refused with -EOPNOTSUPP, and a reference without
 * a vmap table follows Nouveau's nvkm_volt_map() rule: the byte is a
 * voltage in 10 mV units.  A PERF voltage byte is never used as a physical
 * VID.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

static bool nv_bios_range_ok(struct nv_fermi_priv *priv, u64 off, u64 len) {
  return off <= (u64)priv->vbios_len && len <= (u64)priv->vbios_len - off;
}

static bool nv_uv_sane(u32 uv) {
  return uv >= NV_VOLT_UV_SANE_MIN && uv <= NV_VOLT_UV_SANE_MAX;
}

/* Return the BIT 'P' token and check that the version is one we know. */
static int nv_volt_get_bit_p(struct nv_fermi_priv *priv,
                             struct nv_bit_token *bit_p) {
  if (nv_fermi_bit_find(priv, 'P', bit_p)) {
    pr_info(DRV_NAME ": voltage: BIT token 'P' not found\n");
    return -ENOENT;
  }
  if (bit_p->version == 0 || bit_p->version > 2) {
    pr_warn(DRV_NAME ": voltage: BIT 'P' version %u is not supported\n",
            bit_p->version);
    return -EOPNOTSUPP;
  }
  return 0;
}

/* ------------------------------------------------------------------ */
/*  Phase A: vmap table parser (Nouveau nvbios_vmap)                   */
/* ------------------------------------------------------------------ */

static int nv_fermi_parse_vmap(struct nv_fermi_priv *priv) {
  struct nv_bit_token bit_p;
  u32 ptr;
  u8 ver, hdr, len, cnt, need;
  int i, ret;

  memset(&priv->vmap, 0, sizeof(priv->vmap));

  ret = nv_volt_get_bit_p(priv, &bit_p);
  if (ret) {
    if (ret == -ENOENT)
      return 0; /* no BIT 'P' at all: no vmap, handled by the caller */
    return ret;
  }
  if (bit_p.version != 2)
    return 0; /* version 1 has no vmap pointer: legacy references only */
  if (!nv_bios_range_ok(priv, (u64)bit_p.offset + 0x20, 4))
    return -EINVAL;

  ptr = nv_bios_u32(priv, (size_t)bit_p.offset + 0x20);
  if (!ptr)
    return 0; /* no vmap table: legacy voltage references only */
  if (!nv_bios_range_ok(priv, ptr, 4))
    return -EINVAL;

  ver = nv_bios_u8(priv, ptr);
  hdr = nv_bios_u8(priv, ptr + 1);
  len = nv_bios_u8(priv, ptr + 2);
  cnt = nv_bios_u8(priv, ptr + 3);

  if (ver == 0x10)
    need = 0x14; /* min, max, arg0..arg2 */
  else if (ver == 0x20)
    need = 0x22; /* mode, link, min, max, arg0..arg5 */
  else {
    pr_warn(DRV_NAME ": voltage: vmap version 0x%02x is not supported\n",
            ver);
    return -EOPNOTSUPP;
  }

  if (!hdr || len < need) {
    pr_err(DRV_NAME ": voltage: vmap header corrupt (hdr=%u len=%u)\n", hdr,
           len);
    return -EINVAL;
  }
  if (ver == 0x10 && hdr < 4) {
    pr_err(DRV_NAME ": voltage: vmap 0x10 header too short (%u)\n", hdr);
    return -EINVAL;
  }
  if (ver == 0x20 && hdr < 0xd) {
    pr_err(DRV_NAME ": voltage: vmap 0x20 header too short (%u)\n", hdr);
    return -EINVAL;
  }
  if (!nv_bios_range_ok(priv, ptr, (u64)hdr + (u64)cnt * len)) {
    pr_err(DRV_NAME ": voltage: vmap table runs past the VBIOS end\n");
    return -EINVAL;
  }

  priv->vmap.version = ver;
  priv->vmap.hdr = hdr;
  priv->vmap.len = len;
  priv->vmap.cnt = cnt;

  if (ver == 0x10) {
    priv->vmap.max0 = 0xff;
    priv->vmap.max1 = 0xff;
    priv->vmap.max2 = 0xff;
  } else {
    priv->vmap.max0 = nv_bios_u8(priv, ptr + 0x7);
    priv->vmap.max1 = nv_bios_u8(priv, ptr + 0x8);
    priv->vmap.max2 =
        hdr > 0xc ? nv_bios_u8(priv, ptr + 0xc) : 0xff;
  }

  for (i = 0; i < cnt; i++) {
    struct nv_vmap_entry e;
    size_t o = (size_t)ptr + hdr + (size_t)i * len;
    int a;

    memset(&e, 0, sizeof(e));
    if (ver == 0x10) {
      e.mode = 0;
      e.link = 0xff;
      e.min_uv = nv_bios_u32(priv, o + 0x00);
      e.max_uv = nv_bios_u32(priv, o + 0x04);
      for (a = 0; a < 3; a++)
        e.arg[a] = (s32)nv_bios_u32(priv, o + 0x08 + (size_t)a * 4);
    } else {
      e.mode = nv_bios_u8(priv, o + 0x00);
      e.link = nv_bios_u8(priv, o + 0x01);
      e.min_uv = nv_bios_u32(priv, o + 0x02);
      e.max_uv = nv_bios_u32(priv, o + 0x06);
      for (a = 0; a < 6; a++)
        e.arg[a] = (s32)nv_bios_u32(priv, o + 0x0a + (size_t)a * 4);
    }

    if (!nv_uv_sane(e.min_uv) || !nv_uv_sane(e.max_uv) ||
        e.min_uv > e.max_uv) {
      pr_err(DRV_NAME ": voltage: vmap entry %d has invalid range "
                      "%u..%u uV\n", i, e.min_uv, e.max_uv);
      memset(&priv->vmap, 0, sizeof(priv->vmap));
      return -EINVAL;
    }
    if (e.link != 0xff && e.link >= cnt) {
      pr_err(DRV_NAME ": voltage: vmap entry %d links to missing entry "
                      "%u\n", i, e.link);
      memset(&priv->vmap, 0, sizeof(priv->vmap));
      return -EINVAL;
    }
    priv->vmap.entries[i] = e;
  }

  priv->vmap.present = true;
  priv->vmap.entry_count = cnt;
  pr_info(DRV_NAME ": voltage: vmap version 0x%02x, %d entries, "
                   "max ids %u/%u/%u\n", ver, cnt, priv->vmap.max0,
          priv->vmap.max1, priv->vmap.max2);
  return 0;
}
/* The vmap mode 1 formula needs the GPU temperature; it comes from the
 * thermal monitor (nv_fermi_temp_c()).  Without a sensor reading those
 * entries stay unresolved instead of being computed with a guessed
 * temperature. */

/* Resolve one vmap entry (including its link chain) to a single uV value
 * and the normalised range contributed by the whole chain.
 *
 * The formulas are the ones Nouveau's nvkm_volt_map() applies
 * (subdev/volt/base.c):
 *   v0x10 / mode 0 : arg0/10 + arg1*speedo/10 + arg2*speedo^2/100000
 *   mode 1         : arg0 + arg1*speedo + arg2*temp + arg3*speedo*temp
 *                    + arg4*speedo^2 + arg5*temp^2   (fixed point 2^-18)
 *   mode 3         : (min + max) / 2
 *   mode 2/default : min
 * followed by a clamp to the entry's own [min, max] and, when the entry
 * links to another one, the addition of the linked value/range.
 *
 * A formula that needs a value the driver does not have (speedo, or the
 * temperature for mode 1) is refused with -EOPNOTSUPP: no number is ever
 * guessed. */
#ifndef S64_MAX
#define S64_MAX ((s64)(~0ull >> 1))
#define S64_MIN (-S64_MAX - 1)
#endif

/* O4: a corrupted vmap entry must not cause signed overflow (UB in C).
 * These helpers saturate instead; the final value is clamped to the entry
 * range anyway, so a saturated result simply lands on the bound. */
static s64 nv_s64_sat_mul(s64 a, s64 b) {
  if (!a || !b)
    return 0;
  if (a > 0) {
    if (b > 0) {
      if (a > S64_MAX / b)
        return S64_MAX;
    } else {
      if (b < S64_MIN / a)
        return S64_MIN;
    }
  } else {
    if (b > 0) {
      if (a < S64_MIN / b)
        return S64_MIN;
    } else {
      if (b == -1)
        return a == S64_MIN ? S64_MAX : -a;
      if (a < S64_MAX / b)
        return S64_MAX;
    }
  }
  return a * b;
}

static s64 nv_s64_sat_add(s64 a, s64 b) {
  if (b > 0 && a > S64_MAX - b)
    return S64_MAX;
  if (b < 0 && a < S64_MIN - b)
    return S64_MIN;
  return a + b;
}

static int nv_vmap_resolve(struct nv_fermi_priv *priv, u8 idx, int depth,
                           u8 *seen, u32 *out_uv, u32 *out_min,
                           u32 *out_max) {
  const struct nv_vmap_entry *e;
  s64 val, min, max;
  int k, ret;

  if (idx >= priv->vmap.entry_count)
    return -ENOENT;
  if (depth >= 8)
    return -ELOOP;
  for (k = 0; k < depth; k++)
    if (seen[k] == idx)
      return -ELOOP;
  seen[depth] = idx;

  e = &priv->vmap.entries[idx];

  if (priv->vmap.version == 0x10 || e->mode == 0x0) {
    /* Both need the chip speedo value (nvkm_volt_map: ver == 0x10 ||
     * (ver == 0x20 && mode == 0)). */
    s64 speedo = priv->speedo;

    if (speedo < 0)
      return -EOPNOTSUPP;
    val = (s64)e->arg[0] / 10;
    val = nv_s64_sat_add(val, nv_s64_sat_mul(speedo, e->arg[1]) / 10);
    val = nv_s64_sat_add(val, nv_s64_sat_mul(nv_s64_sat_mul(e->arg[2], speedo),
                                             speedo) / 100000);
  } else if (e->mode == 0x1) {
    s64 speedo = priv->speedo;
    s64 temp = nv_fermi_temp_c(priv);

    if (speedo < 0 || temp < 0)
      return -EOPNOTSUPP;
    val = nv_s64_sat_mul(e->arg[0], 15625) >> 18;
    val = nv_s64_sat_add(val, nv_s64_sat_mul(nv_s64_sat_mul(e->arg[1], speedo),
                                             15625) >> 18);
    val = nv_s64_sat_add(val, nv_s64_sat_mul(nv_s64_sat_mul(e->arg[2], temp),
                                             15625) >> 10);
    val = nv_s64_sat_add(val, nv_s64_sat_mul(
                                  nv_s64_sat_mul(nv_s64_sat_mul(e->arg[3], speedo),
                                                 temp), 15625) >> 18);
    val = nv_s64_sat_add(val, nv_s64_sat_mul(
                                  nv_s64_sat_mul(nv_s64_sat_mul(e->arg[4], speedo),
                                                 speedo), 15625) >> 30);
    val = nv_s64_sat_add(val, nv_s64_sat_mul(nv_s64_sat_mul(e->arg[5], temp),
                                             15625) >> 18);
  } else if (e->mode == 0x3) {
    val = ((s64)e->min_uv + e->max_uv) / 2;
  } else {
    /* mode 2 and any unknown mode: the lower bound of the entry. */
    val = e->min_uv;
  }

  /* Same as Nouveau: the computed value is clamped to the entry range. */
  min = e->min_uv;
  max = e->max_uv;
  if (val < min)
    val = min;
  if (val > max)
    val = max;

  if (e->link != 0xff) {
    u32 luv, lmin, lmax;

    ret = nv_vmap_resolve(priv, e->link, depth + 1, seen, &luv, &lmin,
                          &lmax);
    if (ret)
      return ret;
    if (max + lmax > NV_VOLT_UV_SANE_MAX || min + lmin > NV_VOLT_UV_SANE_MAX ||
        val + luv > NV_VOLT_UV_SANE_MAX)
      return -EOPNOTSUPP;
    min += lmin;
    max += lmax;
    val += luv;
  }
  if (val < NV_VOLT_UV_SANE_MIN || min < NV_VOLT_UV_SANE_MIN ||
      max > NV_VOLT_UV_SANE_MAX || min > max)
    return -ERANGE;

  if (out_uv)
    *out_uv = (u32)val;
  if (out_min)
    *out_min = (u32)min;
  if (out_max)
    *out_max = (u32)max;
  return 0;
}

/* ------------------------------------------------------------------ */
/*  Phase A: voltage table parser (Nouveau nvbios_volt)                */
/* ------------------------------------------------------------------ */

/* Record a VID -> uV point.  Conflicting duplicates reject the table. */
static int nv_volt_add_entry(struct nv_volt_table *t, u8 vid, u32 uv) {
  int i;

  if (!nv_uv_sane(uv))
    return -EINVAL;
  for (i = 0; i < t->entry_count; i++) {
    if (t->entries[i].vid != vid)
      continue;
    return t->entries[i].uv == uv ? 0 : -EINVAL;
  }
  if (t->entry_count >= NV_MAX_VOLT_ENTRIES)
    return -E2BIG;
  t->entries[t->entry_count].vid = vid;
  t->entries[t->entry_count].uv = uv;
  t->entry_count++;
  return 0;
}

static int nv_volt_parse_entries(struct nv_fermi_priv *priv,
                                 struct nv_volt_table *t, u32 base, u8 ver) {
  int i;

  if (!t->cnt)
    return 0;
  if (ver == 0x50) {
    if (t->len < 4)
      return -EINVAL;
  } else if (t->len < 2) {
    return -EINVAL;
  }
  if (!nv_bios_range_ok(priv, base, (u64)t->hdr + (u64)t->cnt * t->len))
    return -EINVAL;

  for (i = 0; i < t->cnt; i++) {
    size_t o = (size_t)base + t->hdr + (size_t)i * t->len;
    u32 uv;
    u8 vid;
    int ret;

    if (ver == 0x12 || ver == 0x20) {
      uv = (u32)nv_bios_u8(priv, o + 0x00) * 10000u;
      vid = nv_bios_u8(priv, o + 0x01);
    } else if (ver == 0x30) {
      uv = (u32)nv_bios_u8(priv, o + 0x00) * 10000u;
      vid = nv_bios_u8(priv, o + 0x01) >> 2;
    } else {
      u32 raw = nv_bios_u32(priv, o);

      uv = raw & 0x001fffffu;
      vid = (u8)((raw >> 23) & 0xffu);
    }

    if (t->type == NV_VOLT_TYPE_GPIO && vid > t->vidmask) {
      pr_err(DRV_NAME ": voltage: table entry %d VID %u is outside mask "
                      "0x%02x\n", i, vid, t->vidmask);
      return -EINVAL;
    }
    ret = nv_volt_add_entry(t, vid, uv);
    if (ret) {
      pr_err(DRV_NAME ": voltage: table entry %d (VID %u, %u uV) is "
                      "invalid (%d)\n", i, vid, uv, ret);
      return ret;
    }
  }
  return 0;
}

/* Range covered by a base/step/vidmask description.  step is signed: a
 * negative step means the voltage falls as the VID rises, so the range is
 * [base + step*mask, base] rather than [base, base + step*mask]. */
static bool nv_volt_range_ok(u32 base, s32 step, u32 mask, s64 *lo, s64 *hi) {
  s64 a = (s64)base;
  s64 b = (s64)base + (s64)step * (s64)mask;

  *lo = a < b ? a : b;
  *hi = a > b ? a : b;
  return *lo >= NV_VOLT_UV_SANE_MIN && *hi <= NV_VOLT_UV_SANE_MAX;
}

static int nv_volt_parse_ranged(struct nv_volt_table *t) {
  s64 lo, hi, v;
  u32 i;
  int ret;

  if (!t->base_uv || !t->step_uv) {
    pr_err(DRV_NAME ": voltage: ranged table has base=%u step=%d\n",
           t->base_uv, t->step_uv);
    return -EINVAL;
  }
  /* nv_volt_range_ok() already bounds-checks both ends (including the base),
   * and always writes lo/hi before returning, so the error message below
   * never prints uninitialised values. */
  if (!nv_volt_range_ok(t->base_uv, t->step_uv, t->vidmask, &lo, &hi)) {
    pr_err(DRV_NAME ": voltage: ranged table is outside sane bounds "
                    "(base=%u step=%d mask=0x%02x -> %lld..%lld uV)\n",
           t->base_uv, t->step_uv, t->vidmask, lo, hi);
    return -EINVAL;
  }
  if (!t->max_uv)
    t->max_uv = (u32)hi;
  if (t->min_uv == 0 || t->min_uv > t->max_uv)
    t->min_uv = (u32)lo;
  if (!nv_uv_sane(t->min_uv) || !nv_uv_sane(t->max_uv) ||
      t->min_uv > t->max_uv)
    return -EINVAL;

  for (i = 0; i <= t->vidmask; i++) {
    v = (s64)t->base_uv + (s64)t->step_uv * (s64)i;
    if (v < NV_VOLT_UV_SANE_MIN || v > NV_VOLT_UV_SANE_MAX)
      continue;
    if (v < t->min_uv || v > t->max_uv)
      continue;
    ret = nv_volt_add_entry(t, (u8)i, (u32)v);
    if (ret)
      return ret;
  }
  return 0;
}

static int nv_fermi_parse_volt_table(struct nv_fermi_priv *priv) {
  struct nv_bit_token bit_p;
  struct nv_volt_table *t = &priv->volt_table;
  u32 ptr, flags;
  u8 ver;
  int ret;

  memset(t, 0, sizeof(*t));

  ret = nv_volt_get_bit_p(priv, &bit_p);
  if (ret)
    return ret;

  if (!nv_bios_range_ok(priv, (u64)bit_p.offset + (bit_p.version == 2 ? 0x0c : 0x10), 4))
    return -EINVAL;
  ptr = nv_bios_u32(priv, (size_t)bit_p.offset +
                               (bit_p.version == 2 ? 0x0c : 0x10));
  if (!ptr) {
    pr_info(DRV_NAME ": voltage: no voltage table pointer in BIT 'P'\n");
    return -ENOENT;
  }
  if (!nv_bios_range_ok(priv, ptr, 4))
    return -EINVAL;

  ver = nv_bios_u8(priv, ptr);
  t->version = ver;

  switch (ver) {
  case 0x12:
    if (!nv_bios_range_ok(priv, ptr, 5))
      return -EINVAL;
    t->hdr = 5;
    t->cnt = nv_bios_u8(priv, ptr + 2);
    t->len = nv_bios_u8(priv, ptr + 1);
    t->type = NV_VOLT_TYPE_GPIO;
    t->ranged = false;
    t->vidmask = nv_bios_u8(priv, ptr + 4);
    break;
  case 0x20:
    if (!nv_bios_range_ok(priv, ptr, 6))
      return -EINVAL;
    t->hdr = nv_bios_u8(priv, ptr + 1);
    t->cnt = nv_bios_u8(priv, ptr + 2);
    t->len = nv_bios_u8(priv, ptr + 3);
    t->vidmask = nv_bios_u8(priv, ptr + 5);
    t->type = NV_VOLT_TYPE_GPIO;
    t->ranged = false;
    if (t->hdr < 6)
      return -EINVAL;
    break;
  case 0x30:
    if (!nv_bios_range_ok(priv, ptr, 5))
      return -EINVAL;
    t->hdr = nv_bios_u8(priv, ptr + 1);
    t->cnt = nv_bios_u8(priv, ptr + 3);
    t->len = nv_bios_u8(priv, ptr + 2);
    t->vidmask = nv_bios_u8(priv, ptr + 4);
    t->type = NV_VOLT_TYPE_GPIO;
    t->ranged = false;
    if (t->hdr < 5)
      return -EINVAL;
    break;
  case 0x40: {
    s64 lo, hi;

    if (!nv_bios_range_ok(priv, ptr, 0x12))
      return -EINVAL;
    t->hdr = nv_bios_u8(priv, ptr + 1);
    t->cnt = nv_bios_u8(priv, ptr + 3);
    t->len = nv_bios_u8(priv, ptr + 2);
    if (t->hdr < 0x12)
      return -EINVAL;
    t->type = NV_VOLT_TYPE_GPIO;
    t->ranged = true;
    t->base_uv = nv_bios_u32(priv, ptr + 0x04);
    /* s16 in the VBIOS (Nouveau: "s16 step"): the sign is meaningful */
    t->step_uv = (s32)(s16)nv_bios_u16(priv, ptr + 0x08);
    t->vidmask = nv_bios_u8(priv, ptr + 0x0b);
    if (!nv_volt_range_ok(t->base_uv, t->step_uv, t->vidmask, &lo, &hi)) {
      pr_err(DRV_NAME ": voltage: table 0x40 is outside sane bounds "
                      "(base=%u step=%d mask=0x%02x -> %lld..%lld uV)\n",
             t->base_uv, t->step_uv, t->vidmask, lo, hi);
      return -EINVAL;
    }
    t->max_uv = nv_bios_u32(priv, ptr + 0x0e);
    if (!t->max_uv)
      t->max_uv = (u32)hi;
    t->min_uv = (u32)lo;
    break;
  }
  case 0x50:
    if (!nv_bios_range_ok(priv, ptr, 0x18))
      return -EINVAL;
    t->hdr = nv_bios_u8(priv, ptr + 1);
    t->cnt = nv_bios_u8(priv, ptr + 3);
    t->len = nv_bios_u8(priv, ptr + 2);
    if (t->hdr < 0x18)
      return -EINVAL;
    flags = nv_bios_u32(priv, ptr + 0x04);
    t->min_uv = nv_bios_u32(priv, ptr + 0x0a);
    t->max_uv = nv_bios_u32(priv, ptr + 0x0e);
    t->base_uv = nv_bios_u32(priv, ptr + 0x12) & 0x00ffffffu;
    if (flags & 1) {
      if (t->hdr < 0x1a || !nv_bios_range_ok(priv, ptr, 0x1a))
        return -EINVAL;
      t->type = NV_VOLT_TYPE_PWM;
      t->pwm_freq_hz = nv_bios_u32(priv, ptr + 0x05) / 1000;
      t->pwm_range_uv = nv_bios_u32(priv, ptr + 0x16);
    } else {
      t->type = NV_VOLT_TYPE_GPIO;
      t->vidmask = nv_bios_u8(priv, ptr + 0x06);
      t->step_uv = (s32)(s16)nv_bios_u16(priv, ptr + 0x16);
      t->gpio_ranged_flag = !!(flags & 2);
      t->ranged = t->gpio_ranged_flag;
    }
    break;
  default:
    pr_warn(DRV_NAME ": voltage: table version 0x%02x is not supported\n",
            ver);
    return -EOPNOTSUPP;
  }

  if (!t->len && t->cnt) {
    pr_err(DRV_NAME ": voltage: table has %u entries with entry len 0\n",
           t->cnt);
    return -EINVAL;
  }
  if (t->len && t->cnt && !(ver == 0x40)) {
    ret = nv_volt_parse_entries(priv, t, ptr, ver);
    if (ret)
      return ret;
  }

  if (t->type == NV_VOLT_TYPE_GPIO && t->ranged) {
    ret = nv_volt_parse_ranged(t);
    if (ret)
      return ret;
  }

  /* Ranged tables and 0x50 tables carry their own min/max; entry based
   * tables derive the range from the decoded VID points. */
  if (!t->ranged && t->min_uv == 0 && t->max_uv == 0 && t->entry_count) {
    int i;

    t->min_uv = t->max_uv = t->entries[0].uv;
    for (i = 1; i < t->entry_count; i++) {
      if (t->entries[i].uv < t->min_uv)
        t->min_uv = t->entries[i].uv;
      if (t->entries[i].uv > t->max_uv)
        t->max_uv = t->entries[i].uv;
    }
  }
  if (t->min_uv > t->max_uv)
    return -EINVAL;
  if (t->max_uv && (!nv_uv_sane(t->min_uv) || !nv_uv_sane(t->max_uv))) {
    pr_err(DRV_NAME ": voltage: table range %u..%u uV is outside sane "
                    "bounds\n", t->min_uv, t->max_uv);
    return -EINVAL;
  }
  if (t->type == NV_VOLT_TYPE_GPIO && !t->entry_count) {
    pr_err(DRV_NAME ": voltage: GPIO table has no VID points\n");
    return -EINVAL;
  }

  t->present = true;

  /* Complete mapping check: every VID value 0..vidmask must exist. */
  t->vid_complete = false;
  if (t->type == NV_VOLT_TYPE_GPIO && t->vidmask) {
    u32 i;

    t->vid_complete = true;
    for (i = 0; i <= t->vidmask; i++) {
      if (nv_fermi_volt_table_lookup_uv(priv, (u8)i, NULL)) {
        t->vid_complete = false;
        break;
      }
    }
  }

  pr_info(DRV_NAME ": voltage: table version 0x%02x type=%s vidmask=0x%02x "
                   "entries=%d range=%u..%u uV%s\n",
          ver, t->type == NV_VOLT_TYPE_PWM ? "pwm" : "gpio", t->vidmask,
          t->entry_count, t->min_uv, t->max_uv,
          t->vid_complete ? " (complete)" : " (incomplete)");
  return 0;
}

int nv_fermi_parse_volt_tables(struct nv_fermi_priv *priv) {
  int vret, ret;

  priv->volt_tables_parsed = false;
  vret = nv_fermi_parse_vmap(priv);
  priv->vmap.parse_error = vret;
  if (vret)
    pr_warn(DRV_NAME ": voltage: vmap parse failed (%d)\n", vret);

  ret = nv_fermi_parse_volt_table(priv);
  if (ret && ret != -ENOENT)
    pr_warn(DRV_NAME ": voltage: voltage table parse failed (%d)\n", ret);

  priv->volt_tables_parsed = true;
  return ret;
}

/* ------------------------------------------------------------------ */
/*  Phase B helpers: lookup physical VID <-> uV from the parsed table  */
/* ------------------------------------------------------------------ */

int nv_fermi_volt_table_lookup_uv(struct nv_fermi_priv *priv, u8 vid,
                                  u32 *uv) {
  const struct nv_volt_table *t = &priv->volt_table;
  int i;

  if (!t->present)
    return -EOPNOTSUPP;
  for (i = 0; i < t->entry_count; i++) {
    if (t->entries[i].vid == vid) {
      if (uv)
        *uv = t->entries[i].uv;
      return 0;
    }
  }
  return -EOPNOTSUPP;
}

int nv_fermi_volt_table_lookup_vid(struct nv_fermi_priv *priv, u32 uv,
                                   u8 *vid) {
  const struct nv_volt_table *t = &priv->volt_table;
  int i;

  if (!t->present)
    return -EOPNOTSUPP;
  for (i = 0; i < t->entry_count; i++) {
    if (t->entries[i].uv == uv) {
      if (vid)
        *vid = t->entries[i].vid;
      return 0;
    }
  }
  return -EOPNOTSUPP;
}

/* ------------------------------------------------------------------ */
/*  Phase D: normalised voltage resolution                             */
/* ------------------------------------------------------------------ */

/* A legacy PERF voltage reference is a voltage in units of 10 mV (Nouveau
 * nvkm_volt_map() without a vmap entry). It is NOT an index into the voltage
 * table and NOT a physical VID: the VID is only ever found afterwards, by
 * looking the resolved uV up in the voltage table. */
static int nv_legacy_resolve(u8 id, u32 *uv) {
  if (!id)
    return -ENODEV;
  *uv = (u32)id * 10000u;
  return 0;
}

int nv_fermi_voltage_resolve_range(struct nv_fermi_priv *priv, u8 voltage_id,
                                   enum nv_volt_ref ref, u32 *out_uv,
                                   u32 *out_min, u32 *out_max) {
  u32 uv = 0, min = 0, max = 0;
  int ret;

  switch (ref) {
  case NV_VOLT_REF_VMAP_ID: {
    u8 seen[8];

    if (!priv->vmap.present)
      return priv->vmap.parse_error ? priv->vmap.parse_error : -EOPNOTSUPP;
    memset(seen, 0, sizeof(seen));
    ret = nv_vmap_resolve(priv, voltage_id, 0, seen, &uv, &min, &max);
    if (ret)
      return ret;
    break;
  }
  case NV_VOLT_REF_LEGACY_ID:
    ret = nv_legacy_resolve(voltage_id, &uv);
    if (ret)
      return ret;
    /* A legacy reference names exactly one voltage. */
    min = max = uv;
    break;
  default:
    return -EINVAL;
  }

  if (!nv_uv_sane(uv) || min > max || !nv_uv_sane(min) || !nv_uv_sane(max))
    return -ERANGE;
  if (out_uv)
    *out_uv = uv;
  if (out_min)
    *out_min = min;
  if (out_max)
    *out_max = max;
  return 0;
}

int nv_fermi_voltage_resolve(struct nv_fermi_priv *priv, u8 voltage_id,
                             enum nv_volt_ref ref, u32 *out_uv) {
  return nv_fermi_voltage_resolve_range(priv, voltage_id, ref, out_uv,
                                        NULL, NULL);
}

int nv_fermi_voltage_resolve_pstate(struct nv_fermi_priv *priv,
                                    const struct nv_pstate *ps, u32 *out_uv) {
  if (!ps)
    return -EINVAL;
  return nv_fermi_voltage_resolve(priv, ps->voltage_id,
                                  (enum nv_volt_ref)ps->volt_ref, out_uv);
}

/* ------------------------------------------------------------------ */
/*  Phase C: capability discovery                                      */
/* ------------------------------------------------------------------ */

int nv_fermi_voltage_capabilities(struct nv_fermi_priv *priv,
                                  struct nv_volt_caps *out) {
  static const u8 vid_funcs[8] = {
      NV_GPIO_VID0, NV_GPIO_VID1, NV_GPIO_VID2, NV_GPIO_VID3,
      NV_GPIO_VID4, NV_GPIO_VID5, NV_GPIO_VID6, NV_GPIO_VID7,
  };
  struct nv_volt_table *t = &priv->volt_table;
  bool first = true;
  int i;

  if (!out)
    return -EINVAL;
  memset(out, 0, sizeof(*out));
  out->tables_parsed = priv->volt_tables_parsed;
  out->table_present = t->present;
  out->type = t->type;
  out->vidmask = t->vidmask;
  out->min_uv = t->min_uv;
  out->max_uv = t->max_uv;

  if (!t->present) {
    out->error = -ENODEV;
    return 0;
  }

  if (t->type == NV_VOLT_TYPE_GPIO) {
    out->gpio_understood = t->vidmask != 0 && t->vid_complete;
    if (out->gpio_understood) {
      for (i = 0; i < 8; i++) {
        if (!(t->vidmask & (1u << i)))
          continue;
        if (!nv_fermi_gpio_find(priv, vid_funcs[i])) {
          out->gpio_understood = false;
          break;
        }
      }
    }
    if (!out->gpio_understood)
      out->error = t->vidmask ? -EOPNOTSUPP : -ENODEV;
  } else if (t->type == NV_VOLT_TYPE_PWM) {
    /* PWM config is understood when the VBIOS table gives a frequency and
     * a non-empty range and the DCB GPIO table has a NV_GPIO_VID_PWM entry
     * on a PWM controller line this driver knows.  Nothing is driven. */
    u64 base = t->base_uv;
    u64 span = t->pwm_range_uv;
    u64 lo = base;
    u64 hi = base + span;

    if ((u64)t->min_uv > lo)
      lo = t->min_uv;
    if ((u64)t->max_uv < hi)
      hi = t->max_uv;
    out->pwm_understood = t->pwm_freq_hz && span && hi > lo;
    if (out->pwm_understood) {
      const struct nv_gpio_entry *g = nv_fermi_gpio_find(priv,
                                                          NV_GPIO_VID_PWM);
      u32 ctrl, bit, idx;

      if (!g || nv_fermi_pwm_info(g->line, &ctrl, &bit, &idx))
        out->error = -EOPNOTSUPP;
    } else {
      out->error = -EOPNOTSUPP;
    }
  } else {
    out->error = -EOPNOTSUPP;
  }

  /* Representability of all P-state voltage targets. */
  out->all_pstates_resolved = true;
  out->representable = true;
  out->pstate_min_uv = 0;
  out->pstate_max_uv = 0;
  for (i = 0; i < priv->pstate_count; i++) {
    const struct nv_pstate *ps = &priv->pstates[i];

    if (!ps->uv_valid) {
      out->all_pstates_resolved = false;
      out->representable = false;
      if (!out->error)
        out->error = ps->uv_error ? ps->uv_error : -EOPNOTSUPP;
      continue;
    }
    /* Track "first resolved P-state" explicitly: an unresolved P-state
     * (uv_valid false) must not seed the range with the zeroed values,
     * otherwise a resolved P-state 1..n would be compared against 0 and
     * the minimum would stay 0. */
    if (first || ps->uv_min < out->pstate_min_uv)
      out->pstate_min_uv = ps->uv_min;
    if (first || ps->uv_max > out->pstate_max_uv)
      out->pstate_max_uv = ps->uv_max;
    first = false;
    if (t->type == NV_VOLT_TYPE_GPIO) {
      if (nv_fermi_volt_table_lookup_vid(priv, ps->uv, NULL)) {
        out->representable = false;
        if (!out->error)
          out->error = -EOPNOTSUPP;
      }
    } else if (t->type == NV_VOLT_TYPE_PWM) {
      u64 base = t->base_uv, span = t->pwm_range_uv;
      u64 lo = base, hi = base + span;

      if ((u64)t->min_uv > lo)
        lo = t->min_uv;
      if ((u64)t->max_uv < hi)
        hi = t->max_uv;
      if (ps->uv < lo || ps->uv > hi) {
        out->representable = false;
        if (!out->error)
          out->error = -EOPNOTSUPP;
      }
    } else {
      out->representable = false;
    }
  }

  return 0;
}


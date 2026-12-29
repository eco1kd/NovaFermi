// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi host tests for the Phase 4 / 1.0.2 read-only monitor layer.
 *
 * The driver sources are compiled directly into this translation unit and
 * all MMIO goes to a synthetic register window.  The VBIOS image is built in
 * memory: BIT 'P' v2 -> PERF 0x40 (3 P-states), vmap 0x20 (2 entries),
 * voltage table 0x40 (GPIO ranged, 16 VID points), fan table 0x10.
 *
 * Build/run:  ./tests/run_host_tests.sh
 */
#define NV_FERMI_HOST_TEST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "../vbios.c"
#include "../gpio.c"
#include "../nv_hw.c"
#include "../pstate.c"
#include "../clk.c"
#include "../voltbios.c"
#include "../volt.c"
#include "../therm.c"
#include "../pmu.c"
#include "../gov.c"
#include "../sysfs.c"

#define FAKE_SIZE 0x138000u

static u8 *fake_regs;
static struct nv_fermi_priv *P;
static struct device test_dev;
static int fails;
static int checks;
/* 0 = hardware clears PWM bit31 on write; 1 = bit31 stuck; 2 = corrupt duty */
static int pwm_sim_mode;
/* When non-zero, GPIO sense bits ignore driven output writes (triggers readback fail). */
static int gpio_sim_bad_readback;
/* When non-zero, corrupts dir/out control bits on bank 0 line 5 (OD ctrl readback fail). */
static int gpio_sim_corrupt_od_ctrl;
/* Bitmask of GPIO lines 0..7 in bank 0 (0x00e104) with strong external OD pull-up (sense=1). */
static u32 gpio_bank0_od_mask;
/* PLL lock simulator: 1 = auto-set lock bit 17 when PLL enabled; 0 = timeout */
static int pll_sim_auto_lock = 1;
/* When non-zero, 0x137100 bit 0 only switches when PTHERM DI/DT bracket is active */
static int ptherm_sim_require_didt;
/* Order log of GPC mux ('M') and post-divider ('D') changes inside a switch */
static char gpc_seq[64];
static int gpc_seq_n;
static int forbidden_reg_hits;
static unsigned long wr_count; /* every MMIO write that reaches the fake BAR0 */
enum { TRACE_VOLT = 1, TRACE_CORE = 2, TRACE_MEM = 3 };
static int trace_ops[32];
static int trace_cnt;

static void trace_reset(void) { trace_cnt = 0; }
static void trace_push(int op) {
  if (trace_cnt < 32 && (trace_cnt == 0 || trace_ops[trace_cnt - 1] != op))
    trace_ops[trace_cnt++] = op;
}

#define CHECK(cond) do { \
  checks++; \
  if (!(cond)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define CHECK_EQ(a, b) do { \
  long _a = (long)(a), _b = (long)(b); \
  checks++; \
  if (_a != _b) { fails++; printf("FAIL %s:%d: %s=%ld expected %ld\n", \
    __FILE__, __LINE__, #a, _a, _b); } \
} while (0)

u32 nv_test_rd32(const void *addr) {
  size_t off = (const u8 *)addr - fake_regs;

  if (!fake_regs || off + 4 > FAKE_SIZE) {
    printf("FATAL: read outside fake BAR0 at 0x%zx\n", off);
    exit(2);
  }
  if (nv_gf108_reg_forbidden((u32)off))
    forbidden_reg_hits++;
  return *(const u32 *)(fake_regs + off);
}

void nv_test_wr32(void *addr, u32 val) {
  size_t off = (u8 *)addr - fake_regs;

  if (!fake_regs || off + 4 > FAKE_SIZE) {
    printf("FATAL: write outside fake BAR0 at 0x%zx\n", off);
    exit(2);
  }
  if (nv_gf108_reg_forbidden((u32)off))
    forbidden_reg_hits++;
  wr_count++;
  if (off == 0x00e104u)
    trace_push(TRACE_VOLT);
  else if (off == 0x137004u || off == 0x1371d0u)
    trace_push(TRACE_CORE);
  else if (off == 0x132004u || off == 0x137310u)
    trace_push(TRACE_MEM);
  if (off == 0x137100u && ptherm_sim_require_didt) {
    u32 prev = *(const u32 *)(fake_regs + off);
    u32 ctrl1 = *(const u32 *)(fake_regs + 0x020004u);
    u32 f2 = *(const u32 *)(fake_regs + 0x020160u);
    u32 f3 = *(const u32 *)(fake_regs + 0x020180u);
    u32 f4 = *(const u32 *)(fake_regs + 0x0201a0u);
    bool didt_on = ((ctrl1 & 0x1ffu) == 0u) && (f2 == 0x000e008eu) &&
                   (f3 == 0x0000000eu) && (f4 == 0x00004040u);

    if (!didt_on)
      val = (val & ~1u) | (prev & 1u); /* reject GPC mux change without PTHERM bracket */
    /* Real GF108: the glitch-free mux gets no clock edge (and refuses to
     * switch) once the output divider enable 0x137250 bit 31 is cleared. */
    if (!(*(const u32 *)(fake_regs + 0x137250u) & 0x80000000u))
      val = (val & ~1u) | (prev & 1u);
    if ((val ^ prev) & 1u) {
      if (gpc_seq_n < 63)
        gpc_seq[gpc_seq_n++] = 'M';
    }
  }
  if (off == 0x137250u && ptherm_sim_require_didt) {
    u32 prev = *(const u32 *)(fake_regs + off);

    if (val != prev && gpc_seq_n < 63)
      gpc_seq[gpc_seq_n++] = 'D';
  }
  if (off == 0x137000u) {
    /* Core PLL only locks when ref divider 0x137140 bit 31 (enable) is set! */
    bool ref_ok = !!(*(const u32 *)(fake_regs + 0x137140u) & 0x80000000u);

    if ((val & 0x1u) && pll_sim_auto_lock && ref_ok)
      val |= 0x00020000u;
    else
      val &= ~0x00020000u;
  } else if (off == 0x132000u) {
    /* MPLL only locks when ref divider 0x137330 bit 31 (enable) is set! */
    bool ref_ok = !!(*(const u32 *)(fake_regs + 0x137330u) & 0x80000000u);

    if ((val & 0x1u) && pll_sim_auto_lock && ref_ok)
      val |= 0x00020000u;
    else
      val &= ~0x00020000u;
  }
  if (off == 0x00e118u) {
    if (pwm_sim_mode == 0)
      val &= ~0x80000000u; /* simulate hardware clearing update trigger */
    else if (pwm_sim_mode == 2)
      val = 0x00000123u; /* simulate readback mismatch (bit31 cleared) */
  }
  if (off == 0x00e104u || off == 0x00e108u || off == 0x00e280u ||
      off == 0x00e284u) {
    u32 prev = *(u32 *)(fake_regs + off);
    int k;

    for (k = 0; k < 8; k++) {
      u32 sh = (u32)(k * 4);
      u32 nib = (val >> sh) & 0x3u;

      if (gpio_sim_corrupt_od_ctrl && off == 0x00e104u && k == 5) {
        /* Corrupt dir/out bits on line 5 to simulate GPIO controller rejecting write */
        val = (val & ~(0x3u << sh)) | (0x3u << sh);
      }
      if (gpio_sim_bad_readback) {
        /* Keep previous sense bit 2 so readback detects mismatch */
        val = (val & ~(4u << sh)) | (prev & (4u << sh));
      } else if (off == 0x00e104u && (gpio_bank0_od_mask & (1u << k))) {
        /* Real GT 430 PCB behavior: strong external pull-up holds sense=1
         * even when open-drain line 5 is driven output-low (nib==1). */
        val |= (4u << sh);
      } else if (nib & 0x1u) {
        /* Driven push-pull output: bit 2 sense mirrors bit 1 output level */
        if (nib & 0x2u)
          val |= (4u << sh);
        else
          val &= ~(4u << sh);
      }
    }
  }
  *(u32 *)(fake_regs + off) = val;
}

void *nv_stub_pci_map_rom(struct pci_dev *p, size_t *len) {
  (void)p; if (len) *len = 0; return NULL;
}
void nv_stub_pci_unmap_rom(struct pci_dev *p, void *rom) { (void)p; (void)rom; }

static void mmio_poke(u32 reg, u32 val) { *(u32 *)(fake_regs + reg) = val; }
static u32 mmio_peek(u32 reg) { return *(u32 *)(fake_regs + reg); }

/* ------------------------------------------------------------------ */
/*  Synthetic VBIOS image                                              */
/* ------------------------------------------------------------------ */

#define BITSZ 0x2000
static u8 bios[BITSZ];

static void b8(size_t o, u8 v) { bios[o] = v; }
static void b16(size_t o, u16 v) {
  bios[o] = (u8)v; bios[o + 1] = (u8)(v >> 8);
}
static void b32(size_t o, u32 v) {
  bios[o] = (u8)v; bios[o + 1] = (u8)(v >> 8);
  bios[o + 2] = (u8)(v >> 16); bios[o + 3] = (u8)(v >> 24);
}

static const u8 vid_funcs[8] = { 0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75, 0x76 };

static void build_bit(void) {
  static const u8 sig[6] = { 0xFF, 0xB8, 'B', 'I', 'T', 0x00 };
  u8 sum = 0;
  int i;

  memcpy(bios + 0x100, sig, 6);
  b16(0x106, 0x0100);
  b8(0x108, 12);
  b8(0x109, 6);
  b8(0x10a, 1);      /* one token: 'P' */
  b8(0x10b, 0);
  b8(0x10c, 'P');
  b8(0x10d, 2);      /* version 2: vmap/volt/fan pointers present */
  b16(0x10e, 0x5c);
  b16(0x110, 0x1000);
  for (i = 0; i < 12; i++)
    sum += bios[0x100 + i];
  b8(0x10b, (u8)(0 - sum));
}

static void build_dcb_gpio(void) {
  int i;

  b8(0x500, 0x40); b8(0x501, 0x16); b8(0x502, 0); b8(0x503, 0);
  b16(0x504, 0x600);
  b32(0x506, NV_DCB_SIGNATURE);
  b16(0x50a, 0x700);
  b16(0x512, 0x800);

  b8(0x600, 0x40); b8(0x601, 4); b8(0x602, 1); b8(0x603, 4);
  b32(0x604, 0x00000000u); /* NVIO_BIT drive 0 */

  b8(0x700, 0x40); b8(0x701, 4); b8(0x702, 8); b8(0x703, 4);
  for (i = 0; i < 8; i++)
    b32(0x704 + (size_t)i * 4,
        (u32)i | ((u32)vid_funcs[i] << 8) | (1u << 29));

  b8(0x800, 0x10); b8(0x801, 4); b8(0x802, 0); b8(0x803, 0);
}

/* BIT 'P' v2 data: perf @0x1600, volt @0x1200, vmap @0x1400, fan @0x1800 */
static void build_bit_p(int with_vmap) {
  b32(0x1000 + 0x00, 0x1600);
  b32(0x1000 + 0x0c, 0x1200);
  b32(0x1000 + 0x20, with_vmap ? 0x1400 : 0);
  b32(0x1000 + 0x58, 0x1800);
}

/* PERF 0x40: 3 entries, 8 sub-entries of 2 bytes (core = j3, memory = j5) */
static void build_perf(u8 p0_ref, u8 p1_ref, u8 p2_ref) {
  size_t base = 0x1600, e;
  static const struct { u8 id, ref; u16 core, mem; } rows[3] = {
    { 0, 0, 810, 900 },
    { 1, 0, 700, 900 },
    { 2, 0, 405, 405 },
  };
  const u8 refs[3] = { p0_ref, p1_ref, p2_ref };
  int i, j;

  b8(base + 0, 0x40);
  b8(base + 1, 6);      /* header length */
  b8(base + 2, 0x0c);   /* entry length */
  b8(base + 3, 2);      /* sub-entry length */
  b8(base + 4, 8);      /* sub-entry count */
  b8(base + 5, 3);      /* entry count */
  for (i = 0; i < 3; i++) {
    e = base + 6 + (size_t)i * (0x0c + 8 * 2);
    b8(e + 0x00, rows[i].id);
    b8(e + 0x02, refs[i]);
    b8(e + 0x0b, (u8)(i & 3)); /* PCIe link code */
    for (j = 0; j < 8; j++) {
      u16 raw = 0;

      if (j == 3)
        raw = rows[i].core;
      else if (j == 5)
        raw = rows[i].mem;
      b16(e + 0x0c + (size_t)j * 2, raw);
    }
  }
}

/* vmap 0x20, mode 2 (value = entry min), two entries: 0 -> 950 mV, 1 -> 800 mV */
static void build_vmap(void) {
  size_t base = 0x1400, e;

  b8(base + 0, 0x20);
  b8(base + 1, 0x0d);
  b8(base + 2, 0x22);
  b8(base + 3, 2);
  b8(base + 7, 2);
  b8(base + 8, 2);
  b8(base + 0xc, 2);
  e = base + 0x0d;
  b8(e + 0, 2); b8(e + 1, 0xff);
  b32(e + 0x02, 950000); b32(e + 0x06, 990000);
  e += 0x22;
  b8(e + 0, 2); b8(e + 1, 0xff);
  b32(e + 0x02, 800000); b32(e + 0x06, 840000);
}

/* voltage table 0x40: GPIO ranged, base 800 mV, step 12.5 mV, vidmask 0x0f */
static void build_volt_table(void) {
  size_t base = 0x1200;

  b8(base + 0, 0x40);
  b8(base + 1, 0x12);
  b8(base + 2, 0x00);
  b8(base + 3, 0x00);
  b32(base + 0x04, 800000);
  b16(base + 0x08, 12500);
  b8(base + 0x0b, 0x0f);
  b32(base + 0x0e, 0);
}

/* fan table 0x10: PWM fan, duty 30..100 %, 25 kHz */
static void build_fan(void) {
  size_t base = 0x1800, e = base + 4;

  b8(base + 0, 0x10);
  b8(base + 1, 4);
  b8(base + 2, 0x0f);
  b8(base + 3, 1);
  b8(e + 0x00, 1);
  b8(e + 0x02, 30);
  b8(e + 0x03, 100);
  b32(e + 0x0b, 25000);
}

static void build_bios(int with_vmap, u8 p0_ref, u8 p1_ref, u8 p2_ref) {
  memset(bios, 0, sizeof(bios));
  bios[0] = 0x55;
  bios[1] = 0xaa;
  b16(0x36, 0x500);
  build_bit();
  build_bit_p(with_vmap);
  build_dcb_gpio();
  build_perf(p0_ref, p1_ref, p2_ref);
  build_vmap();
  build_volt_table();
  build_fan();
}

/* ------------------------------------------------------------------ */
/*  Board setup                                                        */
/* ------------------------------------------------------------------ */

static void teardown_board(void) {
  if (!P)
    return;
  free(P->vbios);
  P->vbios = NULL;
  free(P);
  P = NULL;
  memset(&test_dev, 0, sizeof(test_dev));
}

static int setup_board(void) {
  teardown_board();
  if (!fake_regs)
    fake_regs = calloc(1, FAKE_SIZE);
  if (!fake_regs)
    return -ENOMEM;
  memset(fake_regs, 0, FAKE_SIZE);
  P = calloc(1, sizeof(*P));
  if (!P)
    return -ENOMEM;
  P->bar0 = fake_regs;
  P->bar0_len = FAKE_SIZE;
  P->vbios = malloc(sizeof(bios));
  if (!P->vbios) {
    teardown_board();
    return -ENOMEM;
  }
  memcpy(P->vbios, bios, sizeof(bios));
  P->vbios_len = sizeof(bios);
  mutex_init(&P->i2c_lock);
  mutex_init(&P->mon_lock);
  nv_fermi_hw_init(P);
  P->crystal_khz = NV_FERMI_CRYSTAL_KHZ;
  P->hw_write_enable = false;
  test_dev.driver_data = P;
  return 0;
}

/* Full read-only bring-up, as probe does it (no I2C engine needed here). */
static int bring_up(void) {
  int ret;

  ret = nv_fermi_parse_dcb(P, &P->dcb);
  if (ret)
    return ret;
  P->dcb_valid = true;
  ret = nv_fermi_parse_gpio(P);
  if (ret)
    return ret;
  nv_fermi_parse_perf(P);
  nv_fermi_volt_init(P);
  (void)nv_fermi_therm_init(P);
  return 0;
}

/* Fuse window: 0x21100 + addr.  Temperature fuse 0x1a8 = 1, speedo 0x1cc = 64 */
static void poke_fuses(u32 temp_enable, u32 speedo) {
  mmio_poke(0x021100 + 0x1a8, temp_enable);
  mmio_poke(0x021100 + 0x1cc, speedo);
}

/* ------------------------------------------------------------------ */
/*  Tests                                                              */
/* ------------------------------------------------------------------ */

static void test_perf_parse(void) {
  const struct nv_pstate *p;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);
  CHECK_EQ(P->pstate_count, 3);
  p = &P->pstates[0];
  CHECK_EQ(p->pstate, 0);
  CHECK_EQ(p->freq[NV_CLK_CORE], 810000);
  CHECK_EQ(p->freq[NV_CLK_MEMORY], 900000);
  CHECK_EQ(p->voltage_id, 1);
  CHECK_EQ(p->volt_ref, NV_VOLT_REF_VMAP_ID);
  CHECK_EQ(p->has_fan_mode, 0);
  CHECK_EQ(p->pcie_code, 0);
  p = nv_fermi_pstate_find(P, 1);
  CHECK(p != NULL);
  if (p) {
    CHECK_EQ(p->freq[NV_CLK_CORE], 700000);
    CHECK_EQ(p->uv, 950000);
    CHECK(p->uv_valid);
  }
  p = nv_fermi_pstate_find(P, 2);
  CHECK(p != NULL);
  if (p) {
    CHECK_EQ(p->freq[NV_CLK_CORE], 405000);
    CHECK_EQ(p->uv, 950000);
  }
  CHECK(nv_fermi_pstate_find(P, 7) == NULL);
}

static void test_volt_tables(void) {
  struct nv_volt_caps caps;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(1, 64);
  CHECK_EQ(bring_up(), 0);

  CHECK(P->volt_table.present);
  CHECK_EQ(P->volt_table.version, 0x40);
  CHECK_EQ(P->volt_table.type, NV_VOLT_TYPE_GPIO);
  CHECK_EQ(P->volt_table.vidmask, 0x0f);
  CHECK_EQ(P->volt_table.entry_count, 16);
  CHECK_EQ(P->volt_table.min_uv, 800000);
  CHECK_EQ(P->volt_table.max_uv, 987500);
  CHECK(P->volt_table.vid_complete);

  CHECK(P->vmap.present);
  CHECK_EQ(P->vmap.entry_count, 2);
  CHECK_EQ(P->vmap.entries[0].min_uv, 950000);

  CHECK_EQ(P->speedo, 64);
  CHECK(P->volt_ready);
  CHECK_EQ(P->vid_mask, 0x0f);
  CHECK(!P->volt_is_pwm);

  CHECK(P->pstates[0].uv_valid);
  CHECK_EQ(P->pstates[0].uv, 800000);
  CHECK_EQ(P->pstates[1].uv, 950000);

  CHECK_EQ(nv_hal_voltage_capabilities(P, &caps), 0);
  CHECK(caps.gpio_understood);
  CHECK(caps.representable);
  CHECK(caps.all_pstates_resolved);
  CHECK_EQ(caps.pstate_min_uv, 800000);
  CHECK_EQ(caps.pstate_max_uv, 990000);
  CHECK_EQ(caps.error, 0);
}

static void test_voltage_legacy(void) {
  /* no vmap pointer: PERF 0x40 voltage ids are 10 mV units */
  build_bios(0, 80, 95, 80);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);
  CHECK(!P->vmap.present);
  CHECK_EQ(P->pstates[0].volt_ref, NV_VOLT_REF_LEGACY_ID);
  CHECK(P->pstates[0].uv_valid);
  CHECK_EQ(P->pstates[0].uv, 800000);
  CHECK_EQ(P->pstates[1].uv, 950000);
}

static void test_voltage_get(void) {
  u32 uv = 0, duty = 0, divs = 0;
  u32 bank = 0;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  /* VID lines 2 and 3 high -> VID 12 -> 950000 uV */
  bank |= 4u << (2 * 4);
  bank |= 4u << (3 * 4);
  mmio_poke(0x00e104, bank);
  CHECK_EQ(nv_fermi_volt_get(P), 12);
  CHECK_EQ(nv_fermi_voltage_get_uv(P, &uv), 0);
  CHECK_EQ(uv, 950000);
  CHECK_EQ(nv_hal_read_voltage(P, &uv), 0);
  CHECK_EQ(uv, 950000);
  CHECK_EQ(nv_hal_set_voltage(P, 900000), -EPERM);
  CHECK_EQ(nv_fermi_pwm_volt_get_duty(P, &duty, &divs), -EOPNOTSUPP);
}

static void test_clock_status(void) {
  struct nv_clk_status st;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  /* engine 0 (core/GPC) on the divider path: crystal 27 MHz, /1 */
  mmio_poke(0x137100, 0x00000000);
  mmio_poke(0x137160, 0x00000000);
  mmio_poke(0x1371d0, 0x00000000);
  mmio_poke(0x137250, 0x80000000); /* output divider enabled, div 2 */
  /* memory divider path: 100 MHz source, div 2 */
  mmio_poke(0x1373f0, 0x00000000);
  mmio_poke(0x137300, 0x00000002);
  mmio_poke(0x137310, 0x80000000);

  CHECK_EQ(nv_fermi_clk_core_khz(P), 13500);
  CHECK_EQ(nv_fermi_clk_mem_khz(P), 100000);
  CHECK_EQ(nv_hal_domain_khz(P, NV_CLK_CORE, &st.core_khz), 0);
  CHECK_EQ(st.core_khz, 13500);

  CHECK_EQ(nv_hal_clock_status(P, &st), 0);
  CHECK_EQ(st.core_khz, 13500);
  CHECK_EQ(st.gpc_khz, 27000);
  CHECK_EQ(st.mem_khz, 100000);
  CHECK_EQ(st.mem_source, 2);
  CHECK_EQ(st.mem_divider, 2);
  CHECK(!st.mem_pll_selected);
  CHECK(!st.pll_lock_timeout);
  CHECK_EQ(st.eng[NV_CLK_ENG_CORE].path, 0);
  CHECK_EQ(st.eng[NV_CLK_ENG_CORE].divider, 2);
  CHECK_EQ(st.crystal_khz, 27000);

  /* switch engine 0 to PLL 0: enabled, locked, N=8 M=1 P=1 -> 216 MHz GPC (108 MHz core) */
  mmio_poke(0x137100, 0x00000001);
  mmio_poke(0x137000, 0x00020001);
  mmio_poke(0x137004, 0x00010801);
  mmio_poke(0x137120, 0x00000000);
  mmio_poke(0x137140, 0x00000000);
  mmio_poke(0x137250, 0x80000000);
  CHECK_EQ(nv_hal_clock_status(P, &st), 0);
  CHECK_EQ(st.gpc_khz, 216000);
  CHECK_EQ(st.core_khz, 108000);
  CHECK_EQ(st.eng[NV_CLK_ENG_CORE].path, 1);
  CHECK_EQ(st.eng[NV_CLK_ENG_CORE].pll_idx, 0);
  CHECK(st.eng[NV_CLK_ENG_CORE].pll_enabled);
  CHECK(st.eng[NV_CLK_ENG_CORE].pll_locked);
  CHECK(!st.pll_lock_timeout);
}

static void test_pll_lock_timeout(void) {
  struct nv_clk_status st;
  bool locked = true;
  int ret;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  /* PLL 1 enabled but never reports lock */
  mmio_poke(0x137020, 0x00000001);
  ret = nv_fermi_clk_pll_lock(P, 0x137020, 2000, &locked);
  CHECK_EQ(ret, -ETIMEDOUT);
  CHECK(!locked);
  CHECK_EQ(nv_hal_clock_status(P, &st), 0);
  CHECK(st.pll_lock_timeout);
  CHECK(st.eng[1].pll_enabled == false); /* engine 1 uses the divider path */

  /* a disabled PLL has nothing to lock: not an error */
  mmio_poke(0x137020, 0x00000000);
  locked = true;
  CHECK_EQ(nv_fermi_clk_pll_lock(P, 0x137020, 2000, &locked), 0);
  CHECK(!locked);
}

static void test_thermal(void) {
  struct nv_therm_status st;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(1, 64);
  CHECK_EQ(bring_up(), 0);

  CHECK(P->therm_fused);
  CHECK(P->therm_ready);
  CHECK_EQ(mmio_peek(0x020008) & 0x80000000u, 0x80000000u);
  CHECK_EQ(mmio_peek(0x02000c) & 0x80000003u, 0);

  mmio_poke(0x020400, 55);
  CHECK_EQ(nv_fermi_temp_c(P), 55);
  CHECK_EQ(P->temp_c, 55);
  CHECK_EQ(P->therm_reads, 1);
  CHECK_EQ(P->therm_errors, 0);

  CHECK_EQ(nv_hal_read_temperature(P, &st.temp_c), 0);
  CHECK_EQ(st.temp_c, 55);

  CHECK_EQ(nv_hal_thermal_status(P, &st), 0);
  CHECK(st.valid);
  CHECK_EQ(st.temp_c, 55);
  CHECK_EQ(st.state, NV_THERM_OK);
  CHECK_EQ(st.warn_c, 80);
  CHECK_EQ(st.max_c, 95);

  mmio_poke(0x020400, 80);
  CHECK_EQ(nv_fermi_therm_status(P, &st), 0);
  CHECK_EQ(st.state, NV_THERM_WARN);

  mmio_poke(0x020400, 96);
  CHECK_EQ(nv_fermi_therm_status(P, &st), 0);
  CHECK_EQ(st.state, NV_THERM_CRITICAL);

  /* an implausible reading is rejected, not used */
  mmio_poke(0x020400, 201);
  CHECK_EQ(nv_fermi_temp_c(P), -ERANGE);
  CHECK_EQ(P->therm_last_error, -ERANGE);
  CHECK(P->therm_errors > 0);
  CHECK_EQ(P->temp_c, 96); /* last valid value kept */
  CHECK_EQ(nv_fermi_therm_status(P, &st), 0);
  CHECK(!st.valid);
  CHECK_EQ(st.state, NV_THERM_ERROR);
  CHECK_EQ(st.last_error, -ERANGE);
  CHECK_EQ(st.last_raw, 201);

  /* threshold parameters are monitor thresholds, not hardware limits */
  mmio_poke(0x020400, 60);
  nv_fermi_therm_warn_c = 50;
  CHECK_EQ(nv_fermi_therm_status(P, &st), 0);
  CHECK_EQ(st.state, NV_THERM_WARN);
  CHECK_EQ(st.warn_c, 50);
  nv_fermi_therm_warn_c = 80;
}

static void test_thermal_fuse_absent(void) {
  struct nv_therm_status st;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(0, 64);
  CHECK_EQ(bring_up(), 0);
  CHECK(!P->therm_fused);
  CHECK(!P->therm_ready);
  CHECK_EQ(nv_fermi_temp_c(P), -ENODATA);
  CHECK_EQ(nv_hal_read_temperature(P, &st.temp_c), -ENODATA);
  CHECK_EQ(nv_hal_thermal_status(P, &st), 0);
  CHECK(!st.valid);
  CHECK(!st.ready);
  CHECK_EQ(st.state, NV_THERM_ERROR);
  CHECK_EQ(st.last_error, -ENODATA);
}

static void test_thermal_sensor_disabled(void) {
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(1, 64);
  CHECK_EQ(nv_fermi_parse_dcb(P, &P->dcb), 0);
  P->dcb_valid = true;
  CHECK_EQ(nv_fermi_parse_gpio(P), 0);
  nv_fermi_therm_sensor_enable = false;
  CHECK_EQ(nv_fermi_therm_init(P), -EPERM);
  CHECK(P->therm_fused);
  CHECK(!P->therm_ready);
  CHECK_EQ(mmio_peek(0x020008), 0); /* no sensor setup write happened */
  nv_fermi_therm_sensor_enable = true;
}

static void test_fan_table(void) {
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);
  CHECK_EQ(nv_fermi_parse_fan_table(P), 0);
  CHECK(P->fan_table.present);
  CHECK_EQ(P->fan_table.version, 0x10);
  CHECK_EQ(P->fan_table.type, 1);
  CHECK_EQ(P->fan_table.min_duty, 30);
  CHECK_EQ(P->fan_table.max_duty, 100);
  CHECK_EQ(P->fan_table.pwm_freq_hz, 25000);
}

static void test_write_gate(void) {
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  CHECK(!P->hw_write_enable);
  CHECK_EQ(nv_hal_write_gate(P, "test"), -EPERM);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_CORE, 100000, NULL), -EPERM);
  CHECK_EQ(nv_hal_set_voltage(P, 900000), -EPERM);
  CHECK_EQ(nv_hal_set_fan(P, 50), -EPERM);

  /* even with the gate open, display hub clocks remain refused (-EOPNOTSUPP);
   * set_clock/set_voltage succeed on valid targets; set_fan returns -ENODEV
   * when no fan PWM GPIO was initialized. */
  P->hw_write_enable = true;
  CHECK_EQ(nv_hal_write_gate(P, "test"), 0);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_HUBK01, 100000, NULL), -EOPNOTSUPP);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_HUBK06, 100000, NULL), -EOPNOTSUPP);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_HUBK07, 100000, NULL), -EOPNOTSUPP);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_CORE, 216000, NULL), 0);
  CHECK_EQ(nv_hal_set_voltage(P, 900000), 0);
  CHECK_EQ(nv_hal_set_voltage(P, 912345), -EINVAL);
  CHECK_EQ(nv_hal_set_fan(P, 50), -ENODEV);

  /* a latched hardware fault closes the gate for good */
  nv_fermi_hw_fault_set(P, "test_fault", -EIO, 0);
  CHECK(P->hw_fault);
  CHECK(!P->hw_write_enable);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_CORE, 100000, NULL), -EHWPOISON);
  CHECK_EQ(nv_hal_write_gate(P, "test"), -EHWPOISON);
}

static void test_readback_and_bounds(void) {
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  mmio_poke(0x020008, 0x80000000u);
  CHECK_EQ(nv_hal_readback(P, 0x020008, 0x80000000u, 0x80000000u, NULL), 0);
  CHECK_EQ(nv_hal_readback(P, 0x020008, 0x80000000u, 0x00000000u, NULL), -EIO);
  CHECK(!P->mmio_fault);
  CHECK(!P->hw_fault);

  /* out-of-bounds readback latches the fault */
  CHECK_EQ(nv_hal_readback(P, 0x138000, 1, 1, NULL), -EIO);
  CHECK(P->mmio_fault);
  CHECK(P->hw_fault);
  CHECK_EQ(P->mmio_fault_reg, 0x138000);
  CHECK(strcmp(P->hw_fault_reason, "mmio_out_of_bounds") == 0);
}

static void test_hal_dispatch(void) {
  u32 uv = 0;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  /* no operation table: capability error, never a fallback */
  P->hw = NULL;
  CHECK_EQ(nv_hal_read_voltage(P, &uv), -EOPNOTSUPP);
  CHECK_EQ(nv_hal_read_clock(P, &uv, &uv), -EOPNOTSUPP);
  CHECK_EQ(nv_hal_thermal_status(P, NULL), -EINVAL);
  nv_fermi_hw_init(P);
  CHECK_EQ(nv_hal_thermal_status(P, NULL), -EINVAL);
  CHECK_EQ(nv_hal_read_voltage(NULL, &uv), -EINVAL);
}

/* ---- sysfs (read-only attributes) ---------------------------------- */

static char sbuf[4096] __attribute__((aligned(4096)));

static ssize_t show(struct device_attribute *a) {
  memset(sbuf, 0, sizeof(sbuf));
  return a->show(&test_dev, a, sbuf);
}

static void test_sysfs(void) {
  ssize_t n;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(1, 64);
  CHECK_EQ(bring_up(), 0);
  CHECK_EQ(nv_fermi_parse_fan_table(P), 0);

  mmio_poke(0x137100, 0x00000000);
  mmio_poke(0x137160, 0x00000000);
  mmio_poke(0x1371d0, 0x00000000);
  mmio_poke(0x137250, 0x80000000);
  mmio_poke(0x1373f0, 0x00000000);
  mmio_poke(0x137300, 0x00000002);
  mmio_poke(0x137310, 0x80000000);
  mmio_poke(0x020400, 55);
  mmio_poke(0x00e104, (4u << (2 * 4)) | (4u << (3 * 4))); /* VID 12 */

  n = show(&dev_attr_clocks);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "core_khz: 13500\n") != NULL);
  CHECK(strstr(sbuf, "gpc_khz: 27000\n") != NULL);
  CHECK(strstr(sbuf, "mem_khz: 100000\n") != NULL);
  CHECK(strstr(sbuf, "pll_lock_timeout: 0\n") != NULL);

  n = show(&dev_attr_clock_status);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "core_khz 13500\n") != NULL);
  CHECK(strstr(sbuf, "gpc_khz 27000\n") != NULL);
  CHECK(strstr(sbuf, "mem_source 2 mem_divider 2") != NULL);
  CHECK(strstr(sbuf, "eng 0 27000 0 0 crystal") != NULL);

  n = show(&dev_attr_pstate_table);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "pstate core_khz mem_khz vid ref") != NULL);
  CHECK(strstr(sbuf, "0 810000 900000 1 vmap 800000 840000 800000 0x00 -\n")
        != NULL);
  CHECK(strstr(sbuf, "1 700000 900000 0 vmap 950000 990000 950000 0x01 -\n")
        != NULL);

  n = show(&dev_attr_voltage);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "type: gpio\n") != NULL);
  CHECK(strstr(sbuf, "vid: 12\n") != NULL);
  CHECK(strstr(sbuf, "uv: 950000\n") != NULL);
  CHECK(strstr(sbuf, "writable: no\n") != NULL);

  n = show(&dev_attr_voltage_table);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "version 0x40 type gpio entries 16 vidmask 0x0f") != NULL);
  CHECK(strstr(sbuf, "0 800000\n") != NULL);
  CHECK(strstr(sbuf, "12 950000\n") != NULL);
  CHECK(strstr(sbuf, "15 987500\n") != NULL);
  CHECK(strstr(sbuf, "vmap_present 1") != NULL);

  n = show(&dev_attr_voltage_caps);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "gpio_understood: 1\n") != NULL);
  CHECK(strstr(sbuf, "representable: 1\n") != NULL);
  CHECK(strstr(sbuf, "pstate_min_uv: 800000\n") != NULL);
  CHECK(strstr(sbuf, "pstate_max_uv: 990000\n") != NULL);

  n = show(&dev_attr_temp_c);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "55\n"), 0);

  n = show(&dev_attr_thermal_status);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "state: ok\n") != NULL);
  CHECK(strstr(sbuf, "fused: 1\n") != NULL);
  CHECK(strstr(sbuf, "ready: 1\n") != NULL);
  CHECK(strstr(sbuf, "temp_c: 55\n") != NULL);
  CHECK(strstr(sbuf, "warn_c: 80\n") != NULL);
  CHECK(strstr(sbuf, "max_c: 95\n") != NULL);

  n = show(&dev_attr_fan_table);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "present: 1\n") != NULL);
  CHECK(strstr(sbuf, "min_duty: 30\n") != NULL);
  CHECK(strstr(sbuf, "pwm_freq_hz: 25000\n") != NULL);

  n = show(&dev_attr_hw_fault);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "hw_fault: none\n") != NULL);

  n = show(&dev_attr_hw_write_enable);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "0\n"), 0);

  /* every attribute is read-only */
  CHECK_EQ(dev_attr_clocks.attr.mode, 0444);
  CHECK_EQ(dev_attr_clock_status.attr.mode, 0444);
  CHECK_EQ(dev_attr_pstate_table.attr.mode, 0444);
  CHECK_EQ(dev_attr_voltage.attr.mode, 0444);
  CHECK_EQ(dev_attr_voltage_table.attr.mode, 0444);
  CHECK_EQ(dev_attr_voltage_caps.attr.mode, 0444);
  CHECK_EQ(dev_attr_temp_c.attr.mode, 0444);
  CHECK_EQ(dev_attr_thermal_status.attr.mode, 0444);
  CHECK_EQ(dev_attr_fan_table.attr.mode, 0444);
  CHECK_EQ(dev_attr_hw_fault.attr.mode, 0444);
  CHECK_EQ(dev_attr_hw_write_enable.attr.mode, 0444);
  CHECK(dev_attr_clocks.store == NULL);
  CHECK(dev_attr_voltage.store == NULL);
  CHECK(dev_attr_temp_c.store == NULL);
  CHECK(nv_fermi_attr_groups[0] == &nv_fermi_attr_group);
  CHECK(nv_fermi_attr_groups[1] == NULL);
}

static void test_sysfs_no_sensor(void) {
  ssize_t n;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(0, 64);
  CHECK_EQ(bring_up(), 0);

  n = show(&dev_attr_temp_c);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "unavailable (-") != NULL);
  n = show(&dev_attr_thermal_status);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "state: error\n") != NULL);
  CHECK(strstr(sbuf, "fused: 0\n") != NULL);
  CHECK(strstr(sbuf, "valid: 0\n") != NULL);
  n = show(&dev_attr_fan_table);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "present: 0\n"), 0);
}

static void test_sysfs_fault(void) {
  ssize_t n;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  (void)nv_rd32(P, 0x138000);
  CHECK(P->hw_fault);
  n = show(&dev_attr_hw_fault);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "hw_fault: mmio_out_of_bounds\n") != NULL);
  CHECK(strstr(sbuf, "writes_blocked: 1\n") != NULL);
  n = show(&dev_attr_clocks);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "unavailable (-5)") != NULL);
}

static void test_fan_pwm_and_rollback(void) {
  int pct = -1;
  ssize_t n;

  pwm_sim_mode = 0;
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);
  CHECK_EQ(nv_fermi_parse_fan_table(P), 0);

  /* Inject DCB GPIO NV_GPIO_FAN on line 16 (0x10 -> ctrl 0x00e28c, bit 0, idx 0) */
  P->gpio_entries[P->gpio_entry_count].line = 16;
  P->gpio_entries[P->gpio_entry_count].func = NV_GPIO_FAN;
  P->gpio_entries[P->gpio_entry_count].log[0] = 0;
  P->gpio_entries[P->gpio_entry_count].log[1] = 1;
  P->gpio_entries[P->gpio_entry_count].param = 1;
  P->gpio_entry_count++;

  /* Seed boot PWM registers; bit 31 set on 0x00e118 to verify & 0x7fffffff mask */
  mmio_poke(0x00e100, 0x00000000u);
  mmio_poke(0x00e28c, 0x00000001u);
  mmio_poke(0x00e280, 0x00000005u);
  mmio_poke(0x00e114, 1000u);
  mmio_poke(0x00e118, 0x800001f4u); /* 500 | bit31 -> 50% */

  CHECK_EQ(nv_fermi_fan_init(P), 0);
  CHECK(P->fan_pwm_valid);
  CHECK_EQ(P->fan_saved_divs, 1000);
  CHECK_EQ(P->fan_saved_duty, 500);
  CHECK_EQ(nv_fermi_fan_get_percent(P, &pct), 0);
  CHECK_EQ(pct, 50);

  /* sysfs show masks bit31; store refuses when hw_write_enable=0 */
  CHECK_EQ(dev_attr_fan_duty_percent.attr.mode, 0644);
  n = show(&dev_attr_fan_duty_percent);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "50\n"), 0);
  CHECK_EQ(dev_attr_fan_duty_percent.store(&test_dev, &dev_attr_fan_duty_percent,
                                           "60\n", 3), -EPERM);

  /* Enable write gate: request 20% -> clamped to VBIOS min_duty (30%) -> 300 ticks */
  P->hw_write_enable = true;
  CHECK_EQ(dev_attr_fan_duty_percent.store(&test_dev, &dev_attr_fan_duty_percent,
                                           "20\n", 3), 3);
  CHECK_EQ(mmio_peek(0x00e118), 300u);
  CHECK_EQ(nv_fermi_fan_get_percent(P, &pct), 0);
  CHECK_EQ(pct, 30);

  /* Valid 75% write -> 750 ticks */
  CHECK_EQ(nv_hal_set_fan(P, 75), 0);
  CHECK_EQ(mmio_peek(0x00e118), 750u);
  CHECK_EQ(nv_hal_set_fan(P, 101), -EINVAL);

  /* Restore brings back saved boot duty (500) */
  nv_fermi_fan_restore(P);
  CHECK_EQ(mmio_peek(0x00e118), 500u);
  CHECK(!P->fan_pwm_modified);

  /* Timeout when bit31 stays stuck -> rollback + hw_fault latched */
  pwm_sim_mode = 1;
  CHECK_EQ(nv_hal_set_fan(P, 80), -ETIMEDOUT);
  CHECK(P->hw_fault);
  CHECK_EQ(mmio_peek(0x00e118) & 0x7fffffffu, 500u);
  CHECK_EQ(nv_hal_set_fan(P, 60), -EHWPOISON);

  /* Readback mismatch -> rollback + hw_fault latched */
  P->hw_fault = false;
  P->hw_write_enable = true;
  pwm_sim_mode = 2;
  CHECK_EQ(nv_hal_set_fan(P, 65), -EIO);
  CHECK(P->hw_fault);
  CHECK_EQ(mmio_peek(0x00e114), 1000u);
  CHECK_EQ(mmio_peek(0x00e28c), 0x00000001u);
  pwm_sim_mode = 0;
}

static void test_ppwr_busyness(void) {
  struct nv_pmu_busy busy;
  ssize_t n;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  CHECK_EQ(bring_up(), 0);

  CHECK_EQ(nv_fermi_pmu_init(P), 0);
  CHECK(P->pmu_ready);
  CHECK_EQ(mmio_peek(0x10a504), 0x00000000u);
  CHECK_EQ(mmio_peek(0x10a50c) & 3u, 3u);
  CHECK_EQ(mmio_peek(0x10a514), 0x00000001u);
  CHECK_EQ(mmio_peek(0x10a51c) & 3u, 2u);
  CHECK_EQ(mmio_peek(0x10a524), 0x00000080u);
  CHECK_EQ(mmio_peek(0x10a534), 0x00000070u);
  CHECK_EQ(mmio_peek(0x10a544), 0x00180000u);

  /* First sample primes counters and returns 0% */
  mmio_poke(0x10a508, 1000u);
  mmio_poke(0x10a518, 100u);
  mmio_poke(0x10a528, 200u);
  mmio_poke(0x10a538, 300u);
  mmio_poke(0x10a548, 400u);
  CHECK_EQ(nv_fermi_pmu_sample(P, &busy), 0);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_GR], 0);
  CHECK_EQ(busy.raw_ref, 1000u);

  /* Zero ref delta -> 0% */
  CHECK_EQ(nv_fermi_pmu_sample(P, &busy), 0);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_GR], 0);

  /* Normal delta: ref +1000, gr +500 (50%), fb +250 (25%), vdec +100 (10%), ce +750 (75%) */
  mmio_poke(0x10a508, 2000u);
  mmio_poke(0x10a518, 600u);
  mmio_poke(0x10a528, 450u);
  mmio_poke(0x10a538, 400u);
  mmio_poke(0x10a548, 1150u);
  CHECK_EQ(nv_fermi_pmu_sample(P, &busy), 0);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_GR], 50);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_FB], 25);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_VDEC], 10);
  CHECK_EQ(busy.pct[NV_PMU_SLOT_CE], 75);

  /* 31-bit wrap-around with bit 31 set:
   * ref: 0x7fffff00 -> 0x000002e8 (delta = 1000)
   * gr:  0x7fffff80 -> 0x00000174 (delta = 500 -> 50%) */
  P->pmu_last_ref = 0x7fffff00u;
  P->pmu_last_cnt[NV_PMU_SLOT_GR] = 0x7fffff80u;
  P->pmu_last_cnt[NV_PMU_SLOT_FB] = 0x7fffff00u;
  P->pmu_last_cnt[NV_PMU_SLOT_VDEC] = 0x7fffff00u;
  P->pmu_last_cnt[NV_PMU_SLOT_CE] = 0x7fffff00u;
  mmio_poke(0x10a508, 0x800002e8u);
  mmio_poke(0x10a518, 0x80000174u);
  mmio_poke(0x10a528, 0x80000000u);
  mmio_poke(0x10a538, 0x7fffff00u);
  mmio_poke(0x10a548, 0x800002e8u);
  n = show(&dev_attr_gpu_busy_percent);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "50\n"), 0);
  CHECK_EQ(dev_attr_gpu_busy_percent.attr.mode, 0444);
  CHECK_EQ(dev_attr_gpu_busy_detail.attr.mode, 0444);

  /* Second sysfs check via gpu_busy_detail */
  mmio_poke(0x10a508, 0x000006d0u); /* +1000 */
  mmio_poke(0x10a518, 0x00000494u); /* +800 -> 80% */
  mmio_poke(0x10a528, 0x00000064u); /* +100 -> 10% */
  mmio_poke(0x10a538, 0x7fffff00u); /* +0 -> 0% */
  mmio_poke(0x10a548, 0x0000034cu); /* +100 -> 10% */
  n = show(&dev_attr_gpu_busy_detail);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "gr:80 fb:10 vdec:0 ce:10\n") != NULL);
}

static void test_voltage_set_and_rollback(void) {
  /* Physically consistent neighbor nibbles on lines 0..4 (1=low, 4=in-hi, 7=hi, 0=in-lo, 1=low) */
  static const u32 neighbor_bits = 0x00010741u;
  /* Real GT 430 DCB 4.0 raw GPIO entries:
   *   GPIO[5]: e5 04 00 21 -> line 5, VID0, open-drain (byte3 bit0 == 1)
   *   GPIO[6]: e6 05 00 20 -> line 6, VID1, push-pull
   *   GPIO[7]: e7 06 00 20 -> line 7, VID2, push-pull */
  static const u8 raw_g5[4] = {0xe5, 0x04, 0x00, 0x21};
  static const u8 raw_g6[4] = {0xe6, 0x05, 0x00, 0x20};
  static const u8 raw_g7[4] = {0xe7, 0x06, 0x00, 0x20};
  u32 uv = 0, bank;
  ssize_t n;

  gpio_sim_bad_readback = 0;
  gpio_bank0_od_mask = (1u << 5); /* line 5 open-drain external pull-up */
  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);

  /* Decode real GT 430 DCB 4.0 GPIO entries and verify open_drain flag */
  P->gpio_valid = true;
  P->gpio_entry_count = 3;
  memset(P->gpio_entries, 0, sizeof(P->gpio_entries));
  CHECK_EQ(nv_fermi_gpio_decode(raw_g5, 0x40, 4, &P->gpio_entries[0]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g6, 0x40, 4, &P->gpio_entries[1]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g7, 0x40, 4, &P->gpio_entries[2]), 0);
  CHECK(P->gpio_entries[0].open_drain);
  CHECK(!P->gpio_entries[1].open_drain);
  CHECK(!P->gpio_entries[2].open_drain);

  /* Configure sparse 0x30 voltage table matching GT 430:
   * VID 0=880mV, VID 1=900mV, VID 3=990mV, VID 5=1080mV */
  memset(&P->volt_table, 0, sizeof(P->volt_table));
  P->volt_table.present = true;
  P->volt_table.version = 0x30;
  P->volt_table.type = NV_VOLT_TYPE_GPIO;
  P->volt_table.vidmask = 0x07;
  P->volt_table.min_uv = 880000;
  P->volt_table.max_uv = 1080000;
  P->volt_table.entry_count = 4;
  P->volt_table.entries[0].vid = 0; P->volt_table.entries[0].uv = 880000;
  P->volt_table.entries[1].vid = 1; P->volt_table.entries[1].uv = 900000;
  P->volt_table.entries[2].vid = 3; P->volt_table.entries[2].uv = 990000;
  P->volt_table.entries[3].vid = 5; P->volt_table.entries[3].uv = 1080000;
  P->vid_mask = 0x07;
  P->volt_ready = true;
  P->volt_gpio_writable = true;
  P->volt_saved_bank_mask = 0x01;
  P->volt_vid_bank_bits[0] = (0x3u << 20) | (0x3u << 24) | (0x3u << 28);

  /* Boot state: neighbor pins 0..4 = neighbor_bits, VID = 1:
   * line 5 open-drain Hi-Z high (0x4: dir=1, sense=1), lines 6,7 driven low (0x1) */
  bank = neighbor_bits | (0x4u << 20) | (0x1u << 24) | (0x1u << 28);
  mmio_poke(0x00e104, bank);
  P->volt_saved_bank_val[0] = bank;
  P->volt_saved_vid = 1;

  CHECK_EQ(dev_attr_voltage_target_uv.attr.mode, 0644);
  n = show(&dev_attr_voltage_target_uv);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "900000\n"), 0);

  /* Closed gate (hw_write_enable=0): voltage shows writable: no, store returns -EPERM */
  n = show(&dev_attr_voltage);
  CHECK(strstr(sbuf, "writable: no\n") != NULL);
  CHECK_EQ(dev_attr_voltage_target_uv.store(&test_dev, &dev_attr_voltage_target_uv,
                                            "1080000\n", 8), -EPERM);

  /* Open gate (hw_write_enable=1): voltage shows writable: yes */
  P->hw_write_enable = true;
  n = show(&dev_attr_voltage);
  CHECK(strstr(sbuf, "writable: yes\n") != NULL);

  /* Reject voltages not present in the VBIOS table */
  CHECK_EQ(nv_hal_set_voltage(P, 950000), -EINVAL);
  CHECK_EQ(nv_hal_set_voltage(P, 700000), -EINVAL);
  CHECK_EQ(nv_hal_set_voltage(P, 1200000), -EINVAL);

  /* P15: 1080000 uV -> VID 5 (line 5 open-drain Hi-Z=0x0/sense=1, line 6=0x1, line 7 push-pull hi=0x3) */
  CHECK_EQ(nv_hal_set_voltage(P, 1080000), 0);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ((mmio_peek(0x00e104) >> 20) & 0x7u, 0x4u); /* OD line 5: dir=1(0), sense=1(4) */
  CHECK_EQ((mmio_peek(0x00e104) >> 28) & 0x7u, 0x7u); /* PP line 7: dir=0/out=1(3), sense=1(4) */
  CHECK_EQ(nv_fermi_volt_get(P), 5);
  CHECK_EQ(nv_hal_read_voltage(P, &uv), 0);
  CHECK_EQ(uv, 1080000);

  /* Open-drain 1 -> 0 transition: P15 (VID 5) -> P3 (880000 uV, VID 0):
   * On real GT 430 PCB, external pull-up holds sense=1 even with dir=0/out=0
   * (nibble = 0x5: ctrl=0x1, sense=0x4); readback verifies dir/out=0x1 and succeeds. */
  CHECK_EQ(dev_attr_voltage_target_uv.store(&test_dev, &dev_attr_voltage_target_uv,
                                            "880000\n", 7), 7);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ((mmio_peek(0x00e104) >> 20) & 0x7u, 0x5u); /* OD line 5: dir=0/out=0(1), ext sense=1(4) */
  CHECK_EQ((mmio_peek(0x00e104) >> 24) & 0x7u, 0x1u); /* PP line 6: low */
  CHECK_EQ((mmio_peek(0x00e104) >> 28) & 0x7u, 0x1u); /* PP line 7: low */

  /* Open-drain 0 -> 1 transition: P3 (VID 0) -> P7 (900000 uV, VID 1):
   * line 5 released to input/Hi-Z (data=0x0, sense=1 via pull-up), NOT 0x3 */
  CHECK_EQ(nv_hal_set_voltage(P, 900000), 0);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ((mmio_peek(0x00e104) >> 20) & 0x7u, 0x4u); /* OD line 5: dir=1(0), sense=1(4) */
  CHECK_EQ(nv_fermi_volt_get(P), 1);

  /* Restore on remove/suspend brings back boot VID 1 (both dir and out bits) */
  CHECK_EQ(nv_hal_set_voltage(P, 880000), 0);
  nv_fermi_volt_restore(P);
  CHECK(!P->volt_gpio_modified);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ((mmio_peek(0x00e104) >> 20) & 0x3u, 0x0u);
  CHECK_EQ(nv_fermi_volt_get(P), 1);

  /* Corrupted dir/out control bits on open-drain line 5 -> readback mismatch, rollback + hw_fault */
  gpio_sim_corrupt_od_ctrl = 1;
  CHECK_EQ(nv_hal_set_voltage(P, 880000), -EIO);
  CHECK(P->hw_fault);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ(nv_hal_set_voltage(P, 900000), -EHWPOISON);
  gpio_sim_corrupt_od_ctrl = 0;

  /* Push-pull sense readback mismatch (line 7) -> rollback + hw_fault latched */
  P->hw_fault = false;
  P->hw_write_enable = true;
  mmio_poke(0x00e104, bank);
  gpio_sim_bad_readback = 1;
  CHECK_EQ(nv_hal_set_voltage(P, 1080000), -EIO);
  CHECK(P->hw_fault);
  CHECK_EQ(mmio_peek(0x00e104) & 0x000fffffu, neighbor_bits);
  CHECK_EQ(mmio_peek(0x00e104) & P->volt_vid_bank_bits[0],
           P->volt_saved_bank_val[0] & P->volt_vid_bank_bits[0]);
  CHECK_EQ(nv_hal_set_voltage(P, 900000), -EHWPOISON);
  gpio_sim_bad_readback = 0;
  gpio_bank0_od_mask = 0;
}

static void test_pstate_switch_and_invariants(void) {
  static const u8 raw_g5[4] = {0xe5, 0x04, 0x00, 0x21};
  static const u8 raw_g6[4] = {0xe6, 0x05, 0x00, 0x20};
  static const u8 raw_g7[4] = {0xe7, 0x06, 0x00, 0x20};
  u32 bank, core_khz = 0, mem_khz = 0;
  u8 active = 0;
  ssize_t n;

  pll_sim_auto_lock = 1;
  ptherm_sim_require_didt = 1;
  forbidden_reg_hits = 0;
  gpio_sim_bad_readback = 0;
  gpio_sim_corrupt_od_ctrl = 0;
  gpio_bank0_od_mask = (1u << 5);

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);

  /* Seed boot PTHERM registers (must be restored after every GPC mux switch) */
  mmio_poke(0x020004, 0x000001ffu);
  mmio_poke(0x020130, 0x00000200u);
  mmio_poke(0x020160, 0x00000011u);
  mmio_poke(0x020180, 0x00000022u);
  mmio_poke(0x0201a0, 0x00000033u);

  /* Seed GT 430 SPPLL0/1 = 1620 MHz (crystal 27 MHz * 60 / 1) */
  mmio_poke(0x00e800, 0x00000001u);
  mmio_poke(0x00e804, (60u << 8) | 1u);
  mmio_poke(0x00e820, 0x00000001u);
  mmio_poke(0x00e824, (60u << 8) | 1u);
  /* Seed real GT 430 boot P7 state: engine 0 on divider path (SPPLL0 / 4 = 810 MHz GPC -> 405 MHz core),
   * core PLL 0x137000 AND ref 0x137120/0x137140 initially 0 (off), MCLK = 324 MHz on divider path. */
  mmio_poke(0x137120, 0x00000000u);
  mmio_poke(0x137140, 0x00000000u);
  mmio_poke(0x137000, 0x00000000u);
  mmio_poke(0x137004, 0x00000000u);
  mmio_poke(0x137100, 0x00000000u); /* engine 0 on divider path */
  mmio_poke(0x137160, 0x00000003u); /* VCO SPPLL0 (1620 MHz) */
  mmio_poke(0x1371d0, 0x80000002u); /* div = 2+2 = 4 -> 810 MHz GPC (405 MHz core) */
  mmio_poke(0x137250, 0x80000100u); /* output divider enabled (bit 31), PLL-path field = 1 */
  mmio_poke(0x1373f0, 0x00000000u); /* memory on divider path */
  mmio_poke(0x137360, 0x00000001u);
  mmio_poke(0x137300, 0x00000003u); /* VCO SPPLL0 (1620 MHz) */
  mmio_poke(0x137310, 0x80000008u); /* div = 8+2 = 10 -> 324 MHz */
  mmio_poke(0x137320, 0x00000000u);
  mmio_poke(0x137330, 0x00000000u);

  /* Configure GT 430 P-states: P3 (50.5/135 @ 880mV), P7 (405/324 @ 900mV), P15 (700/535 @ 1080mV) */
  P->pstate_count = 3;
  memset(P->pstates, 0, sizeof(P->pstates));
  P->pstates[0].pstate = 3;  P->pstates[0].freq[NV_CLK_CORE] = 101000;  P->pstates[0].freq[NV_CLK_MEMORY] = 135000; P->pstates[0].uv = 880000;  P->pstates[0].uv_valid = true;
  P->pstates[1].pstate = 7;  P->pstates[1].freq[NV_CLK_CORE] = 810000;  P->pstates[1].freq[NV_CLK_MEMORY] = 324000; P->pstates[1].uv = 900000;  P->pstates[1].uv_valid = true;
  P->pstates[2].pstate = 15; P->pstates[2].freq[NV_CLK_CORE] = 1400000; P->pstates[2].freq[NV_CLK_MEMORY] = 535000; P->pstates[2].uv = 1080000; P->pstates[2].uv_valid = true;

  /* Configure GT 430 GPIO VID0..2 & sparse 0x30 table */
  P->gpio_valid = true;
  P->gpio_entry_count = 3;
  memset(P->gpio_entries, 0, sizeof(P->gpio_entries));
  CHECK_EQ(nv_fermi_gpio_decode(raw_g5, 0x40, 4, &P->gpio_entries[0]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g6, 0x40, 4, &P->gpio_entries[1]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g7, 0x40, 4, &P->gpio_entries[2]), 0);
  memset(&P->volt_table, 0, sizeof(P->volt_table));
  P->volt_table.present = true; P->volt_table.version = 0x30;
  P->volt_table.type = NV_VOLT_TYPE_GPIO; P->volt_table.vidmask = 0x07;
  P->volt_table.min_uv = 880000; P->volt_table.max_uv = 1080000;
  P->volt_table.entry_count = 4;
  P->volt_table.entries[0].vid = 0; P->volt_table.entries[0].uv = 880000;
  P->volt_table.entries[1].vid = 1; P->volt_table.entries[1].uv = 900000;
  P->volt_table.entries[2].vid = 3; P->volt_table.entries[2].uv = 990000;
  P->volt_table.entries[3].vid = 5; P->volt_table.entries[3].uv = 1080000;
  P->vid_mask = 0x07; P->volt_ready = true; P->volt_gpio_writable = true;
  P->volt_saved_bank_mask = 0x01;
  P->volt_vid_bank_bits[0] = (0x3u << 20) | (0x3u << 24) | (0x3u << 28);
  bank = (0x4u << 20) | (0x1u << 24) | (0x1u << 28); /* VID 1 = 900 mV */
  mmio_poke(0x00e104, bank);
  P->volt_saved_bank_val[0] = bank;

  CHECK_EQ(nv_fermi_clk_init(P), 0);
  CHECK(P->clk_saved);

  /* Active P-state at boot is P7; pstate_target is 0644 and refuses writes at gate=0 */
  CHECK_EQ(dev_attr_pstate_target.attr.mode, 0644);
  n = show(&dev_attr_pstate_target);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "7\n"), 0);
  CHECK_EQ(dev_attr_pstate_target.store(&test_dev, &dev_attr_pstate_target,
                                        "15\n", 3), -EPERM);

  /* Open gate: reject unknown P-state 99 */
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_pstate_set(P, 99), -EINVAL);

  /* Default mode (mem_reclock_enable=0): voltage + core clock switch, MCLK and
   * all memory PLL/mux registers stay untouched (no screen artifacts). */
  CHECK(!P->mem_reclock_enable);
  CHECK_EQ(nv_hal_set_clock(P, NV_CLK_MEMORY, 535000, NULL), -EOPNOTSUPP);
  {
    static const u32 memregs[] = {0x132000, 0x132004, 0x1373f0, 0x137360,
                                  0x137300, 0x137310, 0x137320, 0x137330};
    u32 snap[ARRAY_SIZE(memregs)];
    size_t k;

    for (k = 0; k < ARRAY_SIZE(memregs); k++)
      snap[k] = mmio_peek(memregs[k]);

    trace_reset();
    CHECK_EQ(nv_fermi_pstate_set(P, 15), 0);
    CHECK_EQ(trace_cnt, 2);
    CHECK_EQ(trace_ops[0], TRACE_VOLT);
    CHECK_EQ(trace_ops[1], TRACE_CORE);
    CHECK_EQ(nv_fermi_pstate_get_active(P, &active), 0);
    CHECK_EQ(active, 15);
    CHECK_EQ(nv_hal_read_clock(P, &core_khz, &mem_khz), 0);
    CHECK_EQ(mem_khz, 324000);

    trace_reset();
    CHECK_EQ(nv_fermi_pstate_set(P, 3), 0);
    CHECK_EQ(trace_cnt, 2);
    CHECK_EQ(trace_ops[0], TRACE_CORE);
    CHECK_EQ(trace_ops[1], TRACE_VOLT);
    CHECK_EQ(nv_fermi_pstate_get_active(P, &active), 0);
    CHECK_EQ(active, 3);
    CHECK_EQ(nv_hal_read_clock(P, &core_khz, &mem_khz), 0);
    CHECK_EQ(mem_khz, 324000);

    for (k = 0; k < ARRAY_SIZE(memregs); k++)
      CHECK_EQ(mmio_peek(memregs[k]), snap[k]);
    CHECK_EQ(forbidden_reg_hits, 0);
  }
  nv_fermi_clk_restore(P);
  nv_fermi_volt_restore(P);
  CHECK_EQ(nv_fermi_pstate_get_active(P, &active), 0);
  CHECK_EQ(active, 7);

  /* Experimental mode (mem_reclock_enable=1): full VOLT/CORE/MEM ordering */
  P->mem_reclock_enable = true;

  /* Rising P7 -> P15: voltage MUST rise BEFORE core & mem clocks;
   * 0x137120/0x137140 and 0x137320/0x137330 armed with bit 31 before lock; ENB_LCKDET=0 */
  trace_reset();
  gpc_seq_n = 0;
  CHECK_EQ(dev_attr_pstate_target.store(&test_dev, &dev_attr_pstate_target,
                                        "15\n", 3), 3);
  /* GPC: mux 0x137100 switches first, post-divider 0x137250 fields after it;
   * bit 31 of 0x137250 is never cleared. */
  gpc_seq[gpc_seq_n] = '\0';
  CHECK_EQ(strcmp(gpc_seq, "MD"), 0);
  CHECK_EQ(mmio_peek(0x137250) & 0x80000000u, 0x80000000u);
  CHECK_EQ(mmio_peek(0x137250) & 0x00003f3fu, 0u);
  CHECK_EQ(mmio_peek(0x137100) & 1u, 1u);
  CHECK(trace_cnt >= 3);
  CHECK_EQ(trace_ops[0], TRACE_VOLT);
  CHECK_EQ(trace_ops[1], TRACE_CORE);
  CHECK_EQ(trace_ops[2], TRACE_MEM);
  CHECK_EQ(mmio_peek(0x137140) & 0x80000000u, 0x80000000u);
  CHECK_EQ(mmio_peek(0x137330) & 0x80000000u, 0x80000000u);
  CHECK_EQ(mmio_peek(0x137000) & 0x10u, 0u); /* ENB_LCKDET MUST stay 0 */
  CHECK_EQ(mmio_peek(0x132000) & 0x10u, 0u);
  /* Verify all 4 PTHERM registers restored after GPC mux switch */
  CHECK_EQ(mmio_peek(0x020004), 0x000001ffu);
  CHECK_EQ(mmio_peek(0x020160), 0x00000011u);
  CHECK_EQ(mmio_peek(0x020180), 0x00000022u);
  CHECK_EQ(mmio_peek(0x0201a0), 0x00000033u);
  CHECK_EQ(nv_fermi_pstate_get_active(P, &active), 0);
  CHECK_EQ(active, 15);
  CHECK_EQ(forbidden_reg_hits, 0);

  /* Falling P15 -> P3: clocks (mem, core) MUST drop BEFORE voltage;
   * switches back to divider path and disables unused PLLs. */
  trace_reset();
  gpc_seq_n = 0;
  CHECK_EQ(dev_attr_pstate_target.store(&test_dev, &dev_attr_pstate_target,
                                        "3\n", 2), 2);
  gpc_seq[gpc_seq_n] = '\0';
  CHECK(gpc_seq[0] == 'M'); /* mux first, never a divider change before it */
  CHECK_EQ(mmio_peek(0x137250) & 0x80000000u, 0x80000000u);
  CHECK(trace_cnt >= 3);
  CHECK_EQ(trace_ops[0], TRACE_MEM);
  CHECK_EQ(trace_ops[1], TRACE_CORE);
  CHECK_EQ(trace_ops[2], TRACE_VOLT);
  CHECK_EQ(mmio_peek(0x137100) & 0x1u, 0u); /* engine 0 back on divider path */
  CHECK_EQ(mmio_peek(0x137000) & 0x11u, 0u); /* unused core PLL off, ENB_LCKDET=0 */
  CHECK_EQ(mmio_peek(0x132000) & 0x1u, 0u);  /* unused MPLL off */
  CHECK_EQ(nv_fermi_pstate_get_active(P, &active), 0);
  CHECK_EQ(active, 3);
  CHECK_EQ(forbidden_reg_hits, 0);

  /* Restore on remove/suspend brings back boot P7 (405/324 MHz, VID 1) */
  nv_fermi_clk_restore(P);
  nv_fermi_volt_restore(P);
  CHECK(!P->clk_modified);
  CHECK(!P->volt_gpio_modified);
  CHECK_EQ(nv_hal_read_clock(P, &core_khz, &mem_khz), 0);
  CHECK_EQ(core_khz, 405000);
  CHECK_EQ(mem_khz, 324000);
  CHECK_EQ(mmio_peek(0x137250) & 0x80000000u, 0x80000000u);
  CHECK_EQ(nv_fermi_volt_get(P), 1);

  /* PLL lock timeout -> rollback + hw_fault latched */
  pll_sim_auto_lock = 0;
  CHECK_EQ(nv_fermi_pstate_set(P, 15), -ETIMEDOUT);
  CHECK(P->hw_fault);
  CHECK_EQ(nv_fermi_pstate_set(P, 7), -EHWPOISON);
  pll_sim_auto_lock = 1;

  /* Forbidden register guard: HAL blocks 0x132020 before touching BAR0 */
  P->hw_fault = false;
  P->mmio_fault = false;
  (void)nv_rd32(P, 0x132020u);
  CHECK(P->hw_fault);
  CHECK_EQ(forbidden_reg_hits, 0);
  gpio_bank0_od_mask = 0;
  ptherm_sim_require_didt = 0;
}

/* ------------------------------------------------------------------ */
/*  Phase 5a: auto governor                                            */
/* ------------------------------------------------------------------ */

static u32 gov_ref_acc, gov_gr_acc;

/* Real GT 430-like board: P3/P7/P15, GPIO VID, PTHERM, fuse + sensor, PPWR
 * counters and the PWM fan on GPIO line 16.  Boots in P7. */
static void setup_gov_board(void) {
  static const u8 raw_g5[4] = {0xe5, 0x04, 0x00, 0x21};
  static const u8 raw_g6[4] = {0xe6, 0x05, 0x00, 0x20};
  static const u8 raw_g7[4] = {0xe7, 0x06, 0x00, 0x20};
  u32 bank;

  pll_sim_auto_lock = 1;
  ptherm_sim_require_didt = 1;
  pwm_sim_mode = 0;
  gpio_sim_bad_readback = 0;
  gpio_sim_corrupt_od_ctrl = 0;
  gpio_bank0_od_mask = (1u << 5);
  forbidden_reg_hits = 0;
  gov_ref_acc = 1000;
  gov_gr_acc = 0;

  build_bios(1, 1, 0, 0);
  CHECK_EQ(setup_board(), 0);
  poke_fuses(1, 64);
  mmio_poke(0x020400, 40);
  CHECK_EQ(nv_fermi_therm_init(P), 0);

  mmio_poke(0x020004, 0x000001ffu);
  mmio_poke(0x020130, 0x00000200u);
  mmio_poke(0x020160, 0x00000011u);
  mmio_poke(0x020180, 0x00000022u);
  mmio_poke(0x0201a0, 0x00000033u);
  mmio_poke(0x00e800, 0x00000001u);
  mmio_poke(0x00e804, (60u << 8) | 1u);
  mmio_poke(0x00e820, 0x00000001u);
  mmio_poke(0x00e824, (60u << 8) | 1u);
  mmio_poke(0x137100, 0x00000000u);
  mmio_poke(0x137160, 0x00000003u);
  mmio_poke(0x1371d0, 0x80000002u);
  mmio_poke(0x137250, 0x80000100u);
  mmio_poke(0x1373f0, 0x00000000u);
  mmio_poke(0x137360, 0x00000001u);
  mmio_poke(0x137300, 0x00000003u);
  mmio_poke(0x137310, 0x80000008u);

  P->pstate_count = 3;
  memset(P->pstates, 0, sizeof(P->pstates));
  /* deliberately unsorted: the governor must sort by core clock */
  P->pstates[0].pstate = 15; P->pstates[0].freq[NV_CLK_CORE] = 1400000; P->pstates[0].freq[NV_CLK_MEMORY] = 535000; P->pstates[0].uv = 1080000; P->pstates[0].uv_valid = true;
  P->pstates[1].pstate = 3;  P->pstates[1].freq[NV_CLK_CORE] = 101000;  P->pstates[1].freq[NV_CLK_MEMORY] = 135000; P->pstates[1].uv = 880000;  P->pstates[1].uv_valid = true;
  P->pstates[2].pstate = 7;  P->pstates[2].freq[NV_CLK_CORE] = 810000;  P->pstates[2].freq[NV_CLK_MEMORY] = 324000; P->pstates[2].uv = 900000;  P->pstates[2].uv_valid = true;

  P->gpio_valid = true;
  P->gpio_entry_count = 4;
  memset(P->gpio_entries, 0, sizeof(P->gpio_entries));
  CHECK_EQ(nv_fermi_gpio_decode(raw_g5, 0x40, 4, &P->gpio_entries[0]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g6, 0x40, 4, &P->gpio_entries[1]), 0);
  CHECK_EQ(nv_fermi_gpio_decode(raw_g7, 0x40, 4, &P->gpio_entries[2]), 0);
  P->gpio_entries[3].line = 16;
  P->gpio_entries[3].func = NV_GPIO_FAN;
  P->gpio_entries[3].log[1] = 1;
  P->gpio_entries[3].param = 1;
  memset(&P->volt_table, 0, sizeof(P->volt_table));
  P->volt_table.present = true; P->volt_table.version = 0x30;
  P->volt_table.type = NV_VOLT_TYPE_GPIO; P->volt_table.vidmask = 0x07;
  P->volt_table.min_uv = 880000; P->volt_table.max_uv = 1080000;
  P->volt_table.entry_count = 4;
  P->volt_table.entries[0].vid = 0; P->volt_table.entries[0].uv = 880000;
  P->volt_table.entries[1].vid = 1; P->volt_table.entries[1].uv = 900000;
  P->volt_table.entries[2].vid = 3; P->volt_table.entries[2].uv = 990000;
  P->volt_table.entries[3].vid = 5; P->volt_table.entries[3].uv = 1080000;
  P->vid_mask = 0x07; P->volt_ready = true; P->volt_gpio_writable = true;
  P->volt_saved_bank_mask = 0x01;
  P->volt_vid_bank_bits[0] = (0x3u << 20) | (0x3u << 24) | (0x3u << 28);
  bank = (0x4u << 20) | (0x1u << 24) | (0x1u << 28);
  mmio_poke(0x00e104, bank);
  P->volt_saved_bank_val[0] = bank;
  CHECK_EQ(nv_fermi_clk_init(P), 0);

  P->fan_table.present = true;
  P->fan_table.min_duty = 35;
  P->fan_table.max_duty = 100;
  P->fan_table.pwm_freq_hz = 25000;
  mmio_poke(0x00e28c, 0x00000001u);
  mmio_poke(0x00e280, 0x00000005u);
  mmio_poke(0x00e114, 1000u);
  mmio_poke(0x00e118, 0x000001f4u);
  CHECK_EQ(nv_fermi_fan_init(P), 0);

  CHECK_EQ(nv_fermi_pmu_init(P), 0);
  mmio_poke(0x10a508, gov_ref_acc);
  mmio_poke(0x10a518, gov_gr_acc);
  CHECK_EQ(nv_fermi_pmu_sample(P, &(struct nv_pmu_busy){0}), 0); /* prime */
  nv_fermi_gov_init(P);
}

/* One governor tick with a synthetic GR busyness of busy_pct. */
static void gov_tick(int busy_pct) {
  gov_ref_acc += 1000;
  gov_gr_acc += (u32)busy_pct * 10u;
  mmio_poke(0x10a508, gov_ref_acc);
  mmio_poke(0x10a518, gov_gr_acc);
  mutex_lock(&P->mon_lock);
  nv_fermi_gov_tick(P);
  mutex_unlock(&P->mon_lock);
}

static void gov_ticks(int n, int busy_pct) {
  while (n-- > 0)
    gov_tick(busy_pct);
}

static int gov_active_pstate(void) {
  u8 id = 0;

  return nv_fermi_pstate_get_active(P, &id) ? -1 : (int)id;
}

static int gov_fan_hw_percent(void) {
  int pct = -1;

  (void)nv_fermi_fan_get_percent(P, &pct);
  return pct;
}

static void test_governor_fan_curve(void) {
  /* t<=45: min; 45..warn: min->75; warn..max: 75->max; >=max: max */
  CHECK_EQ(nv_fermi_gov_fan_curve(20, 35, 100, 80, 95), 35);
  CHECK_EQ(nv_fermi_gov_fan_curve(45, 35, 100, 80, 95), 35);
  CHECK_EQ(nv_fermi_gov_fan_curve(62, 35, 100, 80, 95), 35 + 40 * 17 / 35);
  CHECK_EQ(nv_fermi_gov_fan_curve(80, 35, 100, 80, 95), 75);
  CHECK_EQ(nv_fermi_gov_fan_curve(87, 35, 100, 80, 95), 75 + 25 * 7 / 15);
  CHECK_EQ(nv_fermi_gov_fan_curve(95, 35, 100, 80, 95), 100);
  CHECK_EQ(nv_fermi_gov_fan_curve(120, 35, 100, 80, 95), 100);
  /* mid point is clamped into the VBIOS duty range */
  CHECK_EQ(nv_fermi_gov_fan_curve(80, 35, 60, 80, 95), 60);
  CHECK_EQ(nv_fermi_gov_fan_curve(70, 80, 100, 80, 95), 80 + 0);
}

static void test_governor_gate_closed(void) {
  unsigned long w;

  setup_gov_board();
  CHECK(!P->hw_write_enable);
  CHECK(P->gov_enable);
  w = wr_count;

  /* hw_write_enable=0: never armed, no work queued, no register writes */
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  CHECK(!P->gov_running);
  CHECK_EQ(P->gov_work.pending, 0);
  gov_ticks(20, 90);
  CHECK_EQ(P->gov_ticks, 0u);
  CHECK_EQ(wr_count, w);
  CHECK_EQ(nv_fermi_gov_set_auto(P), -EPERM);
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "auto\n", 5), -EPERM);
  CHECK_EQ(wr_count, w);

  /* a stray tick with the gate closed stops itself and still writes nothing */
  P->gov_running = true;
  gov_ticks(5, 90);
  CHECK(!P->gov_running);
  CHECK_EQ(wr_count, w);
  CHECK_EQ(gov_active_pstate(), 7);

  /* gov_enable=0 refuses auto even with an open gate */
  P->hw_write_enable = true;
  P->gov_enable = false;
  CHECK_EQ(nv_fermi_gov_set_auto(P), -EOPNOTSUPP);
  CHECK_EQ(wr_count, w);
}

static void test_governor_pstate_hysteresis(void) {
  unsigned long w;
  int i;

  setup_gov_board();
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  CHECK(P->gov_running);
  CHECK_EQ(P->gov_work.pending, 1);
  CHECK_EQ(P->gov_np, 3);
  CHECK_EQ(P->gov_ids[0], 3);   /* sorted by core clock, not by VBIOS order */
  CHECK_EQ(P->gov_ids[1], 7);
  CHECK_EQ(P->gov_ids[2], 15);
  CHECK_EQ(P->gov_idx, 1);

  /* P7 -> P15 needs > 75 % for two consecutive ticks */
  gov_ticks(1, 80);
  CHECK_EQ(gov_active_pstate(), 7);
  gov_ticks(1, 50);              /* dip resets the counter */
  gov_ticks(1, 80);
  CHECK_EQ(gov_active_pstate(), 7);
  trace_reset();
  gov_ticks(1, 80);
  CHECK_EQ(gov_active_pstate(), 15);
  CHECK(trace_cnt >= 2);
  CHECK_EQ(trace_ops[0], TRACE_VOLT);   /* voltage before clocks on the way up */
  CHECK_EQ(trace_ops[1], TRACE_CORE);
  CHECK_EQ(P->gov_switches, 1u);

  /* P15 -> P7 only after 8 consecutive ticks below 20 % */
  gov_ticks(7, 5);
  CHECK_EQ(gov_active_pstate(), 15);
  gov_ticks(1, 40);              /* mid load resets the down counter */
  gov_ticks(7, 5);
  CHECK_EQ(gov_active_pstate(), 15);
  trace_reset();
  gov_ticks(1, 5);
  CHECK_EQ(gov_active_pstate(), 7);
  CHECK_EQ(trace_ops[0], TRACE_CORE);   /* clocks before voltage on the way down */
  CHECK_EQ(trace_ops[1], TRACE_VOLT);

  /* P7 -> P3 after another 8 idle ticks; the lowest level is a floor */
  gov_ticks(7, 0);
  CHECK_EQ(gov_active_pstate(), 7);
  gov_ticks(1, 0);
  CHECK_EQ(gov_active_pstate(), 3);
  gov_ticks(20, 0);
  CHECK_EQ(gov_active_pstate(), 3);

  /* P3 -> P7 needs > 60 % (2 ticks), then P7 -> P15 needs > 75 % */
  gov_ticks(2, 65);
  CHECK_EQ(gov_active_pstate(), 7);
  gov_ticks(2, 65);              /* 65 % is not enough for the top level */
  CHECK_EQ(gov_active_pstate(), 7);
  gov_ticks(2, 90);
  CHECK_EQ(gov_active_pstate(), 15);
  w = wr_count;
  for (i = 0; i < 10; i++)
    gov_tick(90);                /* already at the top: nothing to do */
  CHECK_EQ(gov_active_pstate(), 15);
  CHECK_EQ(forbidden_reg_hits, 0);
  (void)w;
}

static void test_governor_fan_hysteresis(void) {
  unsigned long w;

  setup_gov_board();
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_gov_start(P), 0);

  mmio_poke(0x020400, 40);
  gov_tick(40);
  CHECK_EQ(P->gov_fan_pct, 35);
  CHECK_EQ(gov_fan_hw_percent(), 35);

  /* +-2 C stays inside the dead band: no fan register write at all */
  w = wr_count;
  mmio_poke(0x020400, 42);
  gov_tick(40);
  CHECK_EQ(wr_count, w);
  mmio_poke(0x020400, 38);
  gov_tick(40);
  CHECK_EQ(wr_count, w);

  /* a 25 C step moves the duty along the curve */
  mmio_poke(0x020400, 65);
  gov_tick(40);
  CHECK_EQ(P->gov_fan_pct, 35 + 40 * 20 / 35);
  CHECK_EQ(gov_fan_hw_percent(), 35 + 40 * 20 / 35);
  CHECK(!P->gov_thermal_throttle);
}

static void test_governor_thermal_override(void) {
  setup_gov_board();
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  gov_ticks(2, 90);
  CHECK_EQ(gov_active_pstate(), 15);

  /* temp >= therm_max_c: fan at max_duty, coldest P-state, throttle flag */
  mmio_poke(0x020400, 95);
  gov_tick(95);
  CHECK(P->gov_thermal_throttle);
  CHECK_EQ(P->gov_fan_pct, 100);
  CHECK_EQ(gov_fan_hw_percent(), 100);
  CHECK_EQ(gov_active_pstate(), 3);

  /* still throttled between warn and max, and no up-step despite 100 % load */
  mmio_poke(0x020400, 85);
  gov_ticks(6, 100);
  CHECK(P->gov_thermal_throttle);
  CHECK_EQ(gov_active_pstate(), 3);

  /* cleared only below therm_warn_c */
  mmio_poke(0x020400, 79);
  gov_tick(100);
  CHECK(!P->gov_thermal_throttle);
  gov_ticks(2, 100);
  CHECK_EQ(gov_active_pstate(), 7);

  /* sensor failure (implausible reading) behaves like an overtemperature */
  mmio_poke(0x020400, 250);
  gov_tick(100);
  CHECK(P->gov_thermal_throttle);
  CHECK(!P->gov_temp_valid);
  CHECK_EQ(P->gov_fan_pct, 100);
  CHECK_EQ(gov_active_pstate(), 3);
  CHECK_EQ(forbidden_reg_hits, 0);
}

static void test_governor_manual_override(void) {
  unsigned long w;
  ssize_t n;

  setup_gov_board();
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  CHECK_EQ(dev_attr_governor_mode.attr.mode, 0644);
  CHECK_EQ(dev_attr_governor_status.attr.mode, 0444);
  n = show(&dev_attr_governor_mode);
  CHECK(n > 0);
  CHECK_EQ(strcmp(sbuf, "auto\n"), 0);

  /* manual pstate_target write switches the governor to manual */
  CHECK_EQ(dev_attr_pstate_target.store(&test_dev, &dev_attr_pstate_target,
                                        "3\n", 2), 2);
  n = show(&dev_attr_governor_mode);
  CHECK_EQ(strcmp(sbuf, "manual\n"), 0);
  w = wr_count;
  gov_ticks(10, 100);            /* governor must not override P3 */
  CHECK_EQ(gov_active_pstate(), 3);
  CHECK_EQ(wr_count, w);
  n = show(&dev_attr_governor_status);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "mode: manual\n") != NULL);

  /* back to auto: it resumes, resyncs with the live P-state and up-steps */
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "bogus\n", 6), -EINVAL);
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "auto\n", 5), 5);
  CHECK(!P->gov_manual);
  gov_ticks(2, 70);
  CHECK_EQ(gov_active_pstate(), 7);

  /* manual fan write */
  CHECK_EQ(dev_attr_fan_duty_percent.store(&test_dev, &dev_attr_fan_duty_percent,
                                           "80\n", 3), 3);
  CHECK(P->gov_manual);
  w = wr_count;
  mmio_poke(0x020400, 70);
  gov_ticks(5, 90);
  CHECK_EQ(wr_count, w);
  CHECK_EQ(gov_fan_hw_percent(), 80);

  /* manual voltage write */
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "auto\n", 5), 5);
  CHECK(!P->gov_manual);
  CHECK_EQ(dev_attr_voltage_target_uv.store(&test_dev,
                                            &dev_attr_voltage_target_uv,
                                            "900000\n", 7), 7);
  CHECK(P->gov_manual);

  /* status shows the live view */
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "manual\n", 7), 7);
  n = show(&dev_attr_governor_status);
  CHECK(n > 0);
  CHECK(strstr(sbuf, "mode: manual\n") != NULL);
  CHECK(strstr(sbuf, "thermal_throttle: 0\n") != NULL);
  CHECK(strstr(sbuf, "ticks: ") != NULL);
  CHECK(strstr(sbuf, "temp_c: ") != NULL);
}

static void test_governor_hw_fault_and_lifecycle(void) {
  unsigned long w;

  setup_gov_board();
  P->hw_write_enable = true;
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  gov_ticks(2, 90);
  CHECK_EQ(gov_active_pstate(), 15);

  /* stop() cancels the work and leaves the governor idle (remove/suspend) */
  nv_fermi_gov_stop(P);
  CHECK(!P->gov_running);
  CHECK_EQ(P->gov_work.pending, 0);
  CHECK(P->gov_work.cancels >= 1);
  w = wr_count;
  gov_ticks(10, 0);              /* a stray tick after stop() is a no-op */
  CHECK_EQ(wr_count, w);
  CHECK_EQ(gov_active_pstate(), 15);

  /* resume: restart re-arms the work */
  CHECK_EQ(nv_fermi_gov_start(P), 0);
  CHECK(P->gov_running);
  CHECK_EQ(P->gov_work.pending, 1);

  /* latched hw_fault: governor stops writing immediately and for good */
  nv_fermi_hw_fault_set(P, "test_fault", -EIO, 0);
  w = wr_count;
  gov_ticks(10, 0);
  CHECK(!P->gov_running);
  CHECK_EQ(wr_count, w);
  CHECK_EQ(gov_active_pstate(), 15);
  CHECK_EQ(nv_fermi_gov_set_auto(P), -EHWPOISON);
  CHECK_EQ(dev_attr_governor_mode.store(&test_dev, &dev_attr_governor_mode,
                                        "auto\n", 5), -EHWPOISON);
  CHECK_EQ(wr_count, w);
}

int main(void) {
  test_perf_parse();
  test_volt_tables();
  test_voltage_legacy();
  test_voltage_get();
  test_clock_status();
  test_pll_lock_timeout();
  test_thermal();
  test_thermal_fuse_absent();
  test_thermal_sensor_disabled();
  test_fan_table();
  test_write_gate();
  test_readback_and_bounds();
  test_hal_dispatch();
  test_sysfs();
  test_sysfs_no_sensor();
  test_sysfs_fault();
  test_fan_pwm_and_rollback();
  test_ppwr_busyness();
  test_voltage_set_and_rollback();
  test_pstate_switch_and_invariants();
  test_governor_fan_curve();
  test_governor_gate_closed();
  test_governor_pstate_hysteresis();
  test_governor_fan_hysteresis();
  test_governor_thermal_override();
  test_governor_manual_override();
  test_governor_hw_fault_and_lifecycle();
  teardown_board();
  free(fake_regs);
  fake_regs = NULL;

  printf("%d checks, %d failure(s)\n", checks, fails);
  if (fails)
    return 1;
  printf("ALL PHASE 4 TESTS PASSED\n");
  return 0;
}

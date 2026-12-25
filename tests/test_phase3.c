// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi host tests for the Phase 3 tree (VBIOS/DCB/GPIO tables and the
 * bit-banged I2C engine).
 *
 * The driver sources are compiled directly into this translation unit and
 * all MMIO goes to a synthetic register window.  No kernel headers or GPU
 * hardware are needed.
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
#include "../i2c.c"

#define FAKE_SIZE 0x138000u  /* NV_BAR0_MIN_SIZE */

static u8 *fake_regs;
static struct nv_fermi_priv *P;
static int fails;
static int checks;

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
  return *(const u32 *)(fake_regs + off);
}

void nv_test_wr32(void *addr, u32 val) {
  size_t off = (u8 *)addr - fake_regs;

  if (!fake_regs || off + 4 > FAKE_SIZE) {
    printf("FATAL: write outside fake BAR0 at 0x%zx\n", off);
    exit(2);
  }
  *(u32 *)(fake_regs + off) = val;
}

/* Unused PCI stubs required because vbios.c is compiled in full. */
void *nv_stub_pci_map_rom(struct pci_dev *p, size_t *len) {
  (void)p; if (len) *len = 0; return NULL;
}
void nv_stub_pci_unmap_rom(struct pci_dev *p, void *rom) { (void)p; (void)rom; }

/* 1.0.2: every register access goes through priv->hw.  The Phase 3 tests do
 * not link nv_hw.c (that is Phase 4's file); they install this minimal
 * operation table with the same BAR0 bounds check so nv_rd32/nv_wr32 keep
 * working against the fake window. */
static u32 t3_read32(struct nv_fermi_priv *p, u32 reg) {
  if (!nv_bar0_range_ok(p, reg)) {
    nv_bar0_bad_access(p, reg, "test-read");
    return 0;
  }
  return *(const u32 *)((const u8 *)p->bar0 + reg);
}

static void t3_write32(struct nv_fermi_priv *p, u32 reg, u32 val) {
  if (!nv_bar0_range_ok(p, reg)) {
    nv_bar0_bad_access(p, reg, "test-write");
    return;
  }
  *(u32 *)((u8 *)p->bar0 + reg) = val;
}

static void t3_mask32(struct nv_fermi_priv *p, u32 reg, u32 mask, u32 val) {
  u32 tmp = t3_read32(p, reg);

  t3_write32(p, reg, (tmp & ~mask) | (mask & val));
}

static const struct nv_hw_ops t3_hw_ops = {
  .name = "host-test",
  .read32 = t3_read32,
  .write32 = t3_write32,
  .mask32 = t3_mask32,
};

static void mmio_poke(u32 reg, u32 val) {
  *(u32 *)(fake_regs + reg) = val;
}

/* ------------------------------------------------------------------ */
/*  Synthetic VBIOS image                                              */
/* ------------------------------------------------------------------ */

static u8 bios[8192];

static void b8(size_t o, u8 v) { bios[o] = v; }
static void b16(size_t o, u16 v) {
  bios[o] = (u8)v; bios[o + 1] = (u8)(v >> 8);
}
static void b32(size_t o, u32 v) {
  bios[o] = (u8)v; bios[o + 1] = (u8)(v >> 8);
  bios[o + 2] = (u8)(v >> 16); bios[o + 3] = (u8)(v >> 24);
}

static const u8 vid_funcs[8] = {
  0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75, 0x76,
};

static void fix_bit_checksum(void) {
  u8 sum = 0;
  int i;

  b8(0x10b, 0);
  for (i = 0; i < 12; i++)
    sum += bios[0x100 + i];
  b8(0x10b, (u8)(0 - sum));
}

static void build_bit(void) {
  static const u8 sig[6] = { 0xFF, 0xB8, 'B', 'I', 'T', 0x00 };

  memcpy(bios + 0x100, sig, 6);
  b16(0x106, 0x0100); /* BCD 1.00 */
  b8(0x108, 12);      /* header size */
  b8(0x109, 6);       /* token size */
  b8(0x10a, 1);       /* token count */
  b8(0x10b, 0);       /* checksum placeholder */
  b8(0x10c, 'i');
  b8(0x10d, 1);
  b16(0x10e, 2);
  b16(0x110, 0x300);
  fix_bit_checksum();
}

/* DCB at 0x500: version 0x40, header_len 0x16, CCB at 0x600, GPIO at 0x700,
 * I2C devices table at 0x800. */
static void build_dcb(int valid_sig) {
  b8(0x500, 0x40);
  b8(0x501, 0x16);
  b8(0x502, 0);
  b8(0x503, 0);
  b16(0x504, 0x600);
  b32(0x506, valid_sig ? NV_DCB_SIGNATURE : 0x12345678u);
  b16(0x50a, 0x700);
  b16(0x512, 0x800);
}

/* CCB version 0x40: two NVIO_BIT entries (drive 0 dedicated pad, drive 3
 * shared pad 2) and one unused entry. */
static void build_ccb40(void) {
  b8(0x600, 0x40);
  b8(0x601, 4);
  b8(0x602, 3);
  b8(0x603, 4);
  b8(0x604 + 0, 0x00); b8(0x604 + 1, 0x00);
  b8(0x604 + 2, 0x00); b8(0x604 + 3, 0x05); /* NVIO_BIT drive 0 */
  b8(0x608 + 0, 0x03); b8(0x608 + 1, 0x05);
  b8(0x608 + 2, 0x00); b8(0x608 + 3, 0x05); /* NVIO_BIT drive 3, share 2 */
  b8(0x60c + 0, 0x00); b8(0x60c + 1, 0x00);
  b8(0x60c + 2, 0x00); b8(0x60c + 3, 0xff); /* unused */
}

/* CCB version 0x41: port pair encoding (i2c_port 2, dpaux_port 1) plus an
 * unused pair. */
static void build_ccb41(void) {
  b8(0x600, 0x41);
  b8(0x601, 4);
  b8(0x602, 2);
  b8(0x603, 4);
  b32(0x604, 2u | (1u << 5));
  b32(0x608, 0x1fu | (0x1fu << 5));
}

/* GPIO version 0x40, 8 entries: VID0..VID7 on lines 0..7, output levels
 * 0/1 (log[0]=0, log[1]=1), param 0. */
static void build_gpio40(void) {
  int i;

  b8(0x700, 0x40);
  b8(0x701, 4);
  b8(0x702, 8);
  b8(0x703, 4);
  for (i = 0; i < 8; i++) {
    u32 info = (u32)i | ((u32)vid_funcs[i] << 8) | (1u << 29);

    b32(0x704 + (size_t)i * 4, info);
  }
}

static void build_i2c_devices(void) {
  b8(0x800, 0x10);
  b8(0x801, 4);
  b8(0x802, 0);
  b8(0x803, 0);
}

static void build_bios(int valid_sig, int ccb41) {
  memset(bios, 0, sizeof(bios));
  bios[0] = 0x55;
  bios[1] = 0xaa;
  b16(0x36, 0x500);
  build_bit();
  build_dcb(valid_sig);
  if (ccb41)
    build_ccb41();
  else
    build_ccb40();
  build_gpio40();
  build_i2c_devices();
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
}

static int setup_board(const u8 *img, size_t len)
{
  teardown_board();
  if (!fake_regs)
    fake_regs = calloc(1, FAKE_SIZE);
  if (!fake_regs)
    return -ENOMEM;
  P = calloc(1, sizeof(*P));
  if (!P)
    return -ENOMEM;
  P->bar0 = fake_regs;
  P->bar0_len = FAKE_SIZE;
  P->vbios = malloc(len);
  if (!P->vbios) {
    teardown_board();
    return -ENOMEM;
  }
  memcpy(P->vbios, img, len);
  P->vbios_len = len;
  memset(fake_regs, 0, FAKE_SIZE);
  mutex_init(&P->i2c_lock);
  mutex_init(&P->mon_lock);
  P->hw = &t3_hw_ops;
  return 0;
}

static int parse_all(void) {
  int ret;

  ret = nv_fermi_parse_dcb(P, &P->dcb);
  if (ret)
    return ret;
  P->dcb_valid = true;
  return nv_fermi_parse_gpio(P);
}

/* ------------------------------------------------------------------ */
/*  Tests                                                              */
/* ------------------------------------------------------------------ */

static void test_vbios_read(void) {
  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(nv_fermi_read_vbios(P), -ENODEV);
}

static void test_bit_token(void) {
  struct nv_bit_token tok;

  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(nv_fermi_bit_find(P, 'i', &tok), 0);
  CHECK_EQ(tok.id, 'i');
  CHECK_EQ(tok.version, 1);
  CHECK_EQ(tok.length, 2);
  CHECK_EQ(tok.offset, 0x300);
  CHECK_EQ(nv_fermi_bit_find(P, 'Z', &tok), -ENOENT);
}

static void test_dcb_parse(void) {
  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(nv_fermi_parse_dcb(P, &P->dcb), 0);
  CHECK_EQ(P->dcb.offset, 0x500);
  CHECK_EQ(P->dcb.version, 0x40);
  CHECK_EQ(P->dcb.header_len, 0x16);
  CHECK_EQ(P->dcb.i2c_table_off, 0x600);
  CHECK_EQ(P->dcb.gpio_table_off, 0x700);
  CHECK_EQ(P->dcb.i2c_devices_table_off, 0x800);
}

static void test_dcb_bad_signature(void) {
  build_bios(0, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK(nv_fermi_parse_dcb(P, &P->dcb) != 0);
  CHECK(!P->dcb_valid);
}

static void test_gpio_parse(void) {
  const struct nv_gpio_entry *g;

  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);
  CHECK(P->gpio_valid);
  CHECK_EQ(P->gpio_version, 0x40);
  CHECK_EQ(P->gpio_entry_count, 8);
  g = nv_fermi_gpio_find(P, 0x04);
  CHECK(g != NULL);
  if (g) {
    CHECK_EQ(g->line, 0);
    CHECK_EQ(g->func, 0x04);
    CHECK_EQ(g->log[0], 0);
    CHECK_EQ(g->log[1], 1);
    CHECK_EQ(g->param, 0);
  }
  g = nv_fermi_gpio_find(P, 0x76);
  CHECK(g != NULL);
  if (g)
    CHECK_EQ(g->line, 7);
  CHECK(nv_fermi_gpio_find(P, 0x09) == NULL);
}

static void test_gpio_sense_and_vid(void) {
  u32 bank = 0;
  int i;

  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);

  /* lines 0, 2 and 5 read high (bit 2 of the 4-bit field) */
  for (i = 0; i < 8; i++) {
    if (i == 0 || i == 2 || i == 5)
      bank |= 4u << (i * 4);
  }
  mmio_poke(0x00e104, bank);

  CHECK_EQ(nv_fermi_gpio_sense(P, 0), 1);
  CHECK_EQ(nv_fermi_gpio_sense(P, 1), 0);
  CHECK_EQ(nv_fermi_gpio_sense(P, 2), 1);
  CHECK_EQ(nv_fermi_gpio_sense(P, 32), -EINVAL);

  CHECK_EQ(nv_fermi_gpio_get(P, 0x04), 1);
  CHECK_EQ(nv_fermi_gpio_get(P, 0x05), 0);
  CHECK_EQ(nv_fermi_gpio_get(P, 0x09), -ENOENT);
  CHECK_EQ(nv_fermi_volt_vid_get(P), (1 << 0) | (1 << 2) | (1 << 5));
}

static void test_i2c_ccb_40(void) {
  struct nv_i2c_bus *b;

  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);
  CHECK_EQ(nv_fermi_i2c_init(P), 0);
  CHECK(P->i2c_ready);
  CHECK_EQ(P->ccb_version, 0x40);
  CHECK_EQ(P->i2c_entry_count, 3);
  CHECK_EQ(P->i2c_bus_count, 2);
  CHECK_EQ(P->i2c_entries[0].type, NV_I2C_NVIO_BIT);
  CHECK_EQ(P->i2c_entries[0].drive, 0);
  CHECK_EQ(P->i2c_entries[0].share, 0xff);
  CHECK_EQ(P->i2c_entries[1].drive, 3);
  CHECK_EQ(P->i2c_entries[1].share, 2);
  CHECK_EQ(P->i2c_entries[2].type, NV_I2C_UNUSED);

  b = nv_fermi_i2c_bus_get(P, 0);
  CHECK(b != NULL);
  if (b) {
    CHECK_EQ(b->reg, 0x00e138);
    CHECK_EQ(b->drive, 0);
  }
  b = nv_fermi_i2c_bus_get(P, 1);
  CHECK(b != NULL);
  if (b) {
    CHECK_EQ(b->reg, 0x00e180);
    CHECK_EQ(b->share, 2);
  }
  CHECK(nv_fermi_i2c_bus_get(P, 2) == NULL);
  CHECK(nv_fermi_i2c_bus_get(P, -1) == NULL);

  nv_fermi_i2c_fini(P);
  CHECK(!P->i2c_ready);
  CHECK_EQ(P->i2c_bus_count, 0);
}

static void test_i2c_ccb_41(void) {
  build_bios(1, 1);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);
  CHECK_EQ(nv_fermi_i2c_init(P), 0);
  CHECK_EQ(P->ccb_version, 0x41);
  CHECK_EQ(P->i2c_entries[0].type, NV_I2C_PMGR);
  CHECK_EQ(P->i2c_entries[0].drive, 2);
  CHECK_EQ(P->i2c_entries[0].share, 1);
  CHECK_EQ(P->i2c_entries[0].auxch, 1);
  CHECK_EQ(P->i2c_entries[1].type, NV_I2C_UNUSED);
  CHECK_EQ(P->i2c_bus_count, 1);
  CHECK(P->i2c_buses[0].reg == 0x00e168);
  nv_fermi_i2c_fini(P);
}

static void test_i2c_no_dcb(void) {
  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(nv_fermi_i2c_init(P), -ENODEV);
  CHECK(!P->i2c_ready);
}

static void test_i2c_xfer_guards(void) {
  struct i2c_msg msg;
  u8 byte = 0;

  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);
  CHECK_EQ(nv_fermi_i2c_init(P), 0);

  msg.addr = 0x50;
  msg.flags = 0;
  msg.len = 1;
  msg.buf = &byte;
  CHECK_EQ(nv_fermi_i2c_xfer(NULL, P->i2c_buses, &msg, 1), -EINVAL);
  CHECK_EQ(nv_fermi_i2c_xfer(P, NULL, &msg, 1), -EINVAL);
  CHECK_EQ(nv_fermi_i2c_xfer(P, P->i2c_buses, NULL, 1), -EINVAL);
  CHECK_EQ(nv_fermi_i2c_xfer(P, P->i2c_buses, &msg, 0), -EINVAL);

  P->mmio_fault = true;
  CHECK_EQ(nv_fermi_i2c_xfer(P, P->i2c_buses, &msg, 1), -EIO);
  P->mmio_fault = false;

  nv_fermi_i2c_fini(P);
  CHECK_EQ(nv_fermi_i2c_xfer(P, P->i2c_buses, &msg, 1), -ENODEV);
}

static void test_mmio_bounds(void) {
  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);

  CHECK(nv_bar0_range_ok(P, 0x00e138));
  CHECK(nv_bar0_range_ok(P, 0x1373f0));
  CHECK(!nv_bar0_range_ok(P, 0x137ffe));
  CHECK(!nv_bar0_range_ok(P, 0x138000));

  CHECK_EQ(nv_rd32(P, 0x00e138), 0);
  CHECK(!P->mmio_fault);

  (void)nv_rd32(P, 0x138000);
  CHECK(P->mmio_fault);
  CHECK_EQ(P->mmio_fault_reg, 0x138000);

  /* the first fault wins and a second access does not overwrite it */
  nv_wr32(P, 0x138010, 0xdeadbeef);
  CHECK_EQ(P->mmio_fault_reg, 0x138000);
}

static void test_i2c_resume(void) {
  build_bios(1, 0);
  CHECK_EQ(setup_board(bios, sizeof(bios)), 0);
  CHECK_EQ(parse_all(), 0);
  CHECK_EQ(nv_fermi_i2c_init(P), 0);
  mmio_poke(0x00e138, 0xdeadbeef);
  nv_fermi_i2c_resume(P);
  CHECK_EQ(nv_rd32(P, 0x00e138), 0x00000007);
  nv_fermi_i2c_fini(P);
  /* resume on a finished device is a no-op */
  nv_fermi_i2c_resume(P);
  CHECK(!P->i2c_ready);
}

int main(void) {
  test_vbios_read();
  test_bit_token();
  test_dcb_parse();
  test_dcb_bad_signature();
  test_gpio_parse();
  test_gpio_sense_and_vid();
  test_i2c_ccb_40();
  test_i2c_ccb_41();
  test_i2c_no_dcb();
  test_i2c_xfer_guards();
  test_mmio_bounds();
  test_i2c_resume();
  teardown_board();
  free(fake_regs);
  fake_regs = NULL;

  printf("%d checks, %d failure(s)\n", checks, fails);
  if (fails)
    return 1;
  printf("ALL PHASE 3 TESTS PASSED\n");
  return 0;
}

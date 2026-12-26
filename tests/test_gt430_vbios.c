// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi host test against a real GeForce GT 430 (GF108, 10de:0de1)
 * VBIOS dump (gt430_vbios.rom, 60928 bytes).
 *
 * Exercises:
 *   - PRAMIN (0x700000) VBIOS fallback when pci_map_rom() returns NULL
 *   - BIT, DCB, GPIO, I2C/CCB, PERF/P-state, voltage/vmap, and fan_table
 *     parsers against real hardware tables
 *   - Reference values observed on physical GT 430 via nouveau & lm_sensors:
 *       P-states: 0x03 (50/135 MHz), 0x07 (405/324 MHz), 0x0f (700/535 MHz)
 *       Voltage table range: 880..1080 mV (VID 1 -> 900 mV)
 *       Fan: active hardware PWM (NV_GPIO_FAN param=1, 2500 Hz, 35..100%)
 */
#define NV_FERMI_HOST_TEST 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "../vbios.c"
#include "../gpio.c"
#include "../i2c.c"
#include "../nv_hw.c"
#include "../pstate.c"
#include "../clk.c"
#include "../voltbios.c"
#include "../volt.c"
#include "../therm.c"

/* 16 MiB fake BAR0 (matches real GF108 BAR0 size, covers PRAMIN 0x700000). */
#define FAKE_BAR0_SIZE 0x1000000u

static u8 *fake_bar0;
static u8 *fake_vram_vbios;
static size_t fake_vram_vbios_len;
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
  size_t off = (const u8 *)addr - fake_bar0;

  if (!fake_bar0 || off + 4 > FAKE_BAR0_SIZE) {
    printf("FATAL: read outside fake BAR0 at 0x%zx\n", off);
    exit(2);
  }
  /* Simulate PRAMIN (0x700000) mapped to end of 1024 MiB VRAM only when
   * NV_PBUS_BAR0_WINDOW (0x001700) is set to (1024 MiB - 64 KiB) >> 16 = 0x3fff. */
  if (off >= NV_PRAMIN_VBIOS_OFFSET &&
      off < NV_PRAMIN_VBIOS_OFFSET + fake_vram_vbios_len) {
    u32 win = *(const u32 *)(fake_bar0 + NV_PBUS_BAR0_WINDOW);

    if ((win & 0x03ffffffu) == 0x3fffu)
      return *(const u32 *)(fake_vram_vbios + (off - NV_PRAMIN_VBIOS_OFFSET));
    return 0;
  }
  return *(const u32 *)(fake_bar0 + off);
}

void nv_test_wr32(void *addr, u32 val) {
  size_t off = (u8 *)addr - fake_bar0;

  if (!fake_bar0 || off + 4 > FAKE_BAR0_SIZE) {
    printf("FATAL: write outside fake BAR0 at 0x%zx\n", off);
    exit(2);
  }
  *(u32 *)(fake_bar0 + off) = val;
}

/* Force PRAMIN fallback by making pci_map_rom() return NULL. */
void *nv_stub_pci_map_rom(struct pci_dev *p, size_t *len) {
  (void)p;
  if (len)
    *len = 0;
  return NULL;
}

void nv_stub_pci_unmap_rom(struct pci_dev *p, void *rom) {
  (void)p;
  (void)rom;
}

static size_t load_rom_into_vram(const char *path) {
  FILE *fp = fopen(path, "rb");
  size_t n;

  if (!fp) {
    printf("FATAL: cannot open %s\n", path);
    exit(2);
  }
  fake_vram_vbios = calloc(1, 0x100000u);
  if (!fake_vram_vbios) {
    fclose(fp);
    printf("FATAL: out of memory\n");
    exit(2);
  }
  n = fread(fake_vram_vbios, 1, 0x100000u, fp);
  fclose(fp);
  if (n < 512) {
    printf("FATAL: %s too small (%zu bytes)\n", path, n);
    exit(2);
  }
  fake_vram_vbios_len = n;
  return n;
}

int main(int argc, char **argv) {
  const char *rom_path = (argc > 1) ? argv[1] : "gt430_vbios.rom";
  struct nv_fermi_priv *priv;
  struct pci_dev pdev;
  struct nv_bit_token bit_p;
  struct nv_volt_caps caps;
  const struct nv_pstate *p03, *p07, *p0f;
  const struct nv_gpio_entry *fan_gpio;
  u32 uv = 0, ctrl = 0, bit = 0, idx = 0;
  size_t file_len;

  fake_bar0 = calloc(1, FAKE_BAR0_SIZE);
  priv = calloc(1, sizeof(*priv));
  memset(&pdev, 0, sizeof(pdev));
  if (!fake_bar0 || !priv) {
    printf("FATAL: out of memory\n");
    return 2;
  }

  file_len = load_rom_into_vram(rom_path);

  /* Place gt430_vbios.rom in NV_PROM (0x300000) and also set up VRAM/PRAMIN
   * state so we can test NV_PROM primary read and PRAMIN fallback. */
  memcpy(fake_bar0 + NV_PROM_VBIOS_OFFSET, fake_vram_vbios, file_len);
  *(u32 *)(fake_bar0 + NV_PFB_CSTATUS) = 0x400u;
  *(u32 *)(fake_bar0 + NV_PBUS_BAR0_WINDOW) = 0x00001234u;

  priv->pdev = &pdev;
  priv->bar0 = fake_bar0;
  priv->bar0_len = FAKE_BAR0_SIZE;
  mutex_init(&priv->i2c_lock);
  mutex_init(&priv->mon_lock);
  nv_fermi_hw_init(priv);

  /* 1a. Primary read via NV_PROM (0x300000), leaving 0x001700 untouched */
  CHECK_EQ(nv_fermi_read_vbios(priv), 0);
  CHECK(priv->vbios != NULL);
  CHECK_EQ(priv->vbios_len, (long)file_len);
  CHECK_EQ(*(u32 *)(fake_bar0 + NV_PBUS_BAR0_WINDOW), 0x00001234u);
  CHECK(!priv->mmio_fault);

  /* 1b. Clear NV_PROM and verify fallback to PRAMIN (0x700000) + restore */
  kfree(priv->vbios);
  priv->vbios = NULL;
  priv->vbios_len = 0;
  memset(fake_bar0 + NV_PROM_VBIOS_OFFSET, 0, file_len);
  CHECK_EQ(nv_fermi_read_vbios(priv), 0);
  CHECK(priv->vbios != NULL);
  CHECK_EQ(priv->vbios_len, (long)file_len);
  CHECK_EQ(*(u32 *)(fake_bar0 + NV_PBUS_BAR0_WINDOW), 0x00001234u);
  CHECK(!priv->mmio_fault);

  /* 2. BIT directory */
  CHECK_EQ(nv_fermi_bit_find(priv, 'P', &bit_p), 0);
  CHECK_EQ(bit_p.version, 2);

  /* 3. DCB & GPIO */
  CHECK_EQ(nv_fermi_parse_dcb(priv, &priv->dcb), 0);
  priv->dcb_valid = true;
  CHECK_EQ(priv->dcb.version, 0x40);
  CHECK_EQ(nv_fermi_parse_gpio(priv), 0);
  CHECK(priv->gpio_valid);
  CHECK(nv_fermi_gpio_find(priv, NV_GPIO_VID0) != NULL);
  CHECK(nv_fermi_gpio_find(priv, NV_GPIO_VID1) != NULL);
  CHECK(nv_fermi_gpio_find(priv, NV_GPIO_VID2) != NULL);

  fan_gpio = nv_fermi_gpio_find(priv, NV_GPIO_FAN);
  CHECK(fan_gpio != NULL);
  if (fan_gpio) {
    CHECK_EQ(fan_gpio->param, 1); /* hardware PWM capable */
    CHECK_EQ(nv_fermi_pwm_info(fan_gpio->line, &ctrl, &bit, &idx), 0);
  }

  /* 4. I2C / CCB */
  CHECK_EQ(nv_fermi_i2c_init(priv), 0);
  CHECK(priv->i2c_ready);
  CHECK(priv->i2c_bus_count > 0);
  CHECK(!priv->mmio_fault);

  /* 5. PERF / P-states: 0x03 (50/135 MHz), 0x07 (405/324 MHz), 0x0f (700/535 MHz).
   * On Fermi PERF 4.0, sub-entry 0x03 is shader clock = 2 * core (GPC) clock. */
  CHECK_EQ(nv_fermi_parse_perf(priv), 0);
  CHECK_EQ(priv->pstate_count, 3);

  p03 = nv_fermi_pstate_find(priv, 0x03);
  p07 = nv_fermi_pstate_find(priv, 0x07);
  p0f = nv_fermi_pstate_find(priv, 0x0f);
  CHECK(p03 != NULL);
  CHECK(p07 != NULL);
  CHECK(p0f != NULL);
  if (p03 && p07 && p0f) {
    CHECK_EQ(p03->freq[NV_CLK_CORE] / 2000, 50);
    CHECK_EQ(p03->freq[NV_CLK_MEMORY] / 1000, 135);
    CHECK_EQ(p07->freq[NV_CLK_CORE] / 2000, 405);
    CHECK_EQ(p07->freq[NV_CLK_MEMORY] / 1000, 324);
    CHECK_EQ(p0f->freq[NV_CLK_CORE] / 2000, 700);
    CHECK_EQ(p0f->freq[NV_CLK_MEMORY] / 1000, 535);
  }

  /* 6. Voltage & vmap: range 880..1080 mV, sparse 0x30 table with VID 1 -> 900 mV */
  /* Poke GPIO bank 0 (0x00e104): line 5 (VID0) sense bit = 1 -> VID 1 (900 mV) */
  *(u32 *)(fake_bar0 + 0x00e104) = (4u << (5 * 4));
  CHECK_EQ(nv_fermi_volt_init(priv), 0);
  CHECK(priv->volt_ready);
  CHECK(priv->volt_table.present);
  CHECK_EQ(priv->volt_table.version, 0x30);
  CHECK_EQ(priv->volt_table.type, NV_VOLT_TYPE_GPIO);
  CHECK_EQ(priv->volt_table.min_uv, 880000);
  CHECK_EQ(priv->volt_table.max_uv, 1080000);
  CHECK_EQ(nv_fermi_volt_get(priv), 1);
  CHECK_EQ(nv_fermi_voltage_get_uv(priv, &uv), 0);
  CHECK_EQ(uv, 900000);
  CHECK_EQ(nv_fermi_volt_table_lookup_uv(priv, 1, &uv), 0);
  CHECK_EQ(uv, 900000);

  /* Zeroed vmap v0x10 is rejected and PERF falls back to 10 mV legacy units. */
  CHECK(!priv->vmap.present);
  CHECK_EQ(priv->vmap.parse_error, -EINVAL);

  CHECK_EQ(nv_fermi_voltage_capabilities(priv, &caps), 0);
  CHECK(caps.all_pstates_resolved);
  CHECK(caps.representable);
  if (p03 && p07 && p0f) {
    CHECK_EQ(p03->uv, 880000);
    CHECK_EQ(p07->uv, 900000);
    CHECK_EQ(p0f->uv, 990000);
  }

  /* 7. Fan table (Fermi thermal-table + GPIO PWM fallback) */
  CHECK_EQ(nv_fermi_parse_fan_table(priv), 0);
  CHECK(priv->fan_table.present);
  CHECK_EQ(priv->fan_table.type, 1); /* PWM */
  CHECK_EQ(priv->fan_table.min_duty, 35);
  CHECK_EQ(priv->fan_table.max_duty, 100);
  CHECK_EQ(priv->fan_table.pwm_freq_hz, 2500);

  nv_fermi_i2c_fini(priv);
  kfree(priv->vbios);
  free(priv);
  free(fake_vram_vbios);
  free(fake_bar0);

  printf("%d checks, %d failure(s)\n", checks, fails);
  if (fails)
    return 1;
  printf("ALL GT430 VBIOS TESTS PASSED\n");
  return 0;
}

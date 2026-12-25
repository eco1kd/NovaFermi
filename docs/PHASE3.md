# NovaFermi Phase 3 — scope and limits

This document describes what the `1.0.1` tree contains and what it does
not.

## What is implemented

| Area | Files | Notes |
|---|---|---|
| PCI glue, BAR0, chip detection | `core.c` | `10de:0de1` / `10de:0f00`; `NV_PMC_BOOT_0` chipset must be `0xC1` (GF108), otherwise `-ENODEV`. |
| Bounds-checked register access | `nv_fermi_drv.h` | `nv_rd32`/`nv_wr32`/`nv_mask32`: every access is checked against `bar0_len`; an out-of-range access is not performed and latches `mmio_fault`. |
| VBIOS / BIT / DCB parsing | `vbios.c` | ROM signature, BIT header and token lookup, DCB header (pointer at 0x36, signature validated). |
| DCB I2C (CCB) table | `i2c.c` | DCB 3.0..4.1 entry decode, separate "I2C devices" table decode. |
| DCB GPIO table | `gpio.c` | Entry formats < 0x40, 0x40, 0x41; lookup by function id; read-only line sensing; VID byte from VID0..VID7 GPIO lines. |
| I2C engine | `i2c.c` | Bit-bang master, shared-pad mux, kernel I2C adapter per usable bus. |

## What is not implemented (by design)

- No hardware abstraction layer: there is no `nv_hw_ops` table and no
  `nv_hal_*` dispatch. `core`, `gpio` and `i2c` call the inline register
  helpers directly.
- No power management: no clock/PLL, DRAM, voltage, P-state, thermal, fan,
  governor or PM daemon code, and no hwmon interface.
- No display code: no display HAL, EDID parser, DCB connector metadata or
  software KMS model, and no DRM/KMS registration.
- No DP AUX engine: `NVIO_AUX` entries are decoded only.
- No NV04/NV4E legacy bit-bang paths: decoded only (Fermi boards do not use
  them).

## Safety model

This tree is read-only towards GPU state except for the I2C engine:

- the only register writes are the I2C data registers (`0x00e138 + drive*0x18`)
  and the shared-pad mux (`0x00e500 + share*0x50`) needed to bit-bang a bus;
- `mmio_fault` latches the first out-of-range access; the I2C transfer path
  refuses to continue (`-EIO`) while it is set;
- probe aborts with `-EIO` if an out-of-range access happened during probe.

## Host tests

`tests/test_phase3.c` compiles the real `vbios.c`, `gpio.c` and `i2c.c`
against the stub headers in `tests/kstub/` and a synthetic VBIOS image with BIT,
DCB, CCB (0x40 and 0x41) and GPIO (0x40) tables. It covers parsing, GPIO
sensing, VID reconstruction, I2C bus creation and the MMIO bounds checks.

```
./tests/run_host_tests.sh           # 105 checks, 0 failure(s)
WERROR=1 ./tests/run_host_tests.sh  # same with warnings as errors
```

The tests do not replace a kernel build or validation on a real GF108 card.

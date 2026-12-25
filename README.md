# NovaFermi 1.0.1

An independent, out-of-tree Linux kernel module for NVIDIA Fermi-architecture GPUs — the GeForce GT 430 and GeForce GT 630 (GF108 chip).

Version **1.0.1** is the current release and completes the Phase 3 layer of the driver: PCI glue and chip detection, bounds-checked register access, VBIOS (BIT/DCB) parsing, DCB I2C (CCB) and GPIO table decoding, read-only GPIO sensing, and the bit-banged I2C/SMBus engine that exports the card's I2C buses as kernel I2C adapters. It deliberately contains **no** hardware abstraction layer (`nv_hw_ops` / `nv_hal_*`), **no** power management or reclocking (no PLL/clock, DRAM, voltage, P-state, thermal, fan, governor or PM daemon code) and **no** display code (no EDID parser, connector metadata, display HAL or KMS model). There is no DRM/KMS registration, no framebuffer and no sysfs/hwmon interface.

So far the project has had exactly two releases: **1.0** (the initial baseline) and **1.0.1** (this release, which finishes Phase 3). See [Version history](#version-history) for what each one contains and how they differ.

## Contents

- [Release at a glance](#release-at-a-glance)
- [Overview](#overview)
- [Scope](#scope)
- [Target hardware](#target-hardware)
- [Source layout](#source-layout)
- [How the driver works](#how-the-driver-works)
- [Current status](#current-status)
- [Testing](#testing)
- [Building](#building)
- [Loading the module](#loading-the-module)
- [Module parameters](#module-parameters)
- [Working with the I2C buses](#working-with-the-i2c-buses)
- [Viewing logs](#viewing-logs)
- [Unloading the module](#unloading-the-module)
- [Warning](#warning)
- [Version history](#version-history)
- [License](#license)

## Release at a glance

| | |
|---|---|
| Version | 1.0.1 |
| Previous release | 1.0 |
| Scope | Phase 3 complete: VBIOS/DCB, DCB I2C (CCB) and GPIO tables, bit-banged I2C/SMBus engine, kernel I2C adapters, MMIO safety, host tests |
| Supported devices | `10de:0de1` (GeForce GT 430), `10de:0f00` (GeForce GT 630, GF108 variant) |
| Not included | HAL, power management / reclocking, display (EDID, connector, KMS) |
| Host tests | 105 checks, 0 failures; `WERROR=1` clean |
| Still pending | real kernel Kbuild compilation, GF108 hardware validation |

## Overview

Phase 3 is the "describe the card truthfully" layer of NovaFermi: it reads the hardware tables, decodes them, and exposes the board's I2C buses — and nothing else. Every write the driver performs is limited to the I2C pad multiplexer and the I2C bit-bang data register; clocks, voltages, fan control and P-states are never touched.

Version 1.0.1 completes the Phase 3 I2C/GPIO implementation:

- DCB I2C/CCB table decoding (all access types, DCB 3.0 .. 4.1) and the separate I2C devices table.
- DCB GPIO table parsing (all three entry formats), lookup by function id and read-only GPIO line sensing, including the VID byte from the VID0..VID7 GPIO lines.
- The bit-banged I2C/SMBus engine (NV50-style data registers, G94 shared pads, timeouts, mutex).
- Kernel I2C adapter registration, one adapter per usable bus (`/dev/i2c-N`).
- MMIO bounds checking and its safety mechanisms (`NV_BAR0_MIN_SIZE`, no out-of-range access, latched `mmio_fault`, probe abort on a fault during probe).
- Host-side regression tests (`tests/test_phase3.c`, 105 checks).

## Scope

Present in 1.0.1:

- PCI driver for `10de:0de1` (GT 430) and `10de:0f00` (GT 630, GF108 variant).
- BAR0 mapping, bounds-checked register access and the `NV_PMC_BOOT_0` chipset gate (GF108 = `0xC1`).
- VBIOS read, BIT header/token parsing, DCB header parsing and signature check.
- DCB I2C (CCB) table decoding (DCB 3.0 .. 4.1) and the "I2C devices" table decode; bus lookup by index.
- DCB GPIO table decoding (entry formats < 0x40, 0x40, 0x41), lookup by function id, read-only GPIO line sensing, VID byte reconstruction.
- Bit-banged I2C/SMBus master, one kernel I2C adapter per usable bus (`/dev/i2c-N`).
- Simple suspend/resume hooks (adapters stay registered; the pad state is restored on resume).

Deliberately not part of NovaFermi (neither in 1.0 nor in 1.0.1):

- An `nv_hw_ops` / `nv_hal_*` hardware abstraction layer.
- Power management and reclocking: PLL/clock, DRAM window, voltage, P-state, thermal, fan, governor, PM daemon, hwmon telemetry, write gates.
- Display: EDID parser, DCB connector metadata, display HAL, software KMS model, DRM/KMS registration.

DP AUX access (`NVIO_AUX` entries are decoded but there is no AUX engine) and the NV04/NV4E legacy bit-bang paths (decoded only) are also outside this release.

## Target hardware

| Parameter | Value |
|---|---|
| Card | GeForce GT 430 / GeForce GT 630 (GF108 variant) |
| Chip | GF108 (Fermi, chipset id 0xC1) |
| Vendor ID | 0x10de |
| Device ID | 0x0de1 (GT 430), 0x0f00 (GT 630 GF108) |

Only GF108-based cards are matched. As a second gate the probe reads `NV_PMC_BOOT_0` and returns `-ENODEV` (refusing the device before any VBIOS, I2C or GPIO code runs) unless the chipset field is GF108 (`0xC1`).

## Source layout

```
nv_fermi_drv.h            shared structures, register defines, prototypes
core.c                    module init/exit, PCI probe/remove, suspend/resume
vbios.c                   VBIOS ROM/BIT/DCB parsing
gpio.c                    DCB GPIO decode, read-only GPIO/VID sensing
i2c.c                     DCB I2C/CCB decode and bit-banged I2C adapter
Makefile                  kbuild module definition and host-test target
dkms.conf                 DKMS package definition (version 1.0.1)
README.md                 this file
LICENSE                   GPL-2.0
tests/
  test_phase3.c           synthetic-VBIOS host regression suite
  run_host_tests.sh       build/run script
  kstub/                  minimal kernel header stubs for the host tests
docs/
  PHASE3.md               short note on the Phase 3 scope and limits
```

The module sources and the header sit flat in the repository root. `nv_fermi_drv.h` holds the shared structures, register defines and prototypes. There is no `src/hw/`, `src/pm/`, `src/display/` or `src/sys/` directory in this tree.

## How the driver works

1. **PCI setup and BAR0** — `pci_enable_device()`, `pci_request_region(0)`, `pci_ioremap_bar(0)`. A BAR0 smaller than `NV_BAR0_MIN_SIZE` (0x138000) is refused with `-ENODEV`.
2. **Register access** — all access goes through `nv_rd32()` / `nv_wr32()` / `nv_mask32()`. The range check (offset + 4 inside BAR0) runs before the hardware access: an out-of-range access is not performed, is logged, and latches `mmio_fault`. The probe aborts with `-EIO` if any fault happened during probe, and the I2C transfer path refuses to continue (`-EIO`) while the latch is set.
3. **Chip detection** — `NV_PMC_BOOT_0` is decoded (chipset = bits 20..28, revision = bits 0..7). Anything other than 0xC1 (GF108) ends the probe with `-ENODEV`.
4. **VBIOS and tables** — the option ROM is read with `pci_map_rom()` (0x55 0xAA signature checked), then the BIT (signature, header, header checksum, tokens), the DCB (fixed pointer at 0x36, signature validated; a signature-verified candidate from BIT `i` is used only as a fallback) and the DCB I2C/CCB, GPIO and I2C-devices tables are decoded.
5. **GPIO** — table entries decoded, lookup by function id, read-only line sensing via the NV50/G94 GPIO registers (0x00e104, 0x00e108, 0x00e280, 0x00e284); the current voltage ID is reconstructed from the VID0..VID7 lines and reported in the probe log (no voltage is computed or written).
6. **I2C engine** — bit-bang master on the NV50-style data registers (0x00e138 + drive * 0x18) with start/stop/ACK, clock-stretch timeout and overall transfer timeout; G94 shared pads are switched to I2C mode (0x00e500 + share * 0x50). Buses are registered with the kernel I2C core, one adapter per usable bus.
7. **Teardown and power states** — adapters removed, I2C engine torn down, BAR0 unmapped, PCI region released, device disabled. On resume the driver sets the device back to D0 and restores the I2C pad state; the adapters are not recreated.

## Current status

The tree is the Phase 3 state of the driver. Phases 1–3 are complete in version 1.0.1:

| Phase | Scope | State |
|---|---|---|
| 1 | Repository and Makefile, PCI id registration, module load/unload logging | Complete |
| 2 | BAR0 reservation and mapping, bounds-checked register access, `NV_PMC_BOOT_0` chipset gate | Complete |
| 3 | VBIOS/BIT/DCB parsing; DCB I2C (CCB) decoding; GPIO decoding and read-only sensing; bit-banged I2C/SMBus engine; kernel I2C adapters; host-side tests | Complete (this release) |

Phase 1:

- Repository structure and Makefile for building the module; DKMS packaging (`dkms.conf`, version `1.0.1`).
- PCI IDs `10de:0de1` and `10de:0f00`.
- Module load/unload functions with dmesg logging.

Phase 2:

- Device activation via `pci_enable_device()` and BAR0 reservation via `pci_request_region()`.
- Mapping of BAR0 (registers) via `pci_ioremap_bar()`; `NV_BAR0_MIN_SIZE` gate.
- Bounds-checked register access helpers; an out-of-range access is refused and latches `mmio_fault`.
- `NV_PMC_BOOT_0` decode; probe fails with `-ENODEV` when the chipset is not GF108 (0xC1).

Phase 3:

- VBIOS read and option ROM signature validation; BIT parser (signature search, header parsing, checksum check, token lookup); DCB location, header parsing and signature validation.
- DCB I2C (CCB) decoding: DCB 3.0/4.0 entries (access type `NVIO_BIT`, `NVIO_AUX`, `NV04_BIT`, `NV4E_BIT`, unused; drive index; shared/hybrid pad id; AUX channel), DCB 4.1+ packed entries, the separate I2C devices table, and a look-up by bus index (`nv_fermi_i2c_bus_get()`).
- GPIO decoding: table located from the DCB header (+0x0a), all three entry formats, bitfield decode (line, function, logical levels, PWM parameter), named function ids in the log, look-up by function id (`nv_fermi_gpio_find()`), read-only sensing, and the VID byte from VID0..VID7 (`nv_fermi_volt_vid_get()`).
- I2C/SMBus engine: bit-banged master, G94 shared pads, timeouts, `nv_fermi_i2c_xfer()` / `nv_fermi_i2c_read_regs()` kernel API protected by a mutex; one kernel I2C adapter per usable bus (`i2c_add_adapter`), so `i2cdetect`, `i2cget`, `i2cdump` and any other I2C userspace tool work on `/dev/i2c-N`.
- Host-side regression tests: `tests/test_phase3.c` — 105 checks against a synthetic VBIOS image.

## Testing

Host-side regression tests (no kernel headers and no GPU required):

```bash
./tests/run_host_tests.sh           # 105 checks, 0 failures
WERROR=1 ./tests/run_host_tests.sh  # same with -Wall -Wextra -Werror
```

The script compiles the real `vbios.c`, `gpio.c` and `i2c.c` against the stub headers in `tests/kstub/` and a synthetic VBIOS image containing BIT, DCB, CCB (0x40 and 0x41) and GPIO (0x40) tables; it also syntax-checks `core.c` against the stubs. Covered: parsing, GPIO sensing, VID reconstruction, I2C bus creation and the MMIO bounds checks.

Test status:

| Check | Result |
|---|---|
| Host-side checks | 105 passed, 0 failed |
| `WERROR=1` validation | Passed |
| Real kernel Kbuild compilation | Pending |
| GF108 hardware validation | Pending |

The host tests use a synthetic register/VBIOS model. They do not replace a kernel build or validation on a real GF108 card.

## Building

Requires the headers for your currently running kernel to be installed.

```bash
make
```

DKMS packaging is included (`dkms.conf`, version `1.0.1`):

```bash
sudo mkdir -p /usr/src/nv_fermi_drv-1.0.1
sudo cp -r . /usr/src/nv_fermi_drv-1.0.1/
sudo dkms add -m nv_fermi_drv -v 1.0.1
sudo dkms build -m nv_fermi_drv -v 1.0.1
sudo dkms install -m nv_fermi_drv -v 1.0.1
```

## Loading the module

```bash
sudo make load
```

If the card is already claimed by the stock driver (nouveau), unbind it first:

```bash
echo 0000:XX:00.0 | sudo tee /sys/bus/pci/drivers/nouveau/unbind
echo 0000:XX:00.0 | sudo tee /sys/bus/pci/drivers/nv_fermi_drv/bind
```

Find the device's bus address with `lspci -nn | grep 10de`.

## Module parameters

Read-only (`0444`); set them at load time only.

| Parameter | Default | Meaning |
|---|---:|---|
| `i2c_enable` | 1 | Enable the I2C engine and register the I2C adapters. |
| `i2c_probe` | 0 | Read EDID at 0x50 on every bus at load time (no address scan is ever done). |
| `dump_tables` | 0 | Print hex dumps of the decoded BIT/DCB/CCB/GPIO tables at load time. |

Supported PCI ids: `10de:0de1` (GeForce GT 430) and `10de:0f00` (GeForce GT 630, GF108 variant).

## Working with the I2C buses

After the module is loaded, each decoded CCB I2C bus appears as a normal I2C adapter:

```bash
ls /sys/bus/i2c/devices/          # i2c-0, i2c-1, ... created by nv_fermi_drv
i2cdetect -l                      # nv_fermi_i2c_0, nv_fermi_i2c_1, ...
i2cdetect -y 0                    # scan the first bus
i2cdump -y 0 0x50                 # read the EDID of a connected monitor (DDC)
```

## Viewing logs

```bash
sudo make log
```

or directly:

```bash
dmesg | grep nv_fermi_drv
```

Sample of what the driver logs on probe:

```
nv_fermi_drv: loading module 1.0.1 (Fermi/GF108, Phase 3: VBIOS, DCB, ...)
nv_fermi_drv: BAR0 (MMIO) mapped, size=16777216 bytes
nv_fermi_drv: NV_PMC_BOOT_0 = 0x........ (raw chip id)
nv_fermi_drv: chipset=0xc1 revision=0x..
nv_fermi_drv: VBIOS read, size=... bytes, signature valid
nv_fermi_drv: DCB at offset 0x....: version=0x40 header_len=22 entry_count=.. entry_len=..
nv_fermi_drv: DCB i2c_table_off=0x.... (confirmed)
nv_fermi_drv: DCB gpio_table_off=0x.... (confirmed by NVIDIA DCB 4.0 spec)
nv_fermi_drv: GPIO table at 0x....: version=0x40 header_len=4 entry_count=.. entry_len=4
nv_fermi_drv: GPIO[0]: line=.. func=0x09 (fan) log=[..,..] param=..
nv_fermi_drv: GPIO table decoded, .. entries stored
nv_fermi_drv: CCB table at 0x....: version=0x40 header_len=4 entry_count=.. entry_len=4
nv_fermi_drv: CCB[1]: NVIO_BIT drive=.. (reg 0x....) share=none
nv_fermi_drv: I2C bus nv_fermi_i2c_0: CCB[1] drive=.. reg=0x.... share=none
nv_fermi_drv: nv_fermi_i2c_0: registered as i2c adapter 'nv_fermi_i2c_0'
nv_fermi_drv: I2C engine ready, N bus(es)
nv_fermi_drv: current voltage id (VID GPIO) = ..
```

## Unloading the module

```bash
sudo make unload
```

## Warning

This tree works with undocumented NVIDIA hardware via direct MMIO and VBIOS access. It only **reads** registers and VBIOS tables; the only writes are the I2C pad multiplexer and the I2C bit-bang data register needed to drive a bus. Unbinding nouveau and binding this driver removes the display driver from the GPU, so the display stops working while it is bound. Use with care.

## Version history

The project has had two releases so far: **1.0** and **1.0.1**.

### 1.0.1 — current release

Completes the Phase 3 I2C/GPIO implementation on top of 1.0. New in this release:

- **DCB I2C/CCB decoding** — full decode of DCB 3.0/4.0 entries (access type `NVIO_BIT`, `NVIO_AUX`, `NV04_BIT`, `NV4E_BIT`, unused; drive index; shared/hybrid pad; AUX channel) and of DCB 4.1+ packed entries; the separate "I2C devices" table; bus objects with lookup by index (`nv_fermi_i2c_bus_get()`).
- **DCB GPIO** — table parse and decode of all three entry formats (version < 0x40, 0x40, 0x41) with line, function, logical levels and PWM parameter, named function ids in the log, lookup by function id, read-only line sensing via the NV50/G94 GPIO registers, and the VID byte from VID0..VID7 (`nv_fermi_volt_vid_get()`, log only — no voltage is written).
- **I2C/SMBus engine** — bit-banged master on the NV50-style data registers (0x00e138 + drive * 0x18): start/stop/ACK, clock-stretch and overall transfer timeouts, G94 shared pads switched to I2C mode (0x00e500 + share * 0x50), mutex-protected `nv_fermi_i2c_xfer()` / `nv_fermi_i2c_read_regs()` kernel API.
- **Kernel I2C adapters** — one `i2c_adapter` per usable bus; userspace sees `/dev/i2c-N` and `i2cdetect` / `i2cget` / `i2cdump` work normally.
- **MMIO safety** — `NV_BAR0_MIN_SIZE` (0x138000) gate, bounds-checked `nv_rd32`/`nv_wr32`/`nv_mask32`, latched `mmio_fault`, probe abort (`-EIO`) on a probe-time fault, and I2C transfers refusing to run while the latch is set.
- **Stricter detection** — a non-GF108 chipset is now refused with `-ENODEV` (in 1.0 it was only a warning and the probe continued); the BAR0 size gate is new; the BIT header checksum is now fatal; a DCB candidate from BIT `i` is accepted only after the DCB signature validates.
- **Device coverage** — `10de:0f00` (GeForce GT 630, GF108 variant) is matched in addition to `10de:0de1`.
- **Module parameters** — `i2c_enable` (default 1), `i2c_probe` (default 0, EDID header at 0x50 only, no address scan), `dump_tables` (default 0, table hex dumps in the log).
- **Power-state hooks** — simple suspend/resume: adapters stay registered, the device is returned to D0 on resume and the I2C pad state is restored.
- **Packaging and tests** — `dkms.conf` (version 1.0.1); host-side regression suite `tests/test_phase3.c` with kernel-header stubs in `tests/kstub/` and `tests/run_host_tests.sh`: 105 checks, 0 failures, `WERROR=1` clean; `docs/PHASE3.md` scope note.
- **Version string** — module version `1.0.1` (`NV_FERMI_VERSION`).

Still excluded from 1.0.1: HAL, power management / reclocking, display. Kernel Kbuild compilation and GF108 hardware validation are pending.

### 1.0 — previous release (initial baseline)

First public baseline of the project; it already had the shape of the driver but Phase 3 was incomplete:

- **PCI and core** — PCI id `10de:0de1` only; `pci_enable_device()`, `pci_request_regions()`, `pci_set_master()`; BAR0 (registers) and BAR1 (VRAM) mapped (a BAR1 failure was only a warning); no BAR0 minimum-size check; no register bounds checks (`nv_rd32`/`nv_wr32` were plain `ioread32`/`iowrite32` wrappers); no suspend/resume hooks.
- **Chip detection** — `NV_PMC_BOOT_0` read and decoded, but a chipset other than GF108 (0xC1) was only a warning and the probe continued.
- **VBIOS/BIT/DCB** — VBIOS read with `pci_map_rom()` and 0x55 0xAA check; BIT signature, header and token list, token lookup; header checksum mismatch only warned; DCB located from BIT `i` first with a plausibility heuristic and the legacy 0x36 pointer as fallback; DCB header dumps, DCB signature check, and the I2C/CCB, GPIO and I2C-devices table offsets with raw hex dumps.
- **I2C tables** — CCB table header and 4-byte entries decoded in the DCB 4.0 layout (access method = low nibble of byte 3; port/speed in byte 0; hybrid flag in byte 1) and logged one line per entry; I2C devices table logged (type and address). No bus objects, no transfers.
- **GPIO** — the table was located, bounds-checked and hex-dumped, but the entries were not decoded; no GPIO sensing and no VID reconstruction.
- **I2C engine** — not implemented: `nv_fermi_i2c_init()` ended with "I2C bit-bang engine not yet implemented"; no kernel I2C adapters, no module parameters.
- **No tests, no DKMS, no docs** — plain Makefile (`all`, `clean`, `load`, `unload`, `install`, `log`, `help`); module version `0.3-alpha`; `MODULE_DESCRIPTION` still described a "DRM/KMS skeleton driver".

### 1.0 → 1.0.1 at a glance

| Area | 1.0 | 1.0.1 |
|---|---|---|
| PCI device ids | `10de:0de1` | `10de:0de1`, `10de:0f00` |
| BAR0 | mapped, no size gate | mapped, `NV_BAR0_MIN_SIZE` (0x138000) gate |
| BAR1 (VRAM) | mapped (optional, warning on failure) | not mapped |
| Register access | plain `ioread32`/`iowrite32` macros | bounds-checked `nv_rd32`/`nv_wr32`/`nv_mask32`, latched `mmio_fault`, probe abort on fault |
| Chipset check | warning only | non-GF108 refused with `-ENODEV` |
| BIT checksum | warning only | mismatch is fatal (`-EINVAL`) |
| DCB location | BIT `i` candidate first, legacy 0x36 fallback | 0x36 first, signature-validated BIT `i` candidate as fallback |
| CCB decoding | 4-byte entries, DCB 4.0 layout, log only | DCB 3.0/4.0 and 4.1+ entries, bus objects, lookup by index |
| I2C devices table | log only | decoded and kept with the bus table |
| GPIO table | located and hex-dumped only | three entry formats decoded, function names, lookup by function id |
| GPIO sensing / VID | none | read-only line sensing (NV50/G94 registers), VID byte from VID0..VID7 (log) |
| I2C engine | stub ("not yet implemented") | bit-bang master, timeouts, shared-pad mux, kernel API |
| I2C adapters | none | one kernel `i2c_adapter` per usable bus (`/dev/i2c-N`) |
| Module parameters | none | `i2c_enable`, `i2c_probe`, `dump_tables` |
| Suspend/resume | none | D0 on resume, I2C pad state restored |
| Tests | none | `tests/test_phase3.c`: 105 host checks, `WERROR=1` clean |
| Packaging | plain Makefile | Makefile + `dkms.conf` (1.0.1) + `docs/PHASE3.md` |
| Module version | `0.3-alpha` | `1.0.1` |
| HAL / power management / display | absent | absent (excluded by design) |

## License

GPL-2.0

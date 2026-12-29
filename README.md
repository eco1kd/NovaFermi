# NovaFermi 1.0.2 (GF108: GeForce GT 430 / GT 630)

Out-of-tree Linux driver for NVIDIA Fermi GF108 boards, built on the 1.0.1
tree.  1.0.2 adds a hardware abstraction layer (HAL), a VBIOS PERF/P-state
parser, clock / voltage / thermal monitors and a read-only sysfs interface.
It is a **monitor release**: no clock, voltage, fan or P-state is changed.

| | |
|---|---|
| Version | 1.0.2 (Phase 4 layer on 1.0.1) |
| Supported ids | `10de:0de1` GT 430 (GF108), `10de:0f00` GT 630 / GF108 |
| Changes operating state | no (no clock / voltage / fan / P-state write) |
| MMIO writes | only read-support writes - see below |
| sysfs | 18 attributes (14 read-only `0444`, plus `pstate_target`, `fan_duty_percent`, `voltage_target_uv` & `governor_mode` `0644` gated by `hw_write_enable=1`) |
| Host tests | `WERROR=1 sh tests/run_host_tests.sh` - pass |
| Real hardware | **verified** on physical GT 430 (`10de:0de1`, GF108, Linux 7.3 — all 11 sysfs attributes validated) |

## Contents

1. [What "read-only" means in 1.0.2](#1-what-read-only-means-in-102)
2. [Architecture](#2-architecture)
3. [Register and VBIOS map](#3-register-and-vbios-map)
4. [sysfs reference](#4-sysfs-reference)
5. [Module parameters](#5-module-parameters)
6. [Error codes and behaviour](#6-error-codes-and-behaviour)
7. [Probe, suspend, resume](#7-probe-suspend-resume)
8. [Safety rules](#8-safety-rules)
9. [What changed vs 1.0.1](#9-what-changed-vs-101)
10. [Verification status](#10-verification-status)
11. [Build, install, test](#11-build-install-test)
12. [Limitations](#12-limitations)

## 1. What "read-only" means in 1.0.2

1.0.2 never changes the GPU's operating state: it does not program clocks
(PLL, dividers, source select), does not write the voltage regulator (VID
GPIO outputs, PWM duty), does not drive the fan and does not switch
P-states.  The HAL has no `set_clock` / `set_voltage` / `set_fan` callback,
the write gate (`hw_write_enable`) defaults to 0, and sysfs has no `store()`
at all.

1.0.2 is **not write-free on MMIO**.  Some things cannot be read without
first writing a register.  These are *read-support* writes: they open a fuse
window, select a fuse word, enable the temperature sensor, or toggle an I2C
line.  They never change a clock, a voltage or the fan.

### 1.1 MMIO writes that exist in 1.0.2 (complete list)

| Code | Registers | Purpose | When | Gated by |
|---|---|---|---|---|
| `therm.c` `nv_fermi_fuse_read()` | `0x022400` (enable bit `0x800`), `0x021000` (select bit `0x1`); both restored to their previous values | open the fuse window, select one fuse word, read it, restore | fuse `0x1cc` (speedo) during voltage init; fuse `0x1a8` (sensor present) during thermal init | always - a fuse cannot be read otherwise |
| `therm.c` `nv_fermi_therm_init()` | `0x020008` (mask `0x80008000` -> `0x80000000`), `0x02000c` (mask `0x80000003` -> `0`) | one-time GF108 temperature sensor setup | probe and resume | `therm_sensor_enable=1` (default) |
| `i2c.c` (from 1.0.1) | `0x00e138 + drive*0x18` | bit-banged I2C data latch (SCL/SDA) | every I2C transfer; idle level at init/resume | `i2c_enable=1` (default) |
| `i2c.c` (from 1.0.1) | `0x00e500 + share*0x50` | shared/hybrid pad mux switched to I2C mode | bus creation, resume | only for CCB entries with `share != 0xff` |

Notes:

* The fuse-window write happens on every probe even when
  `therm_sensor_enable=0` (the fuse has to be opened before it can be read).
  `therm_sensor_enable=0` skips only the `0x020008` / `0x02000c` sensor
  setup.
* There is no other MMIO write in the tree: `clk.c`, `volt.c`, `voltbios.c`,
  `pstate.c`, `sysfs.c` contain no write call at all.

### 1.2 Registers 1.0.2 never writes

* clock controller: `0x137000..` (engine PLLs, source select, dividers),
  `0x132000` (memory PLL), `0x00e800` / `0x00e820` (SPPLL0/1),
  `0x137300` / `0x137310` / `0x1373f0` (memory clock path)
* voltage: VID GPIO outputs (the GPIO bank `0x00e104` / `0x00e108` /
  `0x00e280` / `0x00e284` is only read), PWM duty/divider `0x00e114` /
  `0x00e118`, PWM control `0x00e100` / `0x00e28c`
* fan: fan PWM and tachometer registers
* P-state / power-state / PMC registers

### 1.3 Readback of the read-support writes

* fuse window: after setting enable bit `0x800` in `0x022400` the register is
  read back; a mismatch aborts the fuse read with `-EIO` and no value is
  returned.
* sensor setup: after `mdelay(20)` bit 31 of `0x020008` is read back; a
  mismatch leaves the thermal monitor "not ready" (`-EIO`) instead of reading
  a sensor that did not enable.
* `0x02000c` is written with a mask-clear and is **not** read back.

## 2. Architecture

```
                +-------------------------------+
   PCI probe -->|  core.c                       |
                |  probe/remove, PM, dev_groups |
                +---------------+---------------+
                                | priv->hw (const struct nv_hw_ops *)
                                v
                +-------------------------------+
                |  nv_hw.c  HAL                 |
                |  read32/write32/mask32        |
                |  read_clock, clock_status,    |
                |  read_voltage, caps,          |
                |  read_temperature,            |
                |  thermal_status               |
                |  set_clock/voltage/fan = NULL |
                +---+--------+--------+---------+
                    |        |        |
        +-----------+        |        +-----------+
        v                    v                    v
  +-----------+      +--------------+      +-------------+
  |  clk.c    |      | volt.c       |      |  therm.c    |
  |  clock    |      | voltbios.c   |      |  fuse read  |
  |  monitor  |      | voltage tbl  |      |  sensor     |
  +-----------+      | + vmap       |      |  fan table  |
                     +--------------+      +-------------+
        ^                    ^                    ^
        |                    |                    |
        +---------+----------+---------+----------+
                  |                     |
           +-------------+        +-------------+
           | pstate.c    |        |  sysfs.c    |
           | PERF table  |        |  11 attrs   |
           +-------------+        +-------------+
                  ^
        +---------+----------+
        | vbios.c  gpio.c    |   (1.0.1: VBIOS image, DCB, GPIO,
        | i2c.c              |    bit-banged I2C engine)
        +--------------------+
```

| Area | Files | Notes |
|---|---|---|
| PCI glue | `core.c` | probe/remove, suspend/resume, `devm_device_add_group` sysfs, `hw_write_enable` module parameter (default 0) |
| HAL | `nv_hw.c`, `nv_fermi_drv.h` | one operation table for all register/hardware access; read-only GF108 table; `set_clock` / `set_voltage` / `set_fan` are NULL |
| VBIOS/DCB/GPIO/I2C (1.0.1) | `vbios.c`, `gpio.c`, `i2c.c` | unchanged from 1.0.1 |
| PERF/P-state parser | `pstate.c` | PERF 0x40 (and 0x25/0x30/0x35), core/memory/other clocks, voltage reference, PCIe link code |
| Clock monitor | `clk.c` | core/GPC/memory kHz, SPPLL0/1, per-engine PLL/divider status, bounded PLL lock poll |
| Voltage monitor | `voltbios.c`, `volt.c` | vmap + voltage table parsing, VID/PWM -> uV, capability discovery; no voltage writes |
| Thermal monitor | `therm.c` | fuse check, sensor setup with readback, temperature, state (ok/warn/critical/error), read-only fan table decode; no fan control |
| sysfs | `sysfs.c` | 11 read-only (0444) attributes |

## 3. Register and VBIOS map

### 3.1 Clock controller (`clk.c`)

```
0x00e800 / 0x00e820   SPPLL0 / SPPLL1 ctrl (bit0 enable); coef at +4: N=bits 15..8, M=bits 7..0
0x137000 + idx*0x20   engine PLL idx (0..7): +0 ctrl (bit0 enable, bit2 sync, bit17 lock),
                      +4 coef (P<<16 | N<<8 | M)
0x137100              engine clock source select (bit idx: 0 divider, 1 PLL)
0x137160 + idx*4      divider path source (0 crystal, 2 100 MHz, 3 VCO, bit8 -> SPPLL1)
0x1371d0 + idx*4      divider path input divider (bit31 enable, bits 0..5 / 8..13 = div-2)
0x137250 + idx*4      final divider (bits 0..5 divider path, 8..13 PLL path, bit31 enable)
0x137120 / 0x137140   engine PLL input divider source / control
0x137300 / 0x137310   memory divider path source / divider
0x132000 / 0x132004   memory PLL ctrl / coef (reference PLL 0x132020)
0x1373f0 bit1         memory clock source (0 divider, 1 MPLL)
```

An enabled PLL that does not report lock is polled for at most 2 ms
(`NV_CLK_PLL_LOCK_TIMEOUT_US`) and then flagged `pll_lock_timeout`; the read
never hangs.  GPC is engine 0 (core) on GF108.

### 3.2 Voltage (`volt.c`, `voltbios.c`, `gpio.c`)

```
GPIO bank sense        0x00e104 / 0x00e108 / 0x00e280 / 0x00e284 (read only)
VID lines              DCB GPIO functions 0x04, 0x05, 0x06, 0x1a, 0x73, 0x74, 0x75, 0x76
PWM divider / duty     0x00e114 + idx*8 / 0x00e118 + idx*8 (read only)
PWM controllers        0x00e100 (bit 4 idx 0; bit 9 idx 1), 0x00e28c (bit 0 idx 0)
PWM clock              crystal * 1000 / 20
speedo fuse            0x1cc (through the fuse window)
fuse window            0x021000 ctrl (bit0), 0x021100 data, 0x022400 enable (bit 0x800)
```

VBIOS tables: BIT token `'P'` (v2) -> `+0x00` PERF pointer, `+0x0c` voltage
table pointer, `+0x20` vmap pointer, `+0x58` fan table pointer.
PERF 0x40 header: ver, hdr_len, entry_len, sub_len, sub_count, count; entry:
`+0x00` P-state id, `+0x02` voltage reference, `+0x0b` PCIe link code;
sub-entry: u16 `(raw & 0x3fff) * 1000` kHz (3 core/GPC, 5 memory).
Voltage tables 0x12 / 0x20 / 0x30 / 0x40 / 0x50 (GPIO or PWM); vmap 0x10 /
0x20.  A reference that cannot be resolved is left unresolved (no guessing).

### 3.3 Thermal (`therm.c`)

```
fuse 0x1a8             must read 1 (sensor fused in)
0x020008               mask 0x80008000 -> 0x80000000 (sensor setup)
0x02000c               mask 0x80000003 -> 0
mdelay(20)             then readback of 0x020008 bit 31
0x020400               temperature, degrees C (value > 200 rejected with -ERANGE)
fan table              BIT 'P' v2 + 0x58, version 0x10: type, min/max duty, PWM Hz
```

## 4. sysfs reference

All attributes live under the PCI device (`/sys/bus/pci/devices/<bdf>/`) and
are `0444`.  There is no `store()` in the driver, so sysfs cannot write a
register.  Reads are serialized by `priv->mon_lock`.

| Attribute | Content |
|---|---|
| `clocks` | live core/GPC/memory clocks, crystal, SPPLLs, memory clock source, `pll_lock_timeout` |
| `clock_status` | full clock monitor output: per-engine path/source/PLL enable/lock/divider and the memory clock path |
| `pstate_table` | decoded PERF table with resolved uV range |
| `pstate_target` | (`0644`) active VBIOS P-state ID (or `unknown`); writes require `hw_write_enable=1` and enforce voltage/clock ordering, `ENB_LCKDET=0`, and two-step MCLK |
| `voltage` | current VID lines and the commanded voltage (`writable: yes/no`) |
| `voltage_target_uv` | (`0644`) current/target core voltage in uV; writes require `hw_write_enable=1`, exact VBIOS table match, `udelay(195)` settle, and readback |
| `voltage_table` | decoded VBIOS voltage table and vmap |
| `voltage_caps` | voltage capability discovery (read-only view) |
| `temp_c` | last sensor reading, or `unavailable (<errno>)` |
| `thermal_status` | sensor state, reading, thresholds, error counters |
| `fan_table` | decoded VBIOS fan table (`min_duty`, `max_duty`, PWM Hz) |
| `fan_duty_percent` | (`0644`) current fan PWM duty (%); writes require `hw_write_enable=1` and clamp to `[min_duty, max_duty]` |
| `governor_mode` | (`0644`) auto governor mode (`auto` / `manual`); switching to `auto` requires `gov_enable=1` and `hw_write_enable=1`; manual writes to `pstate_target`, `fan_duty_percent` or `voltage_target_uv` automatically switch to `manual` |
| `governor_status` | (`0444`) governor state: mode (`auto`/`manual`/`disabled`), active flag, target P-state, fan duty, last GR busy %, temperature, tick/switch counters, and `thermal_throttle` |
| `gpu_busy_percent` | (`0444`) live GR engine busyness (0..100%) from PPWR 31-bit counters |
| `gpu_busy_detail` | (`0444`) per-engine PPWR busyness (`gr`, `fb`, `vdec`, `ce`) and raw counters |
| `hw_fault` | latched critical hardware fault, if any |
| `hw_write_enable` | hardware write gate (always 0 in 1.0.2) |

Example outputs (from the host tests, synthetic board):

```
$ cat clocks
core_khz: 27000
gpc_khz: 27000
mem_khz: 100000
crystal_khz: 27000
sppll0_khz: 0 enabled: 0
sppll1_khz: 0 enabled: 0
mem_pll_selected: 0
mpll_khz: 0 enabled: 0 locked: 0
mem_source: 100mhz (2) divider: 2
pll_lock_timeout: 0

$ cat pstate_table
pstate core_khz mem_khz vid ref uv_lo uv_hi uv pcie fan_mode
0 810000 900000 1 vmap 800000 840000 800000 0x00 -
1 700000 900000 0 vmap 950000 990000 950000 0x01 -
2 405000 405000 0 vmap 950000 990000 950000 0x02 -

$ cat voltage
type: gpio
vidmask: 0x0f
vid: 12
uv: 950000
source: VBIOS voltage table (commanded value, not a measurement)
writable: no

$ cat thermal_status
state: ok
fused: 1
ready: 1
valid: 1
temp_c: 55
last_raw: 55
last_error: 0
reads: 1
errors: 0
warn_c: 80
max_c: 95
fan_control: not implemented (monitor only)

$ cat fan_table
present: 1
version: 0x10
type: 1
min_duty: 30
max_duty: 100
pwm_freq_hz: 25000
fan_control: not implemented (read-only)

$ cat hw_fault
hw_fault: none
writes_blocked: 0
```

`uv` is the *commanded* voltage derived from the VID pins (or the PWM duty)
and the VBIOS table - not a hardware measurement.  `state` is `ok`, `warn`,
`critical` or `error`; `warn_c` / `max_c` are monitor thresholds, not
hardware limits.  `clock_status` has the same values as `clocks` plus one
`eng <idx> <khz> <path> <source> <pll> <en> <lock> <div> <dsrc> <ddiv> <mdiv>`
line per engine.

## 5. Module parameters

```
hw_write_enable=0     (0444) write gate for state-changing operations,
                             default closed.  1.0.2 has no write path behind
                             it: even with 1 the calls return -EOPNOTSUPP.
                             Does NOT gate the read-support writes in 1.1.
mem_reclock_enable=0  (0444) allow P-state switches to retune MCLK.  Default 0:
                             voltage and core clock switch, MCLK stays on its
                             boot frequency (no screen artifacts) until DDR3
                             self-refresh / PDISP ISO pause exist.  1 is
                             experimental.
gov_enable=1          (0444) enable the Phase 5a in-kernel auto governor
                             (default 1).  Hardware writes still require
                             hw_write_enable=1; with hw_write_enable=0 the
                             governor stays idle and performs no writes.
therm_sensor_enable=1 (0444) allow the thermal sensor setup writes
                             (0x020008/0x02000c).  0 skips them; the fuse
                             window read of 0x1a8 still happens.
therm_warn_c=80       (0444) monitor threshold for thermal_status "warn"
therm_max_c=95        (0444) monitor threshold for thermal_status "critical"
i2c_enable=1          (0444) bit-banged I2C engine (1.0.1)
i2c_probe=0           (0444) read EDID at 0x50 on every bus at probe (1.0.1)
dump_tables=0         (0444) print raw BIT/DCB/CCB/GPIO tables at probe (1.0.1)
```

All parameters are read-only at runtime (0444); they are boot defaults.

## 6. Error codes and behaviour

| Code | Meaning |
|---|---|
| `-EPERM` | write gate closed (`hw_write_enable=0`) |
| `-EOPNOTSUPP` | no write path in 1.0.2, missing HAL callback, table not present, PWM query on a GPIO board |
| `-EHWPOISON` | `hw_fault` latched - all state-changing calls refused until module reload |
| `-EIO` | MMIO fault (out-of-range access) or readback mismatch |
| `-ENODATA` | thermal sensor not ready / not fused in, no VID mask |
| `-ERANGE` | implausible temperature (> 200 C) |
| `-ETIMEDOUT` | enabled PLL did not report lock inside the 2 ms poll |
| `-ENODEV` | not a GF108, fuse read failed, sensor registers outside BAR0 |
| `-ENOENT` | VBIOS table or BIT token missing |

A missing table, sensor or fuse is never fatal to probe: the affected
monitor reports "unavailable" and the rest keeps working.  An MMIO fault
(out-of-range access) is different - it latches `mmio_fault` + `hw_fault`
and probe aborts with `-EIO`.

## 7. Probe, suspend, resume

Probe (`core.c`):

1. allocate `priv`, `mutex_init(i2c_lock, mon_lock)`, install the GF108 HAL
   table (`nv_fermi_hw_init`), copy `hw_write_enable`;
2. `pci_enable_device`, request BAR0, `pci_ioremap_bar`, require BAR0 >=
   `0x138000`;
3. read `NV_PMC_BOOT_0`, require chipset `0xC1` (GF108);
4. read the VBIOS, parse DCB, parse GPIO;
5. initialise the bit-banged I2C engine;
6. parse PERF, log clocks, voltage init, thermal init, fan table decode;
7. abort with `-EIO` if any MMIO access went out of bounds.

Suspend: save PCI state, D3hot.  Resume: D0, restore state, re-validate
`NV_PMC_BOOT_0` (0xffffffff or non-GF108 latches `resume_boot0`), restore
the I2C pad/latch, re-init the thermal sensor, re-read voltage and clocks.

## 8. Safety rules

* Every MMIO access is bounds-checked against BAR0; an out-of-range access
  latches `mmio_fault` + `hw_fault` and returns no data.
* PLL lock polling is bounded (2 ms); a PLL that does not lock is reported,
  never waited on.
* Hardware readback after the fuse-window enable and the sensor setup
  (`0x02000c` is not read back).
* A latched `hw_fault` closes the write gate permanently (`-EHWPOISON`) until
  the module is reloaded.
* State-changing writes (clock/voltage/fan) are disabled by default and do
  not exist in this release.  The write gate does not apply to the
  read-support writes in section 1.1 - they are part of the read path.
* Resume re-validates `NV_PMC_BOOT_0`, then re-initialises the sensor and
  re-reads clocks/voltage.

## 9. What changed vs 1.0.1

* new: HAL (`nv_hw.c`) with one operation table for all register access;
* new: PERF/P-state parser (`pstate.c`), clock monitor (`clk.c`), voltage
  monitor (`voltbios.c` + `volt.c`), thermal monitor (`therm.c`);
* new: 11 read-only sysfs attributes (`sysfs.c`) attached through
  `driver.dev_groups`;
* new module parameters: `hw_write_enable`, `therm_sensor_enable`,
  `therm_warn_c`, `therm_max_c`;
* new safety rules: BAR0 bounds check, bounded PLL poll, readback, latched
  `hw_fault`, write gate, `NV_PMC_BOOT_0` re-validation on resume;
* unchanged from 1.0.1: `vbios.c`, `gpio.c`, `i2c.c`, the PCI ids and the
  VBIOS/DCB/GPIO/I2C decoding behaviour.

## 10. Verification status

* **Host tests**: `WERROR=1 make test` passes — Phase 3 (VBIOS/DCB/GPIO/I2C,
  105 checks), Phase 4/5a (HAL, PERF, clock/voltage/thermal monitors, gated
  Phase 4b writes, Phase 5a auto governor, sysfs, write gate, readback, bounds
  check, 639 checks), real GT 430 VBIOS dump tests (`tests/test_gt430_vbios.c`
  against `gt430_vbios.rom`, 121 checks), and `tests/check_docs.sh`.
* **Kernel module build**: `make` builds `build/nv_fermi_drv.ko` cleanly with
  zero warnings on Linux 7.3 (`arch1`), keeping the repository root free of
  build artifacts.
* **Real hardware**: full Phase 4a monitor-only validation completed on a
  physical GeForce GT 430 (`10de:0de1`, GF108 `0x0c1080a1`, `0000:05:00.0`,
  Linux 7.3.11-arch1-2) without `nouveau`. All 11 sysfs attributes match
  `nouveau` / `lm_sensors` 1-to-1: `temp_c=37`, `core_khz=405000`,
  `gpc_khz=810000`, `mem_khz=324000`, `voltage` VID `1` -> `900000 uV`
  (`880..1080 mV`), `pstate_table` (`P3`/`P7`/`P15`), `fan_table` PWM
  (`35..100%`, `2500 Hz`), `hw_fault=none`. VBIOS (`60928` bytes) is read
  directly from `NV_PROM` (`0x300000`), with `PRAMIN` (`0x700000`), legacy
  `0xC0000` shadow, and `pci_map_rom()` as fallbacks. See
  [docs/HARDWARE_GT430.md](docs/HARDWARE_GT430.md) for full logs and tables.

* **Phase 4b (complete)**: gated PWM fan control (`nv_hw_ops.set_fan` /
  `fan_duty_percent` `0644`), gated GPIO VID voltage control
  (`nv_hw_ops.set_voltage` / `voltage_target_uv` `0644`, `udelay(195)` settle,
  open-drain dir/out readback), gated P-state & clock switching
  (`nv_hw_ops.set_clock` / `pstate_target` `0644`, strict voltage-before-rise /
  clocks-before-fall ordering, `ENB_LCKDET=0`, two-step MCLK, GF108 forbidden
  register guard, boot restore on suspend/remove), and PPWR hardware busyness
  counters (`pmu.c`: `0x10a504..0x10a54c`, `gpu_busy_percent`,
  `gpu_busy_detail`).
* **Phase 5a (complete)**: in-kernel dynamic P-state and fan-curve auto
  governor (`gov.c`, 150 ms `delayed_work` under `mon_lock`, gated by
  `gov_enable=1` + `hw_write_enable=1`, fast up-step / 8-tick hysteresis
  down-step, piecewise-linear fan curve with 3 °C dead band, hard thermal
  override at `therm_max_c` or sensor error, manual override on sysfs writes,
  `governor_mode` `0644`, `governor_status` `0444`, clean
  `cancel_delayed_work_sync()` before restore/unmap on suspend/remove).
* **Phase 5b (complete)**: DRM/KMS pipeline (`drm.c`, `/dev/dri/cardN`,
  `DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC`, `DRM_GEM_SHMEM_DRIVER_OPS`
  Dumb Buffers, `DRM_FBDEV_SHMEM_DRIVER_OPS` + `drm_client_setup_with_fourcc`
  for `fbcon`, aperture handoff from `simple-framebuffer`, 2 atomic CRTCs +
  `XRGB8888` primary planes blitting damaged rects into linear `BAR1` VRAM),
  DCB 0x40 display/connector parser (`disp.c`: `DVI-I`, `HDMI-A`, `VGA`),
  reliable 1-byte DDC EEPROM detection + `drm_edid_read_ddc`, and clean-room
  GF108 `VPLL` / `DAC` / `SOR` programming with boot register save/restore.

## 11. Build, install, test

```
make                                  # kernel module (needs kernel headers)
sudo make load                       # insmod
sudo make unload                     # rmmod
sudo make install                    # modules_install + copy + depmod
make test                            # host tests (no kernel headers, no GPU)
WERROR=1 sh tests/run_host_tests.sh  # CI: warnings are errors
```

DKMS: `dkms.conf` is provided (`PACKAGE_VERSION="1.0.2"`).
`tests/check_docs.sh` (run at the end of the host test script) verifies that
this README lists every sysfs attribute and every module parameter the
driver exposes.

## 12. Limitations

* No clock, voltage, fan or P-state control - monitor only.
* Fan control is not implemented; the fan table is decoded and reported only.
* Voltage is the commanded value from the VBIOS table, not a measurement.
* `therm_warn_c` / `therm_max_c` are monitor thresholds, not hardware limits.
* The thermal monitor is unavailable when fuse `0x1a8` is not 1 or when
  `therm_sensor_enable=0`.
* A latched `hw_fault` requires a module reload.

## Documentation

* `docs/PHASE3.md` - Phase 3 VBIOS/DCB/GPIO/I2C bring-up notes.
* `docs/PHASE4.md` - what 1.0.2 adds, register map and limits.
* `docs/HARDWARE_GT430.md` - real GF108 / GT 430 validation report, tables and logs.

## License

GPL-2.0 (`LICENSE`).

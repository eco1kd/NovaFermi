# NovaFermi 1.0.2 (GF108: GeForce GT 430 / GT 630)

Out-of-tree Linux driver for NVIDIA Fermi GF108 boards, built on the 1.0.1
tree.  1.0.2 adds a hardware abstraction layer, VBIOS PERF/P-state parsing,
clock/voltage/thermal monitors and a read-only sysfs interface.

## Scope of "read-only" in 1.0.2

1.0.2 never changes the GPU's operating state: it does not program clocks
(PLL, dividers, source select), does not write the voltage regulator (VID
GPIO outputs, PWM duty), does not drive the fan and does not switch
P-states.  The HAL has no `set_clock`/`set_voltage`/`set_fan` callback, the
write gate (`hw_write_enable`) defaults to 0, and sysfs has no `store()` at
all.

1.0.2 is **not write-free on MMIO**.  Some things cannot be read without
first writing a register.  These are *read-support* writes: they open a
fuse window, select a fuse word, enable the temperature sensor, or toggle an
I2C line.  They never change a clock, a voltage or the fan.

### MMIO writes that exist in 1.0.2 (complete list)

| Code | Registers | Purpose | When | Gated by |
|---|---|---|---|---|
| `therm.c` `nv_fermi_fuse_read()` | `0x022400` (enable bit 0x800), `0x021000` (select bit 0); both restored to their previous values | open the fuse window, select one fuse word, read it, restore | fuse `0x1cc` (speedo) during voltage init; fuse `0x1a8` (sensor present) during thermal init | always - a fuse cannot be read otherwise |
| `therm.c` `nv_fermi_therm_init()` | `0x020008` (mask `0x80008000` -> `0x80000000`), `0x02000c` (mask `0x80000003` -> 0) | one-time GF108 temperature sensor setup | probe and resume | `therm_sensor_enable=1` (default) |
| `i2c.c` (from 1.0.1) | `0x00e138 + drive*0x18` | bit-banged I2C data latch (SCL/SDA) | every I2C transfer; idle level at init/resume | `i2c_enable=1` (default) |
| `i2c.c` (from 1.0.1) | `0x00e500 + share*0x50` | shared/hybrid pad mux switched to I2C mode | bus creation, resume | only for CCB entries with `share != 0xff` |

Note: the fuse-window write happens on every probe even when
`therm_sensor_enable=0` (the fuse has to be opened before it can be read).
`therm_sensor_enable=0` skips only the `0x020008`/`0x02000c` sensor setup.

### Registers 1.0.2 never writes

* clock controller: `0x137000..` (engine PLLs, source select, dividers),
  `0x132000` (memory PLL), `0x00e800`/`0x00e820` (SPPLL0/1),
  `0x137300`/`0x137310`/`0x1373f0` (memory clock path)
* voltage: VID GPIO outputs (the GPIO bank `0x00e104`/`0x00e108`/`0x00e280`/
  `0x00e284` is only read), PWM duty/divider `0x00e114`/`0x00e118`,
  PWM control `0x00e100`/`0x00e28c`
* fan: fan PWM and tachometer registers
* P-state / power-state / PMC registers

### Readback of the read-support writes

* fuse window: after setting enable bit `0x800` in `0x022400` the register is
  read back; a mismatch aborts the fuse read with `-EIO` and no value is
  returned.
* sensor setup: after `mdelay(20)` bit 31 of `0x020008` is read back; a
  mismatch leaves the thermal monitor "not ready" (`-EIO`) instead of reading
  a sensor that did not enable.
* `0x02000c` is written with a mask-clear and is **not** read back.

## What is in 1.0.2

| Area | Files | Notes |
|---|---|---|
| PCI glue | `core.c` | probe/remove, suspend/resume, `dev_groups` sysfs, `hw_write_enable` module parameter (default 0) |
| HAL | `nv_hw.c`, `nv_fermi_drv.h` | one operation table for all register/hardware access; read-only GF108 table; `set_clock`/`set_voltage`/`set_fan` are NULL |
| VBIOS/DCB/GPIO/I2C (1.0.1) | `vbios.c`, `gpio.c`, `i2c.c` | unchanged from 1.0.1 |
| PERF/P-state parser | `pstate.c` | PERF 0x40 (and 0x25/0x30/0x35), core/memory/other clocks, voltage reference, PCIe link code |
| Clock monitor | `clk.c` | core/GPC/memory kHz, SPPLL0/1, per-engine PLL/divider status, bounded PLL lock poll |
| Voltage monitor | `voltbios.c`, `volt.c` | vmap + voltage table parsing, VID/PWM -> uV, capability discovery; no voltage writes |
| Thermal monitor | `therm.c` | fuse check, sensor setup with readback, temperature, state (ok/warn/critical/error), read-only fan table decode; no fan control |
| sysfs | `sysfs.c` | 11 read-only (0444) attributes |

## sysfs attributes (under the PCI device)

```
clocks            live core/GPC/memory clocks, crystal, SPPLLs
clock_status      per-engine path/source/PLL enable/lock/divider, memory clock path
pstate_table      decoded PERF table with resolved uV range
voltage           current VID lines and the commanded voltage
voltage_table     decoded VBIOS voltage table + vmap
voltage_caps      voltage capability discovery
temp_c            last sensor reading
thermal_status    sensor state, reading, thresholds, error counters
fan_table         decoded VBIOS fan table (reported only)
hw_fault          latched critical hardware fault, if any
hw_write_enable   hardware write gate (always 0 in 1.0.2)
```

All of them are `0444`: there is no `store()` in the driver, so sysfs cannot
write a register.  The sysfs show functions do call the monitor code, so
reading `temp_c` / `thermal_status` triggers a sensor read (no new writes);
`clocks` / `clock_status` only read registers.

## Module parameters

```
hw_write_enable=0     (0444) write gate for state-changing operations,
                             default closed.  1.0.2 has no write path behind
                             it: even with 1 the calls return -EOPNOTSUPP.
                             Does NOT gate the read-support writes above.
therm_sensor_enable=1 (0444) allow the thermal sensor setup writes
                             (0x020008/0x02000c).  0 skips them; the fuse
                             window read of 0x1a8 still happens.
therm_warn_c=80       (0444) monitor threshold for thermal_status "warn"
therm_max_c=95        (0444) monitor threshold for thermal_status "critical"
i2c_enable=1          (0444) bit-banged I2C engine (1.0.1)
i2c_probe=0           (0444) read EDID at 0x50 on every bus at probe (1.0.1)
dump_tables=0         (0444) print raw BIT/DCB/CCB/GPIO tables at probe (1.0.1)
```

`therm_warn_c` / `therm_max_c` are monitor thresholds, not hardware limits.

## Safety rules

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
  read-support writes listed above - they are part of the read path.
* Resume re-validates `NV_PMC_BOOT_0`, then re-initialises the sensor and
  re-reads clocks/voltage.

## Verification status

* **Host tests**: `WERROR=1 sh tests/run_host_tests.sh` passes - Phase 3
  (VBIOS/DCB/GPIO/I2C) and Phase 4 (HAL, PERF, clock/voltage/thermal
  monitors, sysfs, write gate, readback, bounds check; 271 checks).
  They run against synthetic register windows and synthetic VBIOS images
  with stub kernel headers.
* **Kernel module build**: `make` was not run in the environment where this
  tree was prepared (no kernel headers there); build it on the target system.
* **Real hardware**: not tested on a real GF108 card.  Register offsets,
  PLL/divider formulas, fuse addresses, sensor registers and VBIOS table
  layouts come from the Nouveau GF108 code paths and the VBIOS structure
  definitions; they have only been exercised against synthetic data.  Treat
  values reported on real hardware as unverified until compared with a
  known-good source (Nouveau / nvidia-settings / VBIOS dump).

## Build and test

```
make                 # kernel module (needs kernel headers)
make test            # host tests (no kernel headers, no GPU)
WERROR=1 sh tests/run_host_tests.sh
```

## Documentation

* `docs/PHASE4.md` - what 1.0.2 adds, register map and limits.

## License

GPL-2.0 (`LICENSE`).

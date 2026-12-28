# NovaFermi 1.0.2 - Phase 4 (read-only monitor layer)

1.0.2 is built on 1.0.1 (PCI glue, VBIOS/DCB/GPIO decoding, bit-banged I2C)
and adds the Phase 4 monitor layer.  Nothing in 1.0.2 changes clocks,
voltages, fan speed or P-states.

## 0. What "read-only" means

Read-only refers to the GPU's operating state (clock, voltage, fan,
P-state): the HAL has no write callback for them, `hw_write_enable` defaults
to 0 and sysfs has no `store()`.

The driver is not write-free on MMIO.  The complete list of MMIO writes:

| Code | Registers | Purpose | When | Gated by |
|---|---|---|---|---|
| `therm.c` `nv_fermi_fuse_read()` | `0x022400` (bit 0x800), `0x021000` (bit 0), restored | open fuse window, select fuse, read, restore | fuse `0x1cc` (speedo), fuse `0x1a8` (sensor) | always |
| `therm.c` `nv_fermi_therm_init()` | `0x020008` (mask `0x80008000` -> `0x80000000`), `0x02000c` (mask `0x80000003` -> 0) | one-time sensor setup | probe, resume | `therm_sensor_enable=1` |
| `i2c.c` | `0x00e138 + drive*0x18` | I2C data latch | every I2C transfer, init/resume | `i2c_enable=1` |
| `i2c.c` | `0x00e500 + share*0x50` | shared pad mux -> I2C | bus creation, resume | only `share != 0xff` |

The fuse-window write happens even with `therm_sensor_enable=0` (the fuse has
to be opened to read it).  Readback covers the fuse enable bit and bit 31 of
`0x020008`; `0x02000c` is not read back.  Never written: clock controller
(`0x137000..`, `0x132000`, `0x00e800`/`0x00e820`, `0x137300/0x137310/0x1373f0`),
VID GPIO outputs, PWM voltage registers (`0x00e114`/`0x00e118`,
`0x00e100`/`0x00e28c`), fan PWM/tachometer, PMC/P-state registers.

Verification status: host tests pass with `WERROR=1` (synthetic registers and
VBIOS images only); the kernel module was not built in the preparation
environment; no test on a real GF108 card has been done.

## 1. Hardware abstraction layer (`nv_hw.c`, `nv_fermi_drv.h`)

`struct nv_hw_ops` is the only path to hardware.  `nv_rd32()`/`nv_wr32()`/
`nv_mask32()` dispatch to `read32`/`write32`/`mask32` of the active table;
there is no direct-ioread fallback, so a missing callback is a capability
error (`-EOPNOTSUPP`).

The GF108 table implements the read operations (clocks, clock status,
voltage, temperature, thermal status, capabilities) and the register
accessors (needed by the I2C engine and the sensor's read-support writes).
`set_clock`, `set_voltage` and `set_fan` are `NULL`.

## 2. PERF / P-state parser (`pstate.c`)

* BIT token `'P'` -> PERF table pointer.
* PERF 0x40: entry = P-state id, voltage reference (vmap index), PCIe link
  code, sub-entries (u16 `(raw & 0x3fff) * 1000` kHz).
* Sub-entry -> domain: 0 hubk06, 1 hubk01, 2 copy, 3 core (GPC), 4 rop,
  5 memory, 6 vdec, 0x0a pmu, 0x0b hubk07.
* PERF 4.0 has no fan byte; `has_fan_mode` is false and the fan policy comes
  from the separate VBIOS fan table.
* Older layouts 0x25/0x30/0x35 are also decoded (they carry fan mode and the
  voltage byte inside the entry).

## 3. Clock monitor (`clk.c`)

Registers (GF100/GF108 clock controller):

```
0x137000 + idx*0x20  engine PLL ctrl (bit0 enable, bit17 lock) / coef (P<<16|N<<8|M)
0x137100             engine clock source select (bit idx: 0 divider, 1 PLL)
0x137160 + idx*4     divider source (0 crystal, 2 100 MHz, 3 VCO, bit8 SPPLL1)
0x1371d0 + idx*4     divider path input divider
0x137250 + idx*4     final divider (bits 0..5 divider path, 8..13 PLL path, bit31 enable)
0x137300 / 0x137310  memory divider path source / divider
0x132000 / 0x132004  memory PLL ctrl / coef
0x1373f0 bit1        memory clock source (0 divider, 1 MPLL)
0x00e800 / 0x00e820  SPPLL0 / SPPLL1
```

The monitor reads core/GPC, memory and every engine domain and reports the
path (divider/PLL), source, PLL index, PLL enable/lock, effective divider
and raw register values.  An enabled PLL that does not report lock is polled
for at most 2 ms (`NV_CLK_PLL_LOCK_TIMEOUT_US`) and then flagged as
`pll_lock_timeout`; the read never hangs.

## 4. Voltage monitor (`voltbios.c`, `volt.c`)

* vmap versions 0x10/0x20 (mode 0/1 formulas need speedo/temperature; a
  missing value leaves the entry unresolved, nothing is guessed).
* Voltage tables 0x12/0x20/0x30/0x40/0x50, GPIO (VID) or PWM.
* `nv_fermi_voltage_resolve_range()` turns a PERF voltage reference into a
  uV value and range; `nv_fermi_volt_table_lookup_uv()` maps a VID to uV.
* `nv_fermi_volt_init()` reads the speedo fuse (0x1cc), resolves every
  P-state, runs capability discovery and, for PWM regulators, computes the
  read-only PWM view (duty registers 0x00e114/0x00e118).
* `nv_fermi_voltage_get_uv()` returns the *commanded* voltage derived from
  the VID pins (or PWM duty) and the VBIOS table - not a hardware
  measurement.
* No voltage write exists in this release.

## 5. Thermal monitor (`therm.c`)

* Fuse 0x1a8 must read 1 (sensor fused in); fuse read uses the
  0x021000/0x021100/0x022400 window with a readback-verified enable bit.
* Sensor setup: 0x20008 mask 0x80008000 -> 0x80000000; 0x2000c mask
  0x80000003 -> 0; mdelay(20); then readback of 0x20008 bit31.  These are
  the only sensor writes; `therm_sensor_enable=0` skips them (the fuse
  window read of 0x1a8 still happens).
* Temperature: 0x20400; a value above 200 C is rejected (`-ERANGE`) and
  counted as an error.
* `nv_fermi_therm_status()` reports fused/ready/valid, reading, state
  (ok/warn/critical/error), thresholds, read and error counters.
* Fan table (BIT 'P' v2 + 0x58, version 0x10): type, duty range, PWM
  frequency.  Reported only - fan control is not implemented.

## 6. Safety

* MMIO bounds check on every access; out-of-range access latches
  `mmio_fault` and `hw_fault` (`mmio_out_of_bounds`).
* Bounded PLL lock polling.
* Hardware readback after the read-support writes.
* `hw_fault` closes the write gate: `-EHWPOISON` until module reload.
* The write gate covers state-changing operations only; the read-support
  writes (fuse window, sensor setup, I2C pad/latch) are part of the read
  path and are not gated by it.
* `hw_write_enable` defaults to 0 (`-EPERM`); with the gate open the write
  calls still return `-EOPNOTSUPP` because no callback exists.
* `mem_reclock_enable` defaults to 0: P-state switches (Phase 4b) change the
  voltage and the core clock only; MCLK and the memory PLL/mux registers
  (`0x132000`, `0x1373f0`, ...) are not touched, and a direct memory
  `set_clock` returns `-EOPNOTSUPP`.  Retuning MCLK without DDR3 self-refresh
  (Falcon fexec) and the PDISP ISO pause causes screen artifacts.  With
  `mem_reclock_enable=1` the full `VOLT -> CORE -> MEM` / `MEM -> CORE -> VOLT`
  order is used (experimental).
* Suspend: save state, D3hot.  Resume: D0, restore state, re-validate
  `NV_PMC_BOOT_0` (0xffffffff or non-GF108 latches `resume_boot0`), re-init
  the sensor, re-read voltage and clocks.

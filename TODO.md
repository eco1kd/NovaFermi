# NovaFermi Roadmap (`TODO.md`)

Current version: **1.0.2** (`main`, Phase 4a — read-only monitor layer for NVIDIA GF108).

## Completed

### Phase 1–3 (`v1.0.1`) — Core, VBIOS & I2C
- [x] PCI driver glue for GF108 (`10de:0de1`, `10de:0f00`), BAR0 MMIO mapping, chipset validation, suspend/resume (`core.c`).
- [x] VBIOS ROM reader, BIT token directory parser, signature-verified DCB parser (`vbios.c`).
- [x] DCB GPIO table parser & read-only GPIO/VID line sensing (`gpio.c`).
- [x] CCB/I2C table parser, G94 shared-pad mux handling, bit-banged I2C engine registered with kernel `i2c_adapter`, optional EDID read (`i2c.c`).
- [x] Host test harness without GPU/kernel headers (`tests/test_phase3.c`).

### Phase 4a (`v1.0.2`) — Read-Only Monitor Layer
- [x] Hardware Abstraction Layer (`nv_hw.c`): `nv_hw_ops`, BAR0 bounds checking, readback helper, latched `hw_fault`, and closed write gate (`hw_write_enable=0`).
- [x] VBIOS PERF / P-state parser (`pstate.c`).
- [x] Read-only clock monitor for SPPLL0/1, core/GPC, memory, and engine domains with bounded PLL lock checks (`clk.c`).
- [x] VBIOS vmap (`0x10`/`0x20`) & voltage table (`0x12`..`0x50`) parser + VID/PWM voltage monitor (`voltbios.c`, `volt.c`).
- [x] GF108 thermal monitor (fuse `0x1a8` check, sensor setup, plausibility checks) & read-only VBIOS fan table decoder (`therm.c`).
- [x] 11 read-only (`0444`) sysfs telemetry attributes (`sysfs.c`).
- [x] Phase 4 host tests passing with `WERROR=1` (`tests/test_phase4.c`).

## Current / Next — Hardware Validation (Physical GT 430)

- [ ] Build and load `v1.0.2` (`nv_fermi_drv.ko`) on a physical GF108 (GT 430) in monitor-only mode (`hw_write_enable=0`).
- [ ] Capture full `dmesg` logs (probe, suspend, resume) and raw VBIOS/table dumps (`dump_tables=1`).
- [ ] Cross-check all 11 sysfs attributes against reference tools (Nouveau / `sensors` / VBIOS):
  - `clocks`, `clock_status`, `pstate_table`
  - `voltage`, `voltage_table`, `voltage_caps`
  - `temp_c`, `thermal_status`, `fan_table`
  - `hw_fault`, `hw_write_enable`
- [ ] Verify edge-case module parameters on hardware (`therm_sensor_enable=0`, `i2c_probe=1`).

## Planned

### Phase 4b — Controlled Power & Clock Management (`hw_write_enable=1`)
- [ ] Implement safe core/GPC clock switching via `nv_hw_ops.set_clock` with bounded PLL lock wait, readback verification, and rollback.
- [ ] Implement safe voltage switching (GPIO VID / PWM) via `nv_hw_ops.set_voltage` strictly within VBIOS-verified uV bounds.
- [ ] Implement safe two-step DDR3 memory clock switching after RAM/timing compatibility verification.
- [ ] Implement thermal-aware fan control (`nv_hw_ops.set_fan`) backed by the decoded VBIOS fan table.

### Phase 5 — Governor & Display
- [ ] Dynamic P-state / thermal governor (load & temperature-driven transitions with thermal throttling).
- [ ] Basic DRM/KMS bring-up (modesetting foundation for GF108).

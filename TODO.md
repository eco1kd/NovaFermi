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

### Phase 4a Hardware Validation (Physical GT 430) — Completed
- [x] Built and loaded `v1.0.2` (`build/nv_fermi_drv.ko`) on physical GF108 GT 430 (`10de:0de1`, `0000:05:00.0`, Linux 7.3.11) in monitor-only mode (`hw_write_enable=0`, no `nouveau`).
- [x] Verified full `60928`-byte VBIOS read via `NV_PROM` (`0x300000`), fuses (`0x1a8=1`, speedo `0x5e8`), 8 I2C buses (`i2c-1..8`), and sparse `0x30` GPIO VID voltage monitoring.
- [x] Cross-checked all 11 sysfs attributes 1-to-1 against `nouveau` / `lm_sensors` (`temp_c=37`, `core_khz=405000`, `gpc_khz=810000`, `mem_khz=324000`, `voltage` VID 1 -> `900000 uV`, `P3`/`P7`/`P15`, PWM fan `35..100%` @ `2500 Hz`, `hw_fault=none`).
- [x] Documented real hardware bench and outputs in `docs/HARDWARE_GT430.md` and added `tests/test_gt430_vbios.c`.

## Current / Next — Phase 4b (Controlled Power & Clock Management, `hw_write_enable=1`)

- [x] Implement thermal-aware fan PWM control (`nv_hw_ops.set_fan`, `fan_duty_percent` `0644` behind `hw_write_enable=1`, `min_duty` clamp, 2 ms bit-31 poll, readback, rollback + `hw_fault`, restore on suspend/remove).
- [x] Implement PPWR hardware busyness counters (`pmu.c`, 5-slot `0x10a504..0x10a54c`, 31-bit wrap-around deltas, `gpu_busy_percent`, `gpu_busy_detail`).
- [x] Implement safe voltage switching (GPIO VID) via `nv_hw_ops.set_voltage` and `voltage_target_uv` (`0644` behind `hw_write_enable=1`, exact VBIOS table points only, `udelay(195)` settle, open-drain dir/out readback, rollback + `hw_fault`, restore on suspend/remove).
- [x] Implement safe core/GPC & two-step DDR3 memory clock switching and VBIOS P-state switching (`nv_hw_ops.set_clock`, `pstate_target` `0644`, strict rise/fall voltage-clock ordering, `ENB_LCKDET=0`, GF108 forbidden-register guard, boot restore on suspend/remove). MCLK retuning is gated by `mem_reclock_enable` (default 0).
- [ ] DDR3 self-refresh (Falcon fexec `0x10f090`/`0x10f210`) + PDISP ISO pause (`0x611200`) so `mem_reclock_enable` can become the default.
- [ ] Validate Phase 4b (`fan_duty_percent`, `voltage_target_uv`, `pstate_target`, `gpu_busy_percent`) on physical GT 430 with `hw_write_enable=1`.

## Planned — Phase 5 (Governor & Display)
- [ ] Dynamic P-state / thermal governor (load & temperature-driven transitions with thermal throttling).
- [ ] Basic DRM/KMS bring-up (modesetting foundation for GF108).

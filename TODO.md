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

## Completed — Phase 4b (Controlled Power & Clock Management, hw_write_enable=1)

- [x] Implement thermal-aware fan PWM control (`nv_hw_ops.set_fan`, `fan_duty_percent` `0644` behind `hw_write_enable=1`, `min_duty` clamp, 2 ms bit-31 poll, readback, rollback + `hw_fault`, restore on suspend/remove).
- [x] Implement PPWR hardware busyness counters (`pmu.c`, 5-slot `0x10a504..0x10a54c`, 31-bit wrap-around deltas, `gpu_busy_percent`, `gpu_busy_detail`).
- [x] Implement safe voltage switching (GPIO VID) via `nv_hw_ops.set_voltage` and `voltage_target_uv` (`0644` behind `hw_write_enable=1`, exact VBIOS table points only, `udelay(195)` settle, open-drain dir/out readback, rollback + `hw_fault`, restore on suspend/remove).
- [x] Implement safe core/GPC & two-step DDR3 memory clock switching and VBIOS P-state switching (`nv_hw_ops.set_clock`, `pstate_target` `0644`, strict rise/fall voltage-clock ordering, `ENB_LCKDET=0`, GF108 forbidden-register guard, boot restore on suspend/remove). MCLK retuning is gated by `mem_reclock_enable` (default 0).
- [x] Validate Phase 4b (`fan_duty_percent`, `voltage_target_uv`, `pstate_target`, `gpu_busy_percent`) on physical GT 430 with `hw_write_enable=1`.

## Completed — Phase 5 (Governor & Basic DRM/KMS Display)
- [x] Implement in-kernel dynamic P-state and thermal fan governor (`gov.c`, 150 ms `delayed_work` polling `PPWR` `gpu_busy_percent` and `temp_c` with hysteresis, `governor_mode` `0644` / `governor_status` `0444` / `gov_enable=1`, manual override, gated by `hw_write_enable=1` + hard thermal override).
- [x] Register `DRM` device (`/dev/dri/cardN`, `drm.c`) with `DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC`, `Dumb Buffers` (`DRM_GEM_SHMEM_DRIVER_OPS`), `fbdev`/`fbcon` (`DRM_FBDEV_SHMEM_DRIVER_OPS` + `drm_client_setup_with_fourcc`), and `simple-framebuffer` aperture handoff.
- [x] Parse DCB 0x40 display outputs & connector table (`disp.c`: `DVI-I` / `HDMI-A` / `VGA`) and implement `drm_connector` + 1-byte DDC EEPROM detection + `drm_edid_read_ddc` over `nv_fermi_i2c_0..7` adapters.
- [x] Implement `BAR1` linear VRAM scanout blit (`XRGB8888`, `FB_DAMAGE_CLIPS`), GF108 fractional `VPLL` (`0x614100+`, `ENB_LCKDET=0`), `DAC`/`SOR` enable, and PDISP boot state save/restore.
- [x] Validate Phase 5 on physical GT 430 (`fbcon` console and `X11` `modesetting` desktop output at native monitor resolution).

## Current / Next — Phase 6 (VRAM Manager, GPU MMU & DRM GEM)
- [ ] Detect DDR3 VRAM capacity and configure `BAR1` / `BAR2` (`PRAMIN`) access windows with bounds validation.
- [ ] Implement `VRAM` range/buddy allocator with host unit tests.
- [ ] Initialize GF108 `GPU MMU` page tables in `PRAMIN` and virtual address mapping.
- [ ] Implement `DRM GEM` object lifecycle (`gem_create`, `mmap`, `PRIME` / `DMA-BUF` export & import).

### Phase 7 — Hardware IRQ (MSI), PFIFO & 2D Engine (`NVC0_2D`, `0x902d`)
- [ ] Register PCIe `MSI` / `NV_PMC_INTR_0` interrupt handler with storm protection.
- [ ] Bring up `PFIFO` command submission channels (`USERD`, ring `pushbuf`, `GET`/`PUT` pointers, semaphore fences).
- [ ] Initialize `NVC0_2D` (`0x902d`) engine for hardware-accelerated blits and solid fills in X11.

### Phase 8 — DDR3 Memory Reclocking (`Falcon fexec` + `PDISP ISO Pause`)
- [ ] Parse VBIOS DDR3 timing/strap tables (clean-room method).
- [ ] Execute atomic `Falcon` (`PPWR`) memory transition scripts wrapped in `PDISP` ISO pause (`0x611200`) and DDR3 self-refresh (`0x10f090`/`0x10f210`).
- [ ] Enable `mem_reclock_enable=1` by default for glitch-free `135 <-> 324 <-> 535 MHz` memory scaling.

### Phase 9 — 3D Engine (`PGRAPH` / `NVC0_3D`, `0x9097`) & Mesa Integration
- [ ] Initialize `PGRAPH` (`GPC`/`TPC` units on `GF108`) and context switching microcode.
- [ ] Support `NVC0_3D` (`0x9097`) command streams, shaders, and render targets.
- [ ] Wire userspace rendering `ioctl`s to `Mesa` (`nvc0` / `NVK`) for hardware-accelerated OpenGL/Vulkan and Wayland compositors.

### Phase 10 — In-Kernel Governor, Video Decode (`VP4`) & `v2.0` Release
- [ ] Finalize autonomous in-kernel dynamic P-state governor (`P3 <-> P7 <-> P15`) and thermal fan curve with hysteresis driven by `PPWR` (`0x10a504..0x10a54c`) and `PTHERM`.
- [ ] Add `VP4` / `MSPDEC` hardware video decode support (`VA-API` / `VDPAU`).
- [ ] Expand PCI ID support across Fermi (`GF106`, `GF116`, `GF119`, `GF100`/`GF114`) and package `DKMS v2.0`.
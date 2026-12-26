# NovaFermi Agent Guidelines

Strict rules for AI agents modifying the NovaFermi Linux kernel driver (`v1.0.2`, `main`).

## Architecture & Hardware
- **Target GPU**: NVIDIA Fermi **GF108** (`NV_CHIPSET_GF108` = `0xC1`) only:
  - `10de:0de1` (GeForce GT 430)
  - `10de:0f00` (GeForce GT 630, GF108 variant)
- **Do not break verified GT 430 VBIOS offsets**:
  - DCB pointer at fixed VBIOS offset `0x36` (BIT `'i'` is fallback-only and must pass `NV_DCB_SIGNATURE` validation).
  - GPIO table pointer at DCB header offset `+0x0a` (`p[10..11]`).
- **VBIOS & build layout**:
  - VBIOS read order: primary `NV_PROM` (`0x300000`), fallbacks `PRAMIN` (`0x700000` via `0x001700`), legacy `0xC0000` shadow, and `pci_map_rom()`.
  - Kernel build artifacts are emitted into `build/` (`build/nv_fermi_drv.ko`), keeping the repo root clean.
- **Module layout**: `core.c` (PCI/PM), `nv_hw.c` (HAL), `vbios.c`/`gpio.c`/`i2c.c` (VBIOS/DCB/GPIO/I2C), `pstate.c` (PERF), `clk.c`/`voltbios.c`/`volt.c`/`therm.c` (monitors), `sysfs.c` (read-only telemetry).

## Hardware References & Clean-Room Rules
- **Mandatory reference check**: Before writing or changing GPU register code (PLL, clocks, voltage, fan PWM, memory timings, load counters, display), first verify GF108 (`0xC1`) register addresses and bitmasks against the local reference repo `../nouveau-dkms`:
  - `../nouveau-dkms/docs/MEMORY_RECLOCK_TRIAGE.md`
  - `../nouveau-dkms/docs/RECLOCKING_NOTES.md`
  - `../nouveau-dkms/docs/TODO.md`
  - Relevant patches in `../nouveau-dkms/patches/`
- **Clean-room implementation**: Extract only register addresses, bitmasks, formulas, and operation ordering from `../nouveau-dkms` (GPL-2.0). Implement cleanly in NovaFermi via `nv_hw_ops` (`nv_rd32`/`nv_wr32`/`nv_mask32`) — never copy monolithic `nvkm` structs.
- **GF108 (`0xC1`) hardware invariants**:
  - **Forbidden registers**: never touch `0x10fe20`, `0x10fe24`, `0x132020`, `0x132024`, or `0x10f918..0x10f96c`.
  - **Display hub**: never modify display hub clocks (`hubk01`, `hubk06`, `hubk07`).
  - **PLL lock**: never leave `ENB_LCKDET` (`0x10`) set on `0x137000 + idx*0x20` after PLL lock — it must stay `0`, otherwise the PLL drops to ~25 MHz bypass / hangs PGRAPH.
  - **Memory reclock ordering**: always wrap `MCLK` transitions inside `XBAR` transitions (`XBAR` outside `MCLK`).
  - **Voltage settling**: wait `udelay(195)` after changing GPIO VID lines (`5`, `6`, `7`).
  - **Fan PWM read**: always mask `0x00e118` with `& 0x7fffffff`.

## Ring 0 Safety Rules
- **Write gate default**: `hw_write_enable` MUST default to `0` (disabled). Never enable state-changing hardware writes by default.
- **HAL-only MMIO**: All register access MUST go through `struct nv_hw_ops` (`nv_rd32`, `nv_wr32`, `nv_mask32`). Never add direct `ioread32`/`iowrite32` calls outside `nv_hw.c`.
- **Bounds, readback, rollback**: Every new MMIO write MUST:
  1. Check BAR0 bounds via `nv_bar0_range_ok()`.
  2. Verify the write with `nv_hal_readback()`.
  3. Implement rollback or safe failure handling, latching `hw_fault` (`nv_fermi_hw_fault_set()`) on critical failure.
- **Memory safety**: Never change DDR3 memory timings or memory clock frequency without verified RAM/VBIOS compatibility and a safe two-step transition sequence.
- **No unbounded waits**: All hardware polling (PLL lock, I2C, readback) must have strict timeouts.

## Logging
- Never place unconditional `pr_info()`, `pr_warn()`, or `pr_err()` inside polling loops, bit-bang loops, or frequent sysfs `show()` paths.
- Use `pr_*_ratelimited()` or `pr_*_once()` for recurring or error-path diagnostics to avoid flooding `journald`/`dmesg`.

## Build & Verification
Before every commit:
1. Run host unit tests with warnings-as-errors:
   ```sh
   WERROR=1 make test
   ```
2. Build the kernel module if `linux-headers` are available, then clean `build/`:
   ```sh
   make && make clean
   ```
3. Verify documentation consistency (`README.md` vs code):
   ```sh
   sh tests/check_docs.sh
   ```

## Git Hygiene
- **Never** add `Co-Authored-By` trailers to commit messages.
- **Never** commit build artifacts (`*.o`, `*.ko`, `*.mod*`, `Module.symvers`, `modules.order`, `.*.cmd`, `*.dwo`).
- Keep commits focused and verify `git status` / `git diff` before staging.

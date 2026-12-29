# Hardware Validation Report: GeForce GT 430 (GF108)

Verified Phase 4a (`v1.0.2`, monitor-only) bring-up on a physical NVIDIA
GeForce GT 430 without `nouveau` loaded.

## 1. Test Bench & Hardware Specification

| Field | Value |
|---|---|
| GPU | NVIDIA GeForce GT 430 (Fermi GF108) |
| PCI ID / BDF | `10de:0de1` @ `0000:05:00.0` |
| `NV_PMC_BOOT_0` | `0x0c1080a1` (chipset `0x0c1` GF108, rev `0xa1`) |
| Kernel | Linux `7.3.11-arch1-2` (also built on `7.3.10-arch1-1`) |
| Driver mode | Read-only monitor (`hw_write_enable=0`, no `nouveau`) |
| Fuses | `0x1a8 = 1` (thermal sensor fused in), `0x1cc = 0x5e8` (speedo) |
| VBIOS source | `NV_PROM` (`0x300000`) — full `60928` bytes (`0x77` blocks) |
| VBIOS notes | `PRAMIN` (`0x700000`) & `0xC0000` empty without `nouveau`; `pci_map_rom()` truncated to `55808` bytes |
| DCB / CCB / GPIO | DCB `0x40` @ `0x4e72`, CCB `0x40` @ `0x4f0d`, GPIO `0x40` @ `0x4f5a` |
| Voltage table | Version `0x30` (sparse GPIO, `vidmask=0x07`, 4 points: `880..1080 mV`) |
| Fan | Hardware PWM on GPIO line `16` (`NV_GPIO_FAN`, `param=1`), Thermal table `0x24` (`35..100%`, `2500 Hz`) |

## 2. GPIO Pinout & I2C Buses

Decoded from DCB `0x40` (`0x4e72`):

### GPIO (`0x4f5a`, 7 active entries)
- **VID lines (`vidmask=0x07`)**:
  - `VID0` (`func=0x04`): line `5` (`log=[0,1]`)
  - `VID1` (`func=0x05`): line `6` (`log=[0,1]`)
  - `VID2` (`func=0x06`): line `7` (`log=[0,1]`)
- **Fan PWM**:
  - `NV_GPIO_FAN` (`func=0x09`): line `16` (`0x10`, `log=[0,1]`, `param=1`, PWM controller `0x00e28c` bit `0` idx `0`)
- **Other active lines**: line `0` (`0x07`), line `8` (`0x23`), line `21` (`0x08`).

### I2C Buses (`0x4f0d`, 8 adapters registered: `i2c-1..8`)
- Dedicated buses (`share=none`): CCB[0] drive 0 (`0xe138`), CCB[1] drive 1 (`0xe150`), CCB[2] drive 3 (`0xe180`), CCB[5] drive 5 (`0xe274`).
- Hybrid buses (`share=0..3` switched to I2C mode): CCB[6..9] drives 6..9 (`0xe764`, `0xe780`, `0xe79c`, `0xe7b8`).

## 3. VBIOS P-State & Voltage Tables

### PERF Table (`0x6381`, version `0x40`)
On GF108, PERF sub-entry `0x03` stores the **shader clock (`2 × core`)**:

| P-State | Shader (sub 0x03) | Core (`shader / 2`) | Memory (sub 0x05) | Voltage Ref | Resolved uV |
|---|---|---|---|---|---|
| `P3` (`0x03`) | `101 MHz` | `50 MHz` | `135 MHz` | `88` (legacy 10 mV) | `880000 uV` (`880 mV`) |
| `P7` (`0x07`) | `810 MHz` | `405 MHz` *(active idle)* | `324 MHz` | `90` (legacy 10 mV) | `900000 uV` (`900 mV`) |
| `P15` (`0x0f`) | `1400 MHz` | `700 MHz` | `535 MHz` | `99` (legacy 10 mV) | `990000 uV` (`990 mV`) |

### Voltage Table (`0x67f3`, version `0x30`, sparse GPIO)
| VID | Voltage |
|---|---|
| `0` | `880000 uV` (`880 mV`) |
| `1` | `900000 uV` (`900 mV`) *(active idle)* |
| `3` | `990000 uV` (`990 mV`) |
| `5` | `1080000 uV` (`1080 mV`) |

*(Note: `vmap` @ `0x6822` is version `0x10` with zeroed entries and is rejected; PERF voltage references fall back to legacy 10 mV units and match the `0x30` table exactly.)*

## 4. Real `dmesg` & `sysfs` Outputs

### `dmesg` (key probe lines)
```text
nv_fermi_drv: found device 10de:0de1 (bus 0000:05:00.0), revision=0xa1
nv_fermi_drv: NV_PMC_BOOT_0 = 0x0c1080a1 (raw chip id)
nv_fermi_drv: chipset=0x0c1 revision=0xa1
nv_fermi_drv: VBIOS read via NV_PROM (0x300000), size=60928 bytes, signature valid
nv_fermi_drv: DCB at offset 0x4e72: version=0x40 header_len=27 entry_count=16 entry_len=8
nv_fermi_drv: GPIO table decoded, 7 entries stored
nv_fermi_drv: I2C engine ready, 8 bus(es)
nv_fermi_drv: PERF: 3 pstate profile(s) parsed (read-only)
nv_fermi_drv: clocks (read-only): crystal=27000 kHz SPPLL0=1620000 kHz SPPLL1=1620000 kHz
nv_fermi_drv: clocks (read-only): core/GPC=405000 kHz (405 MHz) memory=324000 kHz (324 MHz)
nv_fermi_drv: therm: GF108 temperature sensor enabled (read-only)
nv_fermi_drv: voltage: speedo 0x5e8
nv_fermi_drv: voltage: table version 0x30 type=gpio vidmask=0x07 entries=4 range=880000..1080000 uV (incomplete)
nv_fermi_drv: voltage: current VID 1 -> 900000 uV (commanded voltage from the VBIOS table, not a measurement)
nv_fermi_drv: fan: thermal-table fallback ver=0x24 type=1 duty=35..100% freq=2500 Hz (read-only, fan control not implemented)
```

### `sysfs` (`/sys/bus/pci/devices/0000:05:00.0/`)
```text
==> temp_c <==
37

==> thermal_status <==
state: ok
fused: 1
ready: 1
valid: 1
temp_c: 37

==> clocks <==
core_khz: 405000
gpc_khz: 810000
mem_khz: 324000
crystal_khz: 27000
sppll0_khz: 1620000 enabled: 1
sppll1_khz: 1620000 enabled: 1

==> voltage <==
type: gpio
vidmask: 0x07
vid: 1
uv: 900000
source: VBIOS voltage table (commanded value, not a measurement)
writable: no

==> voltage_caps <==
table_present: 1
type: gpio
representable: 1
all_pstates_resolved: 1
min_uv: 880000
max_uv: 1080000

==> pstate_table <==
pstate core_khz mem_khz vid ref uv_lo uv_hi uv pcie fan_mode
3 101000 135000 88 legacy 880000 880000 880000 0x03 -
7 810000 324000 90 legacy 900000 900000 900000 0x03 -
15 1400000 535000 99 legacy 990000 990000 990000 0x02 -

==> fan_table <==
present: 1
version: 0x24
type: 1
min_duty: 35
max_duty: 100
pwm_freq_hz: 2500
fan_control: not implemented (read-only)

==> hw_fault <==
hw_fault: none
writes_blocked: 0

==> hw_write_enable <==
0
```

## 5. Phase 4b Gated Hardware Control Verification (`hw_write_enable=1`)

Verified live Ring 0 hardware control and automatic rollback on `0000:05:00.0` (Linux `7.3.11-arch1-2`) behind `hw_write_enable=1`:

### 5.1 PWM Fan Control (`fan_duty_percent` & `PPWR` Load Counters)
- **PWM Controller**: `GPIO 16` (`NV_GPIO_FAN`) -> `ctrl=0x00e28c`, `idx=0`, `divs=540`, boot `duty=189` (`35%`, masked with `& 0x7fffffff`).
- **Live control**: `35%` -> `75%` (`duty=405`) -> `10%` safely clamped to VBIOS `min_duty` (`35%`) -> full register restoration on `rmmod` (`hw_fault: none`).
- **PPWR Engine Counters (`0x10a504..0x10a54c`)**: 5 slots (`Ref`, `GR`, `FB`, `VDEC`, `CE`) active at `202.5 MHz` (`gpu_busy_percent` & `gpu_busy_detail`).

### 5.2 GPIO VID Voltage Control (`voltage_target_uv`)
- **Board electrical finding**: `GPIO 5` (`VID0`, `raw e5 04 00 21`) is open-drain (`od=1`) with an external board pull-up holding sense bit `0x00400000` high (`1`). `GPIO 6` (`VID1`, `0x20`) and `GPIO 7` (`VID2`, `0x20`) are push-pull (`od=0`).
- **Live switching**: `900000 uV` (`VID 1`) <-> `1080000 uV` (`VID 5`) verified via sense bits; `880000 uV` (`VID 0`) verified via `dir`/`out` control bits with `udelay(195)` settling and full rollback on `rmmod` (`hw_fault: none`).

### 5.3 P-State & Core PLL Switching (`pstate_target`, `mem_reclock_enable=0`)
- **Core PLL & GPC mux**: `0x137000` locks cleanly from `27 MHz` crystal reference (`0x137120=0`, `0x137140=0x81200000`) with `ENB_LCKDET` (`0x10`) kept `0` after lock; `0x137100` bit `0` switches inside the `PTHERM` DI/DT window (`0x020004`, `0x020160..0x0201a0`) before updating post-divider `0x137250` (`0x00003f3f`).
- **Live transition sequence (zero display artifacts on active `simple-framebuffer`)**:
  - `P7` (boot): `core=405000 kHz`, `gpc=810000 kHz`, `mem=324000 kHz`, `uv=900000` (`VID 1`)
  - `P15`: `core=698625 kHz`, `gpc=1397250 kHz`, `mem=324000 kHz`, `uv=1080000` (`VID 5`)
  - `P3`: `core=50625 kHz`, `gpc=101250 kHz`, `mem=324000 kHz`, `uv=900000` (`VID 1`)
  - `rmmod` rollback: restored to `405000 / 810000 / 324000 kHz` @ `900000 uV` (`hw_fault: none`).

## 6. Phase 5 Verification: Auto-Governor & Basic DRM/KMS Display

Verified live in-kernel dynamic governor (`gov.c`) and basic DRM/KMS framebuffer output (`drm.c`, `disp.c`) on `0000:05:00.0` (Linux `7.3.11-arch1-2`) with `hw_write_enable=1`:

### 6.1 In-Kernel Auto-Governor (`gov.c`)
- **Autonomous loop**: 150 ms `delayed_work` polling `PPWR` (`gpu_busy_percent`) and `PTHERM` (`temp_c`) (`governor running (auto, 3 P-states)`), keeping idle fan duty at `35%` (`44°C`).
- **Manual override & recovery**: Writing `65` to `fan_duty_percent` automatically switched `governor_mode` to `manual`; writing `auto` back to `governor_mode` resumed autonomous control (`ticks: 7`, `fan_duty_percent: 35`, `hw_fault: none`).

### 6.2 Basic DRM/KMS & `fbcon` Display (`drm.c`, `disp.c`)
- **DCB & Live Monitor EDID**: Parsed 3 DCB `0x40` connectors (`DVI-I-1`, `HDMI-A-1`, `VGA-1`) and read real monitor EDID over `nv_fermi_i2c_0` (`manufacturer=ACI product=0x20d9 version=1.3`, **ASUS VS208**, native `1600x900 @ 60 Hz`, `108.0 MHz`).
- **`simple-framebuffer` Handoff & `fbcon`**: Cleanly handed off display ownership (`vgaarb: deactivate vga console`, `[drm] Initialized nv_fermi_drv 1.0.2 for 0000:05:00.0 on minor 0`) and bound `fb0: nv_fermi_drvdrm frame buffer device` (`BAR1 scanout=ready, fbcon active`) locked 1:1 to the VBIOS boot raster (`1024x768`, `pitch=4096`) with crisp console text and zero visual artifacts.

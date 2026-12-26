# F.Audio KS01 Technical Research & Firmware Architecture

This document records the reverse-engineered hardware platform, memory map, USB recovery protocol, stock firmware defects, and Stage 1–7.5 bare-metal modifications observed on an **F.Audio KS01** running stock **V24 (synchronized volume)**.

---

## 1. Hardware Overview

| Subsystem | Component / Details |
|---|---|
| MCU | NXP `MIMXRT1052` (ARM Cortex-M7, Thumb-2, executing from ITCM `0x00000000`+) |
| QSPI NOR Flash | Puya `P25Q20H` — 256 KB (`64 × 4 KB` sectors, `MfgID=0x85`, `DevID=0x11`) |
| DAC IC | ESS `ES9038Q2M` controlled over I2C (`fw_ess_read_reg` / `fw_ess_write_reg`) |
| Audio Bus | NXP `FLEXIO2` emulating I2S (`BCLK` on Timer 0) + DMA ring buffer |
| Display | 128×16 monochrome `SSD1306` OLED (2 pages × 128 columns) |
| USB Audio Mode | VID:PID `20b1:0008` (UAC2 + HID consumer control + vendor ADFU trigger) |
| USB ADFU Mode | VID:PID `1fc9:0130` (NXP ROM/RAM HID SDP — no external boot button) |

---

## 2. QSPI NOR Flash Map (`0x000000`–`0x03FFFF`, 256 KB)

The `MIMXRT1052` BootROM parses `FCFB` at `0x000000` and `IVT` at `0x001000` (`entry=0x00002000`, `size=0x0001B000`), copying the first `108 KB` (`0x000000`–`0x01AFFF`) directly into ITCM (`VA == QSPI offset`). The upper `148 KB` (`0x01B000`–`0x03FFFF`) is unused (`0xFF`) in stock firmware.

| Flash Range | Sectors | Role | Flasher Policy |
|---|---|---|---|
| `0x000000`–`0x002FFF` | 3 | `FCFB`, `IVT`, vector table, per-unit 16 B factory ID (`0x002800`–`0x00280F`) | **HARD-BLOCKED** |
| `0x003000`–`0x007FFF` | 5 | Stock RTOS / USB / drivers | **HARD-BLOCKED** |
| `0x008000` | 1 | USB pre-buffer (`0x008F18`) + `lcd_thread` (`0x0085A8`–`0x008807`, 608 B cave) | Allowlisted |
| `0x009000` | 1 | Stock ITCM | Untouched |
| `0x00A000` | 1 | `vol_convert` (`0x00ABA8`) + unused ES9039 caves (`0x00ACD0`, `0x00AF88`) | Allowlisted |
| `0x00B000` | 1 | `ES9038Q2M` driver (`0x00B020`, `0x00B73A`) + unused ES9118/9218/9018/9028 caves | Allowlisted |
| `0x00C000` | 1 | Stage 7 self-verifying `OUI1` ITCM loader (`0x00C970`–`0x00CA57`) | Allowlisted |
| `0x00D000` | 1 | `FLEXIO2` Timer 0 `BCLK` init (`0x00D0F8`) | Allowlisted |
| `0x00E000` | 1 | Stock RTOS / GPIO / queue init | Untouched |
| `0x00F000` | 1 | `MainTask` (`0x00F1FC`, `0x00F24E`, `0x00F57E`), splash renderer (`0x00F780`), menu cave (`0x00F850`) | Allowlisted |
| `0x010000` | 1 | Stock ITCM | Untouched |
| `0x011000` | 1 | UAC2 feedback / DMA wrap / volume descriptors (`0x01158C`–`0x011860`) | Allowlisted |
| `0x012000`–`0x01AFFF` | 9 | Stock USB stack, ADFU entry handler, 8×16 font table (`0x018090`) | **HARD-BLOCKED** |
| `0x01B000`–`0x01DFFF` | 3 | `OUI1` OLED Studio Pro resident ITCM engine (`10,496 B` -> ITCM `0x0001B000`) | Allowlisted |
| `0x01E000`–`0x029FFF` | 12 | `SPG2` 12-splash animated OLED gallery (`166` frames, 48 KB) | Allowlisted |
| `0x02A000`–`0x035FFF` | 12 | `CIN1` 3 dim 60-frame burn-in-safe OLED cinemagraphs (`180` frames, 48 KB) | Allowlisted |
| `0x036000`–`0x03BFFF` | 6 | **Free QSPI pool (24 KB pristine `0xFF`)** | Allowlisted |
| `0x03C000` | 1 | `OVS1` Studio visual/audio wear-leveling log (`128 × 16 B`) + `2,048 B` boot ring | Allowlisted |
| `0x03D000` | 1 | `SPL1` standalone fallback animated boot splash (`<= 15` frames) | Allowlisted |
| `0x03E000` | 1 | `KS06` Stage 6 hardware settings wear-leveling log (`256 × 16 B`) | Allowlisted |
| `0x03F000` | 1 | Selftest scratch sector (erased back to `0xFF` after test) | Allowlisted |

### Invariant Stock V24(sync) Verification
Because bytes `0x002800`–`0x00280F` differ per unit, `ks01_patch_flash` verifies the invariant `98,304`-byte firmware body `0x003000`–`0x01AFFF` (`FNV-1a-32 = 0x70c047ce`) plus individual FNV-1a-32 hashes for all 7 target ITCM sectors and every patched slice.

---

## 3. RAM-Only ADFU / SDP Protocol

Standard USB DFU (`dfu-util` / `XMOS_DFU_RESETINTODFU` `0xF2`) stalls with `LIBUSB_ERROR_PIPE`. Instead, the KS01 switches from audio mode (`20b1:0008`) to NXP ADFU (`1fc9:0130`) via a vendor USB request, then communicates over HID Interrupt Reports (Report 1 command out, Report 3 HAB status in, Report 4 payload in):

- `0xA015`: Initialize FlexSPI NOR, returning status + JEDEC `MfgID` (`rep[4]`) and `DevID` (`rep[5]`)
- `0xA615`: Read `4,096`-byte sector at `sec_addr` in 64-byte HID chunks
- Sector erase & page program commands (strictly guarded by `sector_is_allowed()` and `MfgID=0x85 / DevID=0x11`)
- `0x0C0C`: Clean MCU reboot back to audio mode

---

## 4. Root Causes of Stock Firmware Defects

### A. Randomized Left/Right Channel Swap (`0x00D0F8`, `0x00F57E`)
1. **Inverted `BCLK` polarity (`0x00D0F8`):** In the `FLEXIO2` I2S setup routine, Timer 0 (`BCLK`) wrote `PINPOL = 0` (`strb.w r1, [sp, #0x48]`). Sampling data on the wrong `BCLK` edge left half-frame phase ambiguous relative to `LRCLK`, randomly inverting L/R on stream start. Changing `r1`→`r0` sets `PINPOL = 1`.
2. **Skipped FlexIO2 reset on same-rate restarts (`0x00F57E`):** When a new stream started at the same sample rate as the previous one, a `beq` skipped the clean FlexIO2 reset block (`0x00F5B6`), leaving residual shift-register state. Retargeting `beq #0xF5C2` → `beq #0xF5B6` forces a clean reset every start.

### B. Android UAC2 Clock Desync & Underrun Cold-Restarts (`0x01158C`–`0x011734`, `0x008F18`)
1. **DMA wrap boundary off-by-one (`0x01158C`, `0x0116D8`):** `wr == rd` was treated as a wrap (`bls` instead of `blo`), injecting phantom full-buffer delta spikes into UAC2 feedback calculation.
2. **Sluggish feedback loop (`0x01162A`, `0x011674`, `0x01172C`, `0x011734`):** Averaging over `8000` microframes (`1 Hz`) with ±1 tick adjustment could not track bursty Android USB host jitter. Reducing the window to `2000` (`4 Hz`) with ±3 step (`±250 ppm` @ 48 kHz) locks smoothly.
3. **1 ms pre-buffer (`0x008F18`):** Stock waited only `8` microframes (`1 ms`) before starting DMA playback. Stage 6 hooks `0x008F18` to compare against a live RAM variable (`4 / 8 / 12 / 16 ms`).

### C. Volume Resolution & ES9038Q2M Behavior (`0x00ABA8`, `0x00B020`, `0x00B73A`, `0x0117E0`–`0x011860`)
- Stock UAC2 descriptors advertised `wRES = 0x0100` (`1.0 dB`), `wMIN = -127.0 dB`, `wMAX = +1.0 dB`, and `ess_set_vol` shifted the attenuation register left by 1 bit, discarding half of the ES9038Q2M's native `0.5 dB` (`0..255`) range.
- Stage 3 patches UAC2 descriptors to `0.5 dB` (`-127.5..0.0 dB`), rewrites `vol_convert` to `usat8(-(vol >> 7))`, bypasses `<< 1` in `ess_set_vol`, enforces a safe `-32.0 dB` boot default (`0x00F1FC`), lowers USB sync debounce from `100 ms` to `15 ms` (`0x00F2A2`), and clears `Reg 2` automute config bits (`and #0x30` at `0x00B020`) to avoid soft-mute clicks on quiet passages.

---

## 5. Binary Formats (Stages 6–7.5)

### `KS06` Hardware Settings Log (`0x03E000`, 256 × 16-byte slots)
Append-only wear-leveled log (only erased when all 256 slots fill):
- `0..3`: Magic `0x4B533036` (`"60SK"` LE)
- `4`: Version (`1`)
- `5..11`: `[CAP, FLT, DPL, BUF, BRT, SLP, ROT]`
- `12..15`: `FNV-1a-32(bytes[0..11])`

### `OVS1` OLED Studio State Log (`0x03C000`)
- `0x000..0x7FF`: `128 × 16-byte` append-only records: magic `"OVS1"`, ver `1`, `[THM, SCR, SPL, THD, (int8_t)BAL, 0, 0]`, `FNV-1a-32(bytes[0..11])`.
- `0x800..0xFFF`: `2,048`-byte zero-erase boot counter ring (each `AUTO`-mode boot programs the next `0xFF` byte to `0x00` to advance the splash index without erasing the sector).

### `OUI1` Resident ITCM Engine (`0x01B000`–`0x01DFFF`, 3 sectors / 12 KB)
- Page 0 (`256 B` header): `"OUI1"`, `len` (256-byte aligned, `<= 12,032 B`), `entry = 0x0001B001`, `FNV-1a-32(code[0..len-1])`, ASCII version tag.
- Pages `1..47`: Position-fixed Thumb-2 code + `.sec_ro` linked at ITCM `0x0001B000`.
- At boot, the `232 B` Stage 7 loader at `0x00C970` reads `OUI1` into `0x0001B000`, verifies magic/bounds/FNV-1a-32, and jumps to `0x0001B001`. Any mismatch cleanly falls back to Stage 6.

### `SPL1` (`0x03D000`), `SPG2` (`0x01E000`–`0x029FFF`), `CIN1` (`0x02A000`–`0x035FFF`)
- `SPL1`: 256 B header (`"1LPS"`, `nframes <= 15`, per-frame delays in `16 ms` units) + `nframes × 256 B` SSD1306 2-page column-major bitmaps.
- `SPG2`: 512 B header (`"SPG2"`, `nspl <= 12`, `tot_frames <= 190`, 32-byte splash descriptors `<HB6s22BB`) + contiguous 256-byte frames (`166` frames = 10.5 sectors inside 12-sector window).
- `CIN1`: 256 B header (`"CIN1"`, `ncin <= 3`, `tot_frames <= 191`, 16-byte descriptors `<HBB6s`) + `3 × 60` dim 256-byte frames.

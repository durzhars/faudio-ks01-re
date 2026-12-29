# F.Audio KS01 Reverse Engineering & Bare-Metal Firmware Research

Independent reverse engineering, root-cause bug analysis, Linux read-only QSPI NOR tooling, and experimental bare-metal firmware research for the **F.Audio KS01** portable USB-C DAC/Amp (`MIMXRT1052` Cortex-M7 + `ES9038Q2M` + `SSD1306` 128×16 OLED).

> **EXPERIMENTAL RESEARCH — READ THIS BEFORE FLASHING ANYTHING**
> - **Tested on a single unit only:** F.Audio KS01 running stock **V24 (synchronized volume)** with a **Puya P25Q20H** 256 KB QSPI NOR flash (`MfgID=0x85`, `DevID=0x11`).
> - **No external recovery button:** The KS01 enters NXP ADFU (`1fc9:0130`) via a software USB command from running firmware. A mid-erase USB disconnect or an untested hardware revision can leave the unit unable to enumerate over USB, requiring opening the sealed chassis to recover via QSPI/boot pads.
> - **No vendor firmware included:** This repository contains **zero bytes of F.Audio stock firmware** and no copyrighted artwork. Patch verification relies strictly on FNV-1a-32 hashes of your own dumped V24(sync) backup.
> - **Built-in safety locks:** `ks01_patch_flash` defaults to **DRY-RUN** on all mutating commands unless `--yes-flash` is passed, hard-blocks boot (`0x000000`–`0x007FFF`) and USB/ADFU (`0x012000`–`0x01AFFF`) sectors, rejects any non-V24(sync) backup, and aborts on any QSPI NOR IC other than Puya `0x85`/`0x11`.
> - **Provided AS-IS under MIT with no warranty and no support for bricked units.**

---

## Summary of Stock Bugs Found & Fixed

Detailed technical notes, memory maps, and binary specifications live in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

1. **Randomized L/R Channel Swap (Stage 2):**
   - `FLEXIO2` Timer 0 (`BCLK`) was configured with inverted pin polarity (`PINPOL=0`), and same-rate stream restarts jumped past the clean FlexIO2 reset path (`0x00F57E`).
   - Fix: set `PINPOL=1` (`0x00D0F8`) and restore the clean FlexIO2 reset branch (`0x00F57E`).
2. **UAC2 Clock Desync, High-Rate Buffer Overrun & Underrun Recovery (Stage 1 v2.1):**
   - UAC2 DMA wrap comparison used unsigned `<=` (`bls`) instead of `<` (`blo`) at `0x01158C` & `0x0116D8`, causing spurious wrap spikes; SOF feedback averaged over `8000` microframes (`1 Hz`) while discarding sub-frame remainders (causing `-2 Hz` truncation bias); pre-buffer was hardcoded to `1 ms` (`8` microframes) without ZLP filtering or high-rate ring-capacity clamping.
   - Fix (**Stage 1 v2.1**): `bls`→`blo`, `N = 4000` (`500 ms` / `2 Hz`) SOF averaging with exact sub-frame remainder carry (`0.000 ppm` long-term drift), deadbanded/rate-scaled `adjust_cb_v2.1` (`±16` deadband, `±2` gentle trim, rate-scaled `±12/±24/±48` fast catch-up + wrap-safe underrun recovery), ZLP guard, and symmetric `≤ 37.5%` rate-clamped `8/16/24/30 ms` pre-buffer (`≤ 48 kHz`: full `8–30 ms`; `88.2/96 kHz`: `≤ 16 ms`; `176.4/192 kHz`: `≤ 8 ms`; `≥ 352.8 kHz`: `≤ 4 ms`).
   - **Android note:** On desktop Linux hosts this eliminates firmware-side stuttering, drift, and internal restarts. On **Android** (tested on Samsung Galaxy A57), firmware-side desync and silent stream death are **mitigated** with graceful recovery, **not completely eliminated** under very heavy system load — residual crackling under extreme load originates from Android's host-side USB/AudioFlinger scheduling dropping isochronous packets.
3. **Coarse 1 dB Volume Steps & Harsh Defaults (Stage 3):**
   - `vol_convert` (`0x00ABA8`) and `ess_set_vol` (`0x00B73A`) threw away the ES9038Q2M's native `0.5 dB` resolution (`<< 1`), defaulted to `-64 dB`, left OLED contrast at `100%` (`0xFF`) for 40 s, and didn't clear ES9038Q2M `Reg 2` automute bits.
   - Fix: native `0.5 dB` UAC2 range (`-127.5 dB..0.0 dB`), `-32.0 dB` safe IEM boot default, `15 ms` USB volume sync debounce, `44%` / `15 s` OLED default, and `Reg 2` automute guard.
4. **Custom Button Controller & Persistent Wear-Leveled Settings Menu (Stages 4–6):**
   - Adds Play/Pause (`Vol+`↔`Vol-` alt-tap) and Next/Prev (`2×` tap) HID controls, plus a persistent 2-button OLED settings menu backed by a 256-slot append-only FNV-1a-verified NOR log at `0x03E000` (`KS06`): Hard Volume Ceiling Cap (`OFF`/`-12`/`-20`/`-28 dB`), all 7 ES9038Q2M digital filters, 4 DPLL bandwidths, live `8–30 ms` pre-buffer (rate-clamped `≤ 37.5%` at `88.2 kHz+`), OLED brightness/sleep, hardware `RBIT` 180° flip, and session-only HW mute.
5. **Resident Self-Verifying OLED Studio Pro Engine (Stage 7.5 / `OUI1 v2.2`):**
   - Loads an `11.5 KB` (`11,520 B`) FNV-1a-verified Cortex-M7 Thumb-2 engine (`OUI1`, `0x01B000`–`0x01DFFF`) into free upper ITCM (`0x0001B000`+) with clean automatic fallback to Stage 6 on checksum failure.
   - **Audio-safe shared-`LPI2C3` OLED rendering (`OUI1 v2.2`):** Eliminates OLED-induced audible crackling during playback via `16 B` `LPI2C3` bursts with `1 ms` inter-page yields, FNV-1a dirty-frame skipping, **partial dirty-column diff flushes** for live animated themes (`STARS` `~9.6 B/tick` / `26.6×` less, `CASSET` `~6.0 B/tick` / `42.7×` less), automatic `OLED_OFF` (`0xAE`) on sleep during active playback (reserving animated screensavers for IDLE/paused states), removal of the `~340 ms` stock `fw_oled_clear(1)` wake storm, and same-rate restart non-wake protection.
   - Adds ES9038Q2M silicon THD compensation (`Reg 13`, `22–25`), cap-safe L/R balance (`Reg 15/16`), USB-guarded standalone IEM test signals (`440/660 Hz L/R ID`, `1 kHz`, `40–16 kHz` sweep @ `-18 dBFS`), live hardware `DIAG` theme & 3-page I2C register inspector (`Reg 64` lock/format), 6 live OLED themes, 12-splash `SPG2` gallery (`0x01E000`–`0x029FFF`), 3 dim 60-frame `CIN1` cinemagraphs (`0x02A000`–`0x035FFF`), and a 128-slot `OVS1` visual/audio log + 2,048-boot counter at `0x03C000`, leaving **24 KB** (`0x036000`–`0x03BFFF`) free.

---

## Where Each Stage Lives (Stages 1–7.5)

| Stage | Scope | Source Location |
|---|---|---|
| **Stage 1 v2.1** | UAC2 DMA wrap fix (`bls`→`blo`), 2 Hz (`N=4000`) SOF + exact rem-carry, `adjust_cb_v2.1`, ZLP + `≤37.5%` rate-clamped `8–30 ms` pre-buffer | [firmware/build_stage6.py](firmware/build_stage6.py), [tools/ks01_stage_blobs.h](tools/ks01_stage_blobs.h), [tools/ks01_patch_flash.c](tools/ks01_patch_flash.c) |
| **Stage 2** | `FLEXIO2` Timer 0 `BCLK PINPOL=1` + clean same-rate FlexIO2 reset (L/R swap fix) | [tools/ks01_patch_flash.c](tools/ks01_patch_flash.c#L151-L177) (`PATCHES_SWAP_V1`, `PATCHES_PINPOL`) |
| **Stage 3** | Native `0.5 dB` volume, `-32 dB` boot default, `15 ms` sync, `44%`/15 s OLED, `Reg 2` automute guard | [tools/ks01_patch_flash.c](tools/ks01_patch_flash.c#L139-L248) (`PATCHES_*_STAGE3`) |
| **Stage 4** | Custom 2-button HID controller (Alt-Tap Play/Pause, 2× tap Next/Prev) | [firmware/legacy/ks01_stage4_buttons.c](firmware/legacy/ks01_stage4_buttons.c) *(superseded by Stage 6)* |
| **Stage 5** | Combined OLED screen (rate + dB + 2 px volume bar + gesture popups) | [firmware/legacy/ks01_stage5_buttons.c](firmware/legacy/ks01_stage5_buttons.c), [firmware/legacy/ks01_stage5_oled_ui.c](firmware/legacy/ks01_stage5_oled_ui.c) *(superseded by Stage 6)* |
| **Stage 6** | Persistent 2-button Settings Menu, NOR `KS06` log, Hard Cap, 7 filters, 4 DPLL BWs, `RBIT` flip, `SPL1` splash | [firmware/ks01_stage6.c](firmware/ks01_stage6.c) + [firmware/build_stage6.py](firmware/build_stage6.py) |
| **Stage 7.5** | Self-verifying `OUI1 v2.2` resident ITCM Studio Pro engine (partial-diff live themes, playback `OLED_OFF`, 7 savers, `SPG2`/`CIN1`, THD comp, L/R bal, IEM test signals, `DIAG`) | [firmware/ks01_stage7_loader.c](firmware/ks01_stage7_loader.c), [firmware/ks01_oled_studio.c](firmware/ks01_oled_studio.c), [firmware/build_oled_studio.py](firmware/build_oled_studio.py) |

---

## Repository Layout

| Path | Description |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Hardware BOM, 64-sector QSPI map, ADFU/SDP protocol, bug root causes, and binary specs |
| [tools/ks01_qspi_dump.c](tools/ks01_qspi_dump.c) | Read-only 256 KB QSPI NOR dumper over RAM-only ADFU (`1fc9:0130`) |
| [tools/ks01_patch_flash.c](tools/ks01_patch_flash.c) | Surgical sector patcher (Stages 1–3 patch tables + Stage 4–7.5 flasher/verifier, dry-run by default) |
| [tools/ks01_stage_blobs.h](tools/ks01_stage_blobs.h) | Original Capstone-verified Thumb-2 patch blobs (Stages 4–7) + FNV-1a-32 pre-flight hashes |
| [tools/xmos_dfu_dump.c](tools/xmos_dfu_dump.c) | Diagnostic DFU probe from initial USB reverse engineering |
| [tools/gen_demo_pack.py](tools/gen_demo_pack.py) | Procedural generator for original open-source `SPL1` / `SPG2` / `CIN1` demo packs |
| [firmware/legacy/](firmware/legacy/) | Standalone Stage 4 & Stage 5 C prototypes (`ks01_stage4_buttons.c`, `ks01_stage5_buttons.c`, `ks01_stage5_oled_ui.c`) |
| [firmware/ks01_stage6.c](firmware/ks01_stage6.c) | Stage 6 bare-metal C source (unified Stages 4–6: buttons, OLED UI, menu, NOR `KS06`, volume cap, `SPL1` renderer) |
| [firmware/ks01_stage7_loader.c](firmware/ks01_stage7_loader.c) | Stage 7 minimal ITCM `OUI1` loader & fallback hook (`0x008000`, `0x00C000`) |
| [firmware/ks01_oled_studio.c](firmware/ks01_oled_studio.c) | Stage 7.5 resident OLED Studio Pro engine (`OUI1` @ `0x0001B000`) |
| [firmware/build_stage6.py](firmware/build_stage6.py), [firmware/build_oled_studio.py](firmware/build_oled_studio.py) | Clang Thumb-2 linkers & Capstone instruction/relocation auditors |
| [tests/sim_stage6.c](tests/sim_stage6.c) | Native host simulator for Stage 6 FSM, volume cap, RBIT flip, and NOR wear-leveling |
| [tests/test_stage6_flasher.c](tests/test_stage6_flasher.c) | Offline flasher allowlist, recognizer, hash lock, and pack validator tests |
| [tests/test_oled_studio_unicorn.py](tests/test_oled_studio_unicorn.py) | Full Cortex-M7 Unicorn hardware emulation suite (6 suites: OLED Studio Pro partial-diff + Stage 1 v2.1, stack-depth audited) |
| [tests/audit_qspi_dump.c](tests/audit_qspi_dump.c) | Offline read-only 64-sector dump integrity auditor |

---

## Building & Safe Read-Only Usage

### Dependencies
- **Host tools:** `gcc`/`cc`, `libusb-1.0` (`pkg-config`)
- **Firmware rebuild & tests (optional):** `clang` (ARM Thumb-2 target), Python 3 with `capstone`, `unicorn`, `numpy`, `Pillow`

### Build Host Tools
```bash
make
```

### 1. Dump Your Own Stock QSPI NOR Backup (Read-Only)
```bash
sudo ./build/ks01_qspi_dump ks01_qspi_backup.bin
```
Keep this 256 KB dump permanently archived. Note that bytes `0x002800`–`0x00280F` contain a 16-byte per-unit factory blob; the invariant stock V24(sync) code region (`0x003000`–`0x01AFFF`) has FNV-1a-32 `0x70c047ce`.

### 2. Inspect Device State (Read-Only)
```bash
sudo ./build/ks01_patch_flash --verify ks01_qspi_backup.bin
```

### 3. Rebuild Firmware & Run Offline Verification Suites
```bash
make firmware
make test
```
With your stock V24(sync) backup present, `make test` runs:
1. Native Stage 6 FSM + NOR wear-leveling simulator (`sim_stage6`)
2. Exhaustive flasher allowlist, recognizer, Puya ID gate, and pack validator suite (`test_stage6_flasher`)
3. CLI dry-run guard verification
4. Full Cortex-M7 Unicorn emulation across all 6 suites (`test_oled_studio_unicorn.py`: OLED Studio Pro partial-diff + Stage 1 v2.1 `adjust_cb`/`prebuf`/SOF remainder carry)
5. Offline 64-sector integrity audit (`audit_qspi_dump`) if a current dump is present

### 4. Flashing (Only After Dry-Run & Verification)
Any mutating mode runs in **dry-run** by default:
```bash
./build/ks01_patch_flash --stage1-v2 ks01_qspi_backup.bin         # Dry-run only
sudo ./build/ks01_patch_flash --stage1-v2 ks01_qspi_backup.bin --yes-flash
sudo ./build/ks01_patch_flash --oled-studio build/ks01_oled_studio_demo.bin ks01_qspi_backup.bin --yes-flash
sudo ./build/ks01_patch_flash --oled-studio-engine build/ks01_oled_studio_demo.bin --yes-flash  # Engine-only update (preserves SPG2/CIN1 art)
sudo ./build/ks01_patch_flash --restore ks01_qspi_backup.bin --yes-flash
```

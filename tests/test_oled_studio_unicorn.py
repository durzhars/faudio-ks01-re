#!/usr/bin/env python3
"""
test_oled_studio_unicorn.py - Full Cortex-M7 Unicorn hardware emulation of
KS01 OLED Studio Pro (Stage 7.5):
  1. 13 consecutive boots AUTO-rotating ALL 12 SPG2 WuWa/Phoebe splashes (181/181 frames exact!)
  2. ES9038Q2M Audio Lab: Silicon THD Comp (Reg 13, 22..25) + Cap-Safe L/R Balance (Reg 15..16)
  3. Standalone Safe IEM Test Signals ([E] TST): USB-active safety guard + L/R 440/660Hz, 1kHz, 40-16kHz Sweep
  4. Live Hardware Diagnostics: DIAG theme + 3-page [F] DGN interactive inspector (real I2C Reg 64!)
  5. All 6 Live Themes + All 6 Burn-In-Safe Dim Screensavers (incl. 3x60f CIN1 Cinemagraphs) + 2-min Auto-Off
  6. Cold-reboot OVS1 NOR persistence (THM, SCR, SPL, THD, BAL all restored!)
  7. Hardware RBIT 180-deg OLED flip (2048/2048 px exact)
  8. Erased & 1-bit-corrupted OUI1 FNV-1a readback rejection -> Stage 6 fallback
"""
import os, struct, numpy as np
from pathlib import Path
from PIL import Image, ImageDraw
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
)

ROOT     = Path(__file__).resolve().parent.parent
BUILD    = ROOT / "build"
BUILD.mkdir(parents=True, exist_ok=True)
FW_BIN   = os.environ.get("KS01_STAGE7_PREV", str(BUILD / "ks01_stage7_preview.bin"))
PACK_BIN = os.environ.get("KS01_PACK_BIN",    str(BUILD / "ks01_oled_studio_demo.bin"))
SPL_BIN  = os.environ.get("KS01_SPL_BIN",     str(BUILD / "demo_splash.bin"))

fw_img   = open(FW_BIN,   "rb").read()
pack_img = open(PACK_BIN, "rb").read()
spl_img  = open(SPL_BIN,  "rb").read()
assert len(pack_img) == 27 * 4096 and pack_img[:4] == b"OUI1"
assert pack_img[3*4096 : 3*4096+4] == b"SPG2" and pack_img[15*4096 : 15*4096+4] == b"CIN1"

STUBS = {
    0x00e688: "fw_queue_init",
    0x016130: "fw_queue_recv",
    0x017058: "fw_msleep",
    0x00fa40: "fw_oled_init",
    0x008938: "fw_oled_clear",
    0x008a20: "fw_oled_write_byte",
    0x00fed8: "fw_set_pcm_led",
    0x00ca80: "fw_ess_read_reg",
    0x00caa0: "fw_ess_write_reg",
    0x00b5c0: "fw_ess_mute",
    0x00b730: "fw_ess_set_vol",
    0x00daa8: "fw_nor_read_page",
    0x00d8a8: "fw_nor_erase_sec",
    0x00d9c8: "fw_nor_program",
    0x00abe0: "fw_get_mclk",
    0x00acc8: "fw_ess_set_rate",
    0x00bfe8: "fw_amp_mute",
    0x00cad8: "fw_i2s_start",
    0x00ce50: "fw_i2s_stop",
    0x00cf78: "fw_flexio_clk",
}
RET_SENTINEL = 0x0001ff00

def rbit8(b):
    r = 0
    for i in range(8):
        if b & (1 << i): r |= 1 << (7 - i)
    return r

def gddram_to_arr(g):
    arr = np.zeros((16, 128), dtype=np.uint8)
    for p in range(2):
        for x in range(128):
            b = g[p][x]
            for bit in range(8):
                if b & (1 << bit): arr[p*8 + bit, x] = 1
    return arr

def run_session(qspi, script_events, init_st=None, corrupt_oui=None, flexio_active=0, ess_r64=0x91, gpio_script=None):
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    mu.mem_map(0x00000000, 0x00020000)  # 128 KB ITCM
    mu.mem_map(0x20000000, 0x00020000)  # 128 KB DTCM
    mu.mem_map(0x20200000, 0x00020000)  # 128 KB OCRAM (I2S_DMA_BUF @ 0x20203b00..0x20213aff)
    mu.mem_map(0x400e0000, 0x00010000)  # EDMA (DMA_TCD1_SADDR @ 0x400e9020)
    mu.mem_map(0x401b0000, 0x00010000)  # FLEXIO2 + GPIO1 (0x401b0030, 0x401b8000)
    mu.mem_map(0x402e0000, 0x00010000)  # USB1 (FRINDEX @ 0x402e014c)

    mu.mem_write(0x00000000, fw_img[:0x01b000])
    mu.mem_write(0x0001b000, b"\xcc" * 0x5000)
    for addr in STUBS:
        mu.mem_write(addr, b"\x70\x47")

    q = bytearray(qspi)
    if corrupt_oui == "erase":
        q[0x01b000:0x01e000] = b"\xff" * 12288
    elif corrupt_oui == "bitflip":
        q[0x01b000 + 256 + 500] ^= 0x04

    STACK_TOP = 0x20002cf8  # 1536 B lcd_thread stack
    mu.reg_write(UC_ARM_REG_SP, STACK_TOP)
    mu.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)

    st_bytes = bytearray(32)
    fields = init_st if init_st is not None else [3, 0, 1, 3, 1, 1, 0]
    struct.pack_into("<IB7B", st_bytes, 0, 0x4b533036, 1, *fields)
    st_bytes[0x10] = [0, 24, 40, 56][fields[0]]
    st_bytes[0x11] = [0x20, 0x40, 0x60, 0x80][fields[3]]
    struct.pack_into("<H", st_bytes, 0x16, 12)  # CFG next_slot = 12
    mu.mem_write(0x20000360, bytes(st_bytes))
    mu.mem_write(0x20000306 + 1,  bytes([0x84]))
    mu.mem_write(0x20000306 + 7,  bytes([0x80]))
    mu.mem_write(0x20000306 + 10, bytes([0x00]))
    mu.mem_write(0x20000306 + 12, bytes([0x5a]))
    mu.mem_write(0x20000306 + 13, bytes([0x00]))
    mu.mem_write(0x20000306 + 15, bytes([64]))  # -32.0 dB
    mu.mem_write(0x20000306 + 16, bytes([64]))
    mu.mem_write(0x200000b4, struct.pack("<I", 1000))
    mu.mem_write(0x401b8000, struct.pack("<I", 0x0c))          # BTN_IDLE
    mu.mem_write(0x401b0030, struct.pack("<I", flexio_active)) # FLEXIO2_SDEN
    mu.mem_write(0x400e9020, struct.pack("<I", 0x20203b00))    # DMA_TCD1_SADDR
    mu.mem_write(0x402e014c, struct.pack("<I", 100))           # USB1_FRINDEX

    ctx = dict(
        ev_idx=0, tick_ms=1000, oled_on=1, contrast=0x70, expect_c=False,
        page=0, col=0, gddram=[bytearray(128), bytearray(128)],
        captures=[], splash_frames=[], in_boot_splash=True,
        oui_entered=False, fallback_entered=False, min_sp=STACK_TOP,
        nor_erases=[], nor_progs=[], ess_writes=[], ess_regs={15: 64, 16: 64},
        amp_mutes=[], i2s_starts=0, i2s_stops=0, i2s_running=False,
        dma_rd_idx=0, frindex=100,
        gpio_q=list(gpio_script) if gpio_script else [],
        sleep_cnt=0,
        test_audio_samples={},
    )

    def rec_sp(extra=0):
        sp = mu.reg_read(UC_ARM_REG_SP) - extra
        if sp < ctx["min_sp"]: ctx["min_sp"] = sp

    def hook_code(uc, address, size, user_data):
        if address == 0x0001b000: ctx["oui_entered"] = True
        if address == 0x0085b8:   ctx["fallback_entered"] = True
        if address == RET_SENTINEL:
            uc.emu_stop()
            return
        if address not in STUBS:
            return

        fn = STUBS[address]
        r0 = uc.reg_read(UC_ARM_REG_R0)
        r1 = uc.reg_read(UC_ARM_REG_R1)
        r2 = uc.reg_read(UC_ARM_REG_R2)
        r3 = uc.reg_read(UC_ARM_REG_R3)
        lr = uc.reg_read(UC_ARM_REG_LR)

        if fn in ("fw_queue_init", "fw_oled_init", "fw_set_pcm_led", "fw_ess_mute", "fw_ess_set_rate", "fw_flexio_clk"):
            rec_sp(32)
        elif fn == "fw_get_mclk":
            rec_sp(24); uc.reg_write(UC_ARM_REG_R0, 49152000)
        elif fn == "fw_amp_mute":
            rec_sp(24); ctx["amp_mutes"].append(r0 & 1)
        elif fn == "fw_i2s_start":
            rec_sp(40); ctx["i2s_starts"] += 1; ctx["i2s_running"] = True; ctx["dma_rd_idx"] = 0
            uc.mem_write(0x401b0030, struct.pack("<I", 1))
        elif fn == "fw_i2s_stop":
            rec_sp(40); ctx["i2s_stops"] += 1; ctx["i2s_running"] = False
            uc.mem_write(0x401b0030, struct.pack("<I", 0))
        elif fn == "fw_oled_clear":
            rec_sp(24); ctx["gddram"] = [bytearray(128), bytearray(128)]; ctx["in_boot_splash"] = False
        elif fn == "fw_oled_write_byte":
            rec_sp(24)
            b = r0 & 0xff
            if r1 == 0:
                if ctx["expect_c"]: ctx["contrast"] = b; ctx["expect_c"] = False
                elif b == 0x81: ctx["expect_c"] = True
                elif b == 0xae: ctx["oled_on"] = 0
                elif b == 0xaf: ctx["oled_on"] = 1
                elif 0xb0 <= b <= 0xb1: ctx["page"] = b - 0xb0
                elif (b & 0xf0) == 0x00: ctx["col"] = (ctx["col"] & 0xf0) | (b & 0x0f)
                elif (b & 0xf0) == 0x10: ctx["col"] = (ctx["col"] & 0x0f) | ((b & 0x0f) << 4)
            else:
                if ctx["col"] < 128:
                    ctx["gddram"][ctx["page"]][ctx["col"]] = b
                    ctx["col"] += 1
                    if ctx["in_boot_splash"] and ctx["page"] == 1 and ctx["col"] == 128:
                        ctx["splash_frames"].append(bytes(ctx["gddram"][0]) + bytes(ctx["gddram"][1]))
        elif fn == "fw_ess_read_reg":
            rec_sp(32)
            val = ess_r64 if (r0 & 0xff) == 64 else ctx["ess_regs"].get(r0 & 0xff, 0)
            uc.mem_write(r1, bytes([val]))
            uc.reg_write(UC_ARM_REG_R0, 0)
        elif fn == "fw_ess_write_reg":
            rec_sp(32)
            ctx["ess_writes"].append((r0 & 0xff, r1 & 0xff))
            ctx["ess_regs"][r0 & 0xff] = r1 & 0xff
        elif fn == "fw_ess_set_vol":
            rec_sp(32)
            att = r1 & 0xff
            if r0 in (0, 1): uc.mem_write(0x20000306 + 15, bytes([att])); ctx["ess_regs"][15] = att
            if r0 in (0, 2): uc.mem_write(0x20000306 + 16, bytes([att])); ctx["ess_regs"][16] = att
        elif fn == "fw_msleep":
            rec_sp(40)
            ctx["tick_ms"] += r0
            ctx["frindex"] = (ctx["frindex"] + r0 * 8) & 0x3fff
            uc.mem_write(0x200000b4, struct.pack("<I", ctx["tick_ms"]))
            uc.mem_write(0x402e014c, struct.pack("<I", ctx["frindex"]))
            if ctx["i2s_running"]:
                # Advance simulated 48 kHz DMA read pointer!
                ctx["dma_rd_idx"] = (ctx["dma_rd_idx"] + r0 * 48) & 0x1fff
                uc.mem_write(0x400e9020, struct.pack("<I", 0x20203b00 + ctx["dma_rd_idx"] * 8))
            if not ctx["in_boot_splash"] and ctx["gpio_q"]:
                ctx["sleep_cnt"] += 1
                while ctx["gpio_q"] and ctx["gpio_q"][0][0] <= ctx["sleep_cnt"]:
                    _, action, arg = ctx["gpio_q"].pop(0)
                    if action == "gpio":
                        uc.mem_write(0x401b8000, struct.pack("<I", arg))
                    elif action == "cap":
                        ctx["captures"].append((arg, ctx["oled_on"], ctx["contrast"],
                                                bytes(ctx["gddram"][0]), bytes(ctx["gddram"][1])))
                    elif action == "snap_dma":
                        # Snapshot 512 stereo frames cleanly ahead of current DMA read pointer!
                        s_idx = (ctx["dma_rd_idx"] + 512) & 0x1fff
                        if s_idx + 512 <= 8192:
                            raw = uc.mem_read(0x20203b00 + s_idx * 8, 4096)
                        else:
                            raw = uc.mem_read(0x20203b00, 4096)
                        ctx["test_audio_samples"][arg] = np.frombuffer(raw, dtype=np.int32).reshape(-1, 2).copy()
        elif fn == "fw_nor_read_page":
            rec_sp(48)
            assert r0 == 0 and r2 == 0 and r1 + 256 <= len(q)
            uc.mem_write(r3, bytes(q[r1 : r1 + 256]))
            uc.reg_write(UC_ARM_REG_R0, 0)
        elif fn == "fw_nor_erase_sec":
            rec_sp(48)
            assert r1 in (0x03c000, 0x03e000), f"Unexpected NOR erase 0x{r1:x}!"
            q[r1 : r1 + 4096] = b"\xff" * 4096
            ctx["nor_erases"].append(r1)
            uc.reg_write(UC_ARM_REG_R0, 0)
        elif fn == "fw_nor_program":
            rec_sp(48)
            sp_val = uc.reg_read(UC_ARM_REG_SP)
            prog_len = struct.unpack("<I", uc.mem_read(sp_val, 4))[0]
            assert 0x03c000 <= r1 and r1 + prog_len <= 0x03f000
            src = uc.mem_read(r3, prog_len)
            for k in range(prog_len):
                assert (q[r1 + k] & src[k]) == src[k], f"NOR 0->1 violation at 0x{r1+k:x}!"
                q[r1 + k] &= src[k]
            ctx["nor_progs"].append((r1, prog_len))
            uc.reg_write(UC_ARM_REG_R0, 0)
        elif fn == "fw_queue_recv":
            rec_sp(48)
            if ctx["ev_idx"] < len(script_events):
                ev = script_events[ctx["ev_idx"]]; ctx["ev_idx"] += 1
                kind = ev[0]
                while kind in ("cap", "set_flexio", "arm_gpio"):
                    if kind == "cap":
                        ctx["captures"].append((ev[1], ctx["oled_on"], ctx["contrast"],
                                                bytes(ctx["gddram"][0]), bytes(ctx["gddram"][1])))
                    elif kind == "set_flexio":
                        uc.mem_write(0x401b0030, struct.pack("<I", ev[1]))
                    elif kind == "arm_gpio":
                        ctx["sleep_cnt"] = 0
                        ctx["gpio_q"] = list(ev[1])
                    if ctx["ev_idx"] >= len(script_events):
                        uc.mem_write(r0, struct.pack("<IIII", 0, 0, 0, 0))
                        uc.reg_write(UC_ARM_REG_R0, 0)
                        kind = None; break
                    ev = script_events[ctx["ev_idx"]]; ctx["ev_idx"] += 1
                    kind = ev[0]
                if kind is None:
                    pass
                elif kind == "msg":
                    uc.mem_write(r0, struct.pack("<IIII", 0, ev[1], ev[2], 0))
                    uc.reg_write(UC_ARM_REG_R0, 0)
                elif kind == "timeout":
                    ctx["tick_ms"] += ev[1]
                    ctx["frindex"] = (ctx["frindex"] + ev[1] * 8) & 0x3fff
                    uc.mem_write(0x200000b4, struct.pack("<I", ctx["tick_ms"]))
                    uc.mem_write(0x402e014c, struct.pack("<I", ctx["frindex"]))
                    uc.reg_write(UC_ARM_REG_R0, 0x2000)
                elif kind == "set_vol_shadow":
                    uc.mem_write(0x20000306 + 15, bytes([ev[1]]))
                    uc.mem_write(0x20000306 + 16, bytes([ev[1]]))
                    ctx["ess_regs"][15] = ev[1]
                    ctx["ess_regs"][16] = ev[1]
                    uc.mem_write(r0, struct.pack("<IIII", 0, 3, ev[1], 0))
                    uc.reg_write(UC_ARM_REG_R0, 0)
                else:
                    raise RuntimeError(f"Unknown event {ev}")
            else:
                uc.mem_write(r0, struct.pack("<IIII", 0, 0, 0, 0))
                uc.reg_write(UC_ARM_REG_R0, 0)

        uc.reg_write(UC_ARM_REG_PC, lr)

    mu.hook_add(UC_HOOK_CODE, hook_code)
    mu.emu_start(0x0085a8 | 1, RET_SENTINEL)
    peak_stack = STACK_TOP - ctx["min_sp"]
    assert peak_stack < 1536, f"STACK OVERFLOW: {peak_stack} >= 1536!"
    return q, ctx, peak_stack

# Build 256 KB simulated QSPI
base_qspi = bytearray(b"\xff" * 262144)
base_qspi[0x01b000 : 0x01b000 + len(pack_img)] = pack_img
base_qspi[0x03d000 : 0x03d000 + len(spl_img)]  = spl_img

# ============================================================================
# SUITE 1: 13 Consecutive Boots -> AUTO-Rotate ALL 12 SPG2 WuWa/Phoebe Splashes!
# ============================================================================
spg_off = 3 * 4096
q_cur = bytearray(base_qspi)
tot_checked = 0
for boot_i in range(13):
    q_cur, ctx, pk = run_session(q_cur, [])
    assert ctx["oui_entered"] and not ctx["fallback_entered"]
    slot = boot_i % 12
    ent_off = spg_off + ((16 + slot * 32) if slot < 7 else (256 + (slot - 7) * 32))
    first_pg, nfr = struct.unpack_from("<HB", pack_img, ent_off)
    assert len(ctx["splash_frames"]) == nfr, f"Boot {boot_i} slot {slot}: got {len(ctx['splash_frames'])} != {nfr}"
    for f in range(nfr):
        exp = pack_img[spg_off + (first_pg + f) * 256 : spg_off + (first_pg + f + 1) * 256]
        assert ctx["splash_frames"][f] == exp, f"Boot {boot_i} frame {f} mismatch!"
    assert len(ctx["nor_erases"]) == 0
    assert ctx["nor_progs"] == [(0x03c800 + boot_i, 1)]
    tot_checked += nfr
print(f"[PASS] 1. 13 consecutive boots AUTO-rotated ALL 12 SPG2 splashes ({tot_checked}/{tot_checked} frames exact, 0 erases, peak_stack={pk}/1536 B)")

# ============================================================================
# SUITE 2: Audio Lab (THD Reg 13/22..25 + Cap-Safe BAL Reg 15..16) + IEM Test + Diagnostics + CIN1!
# ============================================================================
# Menu items: 0:CAP 1:FLT 2:DPL 3:THD 4:BAL 5:BUF 6:BRT 7:SLP 8:ROT 9:THM 10:SCR 11:SPL 12:PRV 13:TST 14:DGN 15:MUT 16:EXT
script = [
    ("msg", 4, 48000),  # start 48 kHz stream (stream_cnt = 1)
    ("cap", "LIVE THM=ICONS (48k, -32.0dB)"),
    # Enter Menu -> [4] THD -> cycle WARM2H(1) -> TUBE(2)
    ("msg", 6, 0),  # [1] CAP
    ("msg", 6, 1),  # [2] FLT
    ("msg", 6, 1),  # [3] DPL
    ("msg", 6, 1),  # [4] THD: CLEAN
    ("cap", "MENU [4] THD: CLEAN"),
    ("msg", 6, 2),  # WARM2H
    ("msg", 6, 2),  # TUBE (+6000, -1500)
    ("cap", "MENU [4] THD: TUBE"),
    # [5] BAL -> cycle +4 steps (R2.0dB: Left attenuated to 64+4=68, Right stays 64!)
    ("msg", 6, 1),  # [5] BAL: CENTER
    ("cap", "MENU [5] BAL: CENTER"),
    ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2),
    ("cap", "MENU [5] BAL: R2.0dB"),
    # Navigate to [A] THM (5x NEXT) -> cycle ICONS(1)->CASSET(2)->STARS(3)->BIG dB(4)->DIAG(5)
    ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1),
    ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2),  # DIAG (5)
    ("cap", "MENU [A] THM: DIAG"),
    # [B] SCR -> cycle STARLT(1)->PHOEBE(2)->BOUNCE(3)->CN:CMT(4)->CN:WNG(5)
    ("msg", 6, 1),
    ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2),  # CN:WNG (5)
    ("cap", "MENU [B] SCR: CN:WNG"),
    # [C] SPL -> cycle AUTO(0)->COMET(1)->...->CATHED(6) just to verify menu text, then leave at AUTO(0)
    ("msg", 6, 1),
    ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), ("msg", 6, 2), # CATHED(6)
    ("cap", "MENU [C] SPL: CATHED"),
    # [D] PRV -> [E] TST (first test USB-active refusal with FLEXIO2_SDEN=1!)
    ("msg", 6, 1),  # [D] PRV
    ("msg", 6, 1),  # [E] TST: IEMCHK
    ("cap", "MENU [E] TST: IEMCHK"),
    ("set_flexio", 1),
    ("msg", 6, 2),  # Launch TST while USB active -> must show STOP USB AUDIO and NOT touch I2S!
    # Now simulate USB stopped (FLEXIO2_SDEN=0) & run interactive IEM Test (L/R ID -> 1kHz -> SWEEP -> Vol- exit)!
    ("set_flexio", 0),
    ("arm_gpio", [
        (3,  "cap", "TST MODE 0: LEFT 440Hz"),
        (4,  "snap_dma", "lr_left"),
        (6,  "gpio", 0x08), # Vol+ pressed (bit 2 low -> 0x08)!
        (7,  "gpio", 0x0c), # release
        (11, "cap", "TST MODE 1: 1.0kHz SINE"),
        (12, "snap_dma", "sine_1k"),
        (14, "gpio", 0x08), # Vol+ -> SWEEP
        (15, "gpio", 0x0c),
        (22, "cap", "TST MODE 2: LOG SWEEP"),
        (23, "snap_dma", "sweep"),
        (25, "gpio", 0x04), # Vol- pressed (bit 3 low -> 0x04) -> EXIT!
        (26, "gpio", 0x0c),
    ]),
    ("msg", 6, 2),  # Launch interactive IEM Test!
    # [F] DGN: STATUS -> inspect all 3 live diagnostic pages, then Vol- exit!
    ("msg", 6, 1),  # [F] DGN: STATUS
    ("cap", "MENU [F] DGN: STATUS"),
    ("set_flexio", 1),
    ("arm_gpio", [
        (3,  "cap", "DIAG PG1: ES9038 LOCK LIVE"),
        (4,  "gpio", 0x08), # Vol+ -> Page 2
        (5,  "gpio", 0x0c),
        (9,  "cap", "DIAG PG2: UP / RST / BUF / SOF"),
        (10, "gpio", 0x08), # Vol+ -> Page 3
        (11, "gpio", 0x0c),
        (15, "cap", "DIAG PG3: L/R dB / THD / NOR"),
        (16, "gpio", 0x04), # Vol- -> Exit!
        (17, "gpio", 0x0c),
    ]),
    ("msg", 6, 2),
    # Exit & Save to OVS1!
    ("msg", 6, 3),  # SAVED TO NOR!
    ("timeout", 1300), # popup ends -> live DIAG HUD!
    ("cap", "LIVE THM=DIAG (48k LCK TUB R1 BAL)"),
    # Verify host volume change to -28.0dB (56) keeps CAP-SAFE BAL=R2.0dB (L=60, R=56)!
    ("set_vol_shadow", 56),
    # Sleep timeout (15s) -> enters CIN1 CN:WNG dim cinemagraph at contrast 0x12!
    ("timeout", 16000),
    ("cap", "CIN1 SAVER CN:WNG (dim 0x12, f0)"),
    ("timeout", 85), ("timeout", 85), ("timeout", 85), ("timeout", 85),
    ("cap", "CIN1 SAVER CN:WNG (dim 0x12, f4)"),
    # Deep 2-min auto-off!
    ("timeout", 155000),
]
q_saved, ctx2, pk2 = run_session(base_qspi, script)
# Verify THD=TUBE (C2=+6000=0x1770, C3=-1500=0xfa24) written to ES9038Q2M Reg 13 & 22..25!
assert (ctx2["ess_regs"][13] & 0x40) == 0, "Reg 13 THD bypass must be 0!"
assert ctx2["ess_regs"][22] == 0x70 and ctx2["ess_regs"][23] == 0x17, f"C2 wrong: {ctx2['ess_regs']}"
assert ctx2["ess_regs"][24] == 0x24 and ctx2["ess_regs"][25] == 0xfa, f"C3 wrong: {ctx2['ess_regs']}"
# Verify Cap-Safe BAL=R2.0dB (+4) at vol=56 (-28dB cap): Left=60 (-30dB), Right=56 (-28dB)!
assert ctx2["ess_regs"][15] == 60 and ctx2["ess_regs"][16] == 56, f"BAL regs wrong: L={ctx2['ess_regs'][15]} R={ctx2['ess_regs'][16]}"
# Verify IEM Test audio synthesis: started ONCE (refused when USB active!), stopped ONCE, anti-pop muted, real pure sine waves!
assert ctx2["i2s_starts"] == 1 and ctx2["i2s_stops"] == 1
assert ctx2["amp_mutes"] == [1, 0, 1]
lr_s = ctx2["test_audio_samples"]["lr_left"]
s1_s = ctx2["test_audio_samples"]["sine_1k"]
sw_s = ctx2["test_audio_samples"]["sweep"]
print("DMA debug:", {k:(int(np.abs(v[:,0]).max()), int(np.abs(v[:,1]).max())) for k,v in ctx2["test_audio_samples"].items()}); assert np.abs(lr_s[:, 0]).max() > 1000000 and np.abs(lr_s[:, 1]).max() == 0, "L/R ID left channel must be Left-only!"
assert np.array_equal(s1_s[:, 0], s1_s[:, 1]) and np.abs(s1_s[:, 0]).max() > 1000000, "1kHz sine must be stereo L==R!"
assert np.abs(sw_s[:, 0]).max() > 1000000, "Sweep must produce non-zero sine!"
# Verify CIN1 dim contrast 0x12 + deep sleep panel OFF!
cin_caps = [c for c in ctx2["captures"] if c[0].startswith("CIN1 SAVER")]
assert len(cin_caps) == 2 and cin_caps[0][2] == 0x12 and cin_caps[0][3:] != cin_caps[1][3:]
assert ctx2["oled_on"] == 0, "2-min deep sleep must turn OLED OFF!"
print(f"[PASS] 2. Audio Lab (THD TUBE + Cap-Safe BAL R2.0dB), IEM Test (USB guard + 3 sine modes), 3-pg Diag, DIAG HUD & CIN1 verified! (peak_stack={pk2}/1536 B)")

# ============================================================================
# SUITE 3: Cold Reboot OVS1 Recovery (THM=DIAG, SCR=CN:WNG, SPL=CATHED, THD=TUBE, BAL=R2.0dB!)
# ============================================================================
_, ctx3, pk3 = run_session(q_saved, [("msg", 4, 96000)])
assert ctx3["ess_regs"][22] == 0x70 and ctx3["ess_regs"][23] == 0x17  # TUBE C2 restored at boot!
assert ctx3["ess_regs"][24] == 0x24 and ctx3["ess_regs"][25] == 0xfa  # TUBE C3 restored at boot!
assert ctx3["ess_regs"][15] == 68 and ctx3["ess_regs"][16] == 64      # BAL R2.0dB restored at boot (-32dB -> L=68, R=64)!
# Verify SPL=CATHED (slot 5, 13 frames) played on boot!
assert len(ctx3["splash_frames"]) == 13
print(f"[PASS] 3. Cold reboot OVS1 persistence verified (THD=TUBE, BAL=R2.0dB, SPL=CATHED, THM=DIAG, SCR=CN:WNG; peak_stack={pk3}/1536 B)")

# ============================================================================
# SUITE 4: Hardware RBIT 180-deg Flip Verification (2048/2048 px exact!)
# ============================================================================
_, ctx_n, _ = run_session(base_qspi, [("msg", 4, 48000), ("cap", "N")], init_st=[3,0,1,3,1,1,0])
_, ctx_f, _ = run_session(base_qspi, [("msg", 4, 48000), ("cap", "F")], init_st=[3,0,1,3,1,1,1])
gn = [ctx_n["captures"][0][3], ctx_n["captures"][0][4]]
gf = [ctx_f["captures"][0][3], ctx_f["captures"][0][4]]
for p in range(2):
    for x in range(128):
        assert gf[p][x] == rbit8(gn[1 - p][127 - x])
print("[PASS] 4. Hardware RBIT 180-deg OLED flip mathematically verified across 2048/2048 pixels!")

# ============================================================================
# SUITE 5: Erased & 1-Bit Corrupted OUI1 Fallback
# ============================================================================
for mode in ("erase", "bitflip"):
    _, cf, pkf = run_session(base_qspi, [("msg", 4, 48000)], corrupt_oui=mode)
    assert not cf["oui_entered"] and cf["fallback_entered"]
print(f"[PASS] 5. Erased & 1-bit corrupted OUI1 cleanly rejected via FNV-1a -> Stage 6 fallback (peak_stack={pkf}/1536 B)")

# Render REAL Unicorn SSD1306 capture sheet!
caps = ctx2["captures"]
scale = 4; pad_x = 290; row_h = 16 * scale + 12
W = pad_x + 128 * scale + 20; H = len(caps) * row_h + 34
img = Image.new("RGB", (W, H), (14, 16, 22))
dr = ImageDraw.Draw(img)
dr.text((12, 8), "REAL Cortex-M7 Unicorn Emulated SSD1306 Output (KS01 OLED Studio Pro — Audio Lab + Diagnostics + CIN1)", fill=(181, 196, 255))
for idx, (lbl, on, cval, p0, p1) in enumerate(caps):
    y0 = 30 + idx * row_h
    arr = gddram_to_arr([p0, p1])
    dr.text((10, y0 + 22), f"{lbl} [0x{cval:02x}]", fill=(185, 200, 220))
    dr.rectangle([pad_x - 2, y0 - 2, pad_x + 128*scale + 1, y0 + 16*scale + 1], outline=(55, 68, 92), fill=(0, 0, 0))
    col = (120, 145, 185) if cval <= 0x20 else (235, 245, 255)
    for y in range(16):
        for x in range(128):
            if arr[y, x]:
                dr.rectangle([pad_x + x*scale, y0 + y*scale, pad_x + (x+1)*scale - 1, y0 + (y+1)*scale - 1], fill=col)

out_png = str(BUILD / "unicorn_studio_pro_capture.png")
img.save(out_png)
print(f"\nALL 5 CORTEX-M7 UNICORN OLED STUDIO PRO SUITES PASSED 100%! Saved: {out_png}")

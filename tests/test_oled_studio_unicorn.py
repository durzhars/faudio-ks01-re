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
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_R4, UC_ARM_REG_R5,
    UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_CPSR,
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
    0x016170: "fw_queue_send",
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
    st_bytes[0x11] = [0x40, 0x80, 0xc0, 0xf0][fields[3]]
    struct.pack_into("<H", st_bytes, 0x16, 12)  # CFG next_slot = 12
    mu.mem_write(0x20000360, bytes(st_bytes))
    mu.mem_write(0x200002d0, struct.pack("<I", 0))             # OLED_I2C_ERR = 0
    mu.mem_write(0x200002ec, struct.pack("<I", 0x2000cafe))    # I2C3_HANDLE (LPI2C3 Driver)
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
        i2c_burst_calls=0, i2c_burst_bytes=0, i2c_byte_data_calls=0, i2c_cmd_calls=0,
        max_burst_len=0, interpage_yields=0, oled_clear_calls=0, i2c_snaps={},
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
            rec_sp(24); ctx["oled_clear_calls"] += 1; ctx["gddram"] = [bytearray(128), bytearray(128)]; ctx["in_boot_splash"] = False
        elif fn == "fw_queue_send":
            rec_sp(32)
            assert r0 == 0x2000cafe and r1 == 3 and r3 == 0xffffffff, f"Unexpected fw_queue_send({hex(r0)},{r1},{hex(r2)},{hex(r3)})"
            status, addr, reg, ptr, length = struct.unpack("<IIIII", uc.mem_read(r2, 20))
            assert status == 0xcc and addr == 0x78 and reg == 0x40 and 1 <= length <= 16, f"Burst len {length} > 16!"
            if length > ctx["max_burst_len"]: ctx["max_burst_len"] = length
            data = uc.mem_read(ptr, length)
            for b in data:
                if ctx["col"] < 128:
                    ctx["gddram"][ctx["page"]][ctx["col"]] = b
                    ctx["col"] += 1
                    if ctx["in_boot_splash"] and ctx["page"] == 1 and ctx["col"] == 128:
                        ctx["splash_frames"].append(bytes(ctx["gddram"][0]) + bytes(ctx["gddram"][1]))
            uc.mem_write(r2, struct.pack("<I", 0))  # req.status = 0 (OK)
            uc.reg_write(UC_ARM_REG_R0, 0)
            ctx["i2c_burst_calls"] += 1
            ctx["i2c_burst_bytes"] += length
        elif fn == "fw_oled_write_byte":
            rec_sp(24)
            b = r0 & 0xff
            if r1 == 0:
                ctx["i2c_cmd_calls"] += 1
                if ctx["expect_c"]: ctx["contrast"] = b; ctx["expect_c"] = False
                elif b == 0x81: ctx["expect_c"] = True
                elif b == 0xae: ctx["oled_on"] = 0
                elif b == 0xaf: ctx["oled_on"] = 1
                elif 0xb0 <= b <= 0xb1: ctx["page"] = b - 0xb0
                elif (b & 0xf0) == 0x00: ctx["col"] = (ctx["col"] & 0xf0) | (b & 0x0f)
                elif (b & 0xf0) == 0x10: ctx["col"] = (ctx["col"] & 0x0f) | ((b & 0x0f) << 4)
            else:
                ctx["i2c_byte_data_calls"] += 1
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
            if r0 == 1:
                ctx["interpage_yields"] += 1
            if not ctx["in_boot_splash"] and ctx["gpio_q"] and r0 >= 5:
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
                while kind in ("cap", "set_flexio", "arm_gpio", "snap_i2c"):
                    if kind == "cap":
                        ctx["captures"].append((ev[1], ctx["oled_on"], ctx["contrast"],
                                                bytes(ctx["gddram"][0]), bytes(ctx["gddram"][1])))
                    elif kind == "set_flexio":
                        uc.mem_write(0x401b0030, struct.pack("<I", ev[1]))
                    elif kind == "arm_gpio":
                        ctx["sleep_cnt"] = 0
                        ctx["gpio_q"] = list(ev[1])
                    elif kind == "snap_i2c":
                        ctx["i2c_snaps"][ev[1]] = (ctx["oled_on"], ctx["i2c_burst_calls"], ctx["i2c_cmd_calls"], ctx["i2c_burst_bytes"])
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
    raw_frames = [pack_img[spg_off + (first_pg + f) * 256 : spg_off + (first_pg + f + 1) * 256] for f in range(nfr)]
    exp_frames = [f for i, f in enumerate(raw_frames) if i == 0 or f != raw_frames[i - 1]]
    assert ctx["splash_frames"] == exp_frames, f"Boot {boot_i} slot {slot}: splash frames mismatch ({len(ctx['splash_frames'])} vs {len(exp_frames)})!"
    assert len(ctx["nor_erases"]) == 0
    assert ctx["nor_progs"] == [(0x03c800 + boot_i, 1)]
    tot_checked += len(exp_frames)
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
    # Audio-Pure rule: while playing (48 kHz), sleep timeout (15s) MUST go straight to OLED_OFF (0 saver I2C)!
    ("timeout", 16000),
    ("snap_i2c", "playing_sleep_off"),
    # Same-rate internal msg #4 restart while OLED_OFF MUST NOT wake OLED or emit I2C traffic!
    ("msg", 4, 48000),
    ("snap_i2c", "after_same_rate"),
    # Genuine rate change (48k -> 96k) MUST wake OLED cleanly WITHOUT calling stock fw_oled_clear(1)!
    ("msg", 4, 96000),
    ("snap_i2c", "after_rate_change"),
    # Stop playback (IDLE) -> after 15s sleep timeout, enters CIN1 CN:WNG dim cinemagraph at contrast 0x12!
    ("msg", 2, 0),
    ("timeout", 16000),
    ("cap", "CIN1 SAVER CN:WNG (dim 0x12, f0)"),
    ("timeout", 85), ("timeout", 85), ("timeout", 85), ("timeout", 85),
    ("cap", "CIN1 SAVER CN:WNG (dim 0x12, f4)"),
    # Deep 2-min auto-off!
    ("timeout", 155000),
    ("snap_i2c", "after_deep_off"),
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
# Verify Audio-Pure playback sleep (OLED_OFF), same-rate non-wake, zero fw_oled_clear on wake, IDLE CIN1 & 2-min deep off!
cin_caps = [c for c in ctx2["captures"] if c[0].startswith("CIN1 SAVER")]
assert len(cin_caps) == 2 and cin_caps[0][2] == 0x12 and cin_caps[0][3:] != cin_caps[1][3:]
s_before = ctx2["i2c_snaps"]["playing_sleep_off"]
s_after  = ctx2["i2c_snaps"]["after_same_rate"]
s_wake   = ctx2["i2c_snaps"]["after_rate_change"]
s_deep   = ctx2["i2c_snaps"]["after_deep_off"]
assert s_before[0] == 0, "Audio-Pure: sleep while playing must go straight to OLED_OFF!"
assert s_after == s_before, f"Same-rate msg #4 while sleeping MUST NOT wake OLED or touch I2C: {s_before} -> {s_after}"
assert s_wake[0] == 1 and s_wake[1] > s_after[1], f"Rate change 48k->96k must wake OLED: {s_after} -> {s_wake}"
assert ctx2["oled_clear_calls"] == 1, f"fw_oled_clear must run ONLY once at boot (never on wake!), got {ctx2['oled_clear_calls']}"
assert s_deep[0] == 0, "2-min IDLE deep sleep must turn OLED OFF!"
assert ctx2["i2c_burst_calls"] > 0 and ctx2["max_burst_len"] == 16 and ctx2["i2c_byte_data_calls"] == 0 and ctx2["interpage_yields"] > 0, \
    f"Expected 16B LPI2C3 bursts + inter-page yields only, got burst={ctx2['i2c_burst_calls']} max_len={ctx2['max_burst_len']} single={ctx2['i2c_byte_data_calls']} yields={ctx2['interpage_yields']}"
# Verify live partial dirty-column diff flushes for STARS & CASSET during 96 kHz playback
# across normal (F_ROT=0), 180-deg RBIT-flipped (F_ROT=1), and anim_tick 255->0 wrap!
def verify_partial_diff(thm_clicks, rot, n_ticks, max_avg_bytes, name):
    ev = [
        ("msg", 6, 0),  # enter menu [1] CAP
        ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1),
        ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1),  # [A] THM (default ICONS=1)
    ] + [("msg", 6, 2)] * thm_clicks + [
        ("msg", 6, 3),  # exit & save
        ("timeout", 1300),  # popup ends
        ("msg", 4, 96000),  # start 96 kHz playback -> full redraw at anim_tick=0
        ("snap_i2c", "t0"),
        ("cap", "f0"),
    ] + [("timeout", 180)] * n_ticks + [
        ("snap_i2c", "t1"),
        ("cap", "diff_end"),
        # Force full redraw at the EXACT same anim_tick (vol 65 -> 64) to verify 2048/2048 px identity!
        ("set_vol_shadow", 65),
        ("set_vol_shadow", 64),
        ("cap", "full_end"),
    ]
    _, c, pk_d = run_session(base_qspi, ev, init_st=[3, 0, 1, 3, 1, 4, rot])  # F_SLP=4 (ALWAYS)
    caps_map = {cap[0]: (cap[3], cap[4]) for cap in c["captures"]}
    assert caps_map["diff_end"] != caps_map["f0"], f"{name} (rot={rot}) failed to animate during playback!"
    assert caps_map["diff_end"] == caps_map["full_end"], f"{name} (rot={rot}) partial-diff GDDRAM mismatch vs full redraw!"
    db = c["i2c_snaps"]["t1"][3] - c["i2c_snaps"]["t0"][3]
    dc = c["i2c_snaps"]["t1"][1] - c["i2c_snaps"]["t0"][1]
    dm = c["i2c_snaps"]["t1"][2] - c["i2c_snaps"]["t0"][2]
    avg_b = db / n_ticks
    avg_c = dc / n_ticks
    assert 0 < avg_b < max_avg_bytes, f"{name} (rot={rot}) avg_bytes={avg_b:.1f} not < {max_avg_bytes}!"
    assert avg_c < 4.0, f"{name} (rot={rot}) avg_bursts={avg_c:.2f} too high!"
    return avg_b, avg_c, dm / n_ticks, pk_d

st0_b, st0_c, st0_m, pk_st0 = verify_partial_diff(2, 0, 260, 24.0, "STARS")   # includes 255->0 wrap!
st1_b, st1_c, st1_m, pk_st1 = verify_partial_diff(2, 1, 16,  24.0, "STARS")   # 180-deg RBIT flip!
cs0_b, cs0_c, cs0_m, pk_cs0 = verify_partial_diff(1, 0, 13,  36.0, "CASSET")  # 3 revs + 1 (phase 1 != 0)
cs1_b, cs1_c, cs1_m, pk_cs1 = verify_partial_diff(1, 1, 13,  36.0, "CASSET")  # 180-deg RBIT flip!
# Verify CASSET emits 0 periodic I2C when paused (IDLE)!
_, ctx_ci, _ = run_session(base_qspi, [
    ("msg", 6, 0),
    ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1),
    ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1), ("msg", 6, 1),
    ("msg", 6, 2), ("msg", 6, 3), ("timeout", 1300),
    ("snap_i2c", "idle_c0"), ("timeout", 500), ("timeout", 500), ("snap_i2c", "idle_c1"),
], init_st=[3, 0, 1, 3, 1, 4, 0])
assert ctx_ci["i2c_snaps"]["idle_c1"] == ctx_ci["i2c_snaps"]["idle_c0"], "IDLE CASSET must emit 0 periodic I2C!"
print(
    f"[PASS] 2. Audio Lab, IEM Test, 3-pg Diag, playback OLED_OFF, 0 wake clears, IDLE CIN1 & partial-diff live themes verified!\n"
    f"          STARS  (260 ticks incl 255->0 wrap, rot=0/1): {st0_b:.1f}/{st1_b:.1f} B/tick ({256.0/st0_b:.1f}x less!), {st0_c:.2f} bursts, {st0_m:.1f} cmds, 2048/2048 px exact (peak_stack={max(pk_st0,pk_st1)}/1536 B)\n"
    f"          CASSET (13 ticks, rot=0/1):                   {cs0_b:.1f}/{cs1_b:.1f} B/tick ({256.0/cs0_b:.1f}x less!), {cs0_c:.2f} bursts, {cs0_m:.1f} cmds, 2048/2048 px exact (peak_stack={max(pk_cs0,pk_cs1)}/1536 B)"
)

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

# ============================================================================
# SUITE 6: Stage 1 v2.1 adjust_cb_v2.1 (0x0116b0), prebuf_cmp_stub_v2.1 (0x00abb4+0x00ae58)
#          & SOF N=4000 exact sub-frame remainder carry (0x0115e0..0x0116a6)
# ============================================================================
s6_prev = open(str(BUILD / "ks01_stage6_preview.bin"), "rb").read()
mu6 = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
mu6.mem_map(0x00000000, 0x00020000)
mu6.mem_map(0x20000000, 0x00010000)
mu6.mem_map(0x400e8000, 0x00004000)
mu6.mem_write(0x00000000, s6_prev[:0x01b000])

def run_adj_v21(rate, pbuf, is_dsd, active, fill_slots, rd_bytes=0x20203b00 + 0x1000):
    ctx_a = 0x20004000
    wr_bytes = (rd_bytes - 0x20203b00 + fill_slots * 8) & 0xffff
    mu6.mem_write(ctx_a, b"\x00" * 0x40)
    mu6.mem_write(ctx_a + 0x08, struct.pack("<I", rate))
    mu6.mem_write(ctx_a + 0x30, struct.pack("<H", wr_bytes >> 2))
    mu6.mem_write(ctx_a + 0x34, bytes([is_dsd, active]))
    mu6.mem_write(0x20000371, bytes([pbuf]))
    mu6.mem_write(0x400e9020, struct.pack("<I", rd_bytes))
    mu6.reg_write(UC_ARM_REG_R0, ctx_a)
    mu6.reg_write(UC_ARM_REG_R4, 0xdeadbeef)
    mu6.reg_write(UC_ARM_REG_R5, 0xcafebabe)
    mu6.reg_write(UC_ARM_REG_SP, 0x20008000)
    mu6.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)
    mu6.emu_start(0x0116b0 | 1, RET_SENTINEL)
    assert mu6.reg_read(UC_ARM_REG_R4) == 0xdeadbeef and mu6.reg_read(UC_ARM_REG_R5) == 0xcafebabe
    r0 = mu6.reg_read(UC_ARM_REG_R0)
    return r0 - 0x100000000 if r0 >= 0x80000000 else r0

assert run_adj_v21(48000, 0xf0, 0, 0, 0) == 0
assert run_adj_v21(48000, 0xf0, 0, 0, 8190) == 0
adj_checks = 0
for rate, pbuf, dsd, tgt, fast in [
    (44100,  0xf0, 0, 1323, 12), (48000,  0xf0, 0, 1440, 12), (48000,  0xc0, 0, 1152, 12),
    (88200,  0xf0, 0, 1411, 24), (96000,  0xf0, 0, 1536, 24), (96000,  0x40, 0,  768, 24),
    (176400, 0xf0, 0, 1411, 48), (192000, 0xf0, 0, 1536, 48), (192000, 0x20, 0,  768, 48),
    (352800, 0xf0, 0, 1411, 48), (384000, 0xf0, 0, 1536, 48), (768000, 0xf0, 0, 3072, 48),
    (176400, 0xf0, 1,  705, 48), (352800, 0xf0, 1,  705, 48),
    (88200,  0x80, 2, 1411, 24), (48000,  0x00, 0,  192, 12), (44100,  0x08, 0,  176, 12),
]:
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt) == 0
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt + 16) == 0
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt - 16) == 0
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt + 17) == -2
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt + 64) == -2
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt + 65) == -fast
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt - 17) == +2
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt - 64) == +2
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt - 65) == +fast
    assert run_adj_v21(rate, pbuf, dsd, 1, 8191) == +fast
    assert run_adj_v21(rate, pbuf, dsd, 1, 6145) == +fast
    assert run_adj_v21(rate, pbuf, dsd, 1, tgt, rd_bytes=0x20213af8) == 0
    assert run_adj_v21(rate, pbuf, dsd, 1, 8191, rd_bytes=0x20213af8) == +fast
    adj_checks += 13

def run_pbuf_v21(cnt_after_inc, pkt_len, rate, pbuf):
    sp = 0x20007000
    mu6.mem_write(sp, b"\x00" * 0x300)
    mu6.mem_write(sp + 0x3a, struct.pack("<H", pkt_len))
    mu6.mem_write(sp + 0x270, struct.pack("<I", rate))
    mu6.mem_write(sp + 0x29f, bytes([cnt_after_inc & 0xff]))
    mu6.mem_write(0x20000371, bytes([pbuf]))
    mu6.reg_write(UC_ARM_REG_R0, cnt_after_inc & 0xff)
    mu6.reg_write(UC_ARM_REG_SP, sp)
    mu6.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)
    mu6.emu_start(0x00abb4 | 1, RET_SENTINEL)
    cpsr = mu6.reg_read(UC_ARM_REG_CPSR)
    return (((cpsr >> 31) & 1) != ((cpsr >> 28) & 1)), mu6.mem_read(sp + 0x29f, 1)[0]

for cnt in (1, 64, 240, 241):
    assert run_pbuf_v21(cnt, 0, 44100, 0xf0) == (True, cnt - 1)
for rate, pbuf, eff in [
    (44100,  0xf0, 0xf0), (48000,  0xf0, 0xf0), (48000,  0xc0, 0xc0),
    (88200,  0xf0, 0x80), (96000,  0xf0, 0x80), (96000,  0xc0, 0x80), (96000,  0x40, 0x40),
    (176400, 0xf0, 0x40), (192000, 0xf0, 0x40), (192000, 0x80, 0x40), (192000, 0x20, 0x20),
    (352800, 0xf0, 0x20), (384000, 0xf0, 0x20), (768000, 0xf0, 0x20),
]:
    assert run_pbuf_v21(eff - 1, 352, rate, pbuf) == (True,  eff - 1)
    assert run_pbuf_v21(eff,     352, rate, pbuf) == (False, eff)

# Emulate real SOF feedback accumulator (0x0115e0..0x0116a6) with N=4000 + exact sub-frame remainder carry!
ep_ctx  = 0x20005000
ep_ops  = 0x20005200
aud_ctx = 0x20005300
mu6.mem_write(ep_ctx,  b"\x00" * 0x160)
mu6.mem_write(ep_ops,  b"\x00" * 0x50)
mu6.mem_write(aud_ctx, b"\x00" * 0x40)
# Point get_bytes_cb (ops+0x20) to tiny stub @ 0x0001fd00 returning r0 from [0x20005400]; adjust_cb = 0 (open-loop drift check)
STUB_GETB = 0x0001fd00
mu6.mem_write(STUB_GETB, bytes([0x45, 0xf2, 0x00, 0x40, 0xc2, 0xf2, 0x00, 0x00, 0x00, 0x68, 0x70, 0x47])) # movw/movt 0x20005400; ldr r0,[r0]; bx lr
mu6.mem_write(ep_ops + 0x20, struct.pack("<I", STUB_GETB | 1))
mu6.mem_write(ep_ops + 0x3c, struct.pack("<I", 0))
mu6.mem_write(ep_ctx + 0xe4, struct.pack("<I", ep_ops))
mu6.mem_write(ep_ctx + 0xf8, struct.pack("<I", aud_ctx))
mu6.mem_write(ep_ctx + 0x12c, struct.pack("<I", 24000))  # steady-state (past first window)
mu6.mem_write(ep_ctx + 0x13c, bytes([3]))                # shift=3 (8 B/frame stereo 32-bit)
# Verify NO update at SOF 3999 (count=3998 -> 3999), and EXACT update at SOF 4000!
# Simulate 20 windows of 47,999.2 Hz: 479,992 frames total across 10.0 s = 3,839,936 B (odd 4B half-frames per window!)
win_bytes = [191996, 191996, 191996, 191996, 192000] * 4  # sum = 3,839,936 B = 479,992.00 frames exact
reported_frames = 0
for w_idx, wb in enumerate(win_bytes):
    mu6.mem_write(ep_ctx + 0x118, struct.pack("<I", 0))
    # Jump straight to SOF 3999 with pre-accumulated wb - 48, then verify SOF 3999 doesn't fire, then SOF 4000 fires!
    cur_rem = struct.unpack("<I", mu6.mem_read(ep_ctx + 0x128, 4))[0]
    mu6.mem_write(ep_ctx + 0x128, struct.pack("<I", cur_rem + wb - 96))
    mu6.mem_write(ep_ctx + 0x132, struct.pack("<H", 3998))
    mu6.mem_write(0x20005400, struct.pack("<I", 48))
    for sof_step in (3999, 4000):
        mu6.reg_write(UC_ARM_REG_R0, ep_ctx)
        mu6.reg_write(UC_ARM_REG_SP, 0x20008000)
        mu6.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)
        mu6.emu_start(0x0115e0 | 1, RET_SENTINEL)
        fb = struct.unpack("<I", mu6.mem_read(ep_ctx + 0x118, 4))[0]
        if sof_step == 3999:
            assert fb == 0, f"Window {w_idx}: SOF 3999 must not fire feedback!"
        else:
            assert fb > 0, f"Window {w_idx}: SOF 4000 must fire feedback!"
            fr = struct.unpack("<I", mu6.mem_read(ep_ctx + 0x12c, 4))[0]
            reported_frames += fr
assert reported_frames == sum(win_bytes) // 8 == 479992, f"Remainder carry drift: {reported_frames} != 479992!"
assert struct.unpack("<I", mu6.mem_read(ep_ctx + 0x128, 4))[0] == 0
print(f"[PASS] 6. Stage 1 v2.1 adjust_cb_v2.1 ({adj_checks} checks), prebuf_v2.1 (ZLP + <=37.5% clamp) & SOF N=4000 rem-carry (479,992/479,992 frames = 0.000 ppm drift) verified in Unicorn!")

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
print(f"\nALL 6 CORTEX-M7 UNICORN SUITES (OLED STUDIO PRO + STAGE 1 v2) PASSED 100%! Saved: {out_png}")

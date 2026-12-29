#!/usr/bin/env python3
"""
build_oled_studio.py - Links:
  1. ks01_oled_studio.o -> ITCM 0x0001b000..0x0001deff ("OUI1", 3 sectors = 12,288 B)
     + bundles SPG2 gallery (12 sectors = 48 KB) + CIN1 cinemagraphs (12 sectors = 48 KB)
     -> build/ks01_oled_studio_demo.bin (110,592 B = 27 sectors for 0x01b000..0x035fff)
  2. ks01_stage7_loader.o -> Stage 7 minimal loader blobs:
     - STAGE7_LCD_008 (0x0085a8..0x008807, <= 608 B in 0x008000)
     - STAGE7_OUI_00C (0x00c970..0x00ca7f, <= 272 B in 0x00c000)
     -> build/stage7_blobs_gen.h + build/ks01_stage7_preview.bin (when KS01_BACKUP is present)
"""
import os, struct, capstone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
BUILD.mkdir(parents=True, exist_ok=True)
SCR = str(BUILD)
BACKUP = os.environ.get("KS01_BACKUP", str(ROOT / "local/backups/ks01_qspi_backup.bin"))
SPG_BIN = os.environ.get("KS01_SPG_BIN", str(BUILD / "demo_spg2_gallery.bin"))
CIN_BIN = os.environ.get("KS01_CIN_BIN", str(BUILD / "demo_cin1_savers.bin"))
OUT_PACK = os.environ.get("KS01_OUT_PACK", str(BUILD / "ks01_oled_studio_demo.bin"))

FW_SYMS = {
    "fw_queue_init":      0x00e688,
    "fw_queue_recv":      0x016130,
    "fw_queue_send":      0x016170,
    "fw_msleep":          0x017058,
    "fw_oled_init":       0x00fa40,
    "fw_boot_splash":     0x00f780,
    "fw_oled_clear":      0x008938,
    "fw_oled_write_byte": 0x008a20,
    "fw_set_pcm_led":     0x00fed8,
    "fw_ess_read_reg":    0x00ca80,
    "fw_ess_write_reg":   0x00caa0,
    "fw_ess_mute":        0x00b5c0,
    "fw_ess_set_vol":     0x00b730,
    "fw_nor_read_page":   0x00daa8,
    "fw_nor_erase_sec":   0x00d8a8,
    "fw_nor_program":     0x00d9c8,
    "fw_get_mclk":        0x00abe0,
    "fw_ess_set_rate":    0x00acc8,
    "fw_amp_mute":        0x00bfe8,
    "fw_i2s_start":       0x00cad8,
    "fw_i2s_stop":        0x00ce50,
    "fw_flexio_clk":      0x00cf78,
    "s6_oled_apply_hw":   0x00af8c,
    "s6_oled_set_power":  0x00b5dc,
    "s6_draw_combined":   0x00acd4,
    "s6_draw_popup_idx":  0x00ad78,
    "s6_menu_handle":     0x00f850,
}

def enc_bl(pc, tgt, is_jump=False):
    diff = tgt - (pc + 4)
    assert -16777216 <= diff <= 16777214 and (diff & 1) == 0, f"branch out of range: 0x{pc:x} -> 0x{tgt:x}"
    S = (diff >> 24) & 1
    I1 = (diff >> 23) & 1; I2 = (diff >> 22) & 1
    J1 = (~(I1 ^ S)) & 1;  J2 = (~(I2 ^ S)) & 1
    imm10 = (diff >> 12) & 0x3ff; imm11 = (diff >> 1) & 0x7ff
    hw1 = 0xf000 | (S << 10) | imm10
    hw2 = (0x9000 if is_jump else 0xd000) | (J1 << 13) | (J2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)

def fnv1a_32(data):
    h = 0x811c9dc5
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xffffffff
    return h

def align4(n): return (n + 3) & ~3

def parse_elf(path):
    elf = open(path, "rb").read()
    e_shoff = struct.unpack_from("<I", elf, 32)[0]
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", elf, 46)
    shstr_off = struct.unpack_from("<I", elf, e_shoff + e_shstrndx * e_shentsize + 16)[0]
    sections, sec_by_name = [], {}
    for i in range(e_shnum):
        sh = e_shoff + i * e_shentsize
        sh_name, sh_type, sh_flags, sh_addr, sh_off, sh_size, sh_link, sh_info, sh_align, sh_entsz = \
            struct.unpack_from("<IIIIIIIIII", elf, sh)
        end = elf.index(b"\0", shstr_off + sh_name)
        name = elf[shstr_off + sh_name:end].decode()
        s = dict(idx=i, name=name, type=sh_type, flags=sh_flags, off=sh_off, size=sh_size,
                 link=sh_link, info=sh_info, align=sh_align, entsz=sh_entsz,
                 data=bytearray(elf[sh_off:sh_off + sh_size]))
        sections.append(s); sec_by_name[name] = s
    for bad in (".text", ".rodata", ".data", ".bss"):
        if bad in sec_by_name and sec_by_name[bad]["size"] > 0:
            raise RuntimeError(f"{path}: unexpected non-empty {bad}: {sec_by_name[bad]['size']} B")
    symsec = sec_by_name[".symtab"]
    strsec = sections[symsec["link"]]
    symbols = []
    for off in range(0, symsec["size"], 16):
        st_name, st_val, st_size, st_info, st_other, st_shndx = struct.unpack_from("<IIIBBH", symsec["data"], off)
        end = strsec["data"].index(b"\0", st_name)
        symbols.append(dict(name=strsec["data"][st_name:end].decode(), val=st_val, size=st_size,
                            type=st_info & 0xf, bind=st_info >> 4, shndx=st_shndx))
    return sections, sec_by_name, symbols

def relocate_and_audit(sections, sec_by_name, symbols, sec_vma, code_secs, extra_syms=None):
    ext = dict(FW_SYMS)
    if extra_syms: ext.update(extra_syms)
    rel_cnt = 0
    for s in sections:
        if s["type"] != 9: continue
        tsec = sections[s["info"]]; tname = tsec["name"]
        if tname not in sec_vma:
            if tname.startswith(".ARM.exidx"): continue
            raise RuntimeError(f"Unhandled reloc section {tname}")
        base = sec_vma[tname]; buf = tsec["data"]
        for off in range(0, s["size"], 8):
            r_offset, r_info = struct.unpack_from("<II", s["data"], off)
            r_type = r_info & 0xff; sym = symbols[r_info >> 8]
            if sym["shndx"] == 0:
                assert sym["name"] in ext, f"Unresolved extern: {sym['name']}"
                sym_addr = ext[sym["name"]] | 1; is_func = True
            else:
                sym_sec = sections[sym["shndx"]]["name"]
                assert sym_sec in sec_vma, f"Unplaced symbol section {sym_sec}"
                sym_addr = sec_vma[sym_sec] + sym["val"]
                is_func = (sym["type"] == 2) or ((sym["val"] & 1) != 0)
                if sym["type"] == 2: sym_addr |= 1
            pc = base + r_offset
            if r_type in (10, 30):
                assert is_func
                hw1, hw2 = struct.unpack_from("<HH", buf, r_offset)
                assert hw1 == 0xf7ff and hw2 in (0xfffe, 0xbffe)
                buf[r_offset:r_offset + 4] = enc_bl(pc, sym_addr & ~1, is_jump=(r_type == 30))
                rel_cnt += 1
            elif r_type == 2:
                assert (pc & 3) == 0, f"Misaligned ABS32 at 0x{pc:06x}"
                addend = struct.unpack_from("<I", buf, r_offset)[0]
                struct.pack_into("<I", buf, r_offset, (sym_addr + addend) & 0xffffffff)
                rel_cnt += 1
            else:
                raise RuntimeError(f"Unsupported reloc {r_type} in {tname}+0x{r_offset:x}")

    md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB | capstone.CS_MODE_MCLASS)
    valid_targets = set(ext.values())
    for sym in symbols:
        if sym["type"] == 2 and sym["shndx"] != 0:
            valid_targets.add(sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1))

    map_syms = {}
    for sym in symbols:
        if sym["name"].startswith(("$t", "$d")) and sym["shndx"] < len(sections):
            map_syms.setdefault(sections[sym["shndx"]]["name"], []).append((sym["val"], sym["name"][:2]))
    for k in map_syms: map_syms[k].sort()

    bl_cnt = ldr_cnt = 0
    for sn in code_secs:
        lo = sec_vma[sn]; d = sec_by_name[sn]["data"]; sz = len(d)
        rn = f".rel{sn}"
        if rn in sec_by_name:
            rs = sec_by_name[rn]
            for off in range(0, rs["size"], 8):
                r_offset, r_info = struct.unpack_from("<II", rs["data"], off)
                if (r_info & 0xff) in (10, 30):
                    pc = lo + r_offset
                    ins = list(md.disasm(bytes(d[r_offset:r_offset + 4]), pc))
                    assert len(ins) == 1
                    tgt = int(ins[0].op_str.lstrip("#"), 0)
                    assert tgt in valid_targets, f"Bad branch target 0x{tgt:06x} at 0x{pc:06x}"
                    bl_cnt += 1
        ms = map_syms.get(sn, [(0, "$t")])
        for idx, (off, kind) in enumerate(ms):
            end = ms[idx + 1][0] if idx + 1 < len(ms) else sz
            if kind != "$t" or end <= off: continue
            for ins in md.disasm(bytes(d[off:end]), lo + off):
                if ins.mnemonic in ("ldr", "ldr.w") and "[pc" in ins.op_str:
                    parts = ins.op_str.split("#")
                    imm = int(parts[1].rstrip("]"), 0) if len(parts) > 1 else 0
                    eff = ((ins.address + 4) & ~3) + imm
                    assert (eff & 3) == 0 and lo <= eff <= lo + sz - 4, f"Bad LDR at 0x{ins.address:06x}"
                    ldr_cnt += 1
    return rel_cnt, bl_cnt, ldr_cnt

# ============================================================================
# 1. Link Resident ITCM OLED Studio Engine ("OUI1" @ 0x0001b000..0x0001deff)
# ============================================================================
secs1, byn1, syms1 = parse_elf(f"{SCR}/ks01_oled_studio.o")
OUI_BASE = 0x0001b000
vma1 = {}
vma1[".sec_entry"] = OUI_BASE
vma1[".sec_code"]  = align4(vma1[".sec_entry"] + byn1[".sec_entry"]["size"])
vma1[".sec_ro"]    = align4(vma1[".sec_code"]  + byn1[".sec_code"]["size"])
raw1 = (vma1[".sec_ro"] + byn1[".sec_ro"]["size"]) - OUI_BASE
len1 = (raw1 + 255) & ~255
assert len1 <= 12032, f"OUI1 overflow: {len1} > 12032 B!"
for sym in syms1:
    if sym["name"] == "oui_lcd_thread":
        assert vma1[secs1[sym["shndx"]]["name"]] + (sym["val"] & ~1) == OUI_BASE

r1, b1, l1 = relocate_and_audit(secs1, byn1, syms1, vma1, [".sec_entry", ".sec_code"])
print("=== 1. Resident ITCM OLED Studio Engine (OUI1 @ 0x0001b000) ===")
for sn in (".sec_entry", ".sec_code", ".sec_ro"):
    v = vma1[sn]; sz = byn1[sn]["size"]
    print(f"  {sn:<12s}: 0x{v:06x}..0x{v+sz-1:06x} ({sz:4d} B)")
print(f"  Total raw: {raw1} B -> padded {len1} B ({len1//256}/47 pages, {12032-len1} B spare in 12 KB!)")
print(f"  Verified {r1} relocs, {b1} BL/B.W, {l1} PC-rel LDRs!")

oui_code = bytearray(len1)
for sn in (".sec_entry", ".sec_code", ".sec_ro"):
    off = vma1[sn] - OUI_BASE
    d = byn1[sn]["data"]
    oui_code[off:off + len(d)] = d

oui_crc = fnv1a_32(oui_code)
oui_hdr = bytearray(256)
struct.pack_into("<4sIII", oui_hdr, 0, b"OUI1", len1, OUI_BASE | 1, oui_crc)
tag = b"KS01 OLED Studio Pro v2 (AudioLab+Diag+12Spl+3Cin)\0"
oui_hdr[16:16 + len(tag)] = tag
oui_3sec = bytes(oui_hdr) + bytes(oui_code) + b"\xff" * (3 * 4096 - 256 - len1)
assert len(oui_3sec) == 12288

spg_12sec = open(SPG_BIN, "rb").read()
cin_12sec = open(CIN_BIN, "rb").read()
assert len(spg_12sec) == 12 * 4096 and spg_12sec[:4] == b"SPG2"
assert len(cin_12sec) == 12 * 4096 and cin_12sec[:4] == b"CIN1"
pack = oui_3sec + spg_12sec + cin_12sec
assert len(pack) == 27 * 4096
open(OUT_PACK, "wb").write(pack)
print(f"Wrote {OUT_PACK}: {len(pack)} B (3 secs OUI1 CRC=0x{oui_crc:08x} + 12 secs SPG2 @ 0x01e000 + 12 secs CIN1 @ 0x02a000; 24 KB free!)\n")

# ============================================================================
# 2. Link Minimal Stage 7 Boot Loader Hook (0x008000 + 0x00c000 ONLY!)
# ============================================================================
secs2, byn2, syms2 = parse_elf(f"{SCR}/ks01_stage7_loader.o")
vma2 = {}
vma2[".sec_lcd_entry"] = 0x0085a8
vma2[".sec_lcd_fb"]    = align4(vma2[".sec_lcd_entry"] + byn2[".sec_lcd_entry"]["size"])
vma2[".sec_oui_entry"] = 0x00c970
vma2[".sec_oui"]       = align4(vma2[".sec_oui_entry"] + byn2[".sec_oui_entry"]["size"])

print("=== 2. Stage 7 Minimal Loader Hook (0x008000 + 0x00c000 ONLY) ===")
for sn, lo, hi in [
    (".sec_lcd_entry", 0x0085a8, 0x008808),
    (".sec_lcd_fb",    0x0085a8, 0x008808),
    (".sec_oui_entry", 0x00c970, 0x00ca80),
    (".sec_oui",       0x00c970, 0x00ca80),
]:
    v = vma2[sn]; sz = byn2[sn]["size"]; rem = hi - (v + sz)
    print(f"  {sn:<14s}: 0x{v:06x}..0x{v+sz-1:06x} ({sz:4d} B) [limit 0x{hi:06x}, rem {rem:+d} B]")
    assert lo <= v and v + sz <= hi, f"OVERFLOW in {sn}!"
for sym in syms2:
    if sym["name"] == "custom_lcd_thread":
        assert vma2[secs2[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x0085a8
    if sym["name"] == "oui_try_run":
        assert vma2[secs2[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x00c970

r2, b2, l2 = relocate_and_audit(secs2, byn2, syms2, vma2,
                                [".sec_lcd_entry", ".sec_lcd_fb", ".sec_oui_entry", ".sec_oui"])
print(f"  Verified {r2} relocs, {b2} BL/B.W, {l2} PC-rel LDRs!")

def join_aligned(base, parts):
    out = bytearray()
    for a, d in parts:
        pad = a - (base + len(out))
        assert pad >= 0
        out.extend(b"\x00" * pad); out.extend(d)
    return bytes(out)

blob_lcd = join_aligned(0x0085a8, [
    (vma2[".sec_lcd_entry"], byn2[".sec_lcd_entry"]["data"]),
    (vma2[".sec_lcd_fb"],    byn2[".sec_lcd_fb"]["data"]),
])
blob_oui = join_aligned(0x00c970, [
    (vma2[".sec_oui_entry"], byn2[".sec_oui_entry"]["data"]),
    (vma2[".sec_oui"],       byn2[".sec_oui"]["data"]),
])

if os.path.exists(BACKUP):
    orig = open(BACKUP, "rb").read()
    hdr_path = f"{SCR}/stage7_blobs_gen.h"
    with open(hdr_path, "w") as f:
        f.write("/* Auto-generated Capstone-verified Stage 7 OLED Studio Loader blobs */\n")
        for name, addr, data in [("STAGE7_LCD_008", 0x0085a8, blob_lcd), ("STAGE7_OUI_00C", 0x00c970, blob_oui)]:
            f.write(f"\n/* {name}: 0x{addr:06x}..0x{addr+len(data)-1:06x} ({len(data)} B) */\n")
            f.write(f"static const uint8_t {name}_PATCH[{len(data)}] = {{\n")
            for i in range(0, len(data), 16):
                f.write("    " + ", ".join(f"0x{b:02x}" for b in data[i:i+16]) + ",\n")
            f.write("};\n")

    s6_prev = f"{SCR}/ks01_stage6_preview.bin"
    if os.path.exists(s6_prev):
        prev = bytearray(open(s6_prev, "rb").read())
        prev[0x00c000:0x00d000] = orig[0x00c000:0x00d000]  # reset 0x00c000 to stock first
        prev[0x0085a8:0x008808] = orig[0x0085a8:0x008808]  # reset 0x0085a8..0x008807 first
        prev[0x0085a8:0x0085a8+len(blob_lcd)] = blob_lcd
        prev[0x00c970:0x00c970+len(blob_oui)] = blob_oui
        open(f"{SCR}/ks01_stage7_preview.bin", "wb").write(prev)
        print(f"Wrote {hdr_path} (LCD={len(blob_lcd)} B, OUI={len(blob_oui)} B) & {SCR}/ks01_stage7_preview.bin!")
else:
    print("Note: KS01_BACKUP not found; built OUI1 pack only (skipped preview binary).")

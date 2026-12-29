#!/usr/bin/env python3
"""
build_stage6.py - Links ks01_stage6.o + Thumb-2 glue stubs into KS01 V24(sync)
caves across {0x008000, 0x00a000, 0x00b000, 0x00f000}, verifies every instruction
and relocation with Capstone, audits zero overlaps, and generates C blob arrays.
"""
import os, struct, sys, subprocess, capstone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
BUILD.mkdir(parents=True, exist_ok=True)
SCR = str(BUILD)
BACKUP = os.environ.get("KS01_BACKUP", str(ROOT / "local/backups/ks01_qspi_backup.bin"))
OBJ = f"{SCR}/ks01_stage6.o"

# Stock firmware symbol addresses (even = Thumb bit handled per reloc type)
FW_SYMS = {
    "fw_spawn_lcd":          0x00e550,
    "fw_spawn_led":          0x00e590,
    "fw_get_cur_thread":     0x017530,
    "fw_thread_create":      0x00c578,
    "fw_queue_init":         0x00e688,
    "fw_gpio_irq_init":      0x00e320,
    "fw_queue_recv":         0x016130,
    "fw_queue_send":         0x016170,
    "fw_send_hid_key":       0x00fe38,
    "fw_send_lcd_msg":       0x0156c8,
    "fw_msleep":             0x017058,
    "fw_nvic_disable":       0x009d58,
    "fw_nvic_clear_pending": 0x009c90,
    "fw_oled_init":          0x00fa40,
    "fw_boot_splash":        0x00f780,
    "fw_oled_clear":         0x008938,
    "fw_oled_write_byte":    0x008a20,
    "fw_set_pcm_led":        0x00fed8,
    "fw_ess_write_reg":      0x00caa0,
    "fw_ess_mute":           0x00b5c0,
    "fw_ess_set_vol":        0x00b730,
    "fw_nor_init":           0x00e5d0,
    "fw_nor_read_page":      0x00daa8,
    "fw_nor_erase_sec":      0x00d8a8,
    "fw_nor_program":        0x00d9c8,
    "fw_get_mclk":           0x00abe0,
    "fw_ess_set_rate":       0x00acc8,
    "fw_amp_mute":           0x00bfe8,
    "fw_i2s_start":          0x00cad8,
    "fw_i2s_stop":           0x00ce50,
    "fw_flexio_clk":         0x00cf78,
}

def enc_b16(pc, tgt):
    diff = tgt - (pc + 4)
    assert -2048 <= diff <= 2046 and (diff & 1) == 0, f"b16 out of range: 0x{pc:x} -> 0x{tgt:x}"
    imm11 = (diff >> 1) & 0x7ff
    return struct.pack("<H", 0xe000 | imm11)

def enc_bl(pc, tgt, is_jump=False):
    diff = tgt - (pc + 4)
    assert -16777216 <= diff <= 16777214 and (diff & 1) == 0, f"bl/b.w out of range: 0x{pc:x} -> 0x{tgt:x}"
    S = (diff >> 24) & 1
    I1 = (diff >> 23) & 1
    I2 = (diff >> 22) & 1
    J1 = (~(I1 ^ S)) & 1
    J2 = (~(I2 ^ S)) & 1
    imm10 = (diff >> 12) & 0x3ff
    imm11 = (diff >> 1) & 0x7ff
    hw1 = 0xf000 | (S << 10) | imm10
    hw2 = (0x9000 if is_jump else 0xd000) | (J1 << 13) | (J2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)

def asm_thumb(asm_src):
    """Assemble Thumb-2 snippet via clang -c and extract raw .text bytes."""
    src_path = f"{SCR}/_tmp_stub.s"
    obj_path = f"{SCR}/_tmp_stub.o"
    with open(src_path, "w") as f:
        f.write(".syntax unified\n.thumb\n.cpu cortex-m7\n.text\n" + asm_src + "\n")
    subprocess.check_call([
        "clang", "--target=thumbv7em-none-eabi", "-mcpu=cortex-m7", "-mthumb",
        "-c", src_path, "-o", obj_path
    ])
    raw = open(obj_path, "rb").read()
    # Parse ELF32 sections to find .text
    e_shoff = struct.unpack_from("<I", raw, 32)[0]
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", raw, 46)
    shstr_off = struct.unpack_from("<I", raw, e_shoff + e_shstrndx * e_shentsize + 16)[0]
    for i in range(e_shnum):
        sh = e_shoff + i * e_shentsize
        sh_name, sh_type, _, _, sh_off, sh_size = struct.unpack_from("<IIIIII", raw, sh)
        end = raw.index(b"\0", shstr_off + sh_name)
        name = raw[shstr_off + sh_name:end].decode()
        if name == ".text":
            return raw[sh_off:sh_off + sh_size]
    raise RuntimeError("No .text in stub")

# ---- Parse ks01_stage6.o ELF32 ----
elf = open(OBJ, "rb").read()
e_shoff = struct.unpack_from("<I", elf, 32)[0]
e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", elf, 46)
shstr_off = struct.unpack_from("<I", elf, e_shoff + e_shstrndx * e_shentsize + 16)[0]

sections = []
sec_by_name = {}
for i in range(e_shnum):
    sh = e_shoff + i * e_shentsize
    sh_name, sh_type, sh_flags, sh_addr, sh_off, sh_size, sh_link, sh_info, sh_align, sh_entsz = \
        struct.unpack_from("<IIIIIIIIII", elf, sh)
    end = elf.index(b"\0", shstr_off + sh_name)
    name = elf[shstr_off + sh_name:end].decode()
    s = dict(idx=i, name=name, type=sh_type, flags=sh_flags, off=sh_off, size=sh_size,
             link=sh_link, info=sh_info, align=sh_align, entsz=sh_entsz,
             data=bytearray(elf[sh_off:sh_off + sh_size]))
    sections.append(s)
    sec_by_name[name] = s

# Verify zero stray .rodata/.data/.bss/.text
for bad in (".text", ".rodata", ".data", ".bss"):
    if bad in sec_by_name and sec_by_name[bad]["size"] > 0:
        raise RuntimeError(f"Unexpected non-empty {bad}: {sec_by_name[bad]['size']} B")

# Parse symtab
symsec = sec_by_name[".symtab"]
strsec = sections[symsec["link"]]
symbols = []
for off in range(0, symsec["size"], 16):
    st_name, st_val, st_size, st_info, st_other, st_shndx = struct.unpack_from("<IIIBBH", symsec["data"], off)
    end = strsec["data"].index(b"\0", st_name)
    sname = strsec["data"][st_name:end].decode()
    symbols.append(dict(name=sname, val=st_val, size=st_size,
                        type=st_info & 0xf, bind=st_info >> 4, shndx=st_shndx))

def align4(n): return (n + 3) & ~3

# Assign exact ITCM/QSPI VMA addresses for all 11 ELF sections across our 9 caves
sec_vma = {}
sec_vma[".sec_lcd"]   = 0x0085a8
sec_vma[".sec_00a"]   = 0x00acd4
sec_vma[".sec_af"]    = 0x00af8c
sec_vma[".sec_b0"]    = 0x00b054
sec_vma[".sec_btn"]   = 0x00b15c
assert sec_vma[".sec_btn"] + sec_by_name[".sec_btn"]["size"] <= 0x00b368
sec_vma[".sec_tbl"]   = 0x00b368  # pinned so 0x00a000 & 0x00f000 remain 100% byte-identical!
sec_vma[".sec_entry"] = 0x00b49c
sec_vma[".sec_save"]  = align4(sec_vma[".sec_entry"] + sec_by_name[".sec_entry"]["size"])
sec_vma[".sec_b5"]    = 0x00b5dc
sec_vma[".sec_b5_ro"] = align4(sec_vma[".sec_b5"] + sec_by_name[".sec_b5"]["size"])
sec_vma[".sec_b7"]        = 0x00b770
sec_vma[".sec_bap_entry"] = 0x00c6e8
sec_vma[".sec_bap"]       = align4(sec_vma[".sec_bap_entry"] + sec_by_name[".sec_bap_entry"]["size"])
sec_vma[".sec_bco"]       = 0x00c970
sec_vma[".sec_splash"]    = 0x00f780
sec_vma[".sec_menu"]      = 0x00f850

# Check strict cave bounds AND strict 4-byte alignment (required for Thumb PC-rel LDR!)
bounds = [
    (".sec_lcd",       0x0085a8, 0x008808),
    (".sec_00a",       0x00acd4, 0x00ae58),  # 0x00ae58..0x00ae71 reserved for STAGE6_PREBUF_HI_V21_00A (24/26 B)
    (".sec_af",        0x00af8c, 0x00b000),
    (".sec_b0",        0x00b054, 0x00b0b6),
    (".sec_btn",       0x00b15c, 0x00b406),
    (".sec_tbl",       0x00b15c, 0x00b406),
    (".sec_entry",     0x00b49c, 0x00b56e),
    (".sec_save",      0x00b49c, 0x00b56e),
    (".sec_b5",        0x00b5dc, 0x00b6ca),
    (".sec_b5_ro",     0x00b5dc, 0x00b6ca),
    (".sec_b7",        0x00b770, 0x00b860),
    (".sec_bap_entry", 0x00c6e8, 0x00c940),
    (".sec_bap",       0x00c6e8, 0x00c940),
    (".sec_bco",       0x00c970, 0x00ca80),
    (".sec_splash",    0x00f780, 0x00f850),
    (".sec_menu",      0x00f850, 0x00fa3e),
]
print("=== Section Layout ===")
for name, lo, hi in bounds:
    v = sec_vma[name]
    sz = sec_by_name[name]["size"]
    al = max(4, sec_by_name[name]["align"])
    rem = hi - (v + sz)
    status = "OK" if (lo <= v and v + sz <= hi and (v % al) == 0) else "OVERFLOW/MISALIGN!"
    print(f"  {name:<14s}: 0x{v:06x}..0x{v+sz-1:06x} ({sz:4d} B)  [align={al}, limit 0x{hi:06x}, rem {rem:+d} B] {status}")
for name, lo, hi in bounds:
    v = sec_vma[name]
    sz = sec_by_name[name]["size"]
    al = max(4, sec_by_name[name]["align"])
    assert (v % al) == 0, f"MISALIGNED section {name}: 0x{v:06x} not aligned to {al}!"
    assert lo <= v and v + sz <= hi, f"OVERFLOW in {name}: 0x{v:06x}+0x{sz:x} > 0x{hi:06x}"

# Verify ui_init_wrapper is at exact 0x00b49c, custom_lcd_thread at exact 0x0085a8, bad_apple_play at exact 0x00c6e8
for sym in symbols:
    if sym["name"] == "ui_init_wrapper":
        assert sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x00b49c
    if sym["name"] == "custom_lcd_thread":
        assert sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x0085a8
    if sym["name"] == "custom_boot_splash":
        assert sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x00f780
    if sym["name"] == "bad_apple_play":
        assert sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1) == 0x00c6e8

# ---- Apply ALL ELF relocations ----
print("\n=== Applying & Verifying Relocations ===")
reloc_count = 0
for s in sections:
    if s["type"] != 9:  # SHT_REL
        continue
    tgt_sec = sections[s["info"]]
    tname = tgt_sec["name"]
    if tname not in sec_vma:
        if tname.startswith(".ARM.exidx"):
            continue
        raise RuntimeError(f"Unhandled relocation section for {tname}")
    base_vma = sec_vma[tname]
    buf = tgt_sec["data"]
    for off in range(0, s["size"], 8):
        r_offset, r_info = struct.unpack_from("<II", s["data"], off)
        r_type = r_info & 0xff
        r_sym  = r_info >> 8
        sym = symbols[r_sym]
        # Resolve symbol address (with Thumb bit for STT_FUNC or FW_SYMS)
        if sym["shndx"] == 0:
            assert sym["name"] in FW_SYMS, f"Unresolved extern: {sym['name']}"
            sym_addr = FW_SYMS[sym["name"]] | 1
            is_func = True
        else:
            sym_sec = sections[sym["shndx"]]["name"]
            assert sym_sec in sec_vma, f"Symbol {sym['name']} in unplaced section {sym_sec}"
            sym_addr = sec_vma[sym_sec] + sym["val"]
            is_func = (sym["type"] == 2) or ((sym["val"] & 1) != 0)
            if sym["type"] == 2:
                sym_addr |= 1

        pc = base_vma + r_offset
        if r_type in (10, 30):  # R_ARM_THM_CALL (10), R_ARM_THM_JUMP24 (30)
            assert is_func, f"Branch to non-function {sym['name']}"
            hw1, hw2 = struct.unpack_from("<HH", buf, r_offset)
            # Check addend is -4 (standard Thumb BL/B.W addend: f7ff fffe or f7ff bffe)
            assert hw1 == 0xf7ff and hw2 in (0xfffe, 0xbffe), \
                f"Unexpected Thumb branch addend at {tname}+0x{r_offset:x}: {hw1:04x} {hw2:04x}"
            ins = enc_bl(pc, sym_addr & ~1, is_jump=(r_type == 30))
            buf[r_offset:r_offset + 4] = ins
            reloc_count += 1
        elif r_type == 2:  # R_ARM_ABS32
            assert (pc & 3) == 0, f"MISALIGNED ABS32 literal pool word at 0x{pc:06x}!"
            addend = struct.unpack_from("<I", buf, r_offset)[0]
            val = (sym_addr + addend) & 0xffffffff
            # Verify data pointers don't accidentally have Thumb bit, function pointers DO!
            if is_func:
                assert (val & 1) == 1, f"Function pointer missing Thumb bit: {sym['name']} -> 0x{val:08x}"
            struct.pack_into("<I", buf, r_offset, val)
            print(f"  ABS32 {tname}+0x{r_offset:03x} (0x{pc:06x}) -> {sym['name']}+0x{addend:x} = 0x{val:08x} ({'FUNC' if is_func else 'DATA'})")
            reloc_count += 1
        else:
            raise RuntimeError(f"Unsupported relocation type {r_type} in {tname}+0x{r_offset:x}")

print(f"Applied {reloc_count} relocations cleanly!")

# ---- Assemble all 5 glue stubs + 4 skip-branches ----
# 1. Sector 0x008000: 0x008f18 bl #0x00abb4 (prebuf_cmp_stub)
stub_008f18 = enc_bl(0x008f18, 0x00abb4, is_jump=False)

# 2. Sector 0x00a000: 0x00abb4 prebuf_cmp_stub_v2.1 (44/44 B) + 0x00ae58 rate-clamp tail (24/26 B)
#    ZLP guard (pkt_len == 0 -> prebuf_cnt--, force blt) + symmetric <=37.5% half-buffer clamp:
#      <= 48 kHz  : full ST->prebuf_uf (8/16/24/30 ms)
#      88.2-96k   : <= 16 ms (0x80)
#      176.4-192k : <=  8 ms (0x40)
#      >= 352.8k  : <=  4 ms (0x20)
stub_prebuf_hi = asm_thumb("""
    movs   r3, #0x80
    cmp    r2, #3
    it     hs
    movhs  r3, #0x40
    cmp    r2, #6
    it     hs
    movhs  r3, #0x20
    cmp    r1, r3
    it     hi
    movhi  r1, r3
    cmp    r0, r1
    bx     lr
""")
assert len(stub_prebuf_hi) == 24, f"prebuf_hi_v21 len={len(stub_prebuf_hi)}"

_pbuf_lo = bytearray(asm_thumb("""
    uxtb   r0, r0
    ldrh.w r1, [sp, #0x3a]
    cbnz   r1, 1f
    subs   r0, #1
    strb.w r0, [sp, #0x29f]
    cmp    r1, #1
    bx     lr
1:
    ldr    r1, 4f
    ldrb   r1, [r1]
    ldr.w  r2, [sp, #0x270]
    lsrs   r2, r2, #15
    cmp    r2, #2
    blo    2f
    nop
2:
    cmp    r0, r1
    bx     lr
    .align 2
4:  .word 0x20000371
"""))
_nop_off = _pbuf_lo.index(b"\x00\xbf")
_pbuf_lo[_nop_off:_nop_off + 2] = enc_b16(0x00abb4 + _nop_off, 0x00ae58)
stub_prebuf = bytes(_pbuf_lo)
assert len(stub_prebuf) == 44, f"prebuf_v21 stub len={len(stub_prebuf)}"

# 2a. Sector 0x011000: 0x011630..0x011663 exact sub-frame remainder carry (52/52 B)
#     Paired with 0x01162a/0x011674 N=4000 (500 ms / 2 Hz) and 0x01169c nop x3 (no zeroing of [r1,#0x128]):
#     Retains (total_bytes & ((1 << shift) - 1)) across SOF windows -> 0.000 ppm truncation bias!
stub_sof_rem_v21 = asm_thumb("""
    ldr    r1, [sp, #8]
    ldr.w  r0, [r1, #0x128]
    ldrb.w r2, [r1, #0x13c]
    lsr.w  r3, r0, r2
    str    r3, [sp]
    lsl.w  r3, r3, r2
    subs   r0, r0, r3
    str.w  r0, [r1, #0x128]
    ldr.w  r2, [r1, #0xe4]
    ldr    r2, [r2, #0x3c]
    cbz    r2, 1f
    ldr.w  r0, [r1, #0xf8]
    blx    r2
    ldr    r1, [sp]
    add    r0, r1
    str    r0, [sp]
1:
    nop
    nop
    nop
""")
assert len(stub_sof_rem_v21) == 52, f"sof_rem_v21 len={len(stub_sof_rem_v21)}"

# 2b. Sector 0x011000: 0x0116b0..0x01173f adjust_cb_v2.1 (144/144 B)
#     Paired with N=4000 (2 Hz feedback updates) & exact sub-frame remainder carry:
#       - streaming_active==0 guard
#       - symmetric <=37.5% half-buffer target clamp (88.2/96k<=16ms, 176.4/192k<=8ms, 352.8k+<=4ms)
#       - fallback 4ms (0x20) if ST->prebuf_uf < 0x20 (guarantees target >= 176 >= 128 for all UAC2 rates)
#       - DoP-aware half-target + wrap-safe signed error (fill > 6144 -> underrun catch-up)
#       - +-16 frame deadband, +-2 gentle trim (16 < |err| <= 64, +-83 ppm @ 48k),
#         rate-scaled fast recovery (+-12 @ <=48k, +-24 @ 88.2/96k, +-48 @ >=176.4k -> ~+-500 ppm)
stub_adjust_cb_v21 = asm_thumb("""
    ldrh   r1, [r0, #0x34]
    lsrs   r2, r1, #8
    cbnz   r2, 1f
    movs   r0, #0
    bx     lr
1:
    push   {r4, r5}
    ldr    r3, 6f
    ldrb   r3, [r3]
    cmp    r3, #0x20
    it     lo
    movlo  r3, #0x20
    ldr    r2, [r0, #0x08]
    lsrs   r5, r2, #15
    movs   r4, #12
    cmp    r5, #2
    blo    2f
    movs   r4, #24
    movs   r1, #0x80
    cmp    r5, #3
    itt    hs
    movhs  r4, #48
    movhs  r1, #0x40
    cmp    r5, #6
    it     hs
    movhs  r1, #0x20
    cmp    r3, r1
    it     hi
    movhi  r3, r1
2:
    muls   r2, r3, r2
    mov.w  r3, #8000
    udiv   r2, r2, r3
    ldrb.w r3, [r0, #0x34]
    cmp    r3, #1
    it     eq
    lsreq  r2, r2, #1
    ldrh   r1, [r0, #0x30]
    ldr    r3, 5f
    ldr    r3, [r3]
    rsb    r1, r3, r1, lsl #2
    add.w  r1, r1, #0x3b00
    ubfx   r1, r1, #3, #13
    cmp.w  r1, #0x1800
    it     hi
    subhi.w r1, r1, #0x2000
    movs   r0, #0
    subs   r1, r1, r2
    mov    r2, r1
    it     lt
    rsblt  r2, r1, #0
    cmp    r2, #16
    bls    7f
    movs   r0, #2
    cmp    r2, #64
    it     hi
    movhi  r0, r4
    cmp    r1, #0
    it     gt
    rsbgt  r0, r0, #0
7:
    pop    {r4, r5}
    bx     lr
    .align 2
5:  .word 0x400e9020
6:  .word 0x20000371
""")
assert len(stub_adjust_cb_v21) == 144, f"adjust_cb_v21 len={len(stub_adjust_cb_v21)} != 144"
print(f"Assembled v2.1: sof_rem={len(stub_sof_rem_v21)}/52 B, adjust_cb={len(stub_adjust_cb_v21)}/144 B, prebuf={len(stub_prebuf)}/44 B + {len(stub_prebuf_hi)}/26 B")

# 3. Sector 0x00a000: 0x00acd0 skip b #0x00ae72; nop
skip_00a = enc_b16(0x00acd0, 0x00ae72) + b"\x00\xbf"

# 4. Sector 0x00a000: 0x00af88 skip b #0x00b002; nop
skip_af = enc_b16(0x00af88, 0x00b002) + b"\x00\xbf"

# 5. Sector 0x00b000: 0x00b012 bne #0x00b0b8 (was bne #0x00b052)
# bne T1: 0xd100 | ((tgt - (pc+4)) >> 1)
diff_b012 = (0x00b0b8 - (0x00b012 + 4)) >> 1
assert 0 <= diff_b012 <= 127
stub_b012 = struct.pack("<H", 0xd100 | diff_b012)

# 6. Sector 0x00b000: 0x00b14c ES9038Q2M fast-path (16 B)
stub_b14c = asm_thumb("""
    movw r0, #0x02d8
    movt r0, #0x2000
    movw r1, #0x9038
    str  r1, [r0]
""") + enc_b16(0x00b14c + 14, 0x00b406)
assert len(stub_b14c) == 16, f"b14c stub len={len(stub_b14c)}"

# 7. Sector 0x00b000: 0x00b498 skip b #0x00b56e; nop
skip_b4 = enc_b16(0x00b498, 0x00b56e) + b"\x00\xbf"

# 8. Sector 0x00b000: 0x00b5ca hw_mute guard (18 B) -> b #0x00b6ca
stub_b5ca = asm_thumb("""
    movw r0, #0x0373
    movt r0, #0x2000
    ldrb r0, [r0]
    orrs r1, r0
    strb.w r1, [sp, #0xb]
""") + enc_b16(0x00b5ca + 16, 0x00b6ca)
assert len(stub_b5ca) == 18, f"b5ca stub len={len(stub_b5ca)}"

# 9. Sector 0x00b000: 0x00b73a Hard Ceiling Cap inside ess_set_vol (22 B) -> b #0x00b75a
stub_b73a = asm_thumb("""
    movw r0, #0x0370
    movt r0, #0x2000
    ldrb r0, [r0]
    uxtb r1, r1
    cmp  r1, r0
    it   lo
    strblo.w r0, [sp, #0xb]
""") + enc_b16(0x00b73a + 20, 0x00b75a)
assert len(stub_b73a) == 22, f"b73a stub len={len(stub_b73a)}"

# 10. Sector 0x00b000: 0x00b76a skip b #0x00b860; nop; nop (6 B so .sec_b7 starts 4B-aligned @ 0x00b770!)
skip_b7 = enc_b16(0x00b76a, 0x00b860) + b"\x00\xbf\x00\xbf"

# ---- Combine into clean contiguous blobs per sector ----
# Sector 0x008000:
#   - STAGE6_LCD_008 @ 0x0085a8 (604 B)
#   - PATCH_PREBUF_STAGE6 @ 0x008f18 (4 B: bl #0x00abb4)
# Sector 0x00a000:
#   - STAGE6_PREBUF_STUB @ 0x00abb4 (20 B)
#   - STAGE6_CAVE_00A @ 0x00acd0 (4 B skip + 388 B = 392 B)
#   - STAGE6_CAVE_AF @ 0x00af88 (4 B skip + 108 B = 112 B)
# Sector 0x00b000:
#   - STAGE6_CAVE_B0 @ 0x00b052 (88 B) + patch 0x00b012 (2 B)
#   - STAGE6_BIG_CAVE_A @ 0x00b14c (16 B fast-path + align4(.sec_btn) + .sec_tbl)
#   - STAGE6_CAVE_B @ 0x00b498 (4 B skip + align4(.sec_entry) + .sec_save)
#   - STAGE6_CAVE_B5 @ 0x00b5ca (18 B hw_mute + align4(.sec_b5) + .sec_b5_ro)
#   - STAGE6_VOL_CAP @ 0x00b73a (22 B Hard Ceiling Cap)
#   - STAGE6_CAVE_B7 @ 0x00b76a (4 B skip + .sec_b7)
# Sector 0x00f000:
#   - STAGE6_CAVE_00F @ 0x00f850 (.sec_menu)

def join_aligned(base_addr, parts):
    out = bytearray()
    for target_addr, data in parts:
        pad = target_addr - (base_addr + len(out))
        assert pad >= 0, f"Overlap at 0x{target_addr:06x} (cur=0x{base_addr+len(out):06x})"
        if pad:
            out.extend(b"\x00" * pad)
        out.extend(data)
    return bytes(out)

blobs = [
    ("STAGE6_LCD_008",          0x0085a8, bytes(sec_by_name[".sec_lcd"]["data"])),
    ("STAGE6_PREBUF_BL",        0x008f18, stub_008f18),
    ("STAGE6_PREBUF_V21_00A",   0x00abb4, stub_prebuf),
    ("STAGE6_CAVE_00A",         0x00acd0, skip_00a + bytes(sec_by_name[".sec_00a"]["data"])),
    ("STAGE6_PREBUF_HI_V21_00A",0x00ae58, stub_prebuf_hi),
    ("STAGE6_CAVE_AF",          0x00af88, skip_af  + bytes(sec_by_name[".sec_af"]["data"])),
    ("STAGE6_B012_GUARD", 0x00b012, stub_b012),
    ("STAGE6_CAVE_B0",    0x00b054, bytes(sec_by_name[".sec_b0"]["data"])),
    ("STAGE6_BIG_CAVE_A", 0x00b14c, join_aligned(0x00b14c, [
        (0x00b14c, stub_b14c),
        (sec_vma[".sec_btn"], sec_by_name[".sec_btn"]["data"]),
        (sec_vma[".sec_tbl"], sec_by_name[".sec_tbl"]["data"]),
    ])),
    ("STAGE6_CAVE_B",     0x00b498, join_aligned(0x00b498, [
        (0x00b498, skip_b4),
        (sec_vma[".sec_entry"], sec_by_name[".sec_entry"]["data"]),
        (sec_vma[".sec_save"],  sec_by_name[".sec_save"]["data"]),
    ])),
    ("STAGE6_CAVE_B5",    0x00b5ca, join_aligned(0x00b5ca, [
        (0x00b5ca, stub_b5ca),
        (sec_vma[".sec_b5"],    sec_by_name[".sec_b5"]["data"]),
        (sec_vma[".sec_b5_ro"], sec_by_name[".sec_b5_ro"]["data"]),
    ])),
    ("STAGE6_VOL_CAP",    0x00b73a, stub_b73a),
    ("STAGE6_CAVE_B7",    0x00b76a, skip_b7 + bytes(sec_by_name[".sec_b7"]["data"])),
    ("STAGE6_BAP_00C",    0x00c6e8, join_aligned(0x00c6e8, [
        (sec_vma[".sec_bap_entry"], sec_by_name[".sec_bap_entry"]["data"]),
        (sec_vma[".sec_bap"],       sec_by_name[".sec_bap"]["data"]),
    ])),
    ("STAGE6_BCO_00C",    0x00c970, bytes(sec_by_name[".sec_bco"]["data"])),
    ("STAGE6_SPLASH_00F",       0x00f780, bytes(sec_by_name[".sec_splash"]["data"])),
    ("STAGE6_CAVE_00F",         0x00f850, bytes(sec_by_name[".sec_menu"]["data"])),
    ("STAGE1_SOF_REM_V21",      0x011630, stub_sof_rem_v21),
    ("STAGE1_ADJUST_CB_V21",    0x0116b0, stub_adjust_cb_v21),
]

# Verify ZERO overlaps among blobs AND with Stage 1/2/3/4 fixed patches!
fixed_patches = [
    ("S3_vol_convert",  0x00aba8, 12),
    ("S3_reg2_amute",   0x00b020, 4),
    ("S2_pinpol",       0x00d0f8, 4),
    ("S3_boot_vol",     0x00f1fc, 4),
    ("S4_ui_hook",      0x00f24e, 4),
    ("S3_usb_sync",     0x00f2a2, 2),
    ("S3_vol_dn_st",    0x00f4e2, 2),
    ("S3_vol_dn_l",     0x00f514, 2),
    ("S3_vol_dn_r",     0x00f53c, 2),
    ("S2_flexio_rst",   0x00f57e, 2),
    ("S3_oled_ctr",     0x00fa78, 2),
    ("S1_dma_wrap",     0x01158c, 2),
    ("S1_sof_cmp",      0x01162a, 4),
    ("S1_sof_div",      0x011674, 4),
    ("S1_sof_nozero",   0x01169c, 6),
]
all_ranges = [(n, a, a + len(d)) for n, a, d in blobs] + [(n, a, a + l) for n, a, l in fixed_patches]
all_ranges.sort(key=lambda x: x[1])
for i in range(len(all_ranges) - 1):
    n1, s1, e1 = all_ranges[i]
    n2, s2, e2 = all_ranges[i + 1]
    assert e1 <= s2, f"OVERLAP: {n1} [0x{s1:06x}..0x{e1:06x}) vs {n2} [0x{s2:06x}..0x{e2:06x})"

# Apply onto copy of stock backup and Capstone-audit EVERY glue stub & function entry!
orig = open(BACKUP, "rb").read()
patched = bytearray(orig)
for name, addr, data in blobs:
    sec = addr & ~0xfff
    assert sec in (0x008000, 0x00a000, 0x00b000, 0x00c000, 0x00f000, 0x011000), f"Disallowed sector 0x{sec:06x} for {name}"
    assert (addr + len(data) - 1) & ~0xfff == sec, f"Blob {name} crosses 4KB sector boundary!"
    patched[addr:addr + len(data)] = data
# Also apply fixed Stage 1 v2.1 SOF patches so preview binary has complete runnable N=4000 SOF loop
patched[0x01158c:0x01158e] = bytes([0x05, 0xd3])
patched[0x01162a:0x01162e] = bytes([0xb0, 0xf5, 0x7a, 0x6f])
patched[0x011674:0x011678] = bytes([0x4f, 0xf4, 0x7a, 0x62])
patched[0x01169c:0x0116a2] = bytes([0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf])

md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB)
print("\n=== Capstone Audit of ALL Glue Stubs & Skip Branches ===")
audit_spans = [
    ("0x008f18 prebuf BL",            0x008f14, 0x008f20),
    ("0x00abb4 prebuf_cmp_stub_v2.1", 0x00abb4, 0x00abdc),
    ("0x00acd0 Cave 00A skip",        0x00acd0, 0x00acd8),
    ("0x00ae58 prebuf_hi_v2.1",       0x00ae58, 0x00ae70),
    ("0x00af88 Cave AF skip",         0x00af88, 0x00af90),
    ("0x00b012 B0 guard",             0x00b010, 0x00b018),
    ("0x00b14c ES9038 fastpath",      0x00b14c, 0x00b160),
    ("0x00b498 Cave B skip",          0x00b498, 0x00b4a4),
    ("0x00b5ca hw_mute guard",        0x00b5c0, 0x00b5e4),
    ("0x00b73a Hard Cap stub",        0x00b730, 0x00b75e),
    ("0x00b76a Cave B7 skip",         0x00b76a, 0x00b776),
    ("0x01162a SOF N=4000+rem_v2.1",  0x01162a, 0x0116a6),
    ("0x0116b0 adjust_cb_v2.1",       0x0116b0, 0x011738),
]
for title, lo, hi in audit_spans:
    print(f"--- {title} ---")
    for ins in md.disasm(bytes(patched[lo:hi]), lo):
        print(f"  0x{ins.address:06x}: {ins.bytes.hex():<10s} {ins.mnemonic} {ins.op_str}")

# Audit EVERY BL / B.W inside our compiled C code sections!
print("\n=== Capstone Audit of ALL Cross-Function Calls in Stage 6 C Code ===")
valid_targets = set(FW_SYMS.values())
for sym in symbols:
    if sym["type"] == 2 and sym["shndx"] != 0:
        valid_targets.add(sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1))
# Print resolved function map
func_names = {v: k for k, v in FW_SYMS.items()}
for sym in symbols:
    if sym["type"] == 2 and sym["shndx"] != 0:
        func_names[sec_vma[sections[sym["shndx"]]["name"]] + (sym["val"] & ~1)] = sym["name"]

code_secs = [".sec_lcd", ".sec_00a", ".sec_af", ".sec_b0", ".sec_btn",
             ".sec_entry", ".sec_save", ".sec_b5", ".sec_b7",
             ".sec_bap_entry", ".sec_bap", ".sec_bco",
             ".sec_splash", ".sec_menu"]
bl_verified = 0
for sname in code_secs:
    lo = sec_vma[sname]
    hi = lo + sec_by_name[sname]["size"]
    # Stop before literal pool? Capstone decodes whole section; check all valid BL/B.W via ELF relocs
    rel_name = f".rel{sname}"
    if rel_name in sec_by_name:
        rsec = sec_by_name[rel_name]
        for off in range(0, rsec["size"], 8):
            r_offset, r_info = struct.unpack_from("<II", rsec["data"], off)
            r_type = r_info & 0xff
            if r_type in (10, 30):
                pc = lo + r_offset
                ins_list = list(md.disasm(bytes(patched[pc:pc+4]), pc))
                assert len(ins_list) == 1, f"Bad Thumb-2 branch at 0x{pc:06x}"
                ins = ins_list[0]
                tgt = int(ins.op_str.lstrip("#"), 0)
                assert tgt in valid_targets, f"Invalid target 0x{tgt:06x} at 0x{pc:06x}!"
                bl_verified += 1
print(f"ALL {bl_verified} compiled BL / B.W call sites disassembled & matched exact target addresses!")

# Check RBIT instruction inside oled_draw_frame!
rbit_found = False
for ins in md.disasm(bytes(patched[sec_vma[".sec_00a"]:sec_vma[".sec_00a"]+sec_by_name[".sec_00a"]["size"]]), sec_vma[".sec_00a"]):
    if ins.mnemonic == "rbit":
        print(f"Verified hardware RBIT 180-deg flip @ 0x{ins.address:06x}: {ins.bytes.hex()} {ins.mnemonic} {ins.op_str}")
        rbit_found = True
assert rbit_found, "RBIT instruction not found in oled_draw_frame!"

# Verify EVERY PC-relative LDR inside actual Thumb code ($t, excluding $d literal pools/jump tables)!
print("\n=== PC-Relative Literal Pool Audit ($t code only) ===")
# Build sorted ($t/$d) ranges per section from ELF mapping symbols
map_syms = {}
for sym in symbols:
    if sym["name"].startswith(("$t", "$d")) and sym["shndx"] < len(sections):
        sn = sections[sym["shndx"]]["name"]
        map_syms.setdefault(sn, []).append((sym["val"], sym["name"][:2]))
for sn in map_syms:
    map_syms[sn].sort()

def code_ranges(sname):
    lo = sec_vma[sname]
    sz = sec_by_name[sname]["size"]
    ms = map_syms.get(sname, [(0, "$t")])
    res = []
    for idx, (off, kind) in enumerate(ms):
        end = ms[idx + 1][0] if idx + 1 < len(ms) else sz
        if kind == "$t" and end > off:
            res.append((lo + off, lo + end))
    return res

ldr_cnt = 0
for sname in code_secs:
    lo = sec_vma[sname]
    hi = lo + sec_by_name[sname]["size"]
    for c_lo, c_hi in code_ranges(sname):
        for ins in md.disasm(bytes(patched[c_lo:c_hi]), c_lo):
            if ins.mnemonic in ("ldr", "ldr.w") and "[pc" in ins.op_str:
                parts = ins.op_str.split("#")
                imm = int(parts[1].rstrip("]"), 0) if len(parts) > 1 else 0
                eff = ((ins.address + 4) & ~3) + imm
                assert (eff & 3) == 0 and lo <= eff <= hi - 4, f"BAD PC-rel LDR at 0x{ins.address:06x} -> 0x{eff:06x}"
                val = struct.unpack_from("<I", patched, eff)[0]
                print(f"  0x{ins.address:06x} ({sname:<10s}): {ins.mnemonic} {ins.op_str:<18s} -> [0x{eff:06x}] = 0x{val:08x}")
                ldr_cnt += 1
print(f"ALL {ldr_cnt} PC-relative literal pool loads verified 4-byte aligned & exact!")

# Write C header snippet
hdr_path = f"{SCR}/stage6_blobs_gen.h"
with open(hdr_path, "w") as f:
    f.write("/* Auto-generated Capstone-verified Stage 6 blobs for KS01 V24(sync) */\n")
    for name, addr, data in blobs:
        orig_slice = orig[addr:addr + len(data)]
        f.write(f"\n/* {name}: 0x{addr:06x}..0x{addr+len(data)-1:06x} ({len(data)} B) */\n")
        for suffix, arr in [("ORIG", orig_slice), ("PATCH", data)]:
            f.write(f"static const uint8_t {name}_{suffix}[{len(arr)}] = {{\n")
            for i in range(0, len(arr), 16):
                chunk = ", ".join(f"0x{b:02x}" for b in arr[i:i+16])
                f.write(f"    {chunk},\n")
            f.write("};\n")

# Save patched image for offline flasher tests
open(f"{SCR}/ks01_stage6_preview.bin", "wb").write(patched)
print(f"\nWrote {hdr_path} ({len(blobs)} blobs, total {sum(len(d) for _,_,d in blobs)} B) & preview binary!")

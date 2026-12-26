#!/usr/bin/env python3
"""
gen_demo_pack.py - Procedurally generates 100% original open-source OLED demo assets
for KS01 OLED Studio Pro (zero copyrighted artwork):
  - build/demo_splash.bin        (4,096 B  SPL1: 12-frame geometric starlight wave)
  - build/demo_spg2_gallery.bin  (49,152 B SPG2: 12 procedural animated splashes, 166 frames)
  - build/demo_cin1_savers.bin   (49,152 B CIN1: 3 dim 60-frame burn-in-safe cinemagraphs)
"""
import math, os, struct
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
BUILD.mkdir(parents=True, exist_ok=True)


def pack_ssd1306(grid):
    """Pack 16x128 bool/int array into 256-byte SSD1306 2-page column-major buffer."""
    out = bytearray(256)
    for p in range(2):
        for x in range(128):
            v = 0
            for b in range(8):
                if grid[p * 8 + b][x]:
                    v |= (1 << b)
            out[p * 128 + x] = v
    return bytes(out)


def new_grid():
    return [[0] * 128 for _ in range(16)]


def plot(g, x, y):
    ix, iy = int(round(x)), int(round(y))
    if 0 <= ix < 128 and 0 <= iy < 16:
        g[iy][ix] = 1


def draw_star(g, cx, cy, r):
    plot(g, cx, cy)
    for d in range(1, r + 1):
        plot(g, cx - d, cy)
        plot(g, cx + d, cy)
        plot(g, cx, cy - d)
        plot(g, cx, cy + d)


# Minimal 3x5 uppercase pixel font for clean geometric tags ("KS01")
FONT35 = {
    'K': ["101", "101", "110", "101", "101"],
    'S': ["111", "100", "111", "001", "111"],
    '0': ["111", "101", "101", "101", "111"],
    '1': ["010", "110", "010", "010", "111"],
    'D': ["110", "101", "101", "101", "110"],
    'A': ["010", "101", "111", "101", "101"],
    'C': ["111", "100", "100", "100", "111"],
    ' ': ["000", "000", "000", "000", "000"],
}


def draw_tag(g, x0, y0, text):
    x = x0
    for ch in text:
        rows = FONT35.get(ch, FONT35[' '])
        for ry, row in enumerate(rows):
            for rx, c in enumerate(row):
                if c == '1':
                    plot(g, x + rx, y0 + ry)
        x += 4


def make_splash_frame(style, k, nfr):
    """Render one 16x128 frame for procedural splash style 0..11."""
    g = new_grid()
    u = k / float(max(1, nfr - 1))
    if style == 0:  # COMET: arcing shooting star + trailing sparkles + "KS01"
        cx = int(10 + u * 102)
        cy = int(2 + 10 * math.sin(u * math.pi * 0.85))
        draw_star(g, cx, cy, 3 if k < nfr - 2 else 2)
        for t in range(1, 18):
            tx = cx - t * 2
            ty = cy - int(t * 0.25)
            if (t + k) % 2 == 0 or t < 8:
                plot(g, tx, ty)
        if k >= nfr - 5:
            draw_tag(g, 10, 5, "KS01 DAC")
    elif style == 1:  # WAVE: travelling dual-harmonic audio oscilloscope
        for x in range(128):
            env = math.sin(math.pi * x / 127.0)
            y = 7.5 + 6.2 * env * math.sin(x * 0.16 - u * 4.0 * math.pi)
            plot(g, x, y)
            if x % 4 == 0:
                plot(g, x, 7.5 + 3.0 * env * math.cos(x * 0.09 + u * 2.0 * math.pi))
    elif style == 2:  # PULSE: symmetric expanding center audio bars
        for i in range(16):
            h = int(1 + 7 * abs(math.sin(u * 2.5 * math.pi + i * 0.45)))
            for dy in range(-h, h + 1):
                plot(g, 64 + i * 3 + 1, 7 + dy)
                plot(g, 62 - i * 3, 7 + dy)
    elif style == 3:  # RINGS: expanding concentric radar ripples
        for ph in (0.0, 0.33, 0.66):
            r = ((u + ph) % 1.0) * 58.0
            for a in range(0, 360, 8):
                rad = math.radians(a)
                plot(g, 64 + r * math.cos(rad), 7.5 + (r * 0.22) * math.sin(rad))
    elif style == 4:  # WINGS: symmetric feathered geometric chevron sweep
        span = int(8 + u * 54)
        for dx in range(2, span, 2):
            y1 = 8 - int(6 * math.sin(dx / max(1, span) * math.pi))
            y2 = 13 - int(5 * (dx / 60.0))
            plot(g, 64 - dx, y1); plot(g, 64 + dx, y1)
            plot(g, 64 - dx, y2); plot(g, 64 + dx, y2)
        draw_star(g, 64, 7, 2)
    elif style == 5:  # ARCH: gothic arcade pillars + drifting top stars
        for px in range(12, 120, 20):
            for y in range(6, 15):
                plot(g, px, y)
            for dx in range(-8, 9):
                y = 6 - int(5 * math.sqrt(max(0.0, 1.0 - (dx / 9.0) ** 2)))
                plot(g, px + dx, y)
        draw_star(g, int(14 + u * 100), 2, 2)
    elif style == 6:  # SUN: rising radial sunbeams from center horizon
        for ang in range(-75, 76, 15):
            rad = math.radians(ang)
            rmax = 12 + u * 48
            for r in range(4, int(rmax), 2):
                plot(g, 64 + r * math.sin(rad) * 1.4, 14 - r * math.cos(rad) * 0.35)
        for x in range(10, 118):
            plot(g, x, 14)
    elif style == 7:  # GRID: scrolling synthwave perspective horizon
        shift = int(u * 12)
        for y in (4, 7, 10, 13, 15):
            for x in range(128):
                if (x + shift) % 2 == 0 or y == 4:
                    plot(g, x, y)
        for i in range(-6, 7):
            for s in range(12):
                t = s / 11.0
                x = 64 + i * (5 + 14 * t)
                plot(g, x, 4 + s)
    elif style == 8:  # BEAM: crisp diagonal cinema shutter sweep + reticle
        sx = int(-16 + u * 156)
        for y in range(16):
            for w in range(4):
                plot(g, sx - y + w, y)
        for cx in (20, 108):
            draw_star(g, cx, 7, 2 if (k % 3 == 0) else 1)
    elif style == 9:  # FOLIO: pulsing diamond lattice + center emblem
        for cx in range(16, 120, 24):
            r = 2 + int(4 * abs(math.sin(u * math.pi + cx * 0.05)))
            for d in range(r + 1):
                plot(g, cx - d, 7 - (r - d)); plot(g, cx + d, 7 - (r - d))
                plot(g, cx - d, 7 + (r - d)); plot(g, cx + d, 7 + (r - d))
    elif style == 10:  # MOON: crescent moon + twinkling constellations
        for a in range(0, 360, 10):
            rad = math.radians(a)
            x = 26 + 6 * math.cos(rad)
            y = 7.5 + 6 * math.sin(rad)
            if x < 28.5:
                plot(g, x, y)
        pts = [(52, 4), (66, 11), (80, 5), (96, 10), (112, 4)]
        for idx, (sx, sy) in enumerate(pts):
            draw_star(g, sx, sy, 2 if ((k + idx) % 4 == 0) else 1)
    else:  # PRISM: three-band diverging light dispersion rays
        for x in range(8, 56):
            plot(g, x, 8)
        for d in range(7):
            plot(g, 56 + d, 8 - d); plot(g, 56 + d, 8 + d)
            plot(g, 68 - d, 8 - d); plot(g, 68 - d, 8 + d)
        reach = int(10 + u * 54)
        for dx in range(reach):
            plot(g, 68 + dx, 8 - dx * 0.12)
            plot(g, 68 + dx, 8)
            plot(g, 68 + dx, 8 + dx * 0.12)
    return pack_ssd1306(g)


def build_demo_spl1():
    """Build 4,096-byte SPL1 procedural 12-frame splash."""
    nfr = 12
    delays = [3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 6, 16]
    hdr = bytearray(256)
    struct.pack_into("<4sB", hdr, 0, b"1LPS", nfr)
    for i, d in enumerate(delays):
        hdr[5 + i] = d
    body = b"".join(make_splash_frame(0, k, nfr) for k in range(nfr))
    sec = bytes(hdr) + body + b"\xff" * (4096 - 256 - len(body))
    assert len(sec) == 4096
    return sec


def build_demo_spg2():
    """Build 49,152-byte (12-sector) SPG2 12-splash procedural gallery (166 frames)."""
    specs = [
        ("COMET ", 15), ("WAVE  ", 14), ("PULSE ", 14), ("RINGS ", 14),
        ("WINGS ", 13), ("ARCH  ", 13), ("SUN   ", 14), ("GRID  ", 14),
        ("BEAM  ", 14), ("FOLIO ", 14), ("MOON  ", 14), ("PRISM ", 13),
    ]
    total_frames = sum(n for _, n in specs)
    assert total_frames == 166
    hdr = bytearray(512)
    struct.pack_into("<4sB3sI", hdr, 0, b"SPG2", len(specs), b"\x00\x00\x00", total_frames)

    frames_blob = bytearray()
    pg = 2
    for idx, (tag, nfr) in enumerate(specs):
        off = (16 + idx * 32) if idx < 7 else (256 + (idx - 7) * 32)
        struct.pack_into("<HB6s", hdr, off, pg, nfr, tag.encode("ascii"))
        for k in range(nfr):
            hdr[off + 9 + k] = 3 if k < nfr - 1 else 16
            frames_blob.extend(make_splash_frame(idx, k, nfr))
        pg += nfr

    out = bytes(hdr) + bytes(frames_blob)
    pad = 12 * 4096 - len(out)
    assert pad >= 0
    return out + b"\xff" * pad


def build_demo_cin1():
    """Build 49,152-byte (12-sector) CIN1 with 3 dim 60-frame procedural cinemagraphs."""
    names = ["CN:STR", "CN:WAV", "CN:ORB"]
    nfr = 60
    hdr = bytearray(256)
    struct.pack_into("<4sB3sI", hdr, 0, b"CIN1", len(names), b"\x00\x00\x00", len(names) * nfr)
    blob = bytearray()
    pg = 1
    for ci, name in enumerate(names):
        off = 16 + ci * 16
        struct.pack_into("<HBB6s", hdr, off, pg, nfr, 4, name.encode("ascii"))
        for k in range(nfr):
            g = new_grid()
            u = k / float(nfr)
            if ci == 0:  # Dim drifting starfield (<5% duty)
                stars = [(14, 3, 0.0), (34, 11, 0.2), (56, 5, 0.4), (78, 12, 0.6),
                         (98, 4, 0.8), (114, 10, 0.1), (46, 2, 0.5), (88, 7, 0.3)]
                for sx, sy, ph in stars:
                    x = (sx + int(u * 16)) % 128
                    if math.sin(2 * math.pi * (u + ph)) > -0.2:
                        plot(g, x, sy)
                        if math.sin(2 * math.pi * (u + ph)) > 0.7:
                            draw_star(g, x, sy, 1)
            elif ci == 1:  # Slow breathing sine ribbon
                for x in range(8, 120, 3):
                    y = 7.5 + 4.5 * math.sin(x * 0.08 + u * 2 * math.pi)
                    plot(g, x, y)
            else:  # Slow orbiting twin points + faint ring
                for s in range(0, 360, 24):
                    rad = math.radians(s + u * 360)
                    plot(g, 64 + 34 * math.cos(rad), 7.5 + 5.5 * math.sin(rad))
                rad0 = u * 2 * math.pi
                draw_star(g, 64 + 34 * math.cos(rad0), 7.5 + 5.5 * math.sin(rad0), 1)
            blob.extend(pack_ssd1306(g))
        pg += nfr

    out = bytes(hdr) + bytes(blob)
    pad = 12 * 4096 - len(out)
    assert pad >= 0
    return out + b"\xff" * pad


def main():
    spl = build_demo_spl1()
    spg = build_demo_spg2()
    cin = build_demo_cin1()
    (BUILD / "demo_splash.bin").write_bytes(spl)
    (BUILD / "demo_spg2_gallery.bin").write_bytes(spg)
    (BUILD / "demo_cin1_savers.bin").write_bytes(cin)
    print(f"Generated demo_splash.bin ({len(spl)} B), demo_spg2_gallery.bin ({len(spg)} B), demo_cin1_savers.bin ({len(cin)} B)")


if __name__ == "__main__":
    main()

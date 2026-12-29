/*
 * ks01_patch_flash.c - Surgical, pre-flight-verified QSPI sector patcher for
 * F.Audio KS01 running V24 (synchronized volume).
 *
 * Safety architecture:
 *  - Hardcoded sector allowlist: physically refuses to erase/write ANY sector
 *    outside {0x008000, 0x00a000, 0x00b000, 0x00d000, 0x00f000, 0x011000,
 *             0x03e000, 0x03f000}.
 *  - Boot headers (0x000000..0x001fff), vector table / factory block / clocks
 *    (0x002000..0x007fff), and USB/ADFU/RTOS stack (0x012000..0x01afff) are
 *    NEVER erased or written.
 *  - 0x03e000 is ONLY erased by --clear-settings (read-only decoded in --verify).
 *  - Pre-flight check verifies ks01_qspi_backup.bin integrity AND reads each
 *    live sector from flash before erasing; aborts on any unexpected byte.
 *  - Post-write read-back memcmp verifies all 4,096 bytes of every written
 *    sector while ADFU stays alive in ITCM RAM (with 3x retry + rollback).
 *
 * Modes:
 *   --selftest        Zero-risk erase/write/verify/cleanup on unused 0x03f000
 *   --verify          Read-only status check of all 6 target + 3 boot + 0x03e000 cfg
 *   --stage1          Apply UAC2 clock + 4 ms pre-buffer (0x011000, 0x008000)
 *   --prebuf-4ms      Set pre-buffer ONLY (0x008000) to 4 ms  (Stages 1-5 only)
 *   --prebuf-8ms      Set pre-buffer ONLY (0x008000) to 8 ms  (Stages 1-5 only)
 *   --prebuf-12ms     Set pre-buffer ONLY (0x008000) to 12 ms (Stages 1-5 only)
 *   --prebuf-16ms     Set pre-buffer ONLY (0x008000) to 16 ms (Stages 1-5 only)
 *   --stage2          Apply clean FlexIO2 reset + BCLK PINPOL=1 (0x00f000, 0x00d000)
 *   --stage2-swap     Apply clean FlexIO2 reset ONLY (0x00f000)
 *   --stage2-pinpol   Apply BCLK PINPOL=1 ONLY (0x00d000)
 *   --stage3-vol-oled Apply 0.5 dB vol + -32 dB boot + dB OLED + 44%/15s OLED +
 *                     15 ms USB sync + 0x116d8 wrap fix + ES9038 automute guard
 *   --stage4-buttons  Apply custom button controller in 0x00b000 + 0x00f000
 *   --stage5-oled-ui  Apply combined OLED screen (rate + dB + 2px volume bar +
 *                     gesture popups + 0.5s splash)
 *   --stage6-menu     Apply persistent 2-button OLED Settings Menu in 0x03e000:
 *                     Hard Ceiling Cap (0/-12/-20/-28 dB), 7 ESS Filters, 4 DPLL BWs,
 *                     live 4-16 ms Pre-Buffer, Brightness, Sleep, 180-deg Flip, HW Mute
 *   --clear-settings  Erase ONLY 0x03e000 NOR settings log back to defaults (0xFF)
 *   --restore-stage6  Revert Stage 6 back to Stage 5 (16 ms prebuf + Stage 5 UI/buttons)
 *   --restore-stage5  Revert ONLY Stage 5 OLED UI back to Stage 3 OLED + Stage 4 buttons
 *   --restore-stage4  Revert ONLY Stage 4 buttons back to stock button controller
 *   --restore-stage3  Revert ONLY Stage 3 (+ Stage 5/6) back to Stage 1+2
 *   --restore-stage2  Restore ONLY Stage 2 (0x00f000 base, 0x00d000) to stock
 *   --restore-swap    Restore ONLY 0x00f000 base to stock
 *   --restore-pinpol  Restore ONLY 0x00d000 to stock
 *   --all             Apply full suite: Stage 1 + Stage 2 + Stage 3 + Stage 4 + Stage 5 + Stage 6
 *   --restore         Restore all 6 firmware sectors back to 100% stock backup
 */

#include <errno.h>
#include <libusb-1.0/libusb.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ks01_stage_blobs.h"

#define AUDIO_VID     0x20b1
#define AUDIO_PID     0x0008
#define ADFU_VID      0x1fc9
#define ADFU_PID      0x0130
#define EP_IN         0x81

#define QSPI_SIZE     262144u
#define SECTOR_SZ     4096u
#define REPORT2_CHUNK 1024u

#define SEC_PREBUF    0x008000u
#define SEC_VOLCVT    0x00a000u
#define SEC_ESS       0x00b000u
#define SEC_BAP_CODE  0x00c000u
#define SEC_PINPOL    0x00d000u
#define SEC_SWAP      0x00f000u
#define SEC_CLOCK     0x011000u
#define SEC_BAP_START   0x01b000u
#define SEC_BAP_END     0x03c000u
#define SEC_BAP_MAX     (34u * SECTOR_SZ)
#define SEC_OUI_START   0x01b000u
#define SEC_SPG_START   0x01e000u
#define SEC_CIN_START   0x02a000u
#define SEC_OUI_SECS    3u
#define SEC_SPG_SECS    5u
#define SEC_SPG2_SECS   12u
#define SEC_CIN_SECS    12u
#define SEC_OUI_PACK_V1 ((SEC_OUI_SECS + SEC_SPG_SECS) * SECTOR_SZ)
#define SEC_OUI_PACK_SZ ((SEC_OUI_SECS + SEC_SPG2_SECS + SEC_CIN_SECS) * SECTOR_SZ)
#define SEC_BCH_START   0x038000u
#define SEC_BCO_ADDR    0x03c000u
#define SEC_OVS_ADDR    0x03c000u
#define SEC_BCH_SECS    4u
#define SEC_BCH_PACK_SZ (5u * SECTOR_SZ)
#define SEC_SPLASH      0x03d000u
#define SEC_CFG       0x03e000u
#define SEC_SCRATCH   0x03f000u

#define EXPECTED_NOR_MFG 0x85u  /* Puya Semiconductor */
#define EXPECTED_NOR_DEV 0x11u  /* P25Q20H (256 KB QSPI NOR) */

typedef struct {
    const char *name;
    uint32_t    addr;   /* QSPI flash offset == ITCM VA (0x002000..0x01a7f3) */
    uint8_t     len;
    uint8_t     orig[64];
    uint8_t     patch[64];
} patch_t;

typedef struct {
    const char    *name;
    uint32_t       addr;
    uint16_t       len;
    uint32_t       orig_fnv;
    const uint8_t *patch;
} blob_patch_t;

static bool nor_id_is_tested(uint8_t mfg, uint8_t dev) {
    return mfg == EXPECTED_NOR_MFG && dev == EXPECTED_NOR_DEV;
}

/* --------------------------------------------------------------------------
 * Capstone-verified patch tables against V24 (synchronized volume) backup
 * -------------------------------------------------------------------------- */

/* Stage 1 (Core UAC2 clock fixes in 0x011000; 0x008f1a handled by prebuf helpers) */
static const patch_t PATCHES_CLOCK_V1[] = {
    { "DMA wrap spike fix (bls -> blo)",
      0x01158c, 2, {0x05, 0xd9}, {0x05, 0xd3} },
    { "SOF window 8000 -> 2000 (1 Hz -> 4 Hz)",
      0x01162a, 4, {0xb0, 0xf5, 0xfa, 0x5f}, {0xb0, 0xf5, 0xfa, 0x6f} },
    { "SOF divisor 8000 -> 2000",
      0x011674, 4, {0x4f, 0xf4, 0xfa, 0x52}, {0x4f, 0xf4, 0xfa, 0x62} },
    { "adjust_cb neg step -1 -> -3 (-250 ppm @ 48k)",
      0x01172c, 4, {0x4f, 0xf0, 0xff, 0x30}, {0x6f, 0xf0, 0x02, 0x00} },
    { "adjust_cb pos step +1 -> +3 (+250 ppm @ 48k)",
      0x011734, 2, {0x01, 0x20}, {0x03, 0x20} },
};

/* Stage 3 additions on top of Stage 1 in 0x011000 */
static const patch_t PATCHES_CLOCK_STAGE3[] = {
    { "adjust_cb wr==rd wrap fix (bls -> blo)",
      0x0116d8, 2, {0x05, 0xd9}, {0x05, 0xd3} },
    { "UAC2 wRES 1.0 dB (0x0100) -> 0.5 dB (0x0080)",
      0x0117e0, 4, {0x4f, 0xf4, 0x80, 0x70}, {0x4f, 0xf0, 0x80, 0x00} },
    { "UAC2 wMIN -127.0 dB (0x8100) -> -127.5 dB (0x8080)",
      0x0117f0, 4, {0x48, 0xf2, 0x00, 0x10}, {0x48, 0xf2, 0x80, 0x00} },
    { "UAC2 wMAX +1.0 dB (0x0100) -> 0.0 dB (0x0000)",
      0x011860, 4, {0x4f, 0xf4, 0x80, 0x70}, {0x4f, 0xf0, 0x00, 0x00} },
};

/* Stage 1 v2 in 0x011000: damped deadbanded wrap-safe fixed-target adjust_cb_v2 (140/144 B) */
static const blob_patch_t PATCHES_CLOCK_V2[] = {
    { "Stage 1 v2 adjust_cb_v2 (0x0116b0..0x01173b: fixed rate/DoP target, +-24 deadband, wrap-safe)",
      0x0116b0, sizeof(STAGE1_ADJUST_CB_V2_PATCH), STAGE1_ADJUST_CB_V2_ORIG_FNV, STAGE1_ADJUST_CB_V2_PATCH },
};

/* Stage 1 v2.1 in 0x011000: N=4000 (500 ms / 2 Hz) + exact sub-frame remainder carry + rate-scaled adjust_cb_v2.1 */
static const patch_t PATCHES_CLOCK_V21_FIXED[] = {
    { "SOF window 8000 -> 4000 (1 Hz -> 2 Hz, 500 ms)",
      0x01162a, 4, {0xb0, 0xf5, 0xfa, 0x5f}, {0xb0, 0xf5, 0x7a, 0x6f} },
    { "SOF divisor 8000 -> 4000",
      0x011674, 4, {0x4f, 0xf4, 0xfa, 0x52}, {0x4f, 0xf4, 0x7a, 0x62} },
    { "SOF keep carried sub-frame remainder @ 0x01169c (nop x3)",
      0x01169c, 6, {0x02, 0x99, 0xc1, 0xf8, 0x28, 0x01}, {0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf} },
};

static const blob_patch_t PATCHES_CLOCK_V21_BLOBS[] = {
    { "Stage 1 v2.1 SOF exact sub-frame remainder carry (0x011630..0x011663, 52 B)",
      0x011630, sizeof(STAGE1_SOF_REM_V21_PATCH), STAGE1_SOF_REM_V21_ORIG_FNV, STAGE1_SOF_REM_V21_PATCH },
    { "Stage 1 v2.1 adjust_cb_v2.1 (0x0116b0..0x01173f: <=37.5% clamp, +-16 deadband, +-2/+-12/24/48)",
      0x0116b0, sizeof(STAGE1_ADJUST_CB_V21_PATCH), STAGE1_ADJUST_CB_V21_ORIG_FNV, STAGE1_ADJUST_CB_V21_PATCH },
};

/* Stage 2a (Clean FlexIO2 reset in 0x00f000) */
static const patch_t PATCHES_SWAP_V1[] = {
    { "Clean FlexIO2 reset on same-rate start (beq #0xf5c2 -> beq #0xf5b6)",
      0x00f57e, 2, {0x20, 0xd0}, {0x1a, 0xd0} },
};

/* Stage 3 additions in 0x00f000 */
static const patch_t PATCHES_SWAP_STAGE3[] = {
    { "Boot default volume -64.0 dB (0xc000) -> -32.0 dB (0xe000)",
      0x00f1fc, 4, {0x4f, 0xf4, 0x40, 0x41}, {0x4f, 0xf4, 0x60, 0x41} },
    { "USB volume sync debounce 100 ms (0x64) -> 15 ms (0x0f)",
      0x00f2a2, 2, {0x64, 0x21}, {0x0f, 0x21} },
    { "HW VOL- ceiling 0x7f (128) -> 0xfe (255) [stereo]",
      0x00f4e2, 2, {0x7f, 0x28}, {0xfe, 0x28} },
    { "HW VOL- ceiling 0x7f (128) -> 0xfe (255) [L]",
      0x00f514, 2, {0x7f, 0x28}, {0xfe, 0x28} },
    { "HW VOL- ceiling 0x7f (128) -> 0xfe (255) [R]",
      0x00f53c, 2, {0x7f, 0x28}, {0xfe, 0x28} },
    { "OLED SSD1306 contrast 0xff (100%) -> 0x70 (~44%)",
      0x00fa78, 2, {0xff, 0x20}, {0x70, 0x20} },
};

/* Stage 2b (FLEXIO2 Timer 0 BCLK PINPOL=1 in 0x00d000) */
static const patch_t PATCHES_PINPOL[] = {
    { "FLEXIO2 Timer0 BCLK PINPOL=1 (strb.w r1 -> r0)",
      0x00d0f8, 4, {0x8d, 0xf8, 0x48, 0x10}, {0x8d, 0xf8, 0x48, 0x00} },
};

/* Stage 3 in 0x00a000: vol_convert 0.5 dB (sxth; asrs #7; rsbs #0; usat #8; bx lr) */
static const patch_t PATCHES_VOLCVT_STAGE3[] = {
    { "vol_convert native 0.5 dB (usat8(-(vol >> 7)))",
      0x00aba8, 12,
      {0x81, 0xb0, 0xad, 0xf8, 0x02, 0x00, 0x9d, 0xf8, 0x03, 0x00, 0x8d, 0xf8},
      {0x00, 0xb2, 0xc0, 0x11, 0x40, 0x42, 0x80, 0xf3, 0x08, 0x00, 0x70, 0x47} },
};

/* Stage 3 in 0x00b000: ess_set_vol native 0.5 dB + ES9038Q2M Reg 2 automute guard */
static const patch_t PATCHES_ESS_STAGE3[] = {
    { "ess9038_set_rate force Reg 2 automute_config=00 (and #0xf0 -> #0x30)",
      0x00b020, 4, {0x01, 0xf0, 0xf0, 0x01}, {0x01, 0xf0, 0x30, 0x01} },
    { "ess_set_vol native 0.5 dB (bypass <<1: b #0xb75a)",
      0x00b73a, 2, {0x9d, 0xf8}, {0x0e, 0xe0} },
};

/* Stage 3 in 0x008000: OLED true dB readout ("0.0 dB", "-32.5 dB", "-127.5 dB") + 15s sleep */
static const patch_t PATCHES_OLED_STAGE3[] = {
    { "OLED true dB volume readout @ 0x0086ea..0x008723 (58 B)",
      0x0086ea, 58,
      {
        0x07, 0x98, 0x81, 0x28, 0x03, 0xd3, 0xff, 0xe7,
        0x80, 0x20, 0x01, 0x90, 0x02, 0xe0, 0x07, 0x98,
        0x01, 0x90, 0xff, 0xe7, 0x01, 0x98, 0x8d, 0xf8,
        0x3b, 0x00, 0x9d, 0xf8, 0x3b, 0x00, 0xc0, 0xf1,
        0x80, 0x02, 0x49, 0xf6, 0x15, 0x41, 0xc0, 0xf2,
        0x01, 0x01, 0x0d, 0xf1, 0x29, 0x00, 0x00, 0x90,
        0x0e, 0xf0, 0x7f, 0xff, 0x00, 0x98, 0x07, 0xf0,
        0x26, 0xf9
      },
      {
        0x07, 0x98,                         /* ldr    r0, [sp, #0x1c]      */
        0x80, 0xf3, 0x08, 0x00,             /* usat   r0, #8, r0           */
        0x8d, 0xf8, 0x3b, 0x00,             /* strb.w r0, [sp, #0x3b]      */
        0x42, 0x08,                         /* lsrs   r2, r0, #1           */
        0x00, 0xf0, 0x01, 0x03,             /* and    r3, r0, #1           */
        0x03, 0xeb, 0x83, 0x03,             /* add.w  r3, r3, r3, lsl #2   */
        0x06, 0xa1,                         /* adr    r1, #0x18 (->0x8718) */
        0x00, 0x28,                         /* cmp    r0, #0               */
        0x08, 0xbf,                         /* it     eq                   */
        0x01, 0x31,                         /* addeq  r1, #1  (->"0.0 dB") */
        0x0d, 0xf1, 0x29, 0x00,             /* add.w  r0, sp, #0x29        */
        0x00, 0x90,                         /* str    r0, [sp]             */
        0x0e, 0xf0, 0x86, 0xff,             /* bl     #0x1761c (sprintf)   */
        0x00, 0x98,                         /* ldr    r0, [sp]             */
        0x07, 0xf0, 0x2d, 0xf9,             /* bl     #0xf970  (oled_draw) */
        0x05, 0xe0,                         /* b      #0x8724              */
        '-', '%', 'd', '.', '%', 'd', ' ', 'd', 'B', 0x00, 0x00, 0x00
      } },
    { "OLED sleep timeout 40 s (0x9c40) -> 15 s (0x3a98)",
      0x0087e0, 4, {0x49, 0xf6, 0x40, 0x41}, {0x43, 0xf6, 0x98, 0x21} },
};

/* Stock-only fingerprint check for 0x008f1a */
static const patch_t PATCH_PREBUF_CHECK[] = {
    { "Pre-buffer opcode check @ 0x008f1a",
      0x008f1a, 2, {0x08, 0x28}, {0x20, 0x28} },
};

/* --------------------------------------------------------------------------
 * Stage 4 & Stage 5 binary patch tables (arrays verified in ks01_stage_blobs.h).
 * Placed strictly in already-allowlisted non-boot / non-ADFU sectors:
 *   0x008000 (lcd_thread in-place), 0x00a000 (ES9039 dead cave),
 *   0x00b000 (ES9118/9218/9018/9039/9028 dead caves), 0x00f000 (1-call hook).
 * ZERO bytes touched in 0x00e000 or 0x015000!
 * -------------------------------------------------------------------------- */

static const blob_patch_t PATCHES_ESS_STAGE4[] = {
    { "Stage 4 Cave A (0x00b284..0x00b3df: skip + custom_button_thread)",
      0x00b284, sizeof(STAGE4_CAVE_A_PATCH), STAGE4_CAVE_A_ORIG_FNV, STAGE4_CAVE_A_PATCH },
    { "Stage 4 Cave B (0x00b498..0x00b4ef: skip + ui_init_wrapper)",
      0x00b498, sizeof(STAGE4_CAVE_B_PATCH), STAGE4_CAVE_B_ORIG_FNV, STAGE4_CAVE_B_PATCH },
};

static const blob_patch_t PATCHES_ESS_STAGE5[] = {
    { "Stage 5 Cave A (0x00b284..0x00b3eb: skip + custom_button_thread + OLED popups)",
      0x00b284, sizeof(STAGE5_CAVE_A_PATCH), STAGE5_CAVE_A_ORIG_FNV, STAGE5_CAVE_A_PATCH },
    { "Stage 4/5 Cave B (0x00b498..0x00b4ef: skip + ui_init_wrapper)",
      0x00b498, sizeof(STAGE4_CAVE_B_PATCH), STAGE4_CAVE_B_ORIG_FNV, STAGE4_CAVE_B_PATCH },
};

static const blob_patch_t PATCHES_OLED_STAGE5[] = {
    { "Stage 5 LCD Thread (0x0085a8..0x0087c3: combined UI + popups + 0.5s splash)",
      0x0085a8, sizeof(STAGE5_LCD_008_PATCH), STAGE5_LCD_008_ORIG_FNV, STAGE5_LCD_008_PATCH },
};

static const blob_patch_t PATCHES_VOLCVT_STAGE5[] = {
    { "Stage 5 Cave 00A (0x00acd0..0x00ae6b: skip ES9039 + OLED combined/bar helpers)",
      0x00acd0, sizeof(STAGE5_CAVE_00A_PATCH), STAGE5_CAVE_00A_ORIG_FNV, STAGE5_CAVE_00A_PATCH },
};

/* Stage 4/5/6 redirect in 0x00f000: MainTask @ 0x00f24e bl #0x00ee08 -> bl #0x00b49c */
static const patch_t PATCHES_SWAP_STAGE4[] = {
    { "Stage 4 MainTask ui_init redirect (bl #0xee08 -> bl #0xb49c)",
      0x00f24e, 4, {0xff, 0xf7, 0xdb, 0xfd}, {0xfc, 0xf7, 0x25, 0xf9} },
};

/* --------------------------------------------------------------------------
 * Stage 6 binary patch tables (persistent NOR settings menu, Hard Ceiling Cap,
 * 7 ESS filters, 4 DPLL BWs, live pre-buffer, brightness, sleep, 180-deg RBIT
 * flip, session-only HW mute). Strictly inside the same 4 sectors:
 * {0x008000, 0x00a000, 0x00b000, 0x00f000}.
 * -------------------------------------------------------------------------- */
static const blob_patch_t PATCHES_OLED_STAGE6_V1[] = {
    { "Stage 6 v1 LCD Thread (legacy 8s timer)",
      0x0085a8, sizeof(STAGE6_V1_LCD_008_PATCH), STAGE6_LCD_008_ORIG_FNV, STAGE6_V1_LCD_008_PATCH },
    { "Stage 6 live prebuf hook (0x008f18: bl #0x00abb4)",
      0x008f18, sizeof(STAGE6_PREBUF_BL_PATCH), STAGE6_PREBUF_BL_ORIG_FNV, STAGE6_PREBUF_BL_PATCH },
};

static const blob_patch_t PATCHES_OLED_STAGE6_V2[] = {
    { "Stage 6 v2/v3 LCD Thread (legacy persistent menu)",
      0x0085a8, sizeof(STAGE6_V2_LCD_008_PATCH), STAGE6_LCD_008_ORIG_FNV, STAGE6_V2_LCD_008_PATCH },
    { "Stage 6 live prebuf hook (0x008f18: bl #0x00abb4)",
      0x008f18, sizeof(STAGE6_PREBUF_BL_PATCH), STAGE6_PREBUF_BL_ORIG_FNV, STAGE6_PREBUF_BL_PATCH },
};

static const blob_patch_t PATCHES_OLED_STAGE6[] = {
    { "Stage 6 v4 LCD Thread (0x0085a8..0x008803: persistent menu + player sleep fix)",
      0x0085a8, sizeof(STAGE6_LCD_008_PATCH), STAGE6_LCD_008_ORIG_FNV, STAGE6_LCD_008_PATCH },
    { "Stage 6 live prebuf hook (0x008f18: bl #0x00abb4)",
      0x008f18, sizeof(STAGE6_PREBUF_BL_PATCH), STAGE6_PREBUF_BL_ORIG_FNV, STAGE6_PREBUF_BL_PATCH },
};

static const blob_patch_t PATCHES_OLED_STAGE7[] = {
    { "Stage 7 OLED Studio LCD Boot Hook + Stage 6 Fallback (0x0085a8..0x0087d3)",
      0x0085a8, sizeof(STAGE7_LCD_008_PATCH), STAGE7_LCD_008_ORIG_FNV, STAGE7_LCD_008_PATCH },
    { "Stage 6 live prebuf hook (0x008f18: bl #0x00abb4)",
      0x008f18, sizeof(STAGE6_PREBUF_BL_PATCH), STAGE6_PREBUF_BL_ORIG_FNV, STAGE6_PREBUF_BL_PATCH },
};

static const blob_patch_t PATCHES_VOLCVT_STAGE6[] = {
    { "Stage 6 prebuf_cmp_stub (0x00abb4..0x00abc7)",
      0x00abb4, sizeof(STAGE6_PREBUF_00A_PATCH), STAGE6_PREBUF_00A_ORIG_FNV, STAGE6_PREBUF_00A_PATCH },
    { "Stage 6 Cave 00A (0x00acd0..0x00ae57: OLED renderer w/ RBIT 180-deg flip)",
      0x00acd0, sizeof(STAGE6_CAVE_00A_PATCH), STAGE6_CAVE_00A_ORIG_FNV, STAGE6_CAVE_00A_PATCH },
    { "Stage 6 Cave AF (0x00af88..0x00aff7: oled_apply_hw + put_db)",
      0x00af88, sizeof(STAGE6_CAVE_AF_PATCH), STAGE6_CAVE_AF_ORIG_FNV, STAGE6_CAVE_AF_PATCH },
};

static const blob_patch_t PATCHES_VOLCVT_STAGE6_V2[] = {
    { "Stage 6 v2 prebuf_cmp_stub_v2 (0x00abb4..0x00abdf: ZLP guard + rate-aware clamp)",
      0x00abb4, sizeof(STAGE6_PREBUF_V2_00A_PATCH), STAGE6_PREBUF_V2_00A_ORIG_FNV, STAGE6_PREBUF_V2_00A_PATCH },
    { "Stage 6 Cave 00A (0x00acd0..0x00ae57: OLED renderer w/ RBIT 180-deg flip)",
      0x00acd0, sizeof(STAGE6_CAVE_00A_PATCH), STAGE6_CAVE_00A_ORIG_FNV, STAGE6_CAVE_00A_PATCH },
    { "Stage 6 v2 prebuf_hi_clamp (0x00ae58..0x00ae69: 176.4/192k<=12ms, 352.8k+<=4ms)",
      0x00ae58, sizeof(STAGE6_PREBUF_HI_00A_PATCH), STAGE6_PREBUF_HI_00A_ORIG_FNV, STAGE6_PREBUF_HI_00A_PATCH },
    { "Stage 6 Cave AF (0x00af88..0x00aff7: oled_apply_hw + put_db)",
      0x00af88, sizeof(STAGE6_CAVE_AF_PATCH), STAGE6_CAVE_AF_ORIG_FNV, STAGE6_CAVE_AF_PATCH },
};

static const blob_patch_t PATCHES_VOLCVT_STAGE6_V21[] = {
    { "Stage 6 v2.1 prebuf_cmp_stub_v2.1 (0x00abb4..0x00abdf: ZLP guard + <=37.5% rate clamp)",
      0x00abb4, sizeof(STAGE6_PREBUF_V21_00A_PATCH), STAGE6_PREBUF_V21_00A_ORIG_FNV, STAGE6_PREBUF_V21_00A_PATCH },
    { "Stage 6 Cave 00A (0x00acd0..0x00ae57: OLED renderer w/ RBIT 180-deg flip)",
      0x00acd0, sizeof(STAGE6_CAVE_00A_PATCH), STAGE6_CAVE_00A_ORIG_FNV, STAGE6_CAVE_00A_PATCH },
    { "Stage 6 v2.1 prebuf_hi_v2.1 (0x00ae58..0x00ae6f: 96k<=16ms, 192k<=8ms, 384k+<=4ms)",
      0x00ae58, sizeof(STAGE6_PREBUF_HI_V21_00A_PATCH), STAGE6_PREBUF_HI_V21_00A_ORIG_FNV, STAGE6_PREBUF_HI_V21_00A_PATCH },
    { "Stage 6 Cave AF (0x00af88..0x00aff7: oled_apply_hw + put_db)",
      0x00af88, sizeof(STAGE6_CAVE_AF_PATCH), STAGE6_CAVE_AF_ORIG_FNV, STAGE6_CAVE_AF_PATCH },
};

static const blob_patch_t PATCHES_ESS_STAGE6_V1[] = {
    { "Stage 6 Cave B0 branch guard (0x00b012: bne #0xb0b8)",
      0x00b012, sizeof(STAGE6_B012_GUARD_PATCH), STAGE6_B012_GUARD_ORIG_FNV, STAGE6_B012_GUARD_PATCH },
    { "Stage 6 Cave B0 (0x00b054..0x00b0ab: put_uint + cfg_crc12)",
      0x00b054, sizeof(STAGE6_CAVE_B0_PATCH), STAGE6_CAVE_B0_ORIG_FNV, STAGE6_CAVE_B0_PATCH },
    { "Stage 6 v1 Big Cave A (legacy button FSM + RT)",
      0x00b14c, sizeof(STAGE6_V1_BIG_CAVE_A_PATCH), STAGE6_BIG_CAVE_A_ORIG_FNV, STAGE6_V1_BIG_CAVE_A_PATCH },
    { "Stage 6 Cave B (0x00b498..0x00b567: ui_init_wrapper + cfg_save_nor)",
      0x00b498, sizeof(STAGE6_CAVE_B_PATCH), STAGE6_CAVE_B_ORIG_FNV, STAGE6_CAVE_B_PATCH },
    { "Stage 6 v1-v3 Cave B5 (legacy 9-item MENU_VALS)",
      0x00b5ca, sizeof(STAGE6_V3_CAVE_B5_PATCH), STAGE6_CAVE_B5_ORIG_FNV, STAGE6_V3_CAVE_B5_PATCH },
    { "Stage 6 Hard Ceiling Cap in ess_set_vol (0x00b73a..0x00b74f)",
      0x00b73a, sizeof(STAGE6_VOL_CAP_PATCH), STAGE6_VOL_CAP_ORIG_FNV, STAGE6_VOL_CAP_PATCH },
    { "Stage 6 v1 Cave B7 (legacy cfg_boot_load)",
      0x00b76a, sizeof(STAGE6_V1_CAVE_B7_PATCH), STAGE6_CAVE_B7_ORIG_FNV, STAGE6_V1_CAVE_B7_PATCH },
};

static const blob_patch_t PATCHES_ESS_STAGE6_V2[] = {
    { "Stage 6 Cave B0 branch guard (0x00b012: bne #0xb0b8)",
      0x00b012, sizeof(STAGE6_B012_GUARD_PATCH), STAGE6_B012_GUARD_ORIG_FNV, STAGE6_B012_GUARD_PATCH },
    { "Stage 6 Cave B0 (0x00b054..0x00b0ab: put_uint + cfg_crc12)",
      0x00b054, sizeof(STAGE6_CAVE_B0_PATCH), STAGE6_CAVE_B0_ORIG_FNV, STAGE6_CAVE_B0_PATCH },
    { "Stage 6 v2 Big Cave A (legacy 0.5s hold exit)",
      0x00b14c, sizeof(STAGE6_V2_BIG_CAVE_A_PATCH), STAGE6_BIG_CAVE_A_ORIG_FNV, STAGE6_V2_BIG_CAVE_A_PATCH },
    { "Stage 6 Cave B (0x00b498..0x00b567: ui_init_wrapper + cfg_save_nor)",
      0x00b498, sizeof(STAGE6_CAVE_B_PATCH), STAGE6_CAVE_B_ORIG_FNV, STAGE6_CAVE_B_PATCH },
    { "Stage 6 v1-v3 Cave B5 (legacy 9-item MENU_VALS)",
      0x00b5ca, sizeof(STAGE6_V3_CAVE_B5_PATCH), STAGE6_CAVE_B5_ORIG_FNV, STAGE6_V3_CAVE_B5_PATCH },
    { "Stage 6 Hard Ceiling Cap in ess_set_vol (0x00b73a..0x00b74f)",
      0x00b73a, sizeof(STAGE6_VOL_CAP_PATCH), STAGE6_VOL_CAP_ORIG_FNV, STAGE6_VOL_CAP_PATCH },
    { "Stage 6 v2/v3 Cave B7 (legacy cfg_boot_load)",
      0x00b76a, sizeof(STAGE6_V3_CAVE_B7_PATCH), STAGE6_CAVE_B7_ORIG_FNV, STAGE6_V3_CAVE_B7_PATCH },
};

static const blob_patch_t PATCHES_ESS_STAGE6_V3[] = {
    { "Stage 6 Cave B0 branch guard (0x00b012: bne #0xb0b8)",
      0x00b012, sizeof(STAGE6_B012_GUARD_PATCH), STAGE6_B012_GUARD_ORIG_FNV, STAGE6_B012_GUARD_PATCH },
    { "Stage 6 Cave B0 (0x00b054..0x00b0ab: put_uint + cfg_crc12)",
      0x00b054, sizeof(STAGE6_CAVE_B0_PATCH), STAGE6_CAVE_B0_ORIG_FNV, STAGE6_CAVE_B0_PATCH },
    { "Stage 6 v3 Big Cave A (legacy 9-item RT)",
      0x00b14c, sizeof(STAGE6_V3_BIG_CAVE_A_PATCH), STAGE6_BIG_CAVE_A_ORIG_FNV, STAGE6_V3_BIG_CAVE_A_PATCH },
    { "Stage 6 Cave B (0x00b498..0x00b567: ui_init_wrapper + cfg_save_nor)",
      0x00b498, sizeof(STAGE6_CAVE_B_PATCH), STAGE6_CAVE_B_ORIG_FNV, STAGE6_CAVE_B_PATCH },
    { "Stage 6 v1-v3 Cave B5 (legacy 9-item MENU_VALS)",
      0x00b5ca, sizeof(STAGE6_V3_CAVE_B5_PATCH), STAGE6_CAVE_B5_ORIG_FNV, STAGE6_V3_CAVE_B5_PATCH },
    { "Stage 6 Hard Ceiling Cap in ess_set_vol (0x00b73a..0x00b74f)",
      0x00b73a, sizeof(STAGE6_VOL_CAP_PATCH), STAGE6_VOL_CAP_ORIG_FNV, STAGE6_VOL_CAP_PATCH },
    { "Stage 6 v2/v3 Cave B7 (legacy cfg_boot_load)",
      0x00b76a, sizeof(STAGE6_V3_CAVE_B7_PATCH), STAGE6_CAVE_B7_ORIG_FNV, STAGE6_V3_CAVE_B7_PATCH },
};

static const blob_patch_t PATCHES_ESS_STAGE6[] = {
    { "Stage 6 Cave B0 branch guard (0x00b012: bne #0xb0b8)",
      0x00b012, sizeof(STAGE6_B012_GUARD_PATCH), STAGE6_B012_GUARD_ORIG_FNV, STAGE6_B012_GUARD_PATCH },
    { "Stage 6 Cave B0 (0x00b054..0x00b0ab: put_uint + cfg_crc12)",
      0x00b054, sizeof(STAGE6_CAVE_B0_PATCH), STAGE6_CAVE_B0_ORIG_FNV, STAGE6_CAVE_B0_PATCH },
    { "Stage 6 v4 Big Cave A (0x00b14c..0x00b3ff: ES9038 fastpath + 1.5s hold exit FSM + 10-item RT)",
      0x00b14c, sizeof(STAGE6_BIG_CAVE_A_PATCH), STAGE6_BIG_CAVE_A_ORIG_FNV, STAGE6_BIG_CAVE_A_PATCH },
    { "Stage 6 Cave B (0x00b498..0x00b567: ui_init_wrapper + cfg_save_nor)",
      0x00b498, sizeof(STAGE6_CAVE_B_PATCH), STAGE6_CAVE_B_ORIG_FNV, STAGE6_CAVE_B_PATCH },
    { "Stage 6 v4 Cave B5 (0x00b5ca..0x00b6c3: hw_mute + oled_set_power + 10-item MENU_VALS)",
      0x00b5ca, sizeof(STAGE6_CAVE_B5_PATCH), STAGE6_CAVE_B5_ORIG_FNV, STAGE6_CAVE_B5_PATCH },
    { "Stage 6 Hard Ceiling Cap in ess_set_vol (0x00b73a..0x00b74f)",
      0x00b73a, sizeof(STAGE6_VOL_CAP_PATCH), STAGE6_VOL_CAP_ORIG_FNV, STAGE6_VOL_CAP_PATCH },
    { "Stage 6 v4 Cave B7 (0x00b76a..0x00b84b: cfg_boot_load)",
      0x00b76a, sizeof(STAGE6_CAVE_B7_PATCH), STAGE6_CAVE_B7_ORIG_FNV, STAGE6_CAVE_B7_PATCH },
};

static const blob_patch_t PATCHES_BAP_STAGE6_V4[] = {
    { "Stage 6 v4 BAP1 silent QSPI Player (legacy 0x00c6e8..0x00c90d)",
      0x00c6e8, sizeof(STAGE6_V4_BAP_00C_PATCH), STAGE6_V4_BAP_00C_ORIG_FNV, STAGE6_V4_BAP_00C_PATCH },
};

static const blob_patch_t PATCHES_BAP_STAGE6[] = {
    { "Stage 6 v5 BAP1 Overlay Dispatcher + FRINDEX Fallback (0x00c6e8..0x00c93f)",
      0x00c6e8, sizeof(STAGE6_BAP_00C_PATCH), STAGE6_BAP_00C_ORIG_FNV, STAGE6_BAP_00C_PATCH },
    { "Stage 6 v5 Self-Verifying BCO1 ITCM Loader (0x00c970..0x00ca75)",
      0x00c970, sizeof(STAGE6_BCO_00C_PATCH), STAGE6_BCO_00C_ORIG_FNV, STAGE6_BCO_00C_PATCH },
};

static const blob_patch_t PATCHES_OUI_STAGE7[] = {
    { "Stage 7 Self-Verifying OUI1 Resident ITCM Loader (0x00c970..0x00ca57)",
      0x00c970, sizeof(STAGE7_OUI_00C_PATCH), STAGE7_OUI_00C_ORIG_FNV, STAGE7_OUI_00C_PATCH },
};

static const blob_patch_t PATCHES_SWAP_STAGE6_V3[] = {
    { "Stage 6 v1-v3 Cave 00F (legacy 9-item menu_handle)",
      0x00f850, sizeof(STAGE6_V3_CAVE_00F_PATCH), STAGE6_CAVE_00F_ORIG_FNV, STAGE6_V3_CAVE_00F_PATCH },
};

static const blob_patch_t PATCHES_SWAP_STAGE6[] = {
    { "Stage 6 v4 Cave 00F (0x00f850..0x00fa3b: 10-item menu_handle + cfg_apply_ess)",
      0x00f850, sizeof(STAGE6_CAVE_00F_PATCH), STAGE6_CAVE_00F_ORIG_FNV, STAGE6_CAVE_00F_PATCH },
};

static const blob_patch_t PATCHES_SWAP_SPLASH[] = {
    { "Animated QSPI Splash Renderer (0x00f780..0x00f84f, RBIT flip)",
      0x00f780, sizeof(STAGE6_SPLASH_00F_PATCH), STAGE6_SPLASH_00F_ORIG_FNV, STAGE6_SPLASH_00F_PATCH },
};

static bool sector_is_allowed(uint32_t sec) {
    if (sec & (SECTOR_SZ - 1)) return false;
    if (sec >= SEC_BAP_START && sec <= SEC_BAP_END) return true;
    return sec == SEC_PREBUF   || sec == SEC_VOLCVT || sec == SEC_ESS   ||
           sec == SEC_BAP_CODE || sec == SEC_PINPOL || sec == SEC_SWAP  ||
           sec == SEC_CLOCK    || sec == SEC_SPLASH || sec == SEC_CFG   ||
           sec == SEC_SCRATCH;
}

static void put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xff);
}
static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xff);
}
static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int sdp_send_cmd(libusb_device_handle *h, uint16_t cmd, uint32_t addr,
                        uint8_t fmt, uint32_t count, uint32_t data) {
    uint8_t pkt[17];
    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x01;
    put_be16(&pkt[1], cmd);
    put_be32(&pkt[3], addr);
    pkt[7] = fmt;
    put_be32(&pkt[8], count);
    put_le32(&pkt[12], data);
    return libusb_control_transfer(h, 0x21, 0x09, 0x0201, 0, pkt, sizeof(pkt), 4000);
}

static int sdp_send_report2(libusb_device_handle *h, const uint8_t *data, size_t len) {
    uint8_t pkt[1 + REPORT2_CHUNK];
    if (len == 0 || len > REPORT2_CHUNK) return -1;
    pkt[0] = 0x02;
    memcpy(&pkt[1], data, len);
    return libusb_control_transfer(h, 0x21, 0x09, 0x0202, 0, pkt, (uint16_t)(1 + len), 4000);
}

static int sdp_read_report3(libusb_device_handle *h, uint32_t *hab) {
    uint8_t buf[65];
    int xfer = 0;
    int r = libusb_interrupt_transfer(h, EP_IN, buf, sizeof(buf), &xfer, 5000);
    if (r < 0) return r;
    if (xfer < 5 || buf[0] != 0x03) {
        fprintf(stderr, "ERROR: unexpected Report 3 (xfer=%d id=0x%02x)\n",
                xfer, xfer > 0 ? buf[0] : 0);
        return -1;
    }
    if (hab) {
        *hab = ((uint32_t)buf[1] << 24) | ((uint32_t)buf[2] << 16) |
               ((uint32_t)buf[3] << 8)  |  (uint32_t)buf[4];
    }
    return 0;
}

static int sdp_read_report4(libusb_device_handle *h, uint8_t *out64) {
    uint8_t buf[65];
    int xfer = 0;
    int r = libusb_interrupt_transfer(h, EP_IN, buf, sizeof(buf), &xfer, 5000);
    if (r < 0) return r;
    if (xfer < 2 || buf[0] != 0x04) {
        fprintf(stderr, "ERROR: unexpected Report 4 (xfer=%d id=0x%02x)\n",
                xfer, xfer > 0 ? buf[0] : 0);
        return -1;
    }
    int n = xfer - 1;
    if (n > 64) n = 64;
    memset(out64, 0, 64);
    memcpy(out64, &buf[1], (size_t)n);
    return n;
}

static int nor_init(libusb_device_handle *h, uint8_t *mfg_out, uint8_t *dev_out) {
    uint32_t hab = 0;
    uint8_t rep[64];
    if (sdp_send_cmd(h, 0xa015, 0, 0, 0, 0) < 0) return -1;
    if (sdp_read_report3(h, &hab) < 0) return -1;
    if (sdp_read_report4(h, rep) < 0) return -1;
    uint32_t st = get_le32(rep);
    if (st != 0) {
        fprintf(stderr, "ERROR: 0xa015 FlexSPI NOR init failed (status=%u)\n", st);
        return -1;
    }
    if (mfg_out) *mfg_out = rep[4];
    if (dev_out) *dev_out = rep[5];
    printf("FlexSPI NOR ready: HAB=0x%08x MfgID=0x%02x DevID=0x%02x\n", hab, rep[4], rep[5]);
    return 0;
}

static int nor_read_sector(libusb_device_handle *h, uint32_t sec_addr, uint8_t out[SECTOR_SZ]) {
    uint32_t hab = 0;
    if (sdp_send_cmd(h, 0xa615, sec_addr, 0x00, SECTOR_SZ, 0) < 0) return -1;
    if (sdp_read_report3(h, &hab) < 0) return -1;
    uint32_t got = 0;
    while (got < SECTOR_SZ) {
        uint8_t rep[64];
        int n = sdp_read_report4(h, rep);
        if (n < 0) return -1;
        uint32_t take = (SECTOR_SZ - got < (uint32_t)n) ? (SECTOR_SZ - got) : (uint32_t)n;
        memcpy(&out[got], rep, take);
        got += take;
    }
    return 0;
}

static int nor_erase_sector(libusb_device_handle *h, uint32_t sec_addr) {
    if (!sector_is_allowed(sec_addr)) {
        fprintf(stderr, "FATAL SAFETY BLOCK: refusing to erase non-allowlisted sector 0x%06x!\n",
                sec_addr);
        return -1;
    }
    uint32_t hab = 0;
    uint8_t rep[64];
    if (sdp_send_cmd(h, 0xa315, sec_addr, 0x00, 0, 0) < 0) return -1;
    if (sdp_read_report3(h, &hab) < 0) return -1;
    if (sdp_read_report4(h, rep) < 0) return -1;
    uint32_t st = get_le32(rep);
    if (st != 0) {
        fprintf(stderr, "ERROR: 0xa315 erase sector 0x%06x failed (status=%u)\n", sec_addr, st);
        return -1;
    }
    return 0;
}

static int nor_program_sector(libusb_device_handle *h, uint32_t sec_addr,
                              const uint8_t buf[SECTOR_SZ]) {
    if (!sector_is_allowed(sec_addr)) {
        fprintf(stderr, "FATAL SAFETY BLOCK: refusing to program non-allowlisted sector 0x%06x!\n",
                sec_addr);
        return -1;
    }
    if (sdp_send_cmd(h, 0xa515, sec_addr, 0x00, SECTOR_SZ, 0) < 0) return -1;
    for (uint32_t off = 0; off < SECTOR_SZ; off += REPORT2_CHUNK) {
        if (sdp_send_report2(h, &buf[off], REPORT2_CHUNK) < 0) {
            fprintf(stderr, "ERROR: Report 2 send failed at 0x%06x+%u\n", sec_addr, off);
            return -1;
        }
    }
    uint32_t hab = 0;
    uint8_t rep[64];
    if (sdp_read_report3(h, &hab) < 0) return -1;
    if (sdp_read_report4(h, rep) < 0) return -1;
    uint32_t st = get_le32(rep);
    if (st != 0) {
        fprintf(stderr, "ERROR: 0xa515 program sector 0x%06x failed (status=%u)\n", sec_addr, st);
        return -1;
    }
    return 0;
}

static int write_and_verify_sector(libusb_device_handle *h, uint32_t sec_addr,
                                   const uint8_t desired[SECTOR_SZ]) {
    uint8_t verify[SECTOR_SZ];
    for (int attempt = 1; attempt <= 3; attempt++) {
        if (nor_erase_sector(h, sec_addr) < 0) continue;
        if (nor_program_sector(h, sec_addr, desired) < 0) continue;
        if (nor_read_sector(h, sec_addr, verify) < 0) continue;
        if (memcmp(verify, desired, SECTOR_SZ) == 0) {
            return 0;
        }
        fprintf(stderr, "WARNING: read-back mismatch on sector 0x%06x (attempt %d/3)!\n",
                sec_addr, attempt);
    }
    return -1;
}

static void apply_patch_list(uint32_t sec_addr, uint8_t buf[SECTOR_SZ],
                             const patch_t *list, size_t count) {
    for (size_t i = 0; i < count; i++) {
        const patch_t *p = &list[i];
        if ((p->addr & ~(SECTOR_SZ - 1)) == sec_addr) {
            memcpy(&buf[p->addr - sec_addr], p->patch, p->len);
        }
    }
}

static void apply_blob_list(uint32_t sec_addr, uint8_t buf[SECTOR_SZ],
                            const blob_patch_t *list, size_t count) {
    for (size_t i = 0; i < count; i++) {
        const blob_patch_t *p = &list[i];
        if ((p->addr & ~(SECTOR_SZ - 1)) == sec_addr) {
            memcpy(&buf[p->addr - sec_addr], p->patch, p->len);
        }
    }
}

static bool verify_patch_list_in_backup(const uint8_t backup[QSPI_SIZE],
                                        const patch_t *list, size_t count) {
    for (size_t i = 0; i < count; i++) {
        const patch_t *p = &list[i];
        if (memcmp(&backup[p->addr], p->orig, p->len) != 0) {
            fprintf(stderr, "ERROR: backup mismatch at 0x%06x (%s) — not stock V24(sync)!\n",
                    p->addr, p->name);
            return false;
        }
    }
    return true;
}

static uint32_t fnv1a_buf(const uint8_t *b, uint32_t len) {
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0; i < len; i++) {
        h ^= b[i];
        h *= 0x01000193u;
    }
    return h;
}

static uint32_t fnv1a_12(const uint8_t *b) {
    return fnv1a_buf(b, 12u);
}

static bool verify_blob_list_in_backup(const uint8_t backup[QSPI_SIZE],
                                       const blob_patch_t *list, size_t count) {
    for (size_t i = 0; i < count; i++) {
        const blob_patch_t *p = &list[i];
        if (fnv1a_buf(&backup[p->addr], p->len) != p->orig_fnv) {
            fprintf(stderr, "ERROR: backup FNV mismatch at 0x%06x (%s) — not stock V24(sync)!\n",
                    p->addr, p->name);
            return false;
        }
    }
    return true;
}

static bool load_and_validate_backup(const char *path, uint8_t backup[QSPI_SIZE]) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "ERROR: cannot open backup %s: %s\n", path, strerror(errno));
        return false;
    }
    size_t n = fread(backup, 1, QSPI_SIZE, fp);
    int extra = fgetc(fp);
    fclose(fp);
    if (n != QSPI_SIZE || extra != EOF) {
        fprintf(stderr, "ERROR: %s must be exactly %u bytes (got %zu)\n", path, QSPI_SIZE, n);
        return false;
    }
    if (memcmp(backup, "FCFB", 4) != 0 ||
        get_le32(&backup[0x1000]) != 0x412000d1u ||
        get_le32(&backup[0x1004]) != 0x00002000u ||
        get_le32(&backup[0x1024]) != 0x0001b000u) {
        fprintf(stderr, "ERROR: %s failed FCFB/IVT/BootData sanity checks!\n", path);
        return false;
    }
    /* Verify full invariant stock V24(sync) firmware region (0x003000..0x01afff,
     * excluding per-unit 16 B factory ID at 0x002800..0x00280f) + all 7 target sectors! */
    if (fnv1a_buf(&backup[0x003000u], 0x018000u) != KS01_V24_CORE_FNV ||
        fnv1a_buf(&backup[SEC_PREBUF],   SECTOR_SZ) != KS01_V24_SEC008_FNV ||
        fnv1a_buf(&backup[SEC_VOLCVT],   SECTOR_SZ) != KS01_V24_SEC00A_FNV ||
        fnv1a_buf(&backup[SEC_ESS],      SECTOR_SZ) != KS01_V24_SEC00B_FNV ||
        fnv1a_buf(&backup[SEC_BAP_CODE], SECTOR_SZ) != KS01_V24_SEC00C_FNV ||
        fnv1a_buf(&backup[SEC_PINPOL],   SECTOR_SZ) != KS01_V24_SEC00D_FNV ||
        fnv1a_buf(&backup[SEC_SWAP],     SECTOR_SZ) != KS01_V24_SEC00F_FNV ||
        fnv1a_buf(&backup[SEC_CLOCK],    SECTOR_SZ) != KS01_V24_SEC011_FNV) {
        fprintf(stderr, "ERROR: %s failed invariant V24(sync) core/sector FNV-1a verification!\n", path);
        return false;
    }
    if (!verify_patch_list_in_backup(backup, PATCH_PREBUF_CHECK,    sizeof(PATCH_PREBUF_CHECK)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_CLOCK_V1,      sizeof(PATCHES_CLOCK_V1)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_CLOCK_STAGE3,  sizeof(PATCHES_CLOCK_STAGE3)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_SWAP_V1,       sizeof(PATCHES_SWAP_V1)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_SWAP_STAGE3,   sizeof(PATCHES_SWAP_STAGE3)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_PINPOL,        sizeof(PATCHES_PINPOL)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_VOLCVT_STAGE3, sizeof(PATCHES_VOLCVT_STAGE3)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_ESS_STAGE3,    sizeof(PATCHES_ESS_STAGE3)/sizeof(patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_OLED_STAGE3,   sizeof(PATCHES_OLED_STAGE3)/sizeof(patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_ESS_STAGE4,    sizeof(PATCHES_ESS_STAGE4)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_ESS_STAGE5,    sizeof(PATCHES_ESS_STAGE5)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_OLED_STAGE5,   sizeof(PATCHES_OLED_STAGE5)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_VOLCVT_STAGE5, sizeof(PATCHES_VOLCVT_STAGE5)/sizeof(blob_patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_SWAP_STAGE4,   sizeof(PATCHES_SWAP_STAGE4)/sizeof(patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_OLED_STAGE6,      sizeof(PATCHES_OLED_STAGE6)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_OLED_STAGE7,      sizeof(PATCHES_OLED_STAGE7)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_VOLCVT_STAGE6,    sizeof(PATCHES_VOLCVT_STAGE6)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_VOLCVT_STAGE6_V2, sizeof(PATCHES_VOLCVT_STAGE6_V2)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_VOLCVT_STAGE6_V21,sizeof(PATCHES_VOLCVT_STAGE6_V21)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_CLOCK_V2,         sizeof(PATCHES_CLOCK_V2)/sizeof(blob_patch_t)) ||
        !verify_patch_list_in_backup(backup, PATCHES_CLOCK_V21_FIXED,  sizeof(PATCHES_CLOCK_V21_FIXED)/sizeof(patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_CLOCK_V21_BLOBS,  sizeof(PATCHES_CLOCK_V21_BLOBS)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_ESS_STAGE6,       sizeof(PATCHES_ESS_STAGE6)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_BAP_STAGE6_V4, sizeof(PATCHES_BAP_STAGE6_V4)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_BAP_STAGE6,    sizeof(PATCHES_BAP_STAGE6)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_OUI_STAGE7,    sizeof(PATCHES_OUI_STAGE7)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_SWAP_STAGE6,   sizeof(PATCHES_SWAP_STAGE6)/sizeof(blob_patch_t)) ||
        !verify_blob_list_in_backup(backup,  PATCHES_SWAP_SPLASH,   sizeof(PATCHES_SWAP_SPLASH)/sizeof(blob_patch_t))) {
        return false;
    }
    return true;
}

/* --------------------------------------------------------------------------
 * Sector state builders & recognizers (recognize stock, Stage 1-5 cleanly)
 * -------------------------------------------------------------------------- */

/* 0x008000: prebuf (5 values) x oled_mode (0..2) + oled_mode 3 (Stage6 v1) + 4 (v2/v3) + 5 (v4) */
static void build_sec_008000(const uint8_t backup[QSPI_SIZE], uint8_t out[SECTOR_SZ],
                             uint8_t prebuf_uframes, int oled_mode) {
    memcpy(out, &backup[SEC_PREBUF], SECTOR_SZ);
    if (oled_mode == 3) {
        apply_blob_list(SEC_PREBUF, out, PATCHES_OLED_STAGE6_V1,
                        sizeof(PATCHES_OLED_STAGE6_V1) / sizeof(blob_patch_t));
        return;
    }
    if (oled_mode == 4) {
        apply_blob_list(SEC_PREBUF, out, PATCHES_OLED_STAGE6_V2,
                        sizeof(PATCHES_OLED_STAGE6_V2) / sizeof(blob_patch_t));
        return;
    }
    if (oled_mode == 5) {
        apply_blob_list(SEC_PREBUF, out, PATCHES_OLED_STAGE6,
                        sizeof(PATCHES_OLED_STAGE6) / sizeof(blob_patch_t));
        return;
    }
    if (oled_mode == 6) {
        apply_blob_list(SEC_PREBUF, out, PATCHES_OLED_STAGE7,
                        sizeof(PATCHES_OLED_STAGE7) / sizeof(blob_patch_t));
        return;
    }
    out[0x008f1au - SEC_PREBUF] = prebuf_uframes;
    if (oled_mode == 1) {
        apply_patch_list(SEC_PREBUF, out, PATCHES_OLED_STAGE3,
                         sizeof(PATCHES_OLED_STAGE3) / sizeof(patch_t));
    } else if (oled_mode == 2) {
        apply_blob_list(SEC_PREBUF, out, PATCHES_OLED_STAGE5,
                        sizeof(PATCHES_OLED_STAGE5) / sizeof(blob_patch_t));
    }
}

static bool identify_sec_008000(const uint8_t live[SECTOR_SZ], const uint8_t backup[QSPI_SIZE],
                                uint8_t *uframes_out, int *oled_mode_out) {
    static const uint8_t KNOWN[] = { 0x08, 0x20, 0x40, 0x60, 0x80 };
    uint8_t cand[SECTOR_SZ];
    for (int om = 6; om >= 3; om--) {
        build_sec_008000(backup, cand, 0, om);
        if (memcmp(live, cand, SECTOR_SZ) == 0) {
            if (uframes_out) *uframes_out = 0;
            if (oled_mode_out) *oled_mode_out = om;
            return true;
        }
    }
    for (int om = 0; om <= 2; om++) {
        for (size_t i = 0; i < sizeof(KNOWN); i++) {
            build_sec_008000(backup, cand, KNOWN[i], om);
            if (memcmp(live, cand, SECTOR_SZ) == 0) {
                if (uframes_out) *uframes_out = KNOWN[i];
                if (oled_mode_out) *oled_mode_out = om;
                return true;
            }
        }
    }
    return false;
}

static const char *oled_mode_str(int om) {
    switch (om) {
        case 0:  return "stock";
        case 1:  return "Stage3 (dB+15s)";
        case 2:  return "Stage5 (Combined+Bar+Popups+0.5s)";
        case 3:  return "Stage6 v1 (8s-timer Menu)";
        case 4:  return "Stage6 v2/v3 (Persistent Menu)";
        case 5:  return "Stage6 v4 (Persistent Menu+Bad Apple!!)";
        case 6:  return "Stage7 (OLED Studio Boot Hook + Stage6 Fallback)";
        default: return "?";
    }
}

static const char *btn_mode_str(int bm) {
    switch (bm) {
        case 0:  return "stock";
        case 1:  return "Stage4 (Alt-Tap)";
        case 2:  return "Stage5 (Alt-Tap+Popups)";
        case 3:  return "Stage6 v1 (Menu+Cap+Mute+NOR)";
        case 4:  return "Stage6 v2 (Persistent Menu 0.5s-exit)";
        case 5:  return "Stage6 v3 (Persistent Menu 1.5s-exit)";
        case 6:  return "Stage6 v4 (10-item Menu+Bad Apple!!)";
        case 7:  return "Stage6 v3+BUFv2 (9-item Menu, 8-30ms BUF)";
        case 8:  return "Stage6 v4+BUFv2 (10-item Menu, 8-30ms BUF)";
        default: return "?";
    }
}

static const char *uframes_str(uint8_t uf) {
    switch (uf) {
        case 0x00: return "live (NOR menu)";
        case 0x08: return "1 ms (stock)";
        case 0x20: return "4 ms";
        case 0x40: return "8 ms";
        case 0x60: return "12 ms";
        case 0x80: return "16 ms";
        default:   return "? ms";
    }
}

/* Generic sector builder: level 0 = stock, 1 = Stage 1/2, 2 = Stage 1/2 + Stage 3,
 * plus SEC_CLOCK levels 3/4 = Stage 1 v2 (+S3) and 5/6 = Stage 1 v2.1 (+S3) */
static void build_sector_level(uint32_t sec_addr, const uint8_t backup[QSPI_SIZE],
                               uint8_t out[SECTOR_SZ], int level) {
    memcpy(out, &backup[sec_addr], SECTOR_SZ);
    if (level <= 0) return;

    switch (sec_addr) {
        case SEC_CLOCK:
            apply_patch_list(sec_addr, out, PATCHES_CLOCK_V1, sizeof(PATCHES_CLOCK_V1)/sizeof(patch_t));
            if (level == 2 || level == 4 || level == 6)
                apply_patch_list(sec_addr, out, PATCHES_CLOCK_STAGE3, sizeof(PATCHES_CLOCK_STAGE3)/sizeof(patch_t));
            if (level == 3 || level == 4) {
                apply_blob_list(sec_addr, out, PATCHES_CLOCK_V2, sizeof(PATCHES_CLOCK_V2)/sizeof(blob_patch_t));
            } else if (level >= 5) {
                apply_patch_list(sec_addr, out, PATCHES_CLOCK_V21_FIXED, sizeof(PATCHES_CLOCK_V21_FIXED)/sizeof(patch_t));
                apply_blob_list(sec_addr, out, PATCHES_CLOCK_V21_BLOBS, sizeof(PATCHES_CLOCK_V21_BLOBS)/sizeof(blob_patch_t));
            }
            break;
        case SEC_SWAP:
            apply_patch_list(sec_addr, out, PATCHES_SWAP_V1, sizeof(PATCHES_SWAP_V1)/sizeof(patch_t));
            if (level >= 2)
                apply_patch_list(sec_addr, out, PATCHES_SWAP_STAGE3, sizeof(PATCHES_SWAP_STAGE3)/sizeof(patch_t));
            break;
        case SEC_PINPOL:
            apply_patch_list(sec_addr, out, PATCHES_PINPOL, sizeof(PATCHES_PINPOL)/sizeof(patch_t));
            break;
        case SEC_VOLCVT:
            if (level >= 2)
                apply_patch_list(sec_addr, out, PATCHES_VOLCVT_STAGE3, sizeof(PATCHES_VOLCVT_STAGE3)/sizeof(patch_t));
            break;
        case SEC_ESS:
            if (level >= 2)
                apply_patch_list(sec_addr, out, PATCHES_ESS_STAGE3, sizeof(PATCHES_ESS_STAGE3)/sizeof(patch_t));
            break;
        default:
            break;
    }
}

/* Returns 0 (stock), 1 (Stage 1/2), 2 (Stage 3), 3/4 (Stage 1 v2 +S3), 5/6 (Stage 1 v2.1 +S3), or -1 */
static int identify_sector_level(uint32_t sec_addr, const uint8_t live[SECTOR_SZ],
                                 const uint8_t backup[QSPI_SIZE]) {
    uint8_t cand[SECTOR_SZ];
    int max_lvl = (sec_addr == SEC_CLOCK) ? 6 : 2;
    for (int lvl = 0; lvl <= max_lvl; lvl++) {
        build_sector_level(sec_addr, backup, cand, lvl);
        if (memcmp(live, cand, SECTOR_SZ) == 0) return lvl;
    }
    return -1;
}

static const char *level_label(int lvl) {
    switch (lvl) {
        case 0:  return "STOCK";
        case 1:  return "PATCHED (Stage 1/2)";
        case 2:  return "PATCHED (Stage 1/2 + Stage 3)";
        case 3:  return "PATCHED (Stage 1 v2: deadband/wrap-safe)";
        case 4:  return "PATCHED (Stage 1 v2 + Stage 3)";
        case 5:  return "PATCHED (Stage 1 v2.1: N=4000 rem-carry + rate-scaled)";
        case 6:  return "PATCHED (Stage 1 v2.1 + Stage 3)";
        default: return "UNKNOWN/MODIFIED!";
    }
}

static int update_sec_008000(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE],
                             int target_uframes, int target_oled_mode) {
    /* target < 0 means preserve current */
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[SEC_PREBUF], SECTOR_SZ);

    if (nor_read_sector(h, SEC_PREBUF, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", SEC_PREBUF);
        return -1;
    }
    uint8_t cur_uf = 0;
    int cur_om = 0;
    if (!identify_sec_008000(live, backup, &cur_uf, &cur_om)) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                SEC_PREBUF);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    uint8_t want_uf = (target_uframes   < 0) ? cur_uf : (uint8_t)target_uframes;
    int     want_om = (target_oled_mode < 0) ? cur_om : target_oled_mode;
    if (want_om >= 3 && target_uframes >= 0 && target_oled_mode < 0) {
        printf("  Sector 0x%06x: running Stage 6 (live menu pre-buffer) — change [4] BUF in DAC menu instead.\n",
               SEC_PREBUF);
        return 0;
    }
    if (want_om >= 3) want_uf = 0;
    else if (want_uf == 0) want_uf = 0x80;
    build_sec_008000(backup, desired, want_uf, want_om);

    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already [%s, OLED=%s] — skipping erase/write.\n",
               SEC_PREBUF, uframes_str(want_uf), oled_mode_str(want_om));
        return 0;
    }

    printf("  Sector 0x%06x: [%s, OLED=%s] -> [%s, OLED=%s] (erasing, writing, verifying)... ",
           SEC_PREBUF,
           uframes_str(cur_uf),  oled_mode_str(cur_om),
           uframes_str(want_uf), oled_mode_str(want_om));
    fflush(stdout);

    if (write_and_verify_sector(h, SEC_PREBUF, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            SEC_PREBUF);
    if (write_and_verify_sector(h, SEC_PREBUF, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

/* Orthogonal builders/recognizers for 0x00a000 (Stage 3 vol_convert x ui_mode 0..4) */
static void build_sec_00a000(const uint8_t backup[QSPI_SIZE], uint8_t out[SECTOR_SZ],
                             bool stage3, int ui_mode) {
    memcpy(out, &backup[SEC_VOLCVT], SECTOR_SZ);
    if (stage3) {
        apply_patch_list(SEC_VOLCVT, out, PATCHES_VOLCVT_STAGE3,
                         sizeof(PATCHES_VOLCVT_STAGE3) / sizeof(patch_t));
    }
    if (ui_mode == 1) {
        apply_blob_list(SEC_VOLCVT, out, PATCHES_VOLCVT_STAGE5,
                        sizeof(PATCHES_VOLCVT_STAGE5) / sizeof(blob_patch_t));
    } else if (ui_mode == 2) {
        apply_blob_list(SEC_VOLCVT, out, PATCHES_VOLCVT_STAGE6,
                        sizeof(PATCHES_VOLCVT_STAGE6) / sizeof(blob_patch_t));
    } else if (ui_mode == 3) {
        apply_blob_list(SEC_VOLCVT, out, PATCHES_VOLCVT_STAGE6_V2,
                        sizeof(PATCHES_VOLCVT_STAGE6_V2) / sizeof(blob_patch_t));
    } else if (ui_mode == 4) {
        apply_blob_list(SEC_VOLCVT, out, PATCHES_VOLCVT_STAGE6_V21,
                        sizeof(PATCHES_VOLCVT_STAGE6_V21) / sizeof(blob_patch_t));
    }
}

static bool identify_sec_00a000(const uint8_t live[SECTOR_SZ], const uint8_t backup[QSPI_SIZE],
                                bool *s3_out, int *ui_out) {
    uint8_t cand[SECTOR_SZ];
    for (int s3 = 0; s3 <= 1; s3++) {
        for (int ui = 0; ui <= 4; ui++) {
            build_sec_00a000(backup, cand, s3 != 0, ui);
            if (memcmp(live, cand, SECTOR_SZ) == 0) {
                if (s3_out) *s3_out = (s3 != 0);
                if (ui_out) *ui_out = ui;
                return true;
            }
        }
    }
    return false;
}

static const char *a000_ui_str(int ui) {
    switch (ui) {
        case 0:  return "none";
        case 1:  return "Stage5";
        case 2:  return "Stage6 (OLED+RBIT+Prebuf)";
        case 3:  return "Stage6 v2 (OLED+RBIT+ZLP/RateClamp Prebuf)";
        case 4:  return "Stage6 v2.1 (OLED+RBIT+ZLP/<=37.5% RateClamp Prebuf)";
        default: return "?";
    }
}

static int update_sec_00a000(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE],
                             int target_s3, int target_ui) {
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[SEC_VOLCVT], SECTOR_SZ);

    if (nor_read_sector(h, SEC_VOLCVT, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", SEC_VOLCVT);
        return -1;
    }
    bool cur_s3 = false;
    int  cur_ui = 0;
    if (!identify_sec_00a000(live, backup, &cur_s3, &cur_ui)) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                SEC_VOLCVT);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    bool want_s3 = (target_s3 < 0) ? cur_s3 : (target_s3 != 0);
    int  want_ui = (target_ui < 0) ? cur_ui : target_ui;
    build_sec_00a000(backup, desired, want_s3, want_ui);

    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already [vol=%s, helpers=%s] — skipping erase/write.\n",
               SEC_VOLCVT, want_s3 ? "0.5dB" : "stock", a000_ui_str(want_ui));
        return 0;
    }

    printf("  Sector 0x%06x: [vol=%s, helpers=%s] -> [vol=%s, helpers=%s] (erasing, writing, verifying)... ",
           SEC_VOLCVT,
           cur_s3  ? "0.5dB" : "stock", a000_ui_str(cur_ui),
           want_s3 ? "0.5dB" : "stock", a000_ui_str(want_ui));
    fflush(stdout);

    if (write_and_verify_sector(h, SEC_VOLCVT, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            SEC_VOLCVT);
    if (write_and_verify_sector(h, SEC_VOLCVT, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

/* Mobile-safe BUF v2 overlay (8/16/24/30 ms) at pinned RT.buf (0x00b3ec) & MENU_VALS (0x00b652) */
static void apply_ess_buf_v2(uint8_t out[SECTOR_SZ]) {
    static const uint8_t BUF_V2_UF[4]   = { 0x40u, 0x80u, 0xc0u, 0xf0u };
    static const char    BUF_V2_STR[25] = "8ms   16ms  24ms  30ms  ";
    memcpy(&out[0x00b3ecu - SEC_ESS], BUF_V2_UF, 4u);
    memcpy(&out[0x00b652u - SEC_ESS], BUF_V2_STR, 24u);
}

/* Orthogonal builders/recognizers for 0x00b000 (Stage 3 x btn_mode 0..8) */
static void build_sec_00b000(const uint8_t backup[QSPI_SIZE], uint8_t out[SECTOR_SZ],
                             bool stage3, int btn_mode) {
    memcpy(out, &backup[SEC_ESS], SECTOR_SZ);
    if (stage3) {
        apply_patch_list(SEC_ESS, out, PATCHES_ESS_STAGE3,
                         sizeof(PATCHES_ESS_STAGE3) / sizeof(patch_t));
    }
    if (btn_mode == 1) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE4,
                        sizeof(PATCHES_ESS_STAGE4) / sizeof(blob_patch_t));
    } else if (btn_mode == 2) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE5,
                        sizeof(PATCHES_ESS_STAGE5) / sizeof(blob_patch_t));
    } else if (btn_mode == 3) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE6_V1,
                        sizeof(PATCHES_ESS_STAGE6_V1) / sizeof(blob_patch_t));
    } else if (btn_mode == 4) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE6_V2,
                        sizeof(PATCHES_ESS_STAGE6_V2) / sizeof(blob_patch_t));
    } else if (btn_mode == 5 || btn_mode == 7) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE6_V3,
                        sizeof(PATCHES_ESS_STAGE6_V3) / sizeof(blob_patch_t));
        if (btn_mode == 7) apply_ess_buf_v2(out);
    } else if (btn_mode == 6 || btn_mode == 8) {
        apply_blob_list(SEC_ESS, out, PATCHES_ESS_STAGE6,
                        sizeof(PATCHES_ESS_STAGE6) / sizeof(blob_patch_t));
        if (btn_mode == 8) apply_ess_buf_v2(out);
    }
}

static bool identify_sec_00b000(const uint8_t live[SECTOR_SZ], const uint8_t backup[QSPI_SIZE],
                                bool *s3_out, int *btn_mode_out) {
    uint8_t cand[SECTOR_SZ];
    for (int s3 = 0; s3 <= 1; s3++) {
        for (int bm = 0; bm <= 8; bm++) {
            build_sec_00b000(backup, cand, s3 != 0, bm);
            if (memcmp(live, cand, SECTOR_SZ) == 0) {
                if (s3_out) *s3_out = (s3 != 0);
                if (btn_mode_out) *btn_mode_out = bm;
                return true;
            }
        }
    }
    return false;
}

/* Builder/recognizer/updater for 0x00c000:
 * 0 = stock, 1 = Stage 6 v4 silent player (legacy), 2 = Stage 6 v5 Audio Overlay Loader + FRINDEX,
 * 3 = Stage 7 OLED Studio Resident ITCM Loader (0x00c970 ONLY) */
static void build_sec_00c000(const uint8_t backup[QSPI_SIZE], uint8_t out[SECTOR_SZ], int bap_mode) {
    memcpy(out, &backup[SEC_BAP_CODE], SECTOR_SZ);
    if (bap_mode == 1) {
        apply_blob_list(SEC_BAP_CODE, out, PATCHES_BAP_STAGE6_V4,
                        sizeof(PATCHES_BAP_STAGE6_V4) / sizeof(blob_patch_t));
    } else if (bap_mode == 2) {
        apply_blob_list(SEC_BAP_CODE, out, PATCHES_BAP_STAGE6,
                        sizeof(PATCHES_BAP_STAGE6) / sizeof(blob_patch_t));
    } else if (bap_mode == 3) {
        apply_blob_list(SEC_BAP_CODE, out, PATCHES_OUI_STAGE7,
                        sizeof(PATCHES_OUI_STAGE7) / sizeof(blob_patch_t));
    }
}

static int identify_sec_00c000(const uint8_t live[SECTOR_SZ], const uint8_t backup[QSPI_SIZE]) {
    uint8_t cand[SECTOR_SZ];
    for (int m = 0; m <= 3; m++) {
        build_sec_00c000(backup, cand, m);
        if (memcmp(live, cand, SECTOR_SZ) == 0) return m;
    }
    return -1;
}

static const char *c000_mode_str(int m) {
    switch (m) {
        case 0:  return "STOCK";
        case 1:  return "PATCHED (Stage 6 v4 silent Bad Apple!! player @ 0x00c6e8)";
        case 2:  return "PATCHED (Stage 6 v5 Audio Overlay Loader + FRINDEX @ 0x00c6e8+0x00c970)";
        case 3:  return "PATCHED (Stage 7 OLED Studio OUI1 ITCM Loader @ 0x00c970)";
        default: return "UNKNOWN/MODIFIED!";
    }
}

static int update_sec_00c000(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE], int target_mode) {
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[SEC_BAP_CODE], SECTOR_SZ);

    if (nor_read_sector(h, SEC_BAP_CODE, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", SEC_BAP_CODE);
        return -1;
    }
    int cur = identify_sec_00c000(live, backup);
    if (cur < 0) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                SEC_BAP_CODE);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    int want = (target_mode < 0) ? cur : target_mode;
    build_sec_00c000(backup, desired, want);
    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already %s — skipping erase/write.\n",
               SEC_BAP_CODE, c000_mode_str(want));
        return 0;
    }

    printf("  Sector 0x%06x: %s -> %s (erasing, writing, verifying)... ",
           SEC_BAP_CODE, c000_mode_str(cur), c000_mode_str(want));
    fflush(stdout);

    if (write_and_verify_sector(h, SEC_BAP_CODE, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            SEC_BAP_CODE);
    if (write_and_verify_sector(h, SEC_BAP_CODE, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

/* Orthogonal builders/recognizers for 0x00f000:
 * base_lvl (0..2) x ui_hook (0=stock, 1=Stage4-5, 2=Stage6 v1-v3, 3=Stage6 v1-v3+Splash,
 *                            4=Stage6 v4 BadApple, 5=Stage6 v4 BadApple+Splash) */
static void build_sec_00f000(const uint8_t backup[QSPI_SIZE], uint8_t out[SECTOR_SZ],
                             int base_lvl, int ui_hook) {
    memcpy(out, &backup[SEC_SWAP], SECTOR_SZ);
    if (base_lvl >= 1) {
        apply_patch_list(SEC_SWAP, out, PATCHES_SWAP_V1,
                         sizeof(PATCHES_SWAP_V1) / sizeof(patch_t));
    }
    if (base_lvl >= 2) {
        apply_patch_list(SEC_SWAP, out, PATCHES_SWAP_STAGE3,
                         sizeof(PATCHES_SWAP_STAGE3) / sizeof(patch_t));
    }
    if (ui_hook >= 1) {
        apply_patch_list(SEC_SWAP, out, PATCHES_SWAP_STAGE4,
                         sizeof(PATCHES_SWAP_STAGE4) / sizeof(patch_t));
    }
    if (ui_hook == 2 || ui_hook == 3) {
        apply_blob_list(SEC_SWAP, out, PATCHES_SWAP_STAGE6_V3,
                        sizeof(PATCHES_SWAP_STAGE6_V3) / sizeof(blob_patch_t));
    } else if (ui_hook == 4 || ui_hook == 5) {
        apply_blob_list(SEC_SWAP, out, PATCHES_SWAP_STAGE6,
                        sizeof(PATCHES_SWAP_STAGE6) / sizeof(blob_patch_t));
    }
    if (ui_hook == 3 || ui_hook == 5) {
        apply_blob_list(SEC_SWAP, out, PATCHES_SWAP_SPLASH,
                        sizeof(PATCHES_SWAP_SPLASH) / sizeof(blob_patch_t));
    }
}

static bool identify_sec_00f000(const uint8_t live[SECTOR_SZ], const uint8_t backup[QSPI_SIZE],
                                int *base_out, int *hook_out) {
    uint8_t cand[SECTOR_SZ];
    for (int base = 0; base <= 2; base++) {
        for (int hk = 0; hk <= 5; hk++) {
            build_sec_00f000(backup, cand, base, hk);
            if (memcmp(live, cand, SECTOR_SZ) == 0) {
                if (base_out) *base_out = base;
                if (hook_out) *hook_out = hk;
                return true;
            }
        }
    }
    return false;
}

static const char *f000_hook_str(int hk) {
    switch (hk) {
        case 0:  return "stock";
        case 1:  return "Stage4/5 (hook -> 0x00b49c)";
        case 2:  return "Stage6 v1-v3 (hook + 9-item Menu)";
        case 3:  return "Stage6 v1-v3+Splash (hook + 9-item Menu + Splash)";
        case 4:  return "Stage6 v4 (hook + 10-item Bad Apple Menu)";
        case 5:  return "Stage6 v4+Splash (hook + 10-item Bad Apple Menu + Splash)";
        default: return "?";
    }
}

static int update_sec_00b000(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE],
                             int target_s3, int target_btn_mode) {
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[SEC_ESS], SECTOR_SZ);

    if (nor_read_sector(h, SEC_ESS, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", SEC_ESS);
        return -1;
    }
    bool cur_s3 = false;
    int  cur_bm = 0;
    if (!identify_sec_00b000(live, backup, &cur_s3, &cur_bm)) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                SEC_ESS);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    bool want_s3 = (target_s3       < 0) ? cur_s3 : (target_s3 != 0);
    int  want_bm = (target_btn_mode < 0) ? cur_bm : target_btn_mode;
    build_sec_00b000(backup, desired, want_s3, want_bm);

    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already [ESS=%s, buttons=%s] — skipping erase/write.\n",
               SEC_ESS, want_s3 ? "0.5dB+automute" : "stock", btn_mode_str(want_bm));
        return 0;
    }

    printf("  Sector 0x%06x: [ESS=%s, buttons=%s] -> [ESS=%s, buttons=%s] (erasing, writing, verifying)... ",
           SEC_ESS,
           cur_s3  ? "0.5dB+automute" : "stock", btn_mode_str(cur_bm),
           want_s3 ? "0.5dB+automute" : "stock", btn_mode_str(want_bm));
    fflush(stdout);

    if (write_and_verify_sector(h, SEC_ESS, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            SEC_ESS);
    if (write_and_verify_sector(h, SEC_ESS, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

static int update_sec_00f000(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE],
                             int target_base, int target_hook) {
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[SEC_SWAP], SECTOR_SZ);

    if (nor_read_sector(h, SEC_SWAP, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", SEC_SWAP);
        return -1;
    }
    int cur_base = 0, cur_hook = 0;
    if (!identify_sec_00f000(live, backup, &cur_base, &cur_hook)) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                SEC_SWAP);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    int want_base = (target_base < 0) ? cur_base : target_base;
    int want_hook = (target_hook < 0) ? cur_hook : target_hook;
    build_sec_00f000(backup, desired, want_base, want_hook);

    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already [%s, ui=%s] — skipping erase/write.\n",
               SEC_SWAP, level_label(want_base), f000_hook_str(want_hook));
        return 0;
    }

    printf("  Sector 0x%06x: [%s, ui=%s] -> [%s, ui=%s] (erasing, writing, verifying)... ",
           SEC_SWAP,
           level_label(cur_base),  f000_hook_str(cur_hook),
           level_label(want_base), f000_hook_str(want_hook));
    fflush(stdout);

    if (write_and_verify_sector(h, SEC_SWAP, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            SEC_SWAP);
    if (write_and_verify_sector(h, SEC_SWAP, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

static int update_sector_level(libusb_device_handle *h, uint32_t sec_addr,
                               const uint8_t backup[QSPI_SIZE], int target_level) {
    uint8_t live[SECTOR_SZ], stock[SECTOR_SZ], desired[SECTOR_SZ];
    memcpy(stock, &backup[sec_addr], SECTOR_SZ);
    build_sector_level(sec_addr, backup, desired, target_level);

    if (nor_read_sector(h, sec_addr, live) < 0) {
        fprintf(stderr, "ERROR: pre-flight read failed for sector 0x%06x\n", sec_addr);
        return -1;
    }

    int cur = identify_sector_level(sec_addr, live, backup);
    if (cur < 0) {
        fprintf(stderr, "SAFETY ABORT: live sector 0x%06x matches NO known stock/patch state!\n",
                sec_addr);
        fprintf(stderr, "Refusing to erase. No bytes were modified.\n");
        return -1;
    }

    if (memcmp(live, desired, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already %s — skipping erase/write.\n",
               sec_addr, level_label(cur));
        return 0;
    }

    printf("  Sector 0x%06x: %s -> %s (erasing, writing, verifying)... ",
           sec_addr, level_label(cur), level_label(target_level));
    fflush(stdout);

    if (write_and_verify_sector(h, sec_addr, desired) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }

    fprintf(stderr, "FAILED!\n  Attempting immediate in-RAM rollback of sector 0x%06x to stock...\n",
            sec_addr);
    if (write_and_verify_sector(h, sec_addr, stock) == 0) {
        fprintf(stderr, "  Rollback to stock succeeded.\n");
    } else {
        fprintf(stderr, "  CRITICAL: rollback failed! Keep USB connected and retry --restore.\n");
    }
    return -1;
}

static int run_selftest(libusb_device_handle *h) {
    uint8_t live[SECTOR_SZ], pat[SECTOR_SZ], verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);

    printf("Phase 0 Self-Test on unused scratch sector 0x%06x (past BootData 0x01b000):\n",
           SEC_SCRATCH);

    printf("  1. Checking 0x%06x is completely blank (0xFF)... ", SEC_SCRATCH);
    fflush(stdout);
    if (nor_read_sector(h, SEC_SCRATCH, live) < 0) return -1;
    if (memcmp(live, all_ff, SECTOR_SZ) != 0) {
        fprintf(stderr, "ABORT: sector 0x%06x is NOT blank! Refusing to touch it.\n", SEC_SCRATCH);
        return -1;
    }
    printf("OK\n");

    for (uint32_t i = 0; i < SECTOR_SZ; i++) {
        pat[i] = (uint8_t)((i * 37u + (i >> 8) * 13u + 0x5au) & 0xffu);
    }

    printf("  2. Erase + program 4096-byte test pattern + read-back verify... ");
    fflush(stdout);
    if (write_and_verify_sector(h, SEC_SCRATCH, pat) < 0) {
        fprintf(stderr, "FAILED!\n");
        return -1;
    }
    printf("OK (4096/4096 bytes matched!)\n");

    printf("  3. Erase 0x%06x cleanly back to 0xFF + verify blank... ", SEC_SCRATCH);
    fflush(stdout);
    if (nor_erase_sector(h, SEC_SCRATCH) < 0) return -1;
    if (nor_read_sector(h, SEC_SCRATCH, verify) < 0) return -1;
    if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
        fprintf(stderr, "FAILED (not all 0xFF after cleanup erase!)\n");
        return -1;
    }
    printf("OK (cleanly restored to all 0xFF)\n");
    printf("Self-test PASSED! Erase/Program/Verify path is 100%% confirmed on your NOR chip.\n");
    return 0;
}

static void print_cfg_sector_status_ex(const uint8_t sec[SECTOR_SZ], bool buf_v2) {
    static const char *CAP_S[]   = { "OFF", "-12dB", "-20dB", "-28dB" };
    static const char *FLT_S[]   = { "APOD", "FSTLIN", "SLWLIN", "FSTMIN", "SLWMIN", "HYBRID", "BRICK" };
    static const char *DPL_S[]   = { "LOW 3", "MED 5", "HI 10", "MAX 15" };
    static const char *BUF_S1[]  = { "4ms", "8ms", "12ms", "16ms" };
    static const char *BUF_S2[]  = { "8ms", "16ms", "24ms", "30ms" };
    static const char *BRT_S[]   = { "20%", "44%", "75%", "100%" };
    static const char *SLP_S[]   = { "5s", "15s", "30s", "60s", "ALWAYS" };
    static const char *ROT_S[]   = { "NORMAL", "FLIP" };
    const char **BUF_S = buf_v2 ? BUF_S2 : BUF_S1;

    int used_slots = 0, valid_slots = 0;
    uint8_t last[7] = { 0, 0, 1, 3, 1, 1, 0 };
    for (int s = 0; s < 256; s++) {
        const uint8_t *r = &sec[s * 16];
        uint32_t w0 = get_le32(&r[0]), w1 = get_le32(&r[4]);
        uint32_t w2 = get_le32(&r[8]), w3 = get_le32(&r[12]);
        if ((w0 & w1 & w2 & w3) == 0xffffffffu) break;
        used_slots = s + 1;
        if (w0 == 0x4b533036u && r[4] == 1u && w3 == fnv1a_12(r)) {
            memcpy(last, &r[5], 7);
            valid_slots++;
        }
    }
    if (used_slots == 0) {
        printf("  %-42s : BLANK (all 0xFF — Stage 6 defaults active)\n",
               "0x03e000 (Stage 6 NOR config log)");
    } else if (valid_slots == 0) {
        printf("  %-42s : %d slot(s) used, 0 valid CRC (defaults fallback)\n",
               "0x03e000 (Stage 6 NOR config log)", used_slots);
    } else {
        printf("  %-42s : VALID (slot %d/256): CAP=%s FLT=%s DPL=%s BUF=%s BRT=%s SLP=%s ROT=%s\n",
               "0x03e000 (Stage 6 NOR config log)", used_slots,
               last[0] <= 3 ? CAP_S[last[0]] : "?",
               last[1] <= 6 ? FLT_S[last[1]] : "?",
               last[2] <= 3 ? DPL_S[last[2]] : "?",
               last[3] <= 3 ? BUF_S[last[3]] : "?",
               last[4] <= 3 ? BRT_S[last[4]] : "?",
               last[5] <= 4 ? SLP_S[last[5]] : "?",
               last[6] <= 1 ? ROT_S[last[6]] : "?");
    }
}

static inline void print_cfg_sector_status(const uint8_t sec[SECTOR_SZ]) {
    print_cfg_sector_status_ex(sec, false);
}

static void print_splash_sector_status(const uint8_t sec[SECTOR_SZ]) {
    uint32_t magic = get_le32(&sec[0]);
    uint8_t n = sec[4];
    bool all_ff = true;
    for (uint32_t i = 0; i < SECTOR_SZ; i++) {
        if (sec[i] != 0xff) { all_ff = false; break; }
    }
    if (all_ff) {
        printf("  %-42s : BLANK (all 0xFF — splash skipped cleanly)\n",
               "0x03d000 (Custom OLED splash art)");
    } else if (magic == 0x53504c31u && n >= 1u && n <= 15u) {
        uint32_t total_ms = 0;
        for (uint32_t i = 0; i < n; i++) total_ms += (uint32_t)sec[5 + i] * 16u;
        const char *tag = (memcmp(sec, SPLASH_DEMO_SEC, SECTOR_SZ) == 0) ? "Built-in Demo" : "Custom";
        printf("  %-42s : VALID (%s: %u frames, %u ms + 500 ms hold)\n",
               "0x03d000 (Custom OLED splash art)", tag, n, total_ms);
    } else {
        printf("  %-42s : INVALID/NON-SPL1 (magic=0x%08x n=%u)\n",
               "0x03d000 (Custom OLED splash art)", magic, n);
    }
}

static int run_flash_splash(libusb_device_handle *h, const uint8_t data[SECTOR_SZ]) {
    uint8_t live[SECTOR_SZ];
    if (nor_read_sector(h, SEC_SPLASH, live) < 0) return -1;
    if (memcmp(live, data, SECTOR_SZ) == 0) {
        printf("  Sector 0x%06x: already matches desired splash — skipping erase/write.\n", SEC_SPLASH);
        return 0;
    }
    printf("  Sector 0x%06x: programming custom splash (%u frames)... ", SEC_SPLASH, data[4]);
    fflush(stdout);
    if (write_and_verify_sector(h, SEC_SPLASH, data) == 0) {
        printf("OK (4096/4096 bytes verified)\n");
        return 0;
    }
    fprintf(stderr, "FAILED!\n");
    return -1;
}

static int run_clear_splash(libusb_device_handle *h) {
    uint8_t verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);
    printf("Clearing custom splash sector 0x%06x back to 0xFF (instant boot)... ", SEC_SPLASH);
    fflush(stdout);
    if (nor_erase_sector(h, SEC_SPLASH) < 0) return -1;
    if (nor_read_sector(h, SEC_SPLASH, verify) < 0) return -1;
    if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
        fprintf(stderr, "FAILED (sector 0x%06x not all 0xFF!)\n", SEC_SPLASH);
        return -1;
    }
    printf("OK (4096/4096 bytes blank 0xFF)\n");
    return 0;
}

static int run_clear_settings(libusb_device_handle *h) {
    uint8_t verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);
    printf("Clearing Stage 6 NOR settings sector 0x%06x back to defaults (0xFF)... ", SEC_CFG);
    fflush(stdout);
    if (nor_erase_sector(h, SEC_CFG) < 0) return -1;
    if (nor_read_sector(h, SEC_CFG, verify) < 0) return -1;
    if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
        fprintf(stderr, "FAILED (sector 0x%06x not all 0xFF after erase!)\n", SEC_CFG);
        return -1;
    }
    printf("OK (4096/4096 bytes blank 0xFF)\n");
    return 0;
}

static uint32_t print_bap_sector_status(const uint8_t sec0[SECTOR_SZ]) {
    uint32_t magic = get_le32(&sec0[0]);
    bool all_ff = true;
    for (uint32_t i = 0; i < SECTOR_SZ; i++) {
        if (sec0[i] != 0xff) { all_ff = false; break; }
    }
    if (all_ff) {
        printf("  %-42s : BLANK (all 0xFF — 136 KB free)\n",
               "0x01b000..0x03cfff (Non-ITCM QSPI payload)");
        return 0u;
    }
    if (magic == 0x3149554fu) { /* "OUI1" OLED Studio Resident Engine */
        uint32_t len   = get_le32(&sec0[4]);
        uint32_t entry = get_le32(&sec0[8]);
        uint32_t crc   = get_le32(&sec0[12]);
        printf("  %-42s : VALID (OUI1 OLED Studio: %u B -> ITCM 0x%08x, CRC=0x%08x)\n",
               "0x01b000..0x01dfff (OLED Studio Engine)", len, entry & ~1u, crc);
        return SEC_OUI_SECS;
    }
    uint16_t nf   = (uint16_t)(sec0[4] | ((uint16_t)sec0[5] << 8));
    uint8_t  w    = sec0[6];
    uint8_t  fps  = sec0[7];
    uint32_t dlen = get_le32(&sec0[8]);
    if (magic == 0x31504142u && nf >= 1u && w >= 4u && w <= 64u && fps >= 1u &&
        16u + dlen <= SEC_BAP_MAX) {
        uint32_t total_b = 16u + dlen;
        uint32_t nsec = (total_b + SECTOR_SZ - 1u) / SECTOR_SZ;
        uint32_t dur_s = (uint32_t)nf / (uint32_t)fps;
        printf("  %-42s : VALID (BAP1: %ux16 @ %u FPS, %u frames / %u:%02u, %.1f KB, %u/34 secs)\n",
               "0x01b000..0x03cfff (Bad Apple!! QSPI data)",
               w, fps, nf, dur_s / 60u, dur_s % 60u,
               (double)total_b / 1024.0, nsec);
        return nsec;
    }
    printf("  %-42s : NON-BLANK/INVALID (magic=0x%08x)\n",
           "0x01b000..0x03cfff (Non-ITCM QSPI payload)", magic);
    return 0u;
}

static uint32_t print_spg_sector_status(const uint8_t spg0[SECTOR_SZ]) {
    uint32_t magic = get_le32(&spg0[0]);
    uint8_t  nspl  = spg0[4];
    uint32_t tot_f = get_le32(&spg0[8]);
    if (magic == 0x32475053u && nspl >= 1u && nspl <= 15u && tot_f <= 190u) {
        printf("  %-42s : VALID (SPG2 Gallery: %u animated splashes, %u frames, 12 secs / 48 KB)\n",
               "0x01e000..0x029fff (12-Splash Gallery)", nspl, tot_f);
        return SEC_SPG2_SECS;
    }
    if (magic == 0x31475053u && nspl >= 1u && nspl <= 7u && tot_f <= 79u) {
        printf("  %-42s : VALID (SPG1 Gallery: %u animated splashes, %u frames, 5 secs / 20 KB)\n",
               "0x01e000..0x022fff (Multi-Splash Gallery)", nspl, tot_f);
        return SEC_SPG_SECS;
    }
    return 0u;
}

static uint32_t print_cin_sector_status(const uint8_t cin0[SECTOR_SZ]) {
    uint32_t magic = get_le32(&cin0[0]);
    uint8_t  ncin  = cin0[4];
    uint32_t tot_f = get_le32(&cin0[8]);
    if (magic == 0x314e4943u && ncin >= 1u && ncin <= 3u && tot_f <= 191u) {
        printf("  %-42s : VALID (CIN1 Savers: %u dim cinemagraphs, %u frames, 12 secs / 48 KB)\n",
               "0x02a000..0x035fff (Dim OLED Cinemagraphs)", ncin, tot_f);
        return SEC_CIN_SECS;
    }
    return 0u;
}

static void print_ovs_sector_status(const uint8_t sec[SECTOR_SZ]) {
    static const char *THM_S[] = { "CLASSC", "ICONS", "CASSET", "STARS", "BIG dB", "DIAG" };
    static const char *SCR_S[] = { "BLANK", "STARLT", "PHOEBE", "BOUNCE", "CN:CMT", "CN:WNG", "CN:NIR" };
    static const char *SPL_S[] = { "AUTO", "COMET", "NOIR", "SUNRAY", "SHADE", "WINGS",
                                   "CATHED", "GOLDEN", "MONO", "PRFILE", "BOOK", "MOON", "PRISM", "OFF" };
    static const char *THD_S[] = { "CLEAN", "WARM2H", "TUBE", "CRISP" };

    int used = 0, valid = 0;
    uint8_t thm = 1, scr = 1, spl = 0, thd = 0;
    int8_t  bal = 0;
    for (int s = 0; s < 128; s++) {
        const uint8_t *r = &sec[s * 16];
        uint32_t w0 = get_le32(&r[0]), w1 = get_le32(&r[4]);
        uint32_t w2 = get_le32(&r[8]), w3 = get_le32(&r[12]);
        if ((w0 & w1 & w2 & w3) == 0xffffffffu) break;
        used = s + 1;
        if (w0 == 0x3153564fu && r[4] == 1u && w3 == fnv1a_12(r)) {
            if (r[5] <= 5u) thm = r[5];
            if (r[6] <= 6u) scr = r[6];
            if (r[7] <= 13u) spl = r[7];
            uint8_t th = (uint8_t)(w2 & 0xffu);
            int8_t  bl = (int8_t)((w2 >> 8) & 0xffu);
            if (th <= 3u) thd = th;
            if (bl >= -12 && bl <= 12) bal = bl;
            valid++;
        }
    }
    int boots = 0;
    for (int i = 0; i < 2048; i++) {
        if (sec[2048 + i] == 0xff) break;
        boots++;
    }
    char bstr[12];
    if (bal == 0) {
        strcpy(bstr, "CENTER");
    } else {
        int mag = bal < 0 ? -bal : bal;
        snprintf(bstr, sizeof(bstr), "%c%d.%ddB", bal < 0 ? 'L' : 'R', mag / 2, (mag & 1) ? 5 : 0);
    }
    if (used == 0 && boots == 0) {
        printf("  %-42s : BLANK (Studio defaults: THM=ICONS SCR=STARLT SPL=AUTO THD=CLEAN BAL=CENTER)\n",
               "0x03c000 (OLED Studio visual+audio state)");
    } else if (used > 0 && valid == 0) {
        printf("  %-42s : CORRUPT/NON-OVS1 (%d slot(s) invalid, %d/2048 boots — defaults active)\n",
               "0x03c000 (OLED Studio visual+audio state)", used, boots);
    } else {
        printf("  %-42s : VALID (slot %d/128, %d/2048 boots): THM=%s SCR=%s SPL=%s THD=%s BAL=%s\n",
               "0x03c000 (OLED Studio visual+audio state)", used, boots,
               THM_S[thm], SCR_S[scr], SPL_S[spl], THD_S[thd], bstr);
    }
}

static bool validate_oled_studio_engine(const uint8_t *buf, size_t fsize) {
    if (fsize != SEC_OUI_SECS * SECTOR_SZ && fsize != SEC_OUI_PACK_V1 && fsize != SEC_OUI_PACK_SZ) {
        fprintf(stderr, "ERROR: OLED Studio engine/pack must be %u B, %u B, or %u B, got %zu B\n",
                SEC_OUI_SECS * SECTOR_SZ, SEC_OUI_PACK_V1, SEC_OUI_PACK_SZ, fsize);
        return false;
    }
    uint32_t magic = get_le32(&buf[0]);
    uint32_t len   = get_le32(&buf[4]);
    uint32_t entry = get_le32(&buf[8]);
    uint32_t crc   = get_le32(&buf[12]);
    if (magic != 0x3149554fu || len < 256u || len > 12032u || (len & 255u) != 0u ||
        entry != 0x0001b001u || fnv1a_buf(&buf[256], len) != crc) {
        fprintf(stderr, "ERROR: OLED Studio engine failed OUI1 header/CRC check (magic=0x%08x len=%u entry=0x%08x)\n",
                magic, len, entry);
        return false;
    }
    return true;
}

static bool validate_oled_studio_pack(const uint8_t *buf, size_t fsize) {
    if (fsize != SEC_OUI_PACK_V1 && fsize != SEC_OUI_PACK_SZ) {
        fprintf(stderr, "ERROR: OLED Studio pack must be %u B (v1) or %u B (Pro v2), got %zu B\n",
                SEC_OUI_PACK_V1, SEC_OUI_PACK_SZ, fsize);
        return false;
    }
    if (!validate_oled_studio_engine(buf, fsize)) return false;
    const uint8_t *spg = &buf[SEC_OUI_SECS * SECTOR_SZ];
    uint32_t smagic = get_le32(&spg[0]);
    uint8_t  nspl   = spg[4];
    uint32_t tot_f  = get_le32(&spg[8]);
    if (fsize == SEC_OUI_PACK_V1) {
        if (smagic != 0x31475053u || nspl < 1u || nspl > 7u || tot_f < 1u || tot_f > 79u) {
            fprintf(stderr, "ERROR: OLED Studio v1 pack failed SPG1 check (magic=0x%08x nspl=%u frames=%u)\n",
                    smagic, nspl, tot_f);
            return false;
        }
    } else {
        if (smagic != 0x32475053u || nspl < 1u || nspl > 15u || tot_f < 1u || tot_f > 190u) {
            fprintf(stderr, "ERROR: OLED Studio Pro pack failed SPG2 check (magic=0x%08x nspl=%u frames=%u)\n",
                    smagic, nspl, tot_f);
            return false;
        }
        const uint8_t *cin = &buf[(SEC_OUI_SECS + SEC_SPG2_SECS) * SECTOR_SZ];
        uint32_t cmagic = get_le32(&cin[0]);
        uint8_t  ncin   = cin[4];
        uint32_t cf     = get_le32(&cin[8]);
        if (cmagic != 0x314e4943u || ncin < 1u || ncin > 3u || cf < 1u || cf > 191u) {
            fprintf(stderr, "ERROR: OLED Studio Pro pack failed CIN1 check (magic=0x%08x ncin=%u frames=%u)\n",
                    cmagic, ncin, cf);
            return false;
        }
    }
    return true;
}

static int run_flash_oled_studio(libusb_device_handle *h, const uint8_t *pack, size_t fsize) {
    /* Power-loss-safe order:
     *   1. Data sectors 3..N-1 (SPG2/SPG1 gallery + CIN1 cinemagraphs)
     *   2. OUI1 payload sectors 1..2 (0x01c000..0x01dfff)
     *   3. OUI1 header sector 0 (0x01b000) LAST! */
    uint32_t nsecs = (uint32_t)(fsize / SECTOR_SZ);
    uint8_t live[SECTOR_SZ];
    uint32_t written = 0u, skipped = 0u;
    printf("Flashing KS01 OLED Studio%s (%u QSPI sectors @ 0x01b000..0x%06x):\n",
           nsecs > 8u ? " Pro (OUI1 + 12-Splash SPG2 + 3-Cin CIN1)" : " (OUI1 + 5-Splash SPG1)",
           nsecs, SEC_OUI_START + nsecs * SECTOR_SZ - 1u);
    for (uint32_t step = 0u; step < nsecs; step++) {
        uint32_t idx;
        if (step < nsecs - 3u) idx = 3u + step;
        else if (step == nsecs - 3u) idx = 1u;
        else if (step == nsecs - 2u) idx = 2u;
        else idx = 0u;

        uint32_t addr = SEC_OUI_START + idx * SECTOR_SZ;
        const uint8_t *src = &pack[idx * SECTOR_SZ];
        if (nor_read_sector(h, addr, live) < 0) {
            fprintf(stderr, "\nERROR: read failed at 0x%06x\n", addr);
            return -1;
        }
        if (memcmp(live, src, SECTOR_SZ) == 0) {
            skipped++;
            continue;
        }
        const char *lbl = (idx < SEC_OUI_SECS) ? "OUI1 engine"
                        : ((nsecs > 8u && idx >= SEC_OUI_SECS + SEC_SPG2_SECS) ? "CIN1 saver" : "SPG gallery");
        printf("  [%2u/%u] 0x%06x (%s): erasing, writing, verifying... ",
               step + 1u, nsecs, addr, lbl);
        fflush(stdout);
        if (write_and_verify_sector(h, addr, src) < 0) {
            fprintf(stderr, "FAILED!\n");
            return -1;
        }
        printf("OK\n");
        written++;
    }
    printf("OLED Studio QSPI payload ready: %u sector(s) written & verified, %u unchanged skipped.\n",
           written, skipped);
    return 0;
}

static int run_flash_oled_studio_engine(libusb_device_handle *h, const uint8_t *pack) {
    /* Surgical engine-only update: ONLY 0x01b000..0x01dfff in power-loss-safe order
     * (0x01c000 -> 0x01d000 -> 0x01b000 header LAST), leaving custom SPG2/CIN1 art at
     * 0x01e000..0x035fff 100% untouched! */
    static const uint32_t ORDER[3] = { 1u, 2u, 0u };
    uint8_t live[SECTOR_SZ];
    uint32_t written = 0u, skipped = 0u;
    printf("Updating KS01 OLED Studio OUI1 engine ONLY (0x01b000..0x01dfff; SPG2/CIN1 gallery preserved):\n");
    for (uint32_t step = 0u; step < 3u; step++) {
        uint32_t idx = ORDER[step];
        uint32_t addr = SEC_OUI_START + idx * SECTOR_SZ;
        const uint8_t *src = &pack[idx * SECTOR_SZ];
        if (nor_read_sector(h, addr, live) < 0) {
            fprintf(stderr, "\nERROR: read failed at 0x%06x\n", addr);
            return -1;
        }
        if (memcmp(live, src, SECTOR_SZ) == 0) {
            skipped++;
            continue;
        }
        printf("  [%u/3] 0x%06x (OUI1 engine): erasing, writing, verifying... ", step + 1u, addr);
        fflush(stdout);
        if (write_and_verify_sector(h, addr, src) < 0) {
            fprintf(stderr, "FAILED!\n");
            return -1;
        }
        printf("OK\n");
        written++;
    }
    printf("OUI1 engine ready: %u sector(s) written & verified, %u unchanged skipped.\n",
           written, skipped);
    return 0;
}

static int run_clear_studio_settings(libusb_device_handle *h) {
    uint8_t verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);
    printf("Clearing OLED Studio visual state & AUTO boot counter 0x%06x back to 0xFF... ", SEC_OVS_ADDR);
    fflush(stdout);
    if (nor_erase_sector(h, SEC_OVS_ADDR) < 0) return -1;
    if (nor_read_sector(h, SEC_OVS_ADDR, verify) < 0) return -1;
    if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
        fprintf(stderr, "FAILED (sector 0x%06x not blank!)\n", SEC_OVS_ADDR);
        return -1;
    }
    printf("OK (4096/4096 bytes blank 0xFF)\n");
    return 0;
}

static bool validate_bap_image(const uint8_t *buf, size_t fsize, uint32_t *nsec_out) {
    if (fsize < 16u || fsize > SEC_BAP_MAX) {
        fprintf(stderr, "ERROR: Bad Apple .bin size %zu out of range (16..%u B)\n",
                fsize, SEC_BAP_MAX);
        return false;
    }
    uint32_t magic = get_le32(&buf[0]);
    uint16_t nf    = (uint16_t)(buf[4] | ((uint16_t)buf[5] << 8));
    uint8_t  w     = buf[6];
    uint8_t  fps   = buf[7];
    uint32_t dlen  = get_le32(&buf[8]);
    if (magic != 0x31504142u || nf < 1u || w < 4u || w > 64u || fps < 1u ||
        16u + dlen > fsize) {
        fprintf(stderr, "ERROR: Bad Apple .bin failed BAP1 header validation "
                "(magic=0x%08x nf=%u w=%u fps=%u dlen=%u fsize=%zu)\n",
                magic, nf, w, fps, dlen, fsize);
        return false;
    }
    if (nsec_out) *nsec_out = (uint32_t)((fsize + SECTOR_SZ - 1u) / SECTOR_SZ);
    return true;
}

static int run_flash_bad_apple(libusb_device_handle *h, const uint8_t *data, uint32_t nsec) {
    /* Power-loss-safe order: write payload sectors 1..nsec-1 FIRST, then header sector 0 (0x01b000) LAST!
     * Already-matching 4KB sectors are skipped cleanly. */
    uint8_t live[SECTOR_SZ];
    uint32_t written = 0u, skipped = 0u;
    printf("Flashing Bad Apple!! video data to QSPI 0x%06x..0x%06x (%u sectors, %u KB):\n",
           SEC_BAP_START, SEC_BAP_START + nsec * SECTOR_SZ - 1u, nsec, nsec * 4u);
    for (uint32_t step = 0u; step < nsec; step++) {
        uint32_t idx = (step + 1u < nsec) ? (step + 1u) : 0u; /* sector 0 LAST! */
        uint32_t addr = SEC_BAP_START + idx * SECTOR_SZ;
        const uint8_t *src = &data[idx * SECTOR_SZ];
        if (nor_read_sector(h, addr, live) < 0) {
            fprintf(stderr, "\nERROR: read failed at 0x%06x\n", addr);
            return -1;
        }
        if (memcmp(live, src, SECTOR_SZ) == 0) {
            skipped++;
            continue;
        }
        printf("  [%2u/%2u] 0x%06x: erasing, writing, verifying... ", step + 1u, nsec, addr);
        fflush(stdout);
        if (write_and_verify_sector(h, addr, src) < 0) {
            fprintf(stderr, "FAILED!\n");
            return -1;
        }
        printf("OK\n");
        written++;
    }
    printf("Bad Apple!! video data ready: %u sector(s) written & verified, %u unchanged skipped.\n",
           written, skipped);
    return 0;
}

static int run_clear_bad_apple(libusb_device_handle *h) {
    uint8_t live[SECTOR_SZ], verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);
    uint32_t erased = 0u;
    printf("Clearing Bad Apple!! QSPI data range 0x%06x..0x%06x back to 0xFF...\n",
           SEC_BAP_START, SEC_BAP_END + SECTOR_SZ - 1u);
    for (uint32_t addr = SEC_BAP_START; addr <= SEC_BAP_END; addr += SECTOR_SZ) {
        if (nor_read_sector(h, addr, live) < 0) return -1;
        if (memcmp(live, all_ff, SECTOR_SZ) == 0) continue;
        if (nor_erase_sector(h, addr) < 0) return -1;
        if (nor_read_sector(h, addr, verify) < 0) return -1;
        if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
            fprintf(stderr, "FAILED: sector 0x%06x not blank after erase!\n", addr);
            return -1;
        }
        erased++;
    }
    printf("OK (%u sector(s) erased back to all 0xFF — 136 KB free)\n", erased);
    return 0;
}

static uint32_t print_bch_sector_status(const uint8_t bch0[SECTOR_SZ]) {
    uint32_t magic = get_le32(&bch0[0]);
    uint16_t nst   = (uint16_t)(bch0[4] | ((uint16_t)bch0[5] << 8));
    uint16_t stp   = (uint16_t)(bch0[6] | ((uint16_t)bch0[7] << 8));
    uint32_t dly   = get_le32(&bch0[8]);
    bool all_ff = true;
    for (uint32_t i = 0; i < SECTOR_SZ; i++) {
        if (bch0[i] != 0xff) { all_ff = false; break; }
    }
    if (all_ff) {
        printf("  %-42s : BLANK (all 0xFF — 16 KB free)\n",
               "0x038000..0x03bfff (Bad Apple!! chiptune)");
        return 0u;
    }
    if (magic == 0x31484342u && nst >= 1u && nst <= 4032u && stp >= 256u) {
        uint32_t dur_s = (uint32_t)(((uint64_t)dly + (uint64_t)nst * (uint64_t)stp) / 48000ull);
        uint32_t raw_b = 256u + (uint32_t)nst * 4u;
        uint32_t nsec  = (raw_b + SECTOR_SZ - 1u) / SECTOR_SZ;
        printf("  %-42s : VALID (BCH1: 4-ch 48kHz, %u steps / %u:%02u, %.1f KB, %u secs)\n",
               "0x038000..0x03bfff (Bad Apple!! chiptune)",
               nst, dur_s / 60u, dur_s % 60u, (double)raw_b / 1024.0, nsec);
        return nsec;
    }
    printf("  %-42s : NON-BLANK/INVALID (magic=0x%08x)\n",
           "0x038000..0x03bfff (Bad Apple!! chiptune)", magic);
    return 0u;
}

static uint32_t print_bco_sector_status(const uint8_t bco[SECTOR_SZ]) {
    uint32_t magic = get_le32(&bco[0]);
    uint32_t len   = get_le32(&bco[4]);
    uint32_t entry = get_le32(&bco[8]);
    uint32_t crc   = get_le32(&bco[12]);
    bool all_ff = true;
    for (uint32_t i = 0; i < SECTOR_SZ; i++) {
        if (bco[i] != 0xff) { all_ff = false; break; }
    }
    if (all_ff) {
        printf("  %-42s : BLANK (all 0xFF — 4 KB free)\n",
               "0x03c000 (BCO1 ITCM audio+FRINDEX engine)");
        return 0u;
    }
    if (magic == 0x314f4342u && len >= 256u && len <= 3840u && (len & 255u) == 0u &&
        entry == 0x0001f001u && fnv1a_buf(&bco[256], len) == crc) {
        printf("  %-42s : VALID (BCO1: %u B -> ITCM 0x0001f000, CRC=0x%08x OK)\n",
               "0x03c000 (BCO1 ITCM audio+FRINDEX engine)", len, crc);
        return 1u;
    }
    printf("  %-42s : INVALID/CRC FAIL (magic=0x%08x len=%u)\n",
           "0x03c000 (BCO1 ITCM audio+FRINDEX engine)", magic, len);
    return 0u;
}

static bool validate_bch_pack(const uint8_t *buf, size_t fsize) {
    if (fsize != SEC_BCH_PACK_SZ) {
        fprintf(stderr, "ERROR: Bad Apple audio pack must be exactly %u bytes (got %zu)\n",
                SEC_BCH_PACK_SZ, fsize);
        return false;
    }
    uint32_t bch_magic = get_le32(&buf[0]);
    uint16_t nst       = (uint16_t)(buf[4] | ((uint16_t)buf[5] << 8));
    uint16_t stp       = (uint16_t)(buf[6] | ((uint16_t)buf[7] << 8));
    if (bch_magic != 0x31484342u || nst < 1u || nst > 4032u || stp < 256u) {
        fprintf(stderr, "ERROR: audio pack failed BCH1 header validation (magic=0x%08x nst=%u stp=%u)\n",
                bch_magic, nst, stp);
        return false;
    }
    const uint8_t *bco = &buf[SEC_BCH_SECS * SECTOR_SZ];
    uint32_t bco_magic = get_le32(&bco[0]);
    uint32_t bco_len   = get_le32(&bco[4]);
    uint32_t bco_entry = get_le32(&bco[8]);
    uint32_t bco_crc   = get_le32(&bco[12]);
    if (bco_magic != 0x314f4342u || bco_len < 256u || bco_len > 3840u || (bco_len & 255u) != 0u ||
        bco_entry != 0x0001f001u || fnv1a_buf(&bco[256], bco_len) != bco_crc) {
        fprintf(stderr, "ERROR: audio pack failed BCO1 overlay/CRC validation (magic=0x%08x len=%u entry=0x%08x)\n",
                bco_magic, bco_len, bco_entry);
        return false;
    }
    return true;
}

static int run_flash_bad_apple_audio(libusb_device_handle *h, const uint8_t pack[SEC_BCH_PACK_SZ]) {
    /* Power-loss-safe order:
     *   1. BCH1 data sectors 1, 2, 3 (0x039000..0x03b000)
     *   2. BCH1 header sector 0 (0x038000)
     *   3. BCO1 overlay sector 4 (0x03c000) LAST! */
    static const uint32_t ORDER[5] = { 1u, 2u, 3u, 0u, 4u };
    uint8_t live[SECTOR_SZ];
    uint32_t written = 0u, skipped = 0u;
    printf("Flashing Bad Apple!! 4-ch Chiptune (0x038000..0x03bfff) + BCO1 Audio/FRINDEX Engine (0x03c000):\n");
    for (uint32_t step = 0u; step < 5u; step++) {
        uint32_t idx = ORDER[step];
        uint32_t addr = SEC_BCH_START + idx * SECTOR_SZ;
        const uint8_t *src = &pack[idx * SECTOR_SZ];
        if (nor_read_sector(h, addr, live) < 0) {
            fprintf(stderr, "\nERROR: read failed at 0x%06x\n", addr);
            return -1;
        }
        if (memcmp(live, src, SECTOR_SZ) == 0) {
            skipped++;
            continue;
        }
        printf("  [%u/5] 0x%06x (%s): erasing, writing, verifying... ",
               step + 1u, addr, idx == 4u ? "BCO1 engine" : "BCH1 audio");
        fflush(stdout);
        if (write_and_verify_sector(h, addr, src) < 0) {
            fprintf(stderr, "FAILED!\n");
            return -1;
        }
        printf("OK\n");
        written++;
    }
    printf("Bad Apple!! audio + engine ready: %u sector(s) written & verified, %u unchanged skipped.\n",
           written, skipped);
    return 0;
}

static int run_clear_bad_apple_audio(libusb_device_handle *h) {
    uint8_t live[SECTOR_SZ], verify[SECTOR_SZ], all_ff[SECTOR_SZ];
    memset(all_ff, 0xff, SECTOR_SZ);
    uint32_t erased = 0u;
    printf("Clearing Bad Apple!! audio + BCO1 engine 0x038000..0x03cfff back to 0xFF (preserving video 0x01b000..0x037fff)...\n");
    for (uint32_t addr = SEC_BCH_START; addr <= SEC_BCO_ADDR; addr += SECTOR_SZ) {
        if (nor_read_sector(h, addr, live) < 0) return -1;
        if (memcmp(live, all_ff, SECTOR_SZ) == 0) continue;
        if (nor_erase_sector(h, addr) < 0) return -1;
        if (nor_read_sector(h, addr, verify) < 0) return -1;
        if (memcmp(verify, all_ff, SECTOR_SZ) != 0) {
            fprintf(stderr, "FAILED: sector 0x%06x not blank after erase!\n", addr);
            return -1;
        }
        erased++;
    }
    printf("OK (%u sector(s) erased back to 0xFF — 20 KB free, built-in FRINDEX video fallback active)\n", erased);
    return 0;
}

static void print_space_summary(int om, int a_ui, int b_bm, int c_bap, int f_hook,
                                uint32_t bap_secs, uint32_t bch_secs, uint32_t bco_secs,
                                const uint8_t splash_sec[SECTOR_SZ],
                                const uint8_t cfg_sec[SECTOR_SZ]) {
    uint32_t u8  = (om == 6) ? (uint32_t)sizeof(STAGE7_LCD_008_PATCH)
                 : ((om >= 3) ? 604u : (om == 2 ? (uint32_t)sizeof(STAGE5_LCD_008_PATCH) : 0u));
    uint32_t c8  = 608u;

    uint32_t ua  = (a_ui == 4) ? (388u + 24u + 108u)
                 : ((a_ui == 3) ? (388u + 18u + 108u)
                 : ((a_ui == 2) ? (388u + 108u) : (a_ui == 1 ? ((uint32_t)sizeof(STAGE5_CAVE_00A_PATCH) - 4u) : 0u)));
    uint32_t ca  = 414u + 116u; /* 530 B (Cave 00A + Cave AF) */

    uint32_t ub  = 0u;
    if (b_bm >= 3) {
        uint32_t btn_sz = (b_bm == 4) ? 488u : ((b_bm >= 5) ? 520u : 524u);
        uint32_t b5_sz  = (b_bm == 6 || b_bm == 8) ? 232u : 226u;
        ub = 88u + btn_sz + 152u + 204u + b5_sz + 220u;
    } else if (b_bm == 2) {
        ub = ((uint32_t)sizeof(STAGE5_CAVE_A_PATCH) - 4u) + ((uint32_t)sizeof(STAGE4_CAVE_B_PATCH) - 4u);
    } else if (b_bm == 1) {
        ub = ((uint32_t)sizeof(STAGE4_CAVE_A_PATCH) - 4u) + ((uint32_t)sizeof(STAGE4_CAVE_B_PATCH) - 4u);
    }
    uint32_t cb  = 98u + 682u + 210u + 238u + 240u; /* 1468 B (B0 + BigA + B + B5 + B7) */

    uint32_t uc  = (c_bap == 3) ? (uint32_t)sizeof(STAGE7_OUI_00C_PATCH)
                 : ((c_bap == 2) ? ((uint32_t)sizeof(STAGE6_BAP_00C_PATCH) + (uint32_t)sizeof(STAGE6_BCO_00C_PATCH))
                 : ((c_bap == 1) ? (uint32_t)sizeof(STAGE6_V4_BAP_00C_PATCH) : 0u));
    uint32_t cc  = 600u + 272u; /* 872 B (0x00c6e8..0x00c93f + 0x00c970..0x00ca7f) */

    uint32_t menu_sz = (f_hook >= 4) ? (uint32_t)sizeof(STAGE6_CAVE_00F_PATCH)
                                     : ((f_hook >= 2) ? (uint32_t)sizeof(STAGE6_V3_CAVE_00F_PATCH) : 0u);
    uint32_t spl_sz  = (f_hook == 3 || f_hook == 5) ? (uint32_t)sizeof(STAGE6_SPLASH_00F_PATCH) : 0u;
    uint32_t uf  = menu_sz + spl_sz;
    uint32_t cf  = 208u + 494u; /* 702 B (Splash 0x00f780 + Menu 0x00f850) */

    uint32_t tot_u = u8 + ua + ub + uc + uf;
    uint32_t tot_c = c8 + ca + cb + cc + cf;
    uint32_t qspi_used = bap_secs + bch_secs + bco_secs;
    if (qspi_used > 34u) qspi_used = 34u;

    int spl_used = 0;
    if (get_le32(&splash_sec[0]) == 0x53504c31u && splash_sec[4] >= 1u && splash_sec[4] <= 15u) {
        spl_used = splash_sec[4];
    }
    int cfg_used = 0;
    for (int s = 0; s < 256; s++) {
        const uint8_t *r = &cfg_sec[s * 16];
        if ((get_le32(&r[0]) & get_le32(&r[4]) & get_le32(&r[8]) & get_le32(&r[12])) == 0xffffffffu) break;
        cfg_used = s + 1;
    }

    printf("\nFirmware dead-space & QSPI flash budget (live):\n");
    printf("  ITCM active caves (5 patched sectors)      : %u / %u B used (%.1f%%), %u B free\n",
           tot_u, tot_c, (100.0 * (double)tot_u) / (double)tot_c, tot_c - tot_u);
    printf("    0x008000 (.sec_lcd)                      : %4u / %4u B  (%3u B free)\n", u8, c8, c8 - u8);
    printf("    0x00a000 (.sec_00a + .sec_af)            : %4u / %4u B  (%3u B free)\n", ua, ca, ca - ua);
    printf("    0x00b000 (B0 + BigA + B + B5 + B7)       : %4u / %4u B  (%3u B free)\n", ub, cb, cb - ub);
    printf("    0x00c000 (%-29s) : %4u / %4u B  (%3u B free)\n",
           c_bap == 3 ? ".sec_oui Stage 7 loader" : ".sec_bap + .sec_bco",
           uc, cc, cc - uc);
    printf("    0x00f000 (.sec_splash + .sec_menu)       : %4u / %4u B  (%3u B free)\n", uf, cf, cf - uf);
    printf("  Untapped ITCM dead cave (still stock)      : 288 B @ 0x00c030..0x00c14f (old hex parser)\n");
    if (c_bap == 3) {
        printf("  QSPI non-ITCM data 0x01b000..0x03cfff      : %u / 34 sectors (%u OUI1 + %u SPG/CIN + %u OVS1, %u KB free)\n",
               qspi_used, bap_secs, bch_secs, bco_secs, (34u - qspi_used) * 4u);
    } else {
        printf("  QSPI non-ITCM data 0x01b000..0x03cfff      : %u / 34 sectors (%u vid + %u aud + %u eng, %u KB free)\n",
               qspi_used, bap_secs, bch_secs, bco_secs, (34u - qspi_used) * 4u);
    }
    printf("  QSPI splash sector 0x03d000 (4 KB)         : %d / 15 frames used (%d free frames / %d B)\n",
           spl_used, 15 - spl_used, (15 - spl_used) * 256);
    printf("  QSPI config log    0x03e000 (4 KB)         : %d / 256 slots used (%d before wrap erase)\n",
           cfg_used, 256 - cfg_used);
}

static int run_verify_only(libusb_device_handle *h, const uint8_t backup[QSPI_SIZE]) {
    uint8_t live[SECTOR_SZ], bap_sec[SECTOR_SZ], bch_sec[SECTOR_SZ], bco_sec[SECTOR_SZ], splash_sec[SECTOR_SZ], cfg_sec[SECTOR_SZ];

    printf("Read-only sector status check:\n");

    if (nor_read_sector(h, SEC_PREBUF, live) < 0) return -1;
    uint8_t uf = 0;
    int om = -1;
    if (identify_sec_008000(live, backup, &uf, &om)) {
        printf("  %-42s : prebuf=%s, OLED=%s\n",
               "0x008000 (USB pre-buffer + OLED UI/sleep)",
               uframes_str(uf), oled_mode_str(om));
    } else {
        printf("  %-42s : UNKNOWN/MODIFIED!\n", "0x008000 (USB pre-buffer + OLED UI/sleep)");
    }

    if (nor_read_sector(h, SEC_VOLCVT, live) < 0) return -1;
    bool a_s3 = false;
    int  a_ui = -1;
    if (identify_sec_00a000(live, backup, &a_s3, &a_ui)) {
        printf("  %-42s : vol=%s, helpers=%s\n",
               "0x00a000 (vol_convert + Stage5/6 OLED)",
               a_s3 ? "PATCHED (0.5dB)" : "STOCK",
               a000_ui_str(a_ui));
    } else {
        printf("  %-42s : UNKNOWN/MODIFIED!\n", "0x00a000 (vol_convert + Stage5/6 OLED)");
    }

    if (nor_read_sector(h, SEC_ESS, live) < 0) return -1;
    bool b_s3 = false;
    int  b_bm = -1;
    if (identify_sec_00b000(live, backup, &b_s3, &b_bm)) {
        printf("  %-42s : ESS=%s, UI=%s\n",
               "0x00b000 (ES9038 0.5dB + Stage4/5/6)",
               b_s3 ? "PATCHED (0.5dB+automute)" : "STOCK",
               btn_mode_str(b_bm));
    } else {
        printf("  %-42s : UNKNOWN/MODIFIED!\n", "0x00b000 (ES9038 0.5dB + Stage4/5/6)");
    }

    if (nor_read_sector(h, SEC_BAP_CODE, live) < 0) return -1;
    int c_bap = identify_sec_00c000(live, backup);
    printf("  %-42s : %s\n", "0x00c000 (Bad Apple!! QSPI player)", c000_mode_str(c_bap));

    struct { uint32_t sec; const char *name; } list[] = {
        { SEC_PINPOL, "0x00d000 (FLEXIO2 BCLK PINPOL=1)" },
        { SEC_CLOCK,  "0x011000 (UAC2 clock + 0.5 dB range)" },
    };
    for (size_t i = 0; i < sizeof(list)/sizeof(list[0]); i++) {
        if (nor_read_sector(h, list[i].sec, live) < 0) return -1;
        int lvl = identify_sector_level(list[i].sec, live, backup);
        printf("  %-42s : %s\n", list[i].name, level_label(lvl));
    }

    if (nor_read_sector(h, SEC_SWAP, live) < 0) return -1;
    int f_base = -1, f_hook = -1;
    if (identify_sec_00f000(live, backup, &f_base, &f_hook)) {
        printf("  %-42s : %s, ui=%s\n",
               "0x00f000 (FlexIO2 + -32dB + Stage4/6)",
               level_label(f_base),
               f000_hook_str(f_hook));
    } else {
        printf("  %-42s : UNKNOWN/MODIFIED!\n", "0x00f000 (FlexIO2 + -32dB + Stage4/6)");
    }

    if (nor_read_sector(h, SEC_BAP_START, bap_sec) < 0) return -1;
    uint32_t bap_secs = print_bap_sector_status(bap_sec);
    uint32_t bch_secs = 0u, bco_secs = 0u;
    if (get_le32(&bap_sec[0]) == 0x3149554fu) {
        /* OLED Studio mode: inspect SPG2/SPG1 gallery @ 0x01e000, CIN1 @ 0x02a000, and OVS1 @ 0x03c000 */
        if (nor_read_sector(h, SEC_SPG_START, bch_sec) < 0) return -1;
        bch_secs = print_spg_sector_status(bch_sec);
        if (bch_secs == SEC_SPG2_SECS) {
            if (nor_read_sector(h, SEC_CIN_START, live) < 0) return -1;
            bch_secs += print_cin_sector_status(live);
        }
        if (nor_read_sector(h, SEC_OVS_ADDR, bco_sec) < 0) return -1;
        print_ovs_sector_status(bco_sec);
        bco_secs = 1u;
    } else {
        if (nor_read_sector(h, SEC_BCH_START, bch_sec) < 0) return -1;
        bch_secs = print_bch_sector_status(bch_sec);
        if (nor_read_sector(h, SEC_BCO_ADDR, bco_sec) < 0) return -1;
        bco_secs = print_bco_sector_status(bco_sec);
    }

    if (nor_read_sector(h, SEC_SPLASH, splash_sec) < 0) return -1;
    print_splash_sector_status(splash_sec);

    if (nor_read_sector(h, SEC_CFG, cfg_sec) < 0) return -1;
    print_cfg_sector_status_ex(cfg_sec, (a_ui >= 3 || b_bm >= 7));

    uint32_t crit[3] = { 0x000000u, 0x001000u, 0x002000u };
    for (int i = 0; i < 3; i++) {
        if (nor_read_sector(h, crit[i], live) < 0) return -1;
        bool ok = (memcmp(live, &backup[crit[i]], SECTOR_SZ) == 0);
        printf("  Critical boot sector 0x%06x              : %s\n",
               crit[i], ok ? "INTACT (matches backup)" : "DIFFERS!");
    }

    if (om >= 0 && a_ui >= 0 && b_bm >= 0 && c_bap >= 0 && f_hook >= 0) {
        print_space_summary(om, a_ui, b_bm, c_bap, f_hook, bap_secs, bch_secs, bco_secs, splash_sec, cfg_sec);
    }
    return 0;
}

static libusb_device_handle *open_adfu(libusb_context *ctx) {
    libusb_device_handle *a = libusb_open_device_with_vid_pid(ctx, AUDIO_VID, AUDIO_PID);
    if (a) {
        printf("Found KS01 in audio mode (%04x:%04x). Switching to RAM-only ADFU...\n",
               AUDIO_VID, AUDIO_PID);
        uint8_t dummy[0x0234];
        libusb_control_transfer(a, 0x80, 0x06, 0x03D9, 0x0000, dummy, sizeof(dummy), 2000);
        libusb_close(a);
    }

    libusb_device_handle *h = NULL;
    for (int i = 0; i < 30; i++) {
        h = libusb_open_device_with_vid_pid(ctx, ADFU_VID, ADFU_PID);
        if (h) break;
        usleep(200000);
    }
    if (!h) {
        fprintf(stderr, "ERROR: KS01 ADFU device (%04x:%04x) not found.\n", ADFU_VID, ADFU_PID);
        return NULL;
    }
    libusb_set_auto_detach_kernel_driver(h, 1);
    if (libusb_claim_interface(h, 0) < 0) {
        fprintf(stderr, "ERROR: cannot claim ADFU interface 0.\n");
        libusb_close(h);
        return NULL;
    }
    return h;
}

static void reboot_device(libusb_device_handle *h) {
    uint32_t hab = 0;
    printf("Requesting clean reboot (0x0c0c)...\n");
    if (sdp_send_cmd(h, 0x0c0c, 0, 0, 0, 0) >= 0) {
        sdp_read_report3(h, &hab);
    }
    printf("Done. If the KS01 stays in ADFU (%04x:%04x), unplug and replug USB.\n",
           ADFU_VID, ADFU_PID);
}

static const char *default_backup_path(void) {
    FILE *f = fopen("local/backups/ks01_qspi_backup.bin", "rb");
    if (f) { fclose(f); return "local/backups/ks01_qspi_backup.bin"; }
    return "ks01_qspi_backup.bin";
}

static void usage(const char *prog) {
    fprintf(stderr,
        "F.Audio KS01 (MIMXRT1052 + ES9038Q2M) Experimental Research Patcher & Verifier\n"
        "WARNING: Tested ONLY on a single KS01 V24(sync) unit (Puya QSPI NOR 0x85/0x11).\n"
        "         The KS01 has NO external hardware recovery button. Mutating commands\n"
        "         default to DRY-RUN unless --yes-flash is explicitly passed.\n\n"
        "Usage: %s <mode> [file] [backup.bin] [--yes-flash] [--allow-unknown-flash]\n"
        "Read-only mode (safe on any unit, no --yes-flash required):\n"
        "  --verify          Read-only check of target sectors, boot sectors, logs & free space\n"
        "Mutating modes (require --yes-flash):\n"
        "  --selftest        Zero-risk write/verify/erase test on unused 0x03f000\n"
        "  --stage1          Apply UAC2 clock + 4 ms pre-buffer (0x011000, 0x008000)\n"
        "  --stage1-v2       Upgrade 0x011000 to Stage 1 v2.1 (N=4000 rem-carry + rate-scaled\n"
        "                    adjust_cb_v2.1 + <=37.5%% rate-clamped 8-30ms BUF if Stage 6)\n"
        "  --prebuf-4ms      Set pre-buffer ONLY (0x008000) to 4 ms  (safe <= 768 kHz / DSD512)\n"
        "  --prebuf-8ms      Set pre-buffer ONLY (0x008000) to 8 ms  (safe <= 384 kHz / DSD256)\n"
        "  --prebuf-12ms     Set pre-buffer ONLY (0x008000) to 12 ms (safe <= 192 kHz / DSD128)\n"
        "  --prebuf-16ms     Set pre-buffer ONLY (0x008000) to 16 ms (safe <= 192 kHz / DSD128)\n"
        "  --stage2          Apply clean FlexIO2 reset + BCLK PINPOL=1 (0x00f000, 0x00d000)\n"
        "  --stage2-swap     Apply clean FlexIO2 reset ONLY (0x00f000)\n"
        "  --stage2-pinpol   Apply BCLK PINPOL=1 ONLY (0x00d000)\n"
        "  --stage3-vol-oled Apply 0.5 dB vol + -32 dB boot + dB OLED + 44%%/15s OLED +\n"
        "                    15 ms sync + 0x116d8 wrap fix + ES9038 automute guard\n"
        "  --stage4-buttons  Apply custom button controller (Alt-Tap Vol+<->Vol- = Play/Pause,\n"
        "                    2x same = Next/Prev, 350 ms window, 500/50 ms ramp, 10 ms debounce)\n"
        "  --stage5-oled-ui  Apply combined OLED screen (rate + dB + 2px bar + popups)\n"
        "  --stage6-menu     Apply persistent 2-button OLED Settings Menu in 0x03e000:\n"
        "                    Hard Ceiling Cap (0/-12/-20/-28 dB), 7 ESS Filters, 4 DPLL BWs,\n"
        "                    live 4-16 ms Pre-Buffer, Brightness, Sleep, 180-deg Flip, HW Mute\n"
        "  --splash-demo     Install built-in 12-frame procedural demo boot splash (0x03d000)\n"
        "  --splash <file>   Flash custom 4096-byte SPL1 splash .bin to 0x03d000 (+ renderer)\n"
        "  --clear-splash    Erase ONLY 0x03d000 splash art back to 0xFF (instant boot)\n"
        "  --oled-studio <bin> Install KS01 OLED Studio Pro pack (OUI1 + SPG2 + CIN1)\n"
        "                    into 0x01b000..0x035fff + upgrade ONLY 0x008000 & 0x00c000\n"
        "  --oled-studio-engine <bin> Update ONLY OUI1 engine (0x01b000..0x01dfff),\n"
        "                    preserving custom SPG2/CIN1 gallery art at 0x01e000..0x035fff\n"
        "  --clear-studio-settings Erase ONLY 0x03c000 OLED Studio state & AUTO boot counter\n"
        "  --remove-oled-studio Remove OLED Studio and revert 0x008000/0x00c000 to Stage 6 v3\n"
        "  --bad-apple <bin> Flash user-supplied BAP1 1-bit video pack to 0x01b000..0x037fff\n"
        "  --bad-apple-audio <bin> Flash user-supplied BCH1+BCO1 pack to 0x038000..0x03cfff\n"
        "  --clear-bad-apple-audio Erase ONLY 0x038000..0x03cfff audio+engine\n"
        "  --clear-bad-apple Erase ONLY 0x01b000..0x03cfff non-ITCM payload back to 0xFF\n"
        "  --remove-bad-apple Remove BAP1/BCO1 payload and revert menu to clean Stage 6 v3\n"
        "  --clear-settings  Erase ONLY 0x03e000 NOR settings log back to defaults (0xFF)\n"
        "  --restore-stage6  Revert Stage 6 back to Stage 5 (16 ms prebuf + Stage 5 UI/buttons)\n"
        "  --restore-stage5  Revert ONLY Stage 5 OLED UI back to Stage 3 OLED + Stage 4 buttons\n"
        "  --restore-stage4  Revert ONLY Stage 4 buttons back to stock button controller\n"
        "  --restore-stage3  Revert ONLY Stage 3 (+ Stage 5/6) back to Stage 1+2\n"
        "  --restore-stage2  Restore ONLY Stage 2 (0x00f000 base, 0x00d000) to stock\n"
        "  --restore-swap    Restore ONLY 0x00f000 base to stock\n"
        "  --restore-pinpol  Restore ONLY 0x00d000 to stock\n"
        "  --all             Apply Stage 1-6 + built-in demo splash\n"
        "  --restore         Restore all 7 firmware sectors back to 100%% stock backup\n"
        "\nSafety flags:\n"
        "  --yes-flash           Required to actually erase/program QSPI NOR (otherwise dry-run)\n"
        "  --allow-unknown-flash Override Puya MfgID=0x85 DevID=0x11 hardware ID lock (DANGEROUS)\n",
        prog);
}

int main(int argc, char **argv) {
    bool yes_flash = false;
    bool allow_unknown_flash = false;
    char *pargv[16];
    int pargc = 0;
    pargv[pargc++] = argv[0];
    for (int i = 1; i < argc && pargc < 16; i++) {
        if (strcmp(argv[i], "--yes-flash") == 0) {
            yes_flash = true;
        } else if (strcmp(argv[i], "--allow-unknown-flash") == 0) {
            allow_unknown_flash = true;
        } else {
            pargv[pargc++] = argv[i];
        }
    }
    if (pargc < 2) { usage(argv[0]); return 1; }
    const char *mode = pargv[1];
    const char *bak_path = (pargc >= 3) ? pargv[2] : default_backup_path();

    bool do_selftest   = strcmp(mode, "--selftest") == 0;
    bool do_verify     = strcmp(mode, "--verify") == 0;
    bool do_stage1     = strcmp(mode, "--stage1") == 0;
    bool do_stage1_v2  = strcmp(mode, "--stage1-v2") == 0;
    bool do_stage2     = strcmp(mode, "--stage2") == 0;
    bool do_s2_swap    = strcmp(mode, "--stage2-swap") == 0;
    bool do_s2_pin     = strcmp(mode, "--stage2-pinpol") == 0;
    bool do_stage3     = strcmp(mode, "--stage3-vol-oled") == 0;
    bool do_stage4     = strcmp(mode, "--stage4-buttons") == 0;
    bool do_stage5     = strcmp(mode, "--stage5-oled-ui") == 0;
    bool do_stage6     = strcmp(mode, "--stage6-menu") == 0;
    bool do_spl_demo   = strcmp(mode, "--splash-demo") == 0;
    bool do_spl_file   = strcmp(mode, "--splash") == 0;
    bool do_clear_spl  = strcmp(mode, "--clear-splash") == 0;
    bool do_oled_stu   = strcmp(mode, "--oled-studio") == 0;
    bool do_oled_eng   = strcmp(mode, "--oled-studio-engine") == 0;
    bool do_clr_ovs    = strcmp(mode, "--clear-studio-settings") == 0;
    bool do_rm_stu     = strcmp(mode, "--remove-oled-studio") == 0;
    bool do_bad_apple  = strcmp(mode, "--bad-apple") == 0;
    bool do_bap_audio  = strcmp(mode, "--bad-apple-audio") == 0;
    bool do_clr_bch    = strcmp(mode, "--clear-bad-apple-audio") == 0;
    bool do_clear_bap  = strcmp(mode, "--clear-bad-apple") == 0;
    bool do_rm_bap     = strcmp(mode, "--remove-bad-apple") == 0;
    bool do_clear_cfg  = strcmp(mode, "--clear-settings") == 0;
    bool do_rst_stage6 = strcmp(mode, "--restore-stage6") == 0;
    bool do_rst_stage5 = strcmp(mode, "--restore-stage5") == 0;
    bool do_rst_stage4 = strcmp(mode, "--restore-stage4") == 0;
    bool do_rst_stage3 = strcmp(mode, "--restore-stage3") == 0;
    bool do_rst_stage2 = strcmp(mode, "--restore-stage2") == 0;
    bool do_rst_swap   = strcmp(mode, "--restore-swap") == 0;
    bool do_rst_pin    = strcmp(mode, "--restore-pinpol") == 0;
    bool do_all        = strcmp(mode, "--all") == 0;
    bool do_restore    = strcmp(mode, "--restore") == 0;

    int prebuf_target = -1;
    if (strcmp(mode, "--prebuf-4ms") == 0)  prebuf_target = 0x20;
    if (strcmp(mode, "--prebuf-8ms") == 0)  prebuf_target = 0x40;
    if (strcmp(mode, "--prebuf-12ms") == 0) prebuf_target = 0x60;
    if (strcmp(mode, "--prebuf-16ms") == 0) prebuf_target = 0x80;

    if (!do_selftest && !do_verify && !do_stage1 && !do_stage1_v2 && !do_stage2 &&
        !do_s2_swap && !do_s2_pin && !do_stage3 && !do_stage4 &&
        !do_stage5 && !do_stage6 && !do_spl_demo && !do_spl_file &&
        !do_clear_spl && !do_oled_stu && !do_oled_eng && !do_clr_ovs && !do_rm_stu &&
        !do_bad_apple && !do_bap_audio && !do_clr_bch &&
        !do_clear_bap && !do_rm_bap && !do_clear_cfg &&
        !do_rst_stage6 && !do_rst_stage5 && !do_rst_stage4 && !do_rst_stage3 &&
        !do_rst_stage2 && !do_rst_swap && !do_rst_pin && !do_all &&
        !do_restore && prebuf_target < 0) {
        usage(argv[0]);
        return 1;
    }

    static uint8_t custom_splash[SECTOR_SZ];
    if (do_spl_file) {
        if (pargc < 3) {
            fprintf(stderr, "ERROR: --splash requires a 4096-byte SPL1 .bin file path\n");
            return 1;
        }
        bak_path = (pargc >= 4) ? pargv[3] : default_backup_path();
        FILE *sf = fopen(pargv[2], "rb");
        if (!sf || fread(custom_splash, 1, SECTOR_SZ, sf) != SECTOR_SZ || fgetc(sf) != EOF) {
            if (sf) fclose(sf);
            fprintf(stderr, "ERROR: %s must be an exact 4096-byte SPL1 file\n", pargv[2]);
            return 1;
        }
        fclose(sf);
        if (get_le32(&custom_splash[0]) != 0x53504c31u || custom_splash[4] < 1u || custom_splash[4] > 15u) {
            fprintf(stderr, "ERROR: %s failed SPL1 header validation\n", pargv[2]);
            return 1;
        }
    }

    static uint8_t bap_img[SEC_BAP_MAX];
    uint32_t bap_nsec = 0u;
    if (do_bad_apple) {
        if (pargc < 3) {
            fprintf(stderr, "ERROR: --bad-apple requires a BAP1 .bin file path\n");
            return 1;
        }
        bak_path = (pargc >= 4) ? pargv[3] : default_backup_path();
        memset(bap_img, 0xff, sizeof(bap_img));
        FILE *bf = fopen(pargv[2], "rb");
        if (!bf) {
            fprintf(stderr, "ERROR: cannot open %s: %s\n", pargv[2], strerror(errno));
            return 1;
        }
        size_t n = fread(bap_img, 1, sizeof(bap_img), bf);
        int extra = fgetc(bf);
        fclose(bf);
        if (extra != EOF) {
            fprintf(stderr, "ERROR: %s exceeds maximum non-ITCM QSPI size (%u B)\n",
                    pargv[2], SEC_BAP_MAX);
            return 1;
        }
        if (!validate_bap_image(bap_img, n, &bap_nsec)) return 1;
        printf("Validated BAP1 pack: %s (%ux16 @ %u FPS, %u frames, %u/34 sectors)\n",
               pargv[2], bap_img[6], bap_img[7],
               (unsigned)(bap_img[4] | ((uint16_t)bap_img[5] << 8)), bap_nsec);
    }

    static uint8_t bch_pack[SEC_BCH_PACK_SZ];
    if (do_bap_audio) {
        if (pargc < 3) {
            fprintf(stderr, "ERROR: --bad-apple-audio requires a 20480-byte BCH1+BCO1 .bin path\n");
            return 1;
        }
        bak_path = (pargc >= 4) ? pargv[3] : default_backup_path();
        FILE *af = fopen(pargv[2], "rb");
        if (!af) {
            fprintf(stderr, "ERROR: cannot open %s: %s\n", pargv[2], strerror(errno));
            return 1;
        }
        size_t n = fread(bch_pack, 1, sizeof(bch_pack), af);
        int extra = fgetc(af);
        fclose(af);
        if (extra != EOF || !validate_bch_pack(bch_pack, n)) return 1;
        uint16_t nst = (uint16_t)(bch_pack[4] | ((uint16_t)bch_pack[5] << 8));
        uint32_t bco_len = get_le32(&bch_pack[SEC_BCH_SECS * SECTOR_SZ + 4u]);
        uint32_t bco_crc = get_le32(&bch_pack[SEC_BCH_SECS * SECTOR_SZ + 12u]);
        printf("Validated BCH1+BCO1 pack: %s (BCH1 %u steps + BCO1 %u B CRC=0x%08x)\n",
               pargv[2], nst, bco_len, bco_crc);
    }

    static uint8_t oui_pack[SEC_OUI_PACK_SZ];
    size_t oui_pack_sz = 0u;
    if (do_oled_stu || do_oled_eng) {
        if (pargc < 3) {
            fprintf(stderr, "ERROR: %s requires an OUI1 Studio pack .bin path\n", mode);
            return 1;
        }
        bak_path = (pargc >= 4) ? pargv[3] : default_backup_path();
        FILE *of = fopen(pargv[2], "rb");
        if (!of) {
            fprintf(stderr, "ERROR: cannot open %s: %s\n", pargv[2], strerror(errno));
            return 1;
        }
        oui_pack_sz = fread(oui_pack, 1, sizeof(oui_pack), of);
        int extra = fgetc(of);
        fclose(of);
        if (extra != EOF) {
            fprintf(stderr, "ERROR: %s exceeds OLED Studio pack size (%u B)\n", pargv[2], SEC_OUI_PACK_SZ);
            return 1;
        }
        if (do_oled_stu ? !validate_oled_studio_pack(oui_pack, oui_pack_sz)
                        : !validate_oled_studio_engine(oui_pack, oui_pack_sz)) {
            return 1;
        }
        uint32_t olen = get_le32(&oui_pack[4]);
        uint32_t ocrc = get_le32(&oui_pack[12]);
        if (do_oled_eng) {
            printf("Validated KS01 OLED Studio OUI1 engine: %s (OUI1 %u B CRC=0x%08x; SPG2/CIN1 untouched)\n",
                   pargv[2], olen, ocrc);
        } else if (oui_pack_sz == SEC_OUI_PACK_SZ) {
            uint8_t nspl = oui_pack[SEC_OUI_SECS * SECTOR_SZ + 4u];
            uint8_t ncin = oui_pack[(SEC_OUI_SECS + SEC_SPG2_SECS) * SECTOR_SZ + 4u];
            printf("Validated KS01 OLED Studio Pro pack: %s (OUI1 %u B CRC=0x%08x + SPG2 %u splashes + CIN1 %u cinemagraphs)\n",
                   pargv[2], olen, ocrc, nspl, ncin);
        } else {
            uint8_t nspl = oui_pack[SEC_OUI_SECS * SECTOR_SZ + 4u];
            printf("Validated KS01 OLED Studio v1 pack: %s (OUI1 %u B CRC=0x%08x + SPG1 %u splashes)\n",
                   pargv[2], olen, ocrc, nspl);
        }
    }

    static uint8_t backup[QSPI_SIZE];
    if (!do_selftest && !do_clear_cfg && !do_clear_spl && !do_clear_bap && !do_clr_bch && !do_clr_ovs) {
        if (!load_and_validate_backup(bak_path, backup)) return 1;
        printf("Validated stock V24(sync) backup: %s (%u bytes, invariant core FNV=0x%08x)\n",
               bak_path, QSPI_SIZE, KS01_V24_CORE_FNV);
    }

    if (!do_verify && !yes_flash) {
        printf("\nDRY-RUN ONLY (%s): pre-flight input checks passed; NO bytes written to QSPI NOR.\n"
               "WARNING: Experimental research tool tested on a SINGLE KS01 V24(sync) unit\n"
               "         (Puya P25Q20H MfgID=0x%02x DevID=0x%02x). The KS01 has NO external\n"
               "         hardware recovery button. Re-run with --yes-flash to program flash.\n",
               mode, EXPECTED_NOR_MFG, EXPECTED_NOR_DEV);
        return 0;
    }

    libusb_context *ctx = NULL;
    if (libusb_init(&ctx) < 0) return 1;

    libusb_device_handle *h = open_adfu(ctx);
    if (!h) { libusb_exit(ctx); return 1; }

    int rc = 0;
    uint8_t mfg = 0, dev = 0;
    if (nor_init(h, &mfg, &dev) < 0) { rc = 1; goto out; }

    if (!nor_id_is_tested(mfg, dev)) {
        if (do_verify) {
            printf("  WARNING: Untested QSPI NOR IC (MfgID=0x%02x DevID=0x%02x; tested ONLY on Puya 0x%02x/0x%02x)!\n",
                   mfg, dev, EXPECTED_NOR_MFG, EXPECTED_NOR_DEV);
        } else if (!allow_unknown_flash) {
            fprintf(stderr,
                    "SAFETY ABORT: Untested QSPI NOR IC detected (MfgID=0x%02x DevID=0x%02x).\n"
                    "This tool was tested ONLY on Puya P25Q20H (MfgID=0x%02x DevID=0x%02x).\n"
                    "Refusing to erase/write. Pass --allow-unknown-flash ONLY if you accept brick risk.\n",
                    mfg, dev, EXPECTED_NOR_MFG, EXPECTED_NOR_DEV);
            rc = 1;
            goto out;
        } else {
            printf("  WARNING: Proceeding on untested QSPI NOR IC (0x%02x/0x%02x) due to --allow-unknown-flash!\n",
                   mfg, dev);
        }
    }

    if (do_selftest) {
        rc = run_selftest(h);
    } else if (do_clear_spl) {
        rc = run_clear_splash(h);
    } else if (do_clear_bap) {
        rc = run_clear_bad_apple(h);
    } else if (do_clr_bch) {
        rc = run_clear_bad_apple_audio(h);
    } else if (do_rm_bap) {
        /* Complete Bad Apple!! removal while keeping Stage 1-3 + Stage 6 v3 9-item menu +
         * animated splash (0x03d000) + NOR settings (0x03e000), and keeping all flasher options! */
        printf("Removing Bad Apple!! completely from DAC (reverting to clean 9-item Stage 6 v3 + Splash, freeing 136 KB QSPI):\n");
        if (run_clear_bad_apple(h) < 0) rc = 1;
        /* Preserve whether splash renderer was enabled in 0x00f000 (5->3, 4->2) */
        uint8_t f_live[SECTOR_SZ];
        int f_base = 0, f_hook = 0, want_hk = 3;
        if (!rc && nor_read_sector(h, SEC_SWAP, f_live) == 0 &&
            identify_sec_00f000(f_live, backup, &f_base, &f_hook)) {
            want_hk = (f_hook == 3 || f_hook == 5) ? 3 : 2;
        }
        if (!rc && update_sec_00f000(h, backup, -1, want_hk) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, -1, 5) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, 0, 4) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 0) < 0) rc = 1;
    } else if (do_clear_cfg) {
        rc = run_clear_settings(h);
    } else if (do_spl_demo || do_spl_file) {
        printf("Installing Animated QSPI Boot Splash (0x03d000 artwork + 0x00f780 RBIT renderer; all other sectors & 0x03e000 preserved):\n");
        if (run_flash_splash(h, do_spl_file ? custom_splash : SPLASH_DEMO_SEC) < 0) rc = 1;
        /* Preserve Stage 6 v4 vs v3 menu_handle while enabling splash renderer! */
        uint8_t f_live[SECTOR_SZ];
        int f_base = 0, f_hook = 0;
        if (!rc && nor_read_sector(h, SEC_SWAP, f_live) == 0 &&
            identify_sec_00f000(f_live, backup, &f_base, &f_hook)) {
            int want_hk = (f_hook >= 4) ? 5 : 3;
            if (update_sec_00f000(h, backup, -1, want_hk) < 0) rc = 1;
        } else if (!rc) {
            if (update_sec_00f000(h, backup, -1, 5) < 0) rc = 1;
        }
    } else if (do_clr_ovs) {
        rc = run_clear_studio_settings(h);
    } else if (do_oled_stu || do_oled_eng) {
        uint8_t chk_a[SECTOR_SZ], chk_b[SECTOR_SZ], chk_f[SECTOR_SZ], chk_ovs[SECTOR_SZ];
        bool av = false, be = false;
        int au = 0, bm = 0, fb = 0, fh = 0;
        if (nor_read_sector(h, SEC_VOLCVT,  chk_a) < 0 ||
            nor_read_sector(h, SEC_ESS,     chk_b) < 0 ||
            nor_read_sector(h, SEC_SWAP,    chk_f) < 0 ||
            nor_read_sector(h, SEC_OVS_ADDR, chk_ovs) < 0) {
            rc = 1;
        } else if (!identify_sec_00a000(chk_a, backup, &av, &au) || au < 2 ||
                   !identify_sec_00b000(chk_b, backup, &be, &bm) || bm < 5 ||
                   !identify_sec_00f000(chk_f, backup, &fb, &fh) || fh < 2) {
            fprintf(stderr, "ERROR: %s requires Stage 6 base (0x00a000/0x00b000/0x00f000).\n"
                            "       Run --stage6-menu or --all first, then %s %s.\n", mode, mode, pargv[2]);
            rc = 1;
        } else if (do_oled_eng) {
            if (run_flash_oled_studio_engine(h, oui_pack) < 0) rc = 1;
            if (!rc && update_sec_00c000(h, backup, 3) < 0) rc = 1;
            if (!rc && update_sec_008000(h, backup, 0, 6) < 0) rc = 1;
        } else {
            printf("Installing KS01 OLED Studio%s:\n",
                   oui_pack_sz == SEC_OUI_PACK_SZ
                       ? " Pro (ES9038 Audio Lab + Diagnostics + 12 Splashes + 3 Dim Cinemagraphs)"
                       : " (5 Live Themes + 3 Screensavers + 5 Splashes)");
            if (get_le32(&chk_ovs[0]) == 0x314f4342u) {
                printf("  Clearing leftover Bad Apple!! audio overlay (BCO1) at 0x03c000 for OVS1...\n");
                if (run_clear_studio_settings(h) < 0) rc = 1;
            }
            if (!rc && run_flash_oled_studio(h, oui_pack, oui_pack_sz) < 0) rc = 1;
            if (!rc && update_sec_00c000(h, backup, 3) < 0) rc = 1;
            if (!rc && update_sec_008000(h, backup, 0, 6) < 0) rc = 1;
        }
    } else if (do_stage1_v2) {
        /* Surgical Stage 1 v2.1 upgrade:
         *  - 0x011000: N=4000 (500 ms / 2 Hz) + exact remainder carry + adjust_cb_v2.1 (preserves Stage 3 if present)
         *  - 0x00a000: if Stage 6 present, upgrades to prebuf_cmp_stub_v2.1 (ZLP + <=37.5% rate clamp)
         *  - 0x00b000: if Stage 6 v3/v4 present, upgrades BUF table to 8/16/24/30 ms (v3->7, v4->8)
         * Preserves 0x008000, 0x00c000, 0x00d000, 0x00f000, and 0x01b000..0x03e000 untouched! */
        printf("Applying Stage 1 v2.1 (N=4000 rem-carry + rate-scaled adjust_cb_v2.1 + <=37.5%% rate-clamped 8-30ms BUF):\n");
        uint8_t cur_clk[SECTOR_SZ], cur_a[SECTOR_SZ], cur_b[SECTOR_SZ];
        if (nor_read_sector(h, SEC_CLOCK, cur_clk) < 0 ||
            nor_read_sector(h, SEC_VOLCVT, cur_a)  < 0 ||
            nor_read_sector(h, SEC_ESS,    cur_b)  < 0) {
            rc = 1;
        } else {
            int clk_lvl = identify_sector_level(SEC_CLOCK, cur_clk, backup);
            bool a_s3 = false, b_s3 = false;
            int a_ui = -1, b_bm = -1;
            bool ok_a = identify_sec_00a000(cur_a, backup, &a_s3, &a_ui);
            bool ok_b = identify_sec_00b000(cur_b, backup, &b_s3, &b_bm);
            if (clk_lvl < 0 || !ok_a || !ok_b) {
                fprintf(stderr, "SAFETY ABORT: live 0x011000/0x00a000/0x00b000 state unrecognized! No bytes written.\n");
                rc = 1;
            } else {
                int want_clk = (clk_lvl == 2 || clk_lvl == 4 || clk_lvl == 6) ? 6 : 5;
                if (update_sector_level(h, SEC_CLOCK, backup, want_clk) < 0) rc = 1;
                if (!rc && a_ui >= 2) {
                    if (update_sec_00a000(h, backup, -1, 4) < 0) rc = 1;
                }
                if (!rc && (b_bm == 5 || b_bm == 7)) {
                    if (update_sec_00b000(h, backup, -1, 7) < 0) rc = 1;
                } else if (!rc && (b_bm == 6 || b_bm == 8)) {
                    if (update_sec_00b000(h, backup, -1, 8) < 0) rc = 1;
                }
            }
        }
    } else if (do_rm_stu) {
        printf("Removing KS01 OLED Studio (reverting 0x008000/0x00c000 to Stage 6 v3 + freeing 0x01b000..0x035fff & 0x03c000):\n");
        if (update_sec_008000(h, backup, 0, 4) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 0) < 0) rc = 1;
        if (!rc) {
            uint8_t live[SECTOR_SZ], ver[SECTOR_SZ], ff[SECTOR_SZ];
            memset(ff, 0xff, SECTOR_SZ);
            for (uint32_t i = 0; i < SEC_OUI_SECS + SEC_SPG2_SECS + SEC_CIN_SECS; i++) {
                uint32_t addr = SEC_OUI_START + i * SECTOR_SZ;
                if (nor_read_sector(h, addr, live) < 0) { rc = 1; break; }
                if (memcmp(live, ff, SECTOR_SZ) == 0) continue;
                if (nor_erase_sector(h, addr) < 0 || nor_read_sector(h, addr, ver) < 0 ||
                    memcmp(ver, ff, SECTOR_SZ) != 0) { rc = 1; break; }
            }
        }
        if (!rc && run_clear_studio_settings(h) < 0) rc = 1;
    } else if (do_bap_audio) {
        /* Surgical upgrade: ONLY 5 non-ITCM audio/engine sectors (0x038000..0x03cfff) + 1 firmware sector (0x00c000)!
         * Leaves 0x008000, 0x00a000, 0x00b000, 0x00d000, 0x00f000, 0x011000, 0x01b000..0x037fff, 0x03d000, 0x03e000 UNTOUCHED! */
        printf("Installing Bad Apple!! Standalone 4-ch Chiptune + Exact-Speed Audio/FRINDEX Engine (only 0x038000..0x03cfff + 0x00c000):\n");
        if (run_flash_bad_apple_audio(h, bch_pack) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 2) < 0) rc = 1;
    } else if (do_bad_apple) {
        /* Power-loss-safe order:
         * 1. Video data sectors 1..N-1 then header sector 0 (0x01b000) LAST
         * 2. Firmware: 0x011000 -> 0x00c000 (Stage 6 v5) -> 0x00a000 -> 0x00b000 -> 0x00f000 -> 0x008000
         * Preserves 0x03d000 (Phoebe+durzhars splash) and 0x03e000 (NOR settings)! */
        printf("Installing Bad Apple!! QSPI Video Player + Stage 6 v5 Exact-Speed Menu (preserving 0x03d000 splash & 0x03e000 settings):\n");
        if (run_flash_bad_apple(h, bap_img, bap_nsec) < 0) rc = 1;
        if (!rc && update_sector_level(h, SEC_CLOCK,  backup, 2) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 2) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 1, 2) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 1, 6) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 2, 5) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, 0, 5) < 0) rc = 1;
    } else if (do_verify) {
        rc = run_verify_only(h, backup);
    } else if (prebuf_target >= 0) {
        printf("Updating USB pre-buffer ONLY (sector 0x008000 -> %s, preserving OLED state):\n",
               uframes_str((uint8_t)prebuf_target));
        if (update_sec_008000(h, backup, prebuf_target, -1) < 0) rc = 1;
    } else if (do_restore) {
        /* Power-loss-safe order:
         * 0x00f000 (unhook + restore stock) -> 0x00c000 -> 0x008000 -> 0x00b000 -> 0x00a000 -> 0x011000 -> 0x00d000 */
        printf("Restoring all 7 firmware sectors to 100%% stock V24:\n");
        if (update_sec_00f000(h, backup, 0, 0) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 0) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, 0x08, 0) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 0, 0) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 0, 0) < 0) rc = 1;
        if (!rc && update_sector_level(h, SEC_CLOCK,  backup, 0) < 0) rc = 1;
        if (!rc && update_sector_level(h, SEC_PINPOL, backup, 0) < 0) rc = 1;
    } else if (do_stage6) {
        /* Power-loss-safe order: 0x011000 -> 0x00c000 -> 0x00a000 -> 0x00b000 -> 0x00f000 -> 0x008000 */
        printf("Applying Stage 6 v5 persistent 10-item Settings Menu (+ Stage 1 v2.1 + ZLP/<=37.5%% 8-30ms BUF):\n");
        if (update_sector_level(h, SEC_CLOCK,  backup, 6) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 2) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 1, 4) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 1, 8) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 2, 5) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, 0, 5) < 0) rc = 1;
    } else if (do_rst_stage6) {
        /* Exact reverse order back to Stage 5 (16 ms prebuf + Stage 5 UI & buttons): */
        printf("Reverting Stage 6 Settings Menu back to Stage 5 (16 ms prebuf + Stage 5 OLED/buttons; 0x03e000 preserved):\n");
        if (update_sec_008000(h, backup, 0x80, 2) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 1, 2) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 1, 1) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 2, 1) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 0) < 0) rc = 1;
    } else if (do_stage5) {
        /* Power-loss-safe order: 0x00a000 helpers -> 0x008000 lcd_thread -> 0x00b000 buttons -> 0x00f000 hook */
        printf("Applying Stage 5 OLED UI (combined rate+dB, 2px vol bar, gesture popups, 0.5s splash):\n");
        if (update_sec_00a000(h, backup, -1, 1) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, -1, 2) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, -1, 2) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, -1, 1) < 0) rc = 1;
    } else if (do_rst_stage5) {
        /* Power-loss-safe order: 0x00b000 remove msg5 -> 0x008000 Stage 3 OLED -> 0x00a000 remove helpers */
        printf("Reverting Stage 5 OLED UI back to Stage 3 OLED + Stage 4 buttons:\n");
        if (update_sec_00b000(h, backup, -1, 1) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, -1, 1) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, -1, 0) < 0) rc = 1;
    } else if (do_stage4) {
        /* Power-loss-safe order: write code caves in 0x00b000 FIRST, then hook 0x00f000 SECOND! */
        printf("Applying Stage 4 custom button controller (Alt-Tap Play/Pause, 350/500/50 ms, preserving Stage 1-3):\n");
        if (update_sec_00b000(h, backup, -1, 1) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, -1, 1) < 0) rc = 1;
    } else if (do_rst_stage4) {
        /* Power-loss-safe order: unhook 0x00f000 FIRST, then restore 0x00b000 caves SECOND! */
        printf("Reverting Stage 4 button controller back to stock (preserving Stage 1-3):\n");
        if (update_sec_00f000(h, backup, -1, 0) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, -1, 0) < 0) rc = 1;
    } else if (do_rst_stage3) {
        /* Safe order if Stage 5/6 was present: 0x00f000 -> 0x008000 -> 0x00b000 -> 0x00a000 -> 0x011000 */
        printf("Reverting Stage 3 (+ Stage 5/6 if present) back to Stage 1 + Stage 2 (preserving prebuf, PINPOL):\n");
        if (update_sector_level(h, SEC_CLOCK,  backup, 1) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 1, 0) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 0) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, -1, 0) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 0, 0) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 0, 0) < 0) rc = 1;
    } else if (do_rst_stage2 || do_rst_swap || do_rst_pin) {
        if (do_rst_stage2 || do_rst_swap) {
            printf("Restoring 0x00f000 base to stock V24 (preserving Stage 4/6 hook if installed):\n");
            if (update_sec_00f000(h, backup, 0, -1) < 0) rc = 1;
        }
        if (!rc && (do_rst_stage2 || do_rst_pin)) {
            printf("Restoring 0x00d000 to stock V24:\n");
            if (update_sector_level(h, SEC_PINPOL, backup, 0) < 0) rc = 1;
        }
    } else if (do_stage3) {
        printf("Applying Stage 3 (0.5 dB vol + -32 dB boot + dB OLED + 44%%/15s OLED + 15 ms sync + wrap + automute guard):\n");
        if (update_sector_level(h, SEC_CLOCK,  backup, 2) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 1, -1) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 1, -1) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 2, -1) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, -1, 1) < 0) rc = 1;
    } else if (do_all) {
        /* Power-loss-safe order: 0x011000 -> 0x00d000 -> 0x03d000 -> 0x00c000 -> 0x00a000 -> 0x00b000 -> 0x00f000 -> 0x008000! */
        printf("Applying full suite (Stage 1 v2.1 + Stage 2-6 + Built-in Demo Splash):\n");
        if (update_sector_level(h, SEC_CLOCK,  backup, 6) < 0) rc = 1;
        if (!rc && update_sector_level(h, SEC_PINPOL, backup, 1) < 0) rc = 1;
        if (!rc && run_flash_splash(h, SPLASH_DEMO_SEC) < 0) rc = 1;
        if (!rc && update_sec_00c000(h, backup, 2) < 0) rc = 1;
        if (!rc && update_sec_00a000(h, backup, 1, 4) < 0) rc = 1;
        if (!rc && update_sec_00b000(h, backup, 1, 8) < 0) rc = 1;
        if (!rc && update_sec_00f000(h, backup, 2, 5) < 0) rc = 1;
        if (!rc && update_sec_008000(h, backup, 0, 5) < 0) rc = 1;
    } else {
        if (do_stage1) {
            printf("Applying Stage 1 (UAC2 clock + 4 ms pre-buffer):\n");
            if (update_sector_level(h, SEC_CLOCK, backup, 1) < 0) rc = 1;
            if (!rc && update_sec_008000(h, backup, 0x20, 0) < 0) rc = 1;
        }
        if (!rc && (do_stage2 || do_s2_swap)) {
            printf("Applying Stage 2a (Clean FlexIO2 reset on same-rate start):\n");
            if (update_sec_00f000(h, backup, 1, -1) < 0) rc = 1;
        }
        if (!rc && (do_stage2 || do_s2_pin)) {
            printf("Applying Stage 2b (FLEXIO2 Timer 0 BCLK PINPOL=1):\n");
            if (update_sector_level(h, SEC_PINPOL, backup, 1) < 0) rc = 1;
        }
    }

    if (rc == 0) {
        reboot_device(h);
    }

out:
    libusb_release_interface(h, 0);
    libusb_close(h);
    libusb_exit(ctx);
    return rc == 0 ? 0 : 1;
}

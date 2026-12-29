/*
 * ks01_oled_studio.c - Resident ITCM OLED Studio Pro ("OUI1" @ 0x0001b000..0x0001dfff)
 *
 * Loaded ONCE at boot from QSPI 0x01b000..0x01dfff into zero-wait-state ITCM RAM
 * (verified by FNV-1a read-back CRC before jump). ZERO QSPI reads during music playback!
 *
 * Features (Stage 7.5 — OLED Studio Pro):
 *  - ES9038Q2M Pro Audio Lab:
 *      [4] THD : Silicon THD Compensation (Reg 13 + Reg 22..25: CLEAN / WARM2H / TUBE / CRISP)
 *      [5] BAL : Cap-safe L/R Channel Balance (Reg 15/16: CENTER, L0.5..L6.0, R0.5..R6.0)
 *      [E] TST : Safe Standalone IEM Check Signals (L/R ID 440/660Hz, 1kHz Sine, 40-16kHz Sweep)
 *  - 6 Live OLED UI Themes ([A] THM):
 *      CLASSC, ICONS, CASSET, STARS, BIG dB, DIAG (live hardware telemetry HUD)
 *  - 6 Burn-In-Safe Dim Screensavers ([B] SCR):
 *      BLANK, STARLT, PHOEBE, BOUNCE + 3 seamless 60-frame QSPI Cinemagraphs (CN:CMT, CN:WNG, CN:NIR)
 *      (dim contrast 0x12 + continuous pixel drift + 2-minute deep auto-off!)
 *  - 12-Splash Animated WuWa/Phoebe Boot Gallery ("SPG2" @ 0x01e000..0x029fff):
 *      AUTO (2,048-boot zero-wear round-robin), COMET, NOIR, SUNRAY, SHADE, WINGS,
 *      CATHED, GOLDEN, MONO, PRFILE, BOOK, MOON, PRISM, OFF + [D] PRV: SPLASH live preview
 *  - Live 3-Page Hardware Diagnostics Inspector ([F] DGN: STATUS):
 *      Page 1: Live ES9038Q2M I2C Reg 64 (LOCK/AUTOMUTE/ChipID) + Rate + FlexIO2 DMA state
 *      Page 2: Session Uptime, Stream Starts/Restarts, USB SOF clock & active Pre-Buffer ms
 *      Page 3: Live L/R Reg 15/16 attenuation, THD mode, and NOR wear-level slot counters
 *  - Full 17-Item Persistent Menu ([1]..[9], [A]..[F], [M], [0])
 *    preserving 0x03e000 Stage 6 KS06 100% compatible + storing THM/SCR/SPL/THD/BAL in 0x03c000 OVS1!
 */
#include <stdint.h>
#include "studio_assets.h"

/* Immutable stock firmware functions ONLY (zero dependency on Stage 6 cave addresses!) */
extern void     fw_queue_init(void *hdr, void *buf, uint32_t n);                 /* 0x00e688 */
extern uint32_t fw_queue_recv(uint32_t msg[4], uint32_t timeout_ms);             /* 0x016130 */
extern uint32_t fw_queue_send(uint32_t thr, uint32_t id, uint32_t a, uint32_t b);/* 0x016170 */
extern void     fw_msleep(uint32_t ms);                                          /* 0x017058 */
extern void     fw_oled_init(void);                                              /* 0x00fa40 */
extern void     fw_oled_clear(uint32_t full);                                    /* 0x008938 */
extern void     fw_oled_write_byte(uint8_t byte, uint8_t is_data);               /* 0x008a20 */
extern void     fw_set_pcm_led(uint8_t is_pcm);                                  /* 0x00fed8 */
extern uint32_t fw_ess_read_reg(uint8_t reg, uint8_t *out);                      /* 0x00ca80 */
extern void     fw_ess_write_reg(uint8_t reg, uint8_t val);                      /* 0x00caa0 */
extern void     fw_ess_mute(uint32_t ch, uint8_t mute);                          /* 0x00b5c0 */
extern void     fw_ess_set_vol(uint32_t ch, uint8_t att);                        /* 0x00b730 */
extern uint32_t fw_nor_read_page(uint32_t port, uint32_t addr, uint32_t mode, void *buf); /* 0x00daa8 */
extern uint32_t fw_nor_erase_sec(uint32_t port, uint32_t addr);                  /* 0x00d8a8 */
extern uint32_t fw_nor_program(uint32_t port, uint32_t addr, uint32_t mode, const void *buf, uint32_t len); /* 0x00d9c8 */
extern uint32_t fw_get_mclk(uint32_t rate);                                      /* 0x00abe0 */
extern void     fw_ess_set_rate(uint32_t mclk, uint32_t rate);                   /* 0x00acc8 */
extern void     fw_amp_mute(uint8_t mute);                                       /* 0x00bfe8 */
extern void     fw_i2s_start(uint32_t rate, void *buf, uint32_t len, void *cb);  /* 0x00cad8 */
extern void     fw_i2s_stop(uint32_t rate);                                      /* 0x00ce50 */
extern void     fw_flexio_clk(uint32_t mclk, uint32_t rate, uint32_t pre);       /* 0x00cf78 */

#define GPIO1_DR        (*(volatile uint32_t *)0x401b8000u)
#define TICK_MS         (*(volatile uint32_t *)0x200000b4u)
#define OLED_I2C_ERR    (*(volatile uint32_t *)0x200002d0u)
#define I2S_DMA_CB      (*(volatile uint32_t *)0x200002e0u)
#define I2C3_HANDLE     (*(volatile uint32_t *)0x200002ecu)
#define OLED_LAST_HASH  (*(volatile uint32_t *)0x20000378u)
#define USB_HOST_MUTE   (*(volatile uint8_t  *)0x20000300u)
#define ESS_REG_SHADOW  ((volatile uint8_t   *)0x20000306u)
#define FLEXIO2_SDEN    (*(volatile uint32_t *)0x401b0030u)
#define DMA_TCD1_SADDR  (*(volatile uint32_t *)0x400e9020u)
#define USB1_FRINDEX    (*(volatile uint32_t *)0x402e014cu)
#define I2S_DMA_BUF     ((volatile int32_t   *)0x20203b00u)
#define FONT_8X16       ((const uint16_t     *)0x00018090u)

#define BTN_MASK        0x0cu
#define BTN_IDLE        0x0cu
#define BTN_VOL_UP      0x04u /* bit 2 low when pressed */
#define BTN_VOL_DN      0x08u /* bit 3 low when pressed */

#define SPG_NOR_ADDR    0x0001e000u /* 12 secs: 0x01e000..0x029fff (SPG2 12 splashes) */
#define CIN_NOR_ADDR    0x0002a000u /* 12 secs: 0x02a000..0x035fff (CIN1 3x60f cinemagraphs) */
#define OVS_NOR_ADDR    0x0003c000u
#define OVS_ROT_ADDR    0x0003c800u
#define SPL_NOR_ADDR    0x0003d000u
#define CFG_NOR_ADDR    0x0003e000u

#define SPG1_MAGIC      0x31475053u /* "SPG1" (legacy 5-splash compatibility) */
#define SPG2_MAGIC      0x32475053u /* "SPG2" (12-splash expanded gallery) */
#define CIN1_MAGIC      0x314e4943u /* "CIN1" (3x60f dim cinemagraphs) */
#define OVS_MAGIC       0x3153564fu /* "OVS1" */
#define SPL_MAGIC       0x53504c31u /* "SPL1" */
#define CFG_MAGIC       0x4b533036u /* "KS06" */
#define CFG_VER         1u

#define T_POPUP_MS      1200u
#define T_ANIM_MS       180u    /* ~144 ms real @ 1.25x SysTick (~7 FPS partial-diff STARS & CASSET) */
#define T_DIAG_MS       2500u   /* ~2.0 s real @ 1.25x SysTick (DIAG HUD; 0 OLED flushes when unchanged) */
#define T_SAVER_MS      85u     /* Idle-only screensavers (audio playback sleeps straight to OLED_OFF!) */
#define T_DEEP_SLP_MS   150000u /* ~2.0 real minutes @ 1.25x SysTick -> full panel OFF */
#define SAVER_CONTRAST  0x12u   /* ~7% dim glow for zero burn-in */

/* Shared Stage 6 runtime state @ 0x20000360 (exact layout matched with 0x00b000!) */
typedef struct {
    uint32_t magic;      /* +0x00 */
    uint8_t  ver;        /* +0x04 */
    uint8_t  fields[7];  /* +0x05..+0x0b: [0]=cap,[1]=flt,[2]=dpll,[3]=buf,[4]=brt,[5]=slp,[6]=rot */
    uint32_t crc;        /* +0x0c */
    uint8_t  vol_floor;  /* +0x10 */
    uint8_t  prebuf_uf;  /* +0x11 */
    uint8_t  menu_open;  /* +0x12 */
    uint8_t  hw_mute;    /* +0x13 */
    uint8_t  dirty;      /* +0x14 */
    uint8_t  menu_item;  /* +0x15 */
    uint16_t next_slot;  /* +0x16 */
    uint8_t  pad[8];
} ks01_state_t;

enum { F_CAP = 0, F_FLT = 1, F_DPLL = 2, F_BUF = 3, F_BRT = 4, F_SLP = 5, F_ROT = 6 };
#define ST ((volatile ks01_state_t *)0x20000360u)

enum { MENU_EV_ENTER = 0, MENU_EV_NEXT = 1, MENU_EV_CHANGE = 2, MENU_EV_EXIT = 3 };
enum { THM_CLASSC = 0, THM_ICONS = 1, THM_CASSET = 2, THM_STARS = 3, THM_BIGDB = 4, THM_DIAG = 5 };
enum { SCR_BLANK = 0, SCR_STARLT = 1, SCR_PHOEBE = 2, SCR_BOUNCE = 3, SCR_CN_CMT = 4, SCR_CN_WNG = 5, SCR_CN_NIR = 6 };
enum { OLED_OFF = 0, OLED_ACTIVE = 1, OLED_SAVER = 2 };

/* 17 Menu items:
 * 0:CAP 1:FLT 2:DPL 3:THD 4:BAL 5:BUF 6:BRT 7:SLP 8:ROT
 * 9:THM 10:SCR 11:SPL 12:PRV 13:TST 14:DGN 15:MUT 16:EXT */
enum {
    MI_CAP = 0, MI_FLT = 1, MI_DPL = 2, MI_THD = 3, MI_BAL = 4,
    MI_BUF = 5, MI_BRT = 6, MI_SLP = 7, MI_ROT = 8, MI_THM = 9,
    MI_SCR = 10, MI_SPL = 11, MI_PRV = 12, MI_TST = 13, MI_DGN = 14,
    MI_MUT = 15, MI_EXT = 16
};

/* Resident Studio Pro state (lives on oui_lcd_thread stack — zero global .bss!) */
typedef struct {
    uint8_t  thm;           /* 0..5 */
    uint8_t  scr;           /* 0..6 */
    uint8_t  spl;           /* 0..13 (0=AUTO, 1..12=splash, 13=OFF) */
    uint8_t  thd;           /* 0..3 (CLEAN, WARM2H, TUBE, CRISP) */
    int8_t   bal;           /* -12..+12 (0.5 dB steps: negative=Left louder, positive=Right louder) */
    uint8_t  dirty;         /* 1 if OVS needs NOR append */
    uint8_t  auto_idx;      /* active splash index chosen by AUTO on this boot */
    uint8_t  anim_tick;     /* live theme / screensaver frame counter */
    uint16_t ovs_slot;      /* 0..128 in 0x03c000..0x03c7ff */
    uint16_t rot_cnt;       /* 0..2048 in 0x03c800..0x03cfff */
    uint16_t stream_cnt;    /* session stream starts / cold-restart count */
    uint16_t boot_tick_lo;  /* low 16 of boot tick (full uint32 stored below) */
    uint32_t boot_tick;     /* TICK_MS at boot for uptime calculation */
    uint32_t cur_rate;      /* last active sample rate */
    uint8_t  cur_playing;   /* 0/1 */
    uint8_t  cur_vol;       /* master vol_att (0..255) */
    uint8_t  cin_ok;        /* 1 if CIN1 header loaded */
    uint8_t  sav_flash;     /* bounce corner sparkle countdown */
    int16_t  sav_x;         /* drifting X coordinate */
    int8_t   sav_dx;        /* +1 / -1 velocity */
    uint8_t  cin_frame;     /* current cinemagraph frame index (0..59) */
    uint16_t cin_pg[3];     /* CIN1 first page for slots 0..2 */
    uint16_t cin_nf[3];     /* CIN1 num frames for slots 0..2 */
} ovs_t;

/* Consolidated read-only tables in .sec_ro (zero stray .rodata!) */
typedef struct {
    char    popups[5][16] __attribute__((nonstring));
    char    menu_pref[51] __attribute__((nonstring)); /* 17 x 3-char prefixes */
    uint8_t menu_base[17];
    uint8_t cap[4];
    uint8_t flt[7];
    uint8_t dpll[4];
    uint8_t buf[4];
    uint8_t brt[4];
    uint8_t maxv[7];
    uint8_t slp[5];
    int16_t thd_c2[4];
    int16_t thd_c3[4];
    char    flt_mini[28] __attribute__((nonstring));  /* 7 x 4-char mini names */
    char    thd_mini[12] __attribute__((nonstring));  /* 4 x 3-char mini names */
    char    mini_map[41] __attribute__((nonstring));  /* matches BMP_MED_5X8 & BMP_MICRO_4X5 */
    char    menu_vals[426] __attribute__((nonstring));/* 71 x 6-char values */
} studio_ro_t;

__attribute__((section(".sec_ro"), used))
static const studio_ro_t SRO = {
    .popups = {
        "  PLAY / PAUSE  ",
        ">> NEXT TRACK >>",
        "<< PREV TRACK <<",
        "  SAVED TO NOR  ",
        " STOP USB AUDIO ",
    },
    /* 0:CAP 1:FLT 2:DPL 3:THD 4:BAL 5:BUF 6:BRT 7:SLP 8:ROT 9:THM 10:SCR 11:SPL 12:PRV 13:TST 14:DGN 15:MUT 16:EXT */
    .menu_pref = "CAPFLTDPLTHDBALBUFBRTSLPROTTHMSCRSPLPRVTSTDGNMUTEXT",
    .menu_base = { 0u, 4u, 11u, 15u, 19u, 20u, 24u, 28u, 33u, 35u, 41u, 48u, 62u, 63u, 64u, 65u, 67u },
    .cap    = { 0u, 24u, 40u, 56u },
    .flt    = { 4u, 0u, 1u, 2u, 3u, 6u, 7u },
    .dpll   = { 3u, 5u, 10u, 15u },
    .buf    = { 0x40u, 0x80u, 0xc0u, 0xf0u },
    .brt    = { 0x30u, 0x70u, 0xc0u, 0xffu },
    .maxv   = { 3u, 6u, 3u, 3u, 3u, 4u, 1u },
    .slp    = { 5u, 15u, 30u, 60u, 0u },
    .thd_c2 = { 0, 2500, 6000, -3000 },
    .thd_c3 = { 0, 0, -1500, 2500 },
    .flt_mini = "APODFLINSLINFMINSMINHYBRBRCK",
    .thd_mini = "CLNW2HTUBCRS",
    .mini_map = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZkd.-!",
    .menu_vals =
        "OFF   -12dB -20dB -28dB "                                      /* 0..3   (4) CAP */
        "APOD  FSTLINSLWLIN" "FSTMINSLWMINHYBRIDBRICK "                 /* 4..10  (7) FLT */
        "LOW 3 MED 5 HI 10 MAX 15"                                      /* 11..14 (4) DPL */
        "CLEAN WARM2HTUBE  CRISP "                                      /* 15..18 (4) THD */
        "CENTER"                                                        /* 19     (1) BAL dynamic */
        "8ms   16ms  24ms  30ms  "                                      /* 20..23 (4) BUF */
        "20%   44%   75%   100%  "                                      /* 24..27 (4) BRT */
        "5s    15s   30s   60s   ALWAYS"                                /* 28..32 (5) SLP */
        "NORMALFLIP  "                                                  /* 33..34 (2) ROT */
        "CLASSCICONS CASSETSTARS BIG dBDIAG  "                          /* 35..40 (6) THM */
        "BLANK STARLTPHOEBEBOUNCECN:CMTCN:WNGCN:NIR"                    /* 41..47 (7) SCR */
        "AUTO  COMET NOIR  SUNRAYSHADE WINGS CATHED"                    /* 48..54 (7) SPL p1 */
        "GOLDENMONO  PRFILEBOOK  MOON  PRISM OFF   "                    /* 55..61 (7) SPL p2 */
        "SPLASH"                                                        /* 62     (1) PRV */
        "IEMCHK"                                                        /* 63     (1) TST */
        "STATUS"                                                        /* 64     (1) DGN */
        "OFF   MUTED "                                                  /* 65..66 (2) MUT */
        "& SAVE"                                                        /* 67     (1) EXT */
        "                  ",                                           /* 68..70 (pad) */
};

/* ---------- Entry Point (pinned at exact 0x0001b000 -> Thumb 0x0001b001!) ---------- */
__attribute__((section(".sec_entry"), noinline)) uint32_t oui_lcd_thread(uint32_t arg);

/* ---------- Helpers ---------- */
__attribute__((section(".sec_code"), noinline))
static uint32_t oui_crc12(const void *p) {
    const uint8_t *b = (const uint8_t *)p;
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0u; i < 12u; i++) {
        h ^= b[i];
        h *= 0x01000193u;
    }
    return h;
}

__attribute__((section(".sec_code"), noinline))
static char *oui_put_uint(char *p, uint32_t v) {
    char tmp[8];
    uint32_t n = 0u;
    do { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; } while (v != 0u);
    while (n != 0u) *p++ = tmp[--n];
    return p;
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_master_vol(void) {
    uint32_t a = ESS_REG_SHADOW[15];
    uint32_t b = ESS_REG_SHADOW[16];
    return (a < b) ? a : b;
}

__attribute__((section(".sec_code"), noinline))
static void oui_set_contrast(uint8_t c) {
    fw_oled_write_byte(0x81u, 0u);
    fw_oled_write_byte(c, 0u);
}

__attribute__((section(".sec_code"), noinline))
static void oui_apply_brt(void) {
    oui_set_contrast(SRO.brt[ST->fields[F_BRT] & 3u]);
}

__attribute__((section(".sec_code"), noinline))
static void oui_oled_power(uint32_t on) {
    OLED_LAST_HASH = 0u;
    /* Never call stock fw_oled_clear(1u) on wake — it blasts 524 single-byte
     * 100 kHz LPI2C3 writes (~340 ms!). Boot clears all 4 pages once, and every
     * wake path immediately flushes all 256 bytes of pages 0..1 via 16 B bursts. */
    fw_oled_write_byte(on ? 0xafu : 0xaeu, 0u);
}

/* Multi-byte LPI2C3 burst write (stock I2C Driver msg_id=3 @ 0x006510 / 0x00e040).
 * Stock LPI2C3 runs at 100 kHz (0x000186a0 @ 0x00f230): 16-byte bursts hold the shared
 * I2C bus for only ~1.62 ms (< 2.0 ms USB Audio RX ring) while keeping Priority-3 I2C
 * Driver RPC overhead 12x lower than stock single-byte writes! */
__attribute__((section(".sec_code"), noinline))
static void oui_oled_write_data_burst(const uint8_t *buf, uint32_t len) {
    if (OLED_I2C_ERR != 0u) return;
    uint32_t h = I2C3_HANDLE;
    if (h != 0u) {
        struct {
            uint32_t       status;
            uint32_t       addr;
            uint32_t       reg;
            const uint8_t *ptr;
            uint32_t       len;
        } req;
        req.status = 0xccu;
        req.addr   = 0x78u;
        req.reg    = 0x40u;
        req.ptr    = buf;
        req.len    = len;
        uint32_t rc = fw_queue_send(h, 3u, (uint32_t)(uintptr_t)&req, 0xffffffffu);
        OLED_I2C_ERR = (rc != 0u) ? 0xffffffffu : req.status;
        return;
    }
    for (uint32_t i = 0u; i < len; i++) fw_oled_write_byte(buf[i], 1u);
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_fb_hash(const uint16_t fb[128], uint32_t rot) {
    uint32_t h = 0x811c9dc5u ^ rot;
    for (uint32_t i = 0u; i < 128u; i++) {
        h ^= (uint32_t)fb[i];
        h *= 0x01000193u;
    }
    return (h == 0u) ? 1u : h;
}

__attribute__((section(".sec_code"), noinline))
static uint8_t oui_fb_phys_byte(const uint16_t fb[128], uint32_t page, uint32_t phys_x, uint32_t rot) {
    uint32_t lp = page ^ rot;
    uint32_t lx = rot ? (127u - phys_x) : phys_x;
    uint16_t w = fb[lx];
    uint8_t b = (lp == 0u) ? (uint8_t)(w & 0xffu) : (uint8_t)(w >> 8);
    if (rot) {
        uint32_t rb;
        __asm__("rbit %0, %1" : "=r"(rb) : "r"((uint32_t)b));
        b = (uint8_t)(rb >> 24);
    }
    return b;
}

/* Flush column-packed uint16_t fb[128] to SSD1306 via 16x16-byte LPI2C3 bursts + RBIT flip,
 * yielding 1 ms between page 0 and page 1 for USB Audio RX safety across ALL themes & savers.
 * Skips redundant I2C traffic when rendered framebuffer + rotation are unchanged! */
__attribute__((section(".sec_code"), noinline))
static void oui_flush(const uint16_t fb[128]) {
    uint32_t rot = ST->fields[F_ROT] & 1u;
    uint32_t h = oui_fb_hash(fb, rot);
    if (OLED_LAST_HASH == h) return;
    OLED_LAST_HASH = h;

    uint8_t chunk[16];
    for (uint32_t page = 0u; page < 2u; page++) {
        fw_oled_write_byte((uint8_t)(0xb0u + page), 0u);
        fw_oled_write_byte(0x00u, 0u);
        fw_oled_write_byte(0x10u, 0u);
        for (uint32_t off = 0u; off < 128u; off += 16u) {
            for (uint32_t j = 0u; j < 16u; j++) {
                chunk[j] = oui_fb_phys_byte(fb, page, off + j, rot);
            }
            oui_oled_write_data_burst(chunk, 16u);
        }
        if (page == 0u) fw_msleep(1u);
    }
}

/* Partial dirty-column diff flush for animated themes (STARS / CASSET):
 * Only updates SSD1306 physical columns that actually changed since prev (handling 180-deg
 * RBIT flip identically to oui_flush!), coalescing short <=5-column clean gaps inside <=16 B
 * bursts and trimming trailing clean bytes. Falls back to full oui_flush(cur) if GDDRAM hash
 * does not match prev, guaranteeing zero stale pixels under every transition. */
__attribute__((section(".sec_code"), noinline))
static void oui_flush_diff(const uint16_t cur[128], const uint16_t prev[128]) {
    uint32_t rot = ST->fields[F_ROT] & 1u;
    uint32_t h_cur = oui_fb_hash(cur, rot);
    if (OLED_LAST_HASH == h_cur) return;

    if (prev == (const uint16_t *)0 || OLED_LAST_HASH != oui_fb_hash(prev, rot)) {
        oui_flush(cur);
        return;
    }
    OLED_LAST_HASH = h_cur;

    uint8_t chunk[16];
    for (uint32_t page = 0u; page < 2u; page++) {
        uint32_t x = 0u;
        uint32_t page_set = 0u;
        while (x < 128u) {
            if (oui_fb_phys_byte(cur, page, x, rot) == oui_fb_phys_byte(prev, page, x, rot)) {
                x++;
                continue;
            }
            uint32_t x0 = x;
            uint32_t run_len = 0u;
            uint32_t last_dirty = 0u;
            uint32_t clean_gap = 0u;
            while (x < 128u && run_len < 16u) {
                uint8_t cb = oui_fb_phys_byte(cur, page, x, rot);
                uint8_t pb = oui_fb_phys_byte(prev, page, x, rot);
                chunk[run_len++] = cb;
                x++;
                if (cb != pb) {
                    last_dirty = run_len;
                    clean_gap = 0u;
                } else {
                    clean_gap++;
                    if (clean_gap > 5u) break;
                }
            }
            if (!page_set) {
                fw_oled_write_byte((uint8_t)(0xb0u + page), 0u);
                page_set = 1u;
            }
            fw_oled_write_byte((uint8_t)(x0 & 0x0fu), 0u);
            fw_oled_write_byte((uint8_t)(0x10u | (x0 >> 4)), 0u);
            oui_oled_write_data_burst(chunk, last_dirty);
        }
        if (page == 0u && page_set != 0u) fw_msleep(1u);
    }
}

/* Flush raw 256-byte page-packed frame (2 pages x 128 B) via 16x16-byte bursts + RBIT flip,
 * yielding 1 ms between page 0 and page 1 + FNV-1a dirty-frame skip (ALL CIN1 savers & splashes)! */
__attribute__((section(".sec_code"), noinline))
static void oui_flush_raw256(const uint8_t buf[256]) {
    uint32_t rot = ST->fields[F_ROT] & 1u;
    uint32_t h = 0x811c9dc5u ^ (rot << 1) ^ 0x5au;
    for (uint32_t i = 0u; i < 256u; i++) {
        h ^= (uint32_t)buf[i];
        h *= 0x01000193u;
    }
    if (h == 0u) h = 1u;
    if (OLED_LAST_HASH == h) return;
    OLED_LAST_HASH = h;

    uint8_t chunk[16];
    for (uint32_t page = 0u; page < 2u; page++) {
        fw_oled_write_byte((uint8_t)(0xb0u + page), 0u);
        fw_oled_write_byte(0x00u, 0u);
        fw_oled_write_byte(0x10u, 0u);
        for (uint32_t off = 0u; off < 128u; off += 16u) {
            if (!rot) {
                oui_oled_write_data_burst(&buf[page * 128u + off], 16u);
            } else {
                uint32_t idx = 255u - (page * 128u + off);
                for (uint32_t j = 0u; j < 16u; j++) {
                    uint8_t b = buf[idx - j];
                    uint32_t rb;
                    __asm__("rbit %0, %1" : "=r"(rb) : "r"((uint32_t)b));
                    chunk[j] = (uint8_t)(rb >> 24);
                }
                oui_oled_write_data_burst(chunk, 16u);
            }
        }
        if (page == 0u) fw_msleep(1u);
    }
}

__attribute__((section(".sec_code"), noinline))
static void fb_clear(uint16_t fb[128]) {
    for (uint32_t i = 0u; i < 128u; i++) fb[i] = 0u;
}

__attribute__((section(".sec_code"), noinline))
static void fb_blit16(uint16_t fb[128], int32_t x0, uint32_t y0, const uint16_t *bmp, uint32_t w) {
    for (uint32_t i = 0u; i < w; i++) {
        int32_t x = x0 + (int32_t)i;
        if (x >= 0 && x < 128) fb[x] |= (uint16_t)((uint32_t)bmp[i] << y0);
    }
}

__attribute__((section(".sec_code"), noinline))
static void fb_put_px(uint16_t fb[128], int32_t x, int32_t y) {
    if (x >= 0 && x < 128 && y >= 0 && y < 16) fb[x] |= (uint16_t)(1u << y);
}

__attribute__((section(".sec_code"), noinline))
static void fb_star4(uint16_t fb[128], int32_t x, int32_t y, uint32_t r) {
    fb_put_px(fb, x, y);
    if (r >= 1u) {
        fb_put_px(fb, x - 1, y); fb_put_px(fb, x + 1, y);
        fb_put_px(fb, x, y - 1); fb_put_px(fb, x, y + 1);
    }
    if (r >= 2u) {
        fb_put_px(fb, x - 2, y); fb_put_px(fb, x + 2, y);
        fb_put_px(fb, x, y - 2); fb_put_px(fb, x, y + 2);
    }
}

__attribute__((section(".sec_code"), noinline))
static void fb_draw_str8(uint16_t fb[128], uint32_t x0, const char *s, uint32_t len) {
    for (uint32_t i = 0u; i < len; i++) {
        uint8_t ch = (uint8_t)s[i];
        uint32_t bx = x0 + (i << 3);
        const uint16_t *g = &FONT_8X16[(uint32_t)ch << 3];
        for (uint32_t c = 0u; c < 8u; c++) {
            if (bx + c < 128u) fb[bx + c] |= g[c];
        }
    }
}

__attribute__((section(".sec_code"), noinline))
static void fb_draw_glyphs(uint16_t fb[128], uint32_t x0, uint32_t y0,
                           const char *s, const uint8_t *font, uint32_t gw) {
    uint32_t x = x0;
    while (*s != '\0') {
        char ch = *s++;
        int32_t idx = -1;
        for (uint32_t k = 0u; k < 41u; k++) {
            if (SRO.mini_map[k] == ch) { idx = (int32_t)k; break; }
        }
        if (idx >= 0) {
            const uint8_t *g = &font[(uint32_t)idx * gw];
            for (uint32_t c = 0u; c < gw; c++) {
                if (x + c < 128u) fb[x + c] |= (uint16_t)((uint32_t)g[c] << y0);
            }
        }
        x += gw + 1u;
    }
}

__attribute__((section(".sec_code"), noinline))
static void fb_vol_bar(uint16_t fb[128], uint32_t vol_att, uint32_t segmented, uint32_t slim) {
    uint32_t fill = (256u - vol_att) >> 1;
    uint16_t fill_m = slim ? 0x4000u : 0xc000u;
    uint16_t bg_m   = slim ? 0x4000u : 0x8000u;
    for (uint32_t x = 0u; x < 128u; x++) {
        if (segmented && ((x & 3u) == 3u)) continue;
        if (x < fill) fb[x] |= fill_m;
        else if ((x & 1u) == 0u || x == 127u) fb[x] |= bg_m;
    }
}

__attribute__((section(".sec_code"), noinline))
static void oui_draw_str16_bar(const char str16[16], int32_t vol_att) {
    uint16_t fb[128];
    fb_clear(fb);
    fb_draw_str8(fb, 0u, str16, 16u);
    if (vol_att >= 0) fb_vol_bar(fb, (uint32_t)vol_att, 0u, 0u);
    oui_flush(fb);
}

__attribute__((section(".sec_code"), noinline))
static void oui_put_db16(char line[16], uint32_t vol_att) {
    line[15] = 'B'; line[14] = 'd';
    line[13] = (vol_att & 1u) ? '5' : '0';
    line[12] = '.';
    uint32_t whole = vol_att >> 1, idx = 11u;
    do { line[idx--] = (char)('0' + (whole % 10u)); whole /= 10u; } while (whole != 0u);
    if (vol_att != 0u) line[idx] = '-';
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_fmt_db(char *buf, uint32_t vol_att, uint32_t with_unit) {
    char *p = buf;
    if (vol_att != 0u) *p++ = '-';
    p = oui_put_uint(p, vol_att >> 1);
    *p++ = '.';
    *p++ = (vol_att & 1u) ? '5' : '0';
    if (with_unit) { *p++ = 'd'; *p++ = 'B'; }
    *p = '\0';
    return (uint32_t)(p - buf);
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_fmt_rate(char *buf, uint32_t playing, uint32_t rate, uint32_t compact) {
    char *p = buf;
    if (ST->hw_mute) {
        p[0] = 'M'; p[1] = 'U'; p[2] = 'T'; p[3] = 'E';
        if (!compact) { p[4] = 'D'; p += 5; } else p += 4;
    } else if (!playing) {
        p[0] = 'I'; p[1] = 'D'; p[2] = 'L'; p[3] = 'E'; p += 4;
    } else if (rate >= 0x2b1100u) {
        *p++ = 'D';
        if (!compact) { *p++ = 'S'; *p++ = 'D'; }
        p = oui_put_uint(p, rate / 44100u);
    } else {
        uint32_t khz = rate / 1000u;
        uint32_t dec = (rate % 1000u) / 100u;
        p = oui_put_uint(p, khz);
        if (dec != 0u && !compact) { *p++ = '.'; *p++ = (char)('0' + dec); }
        *p++ = 'k';
    }
    *p = '\0';
    return (uint32_t)(p - buf);
}

/* ---------- ES9038Q2M Audio Lab: Silicon THD Comp (Reg 13, 22..25) & Cap-Safe L/R Balance (Reg 15..16) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_apply_thd(uint8_t thd_idx) {
    uint32_t idx = (thd_idx <= 3u) ? thd_idx : 0u;
    /* Ensure ES9038Q2M Reg 13 bit 6 (thd_comp_bypass) == 0 so THD comp is active */
    uint8_t r13 = (uint8_t)(ESS_REG_SHADOW[13] & (uint8_t)~0x40u);
    ESS_REG_SHADOW[13] = r13;
    fw_ess_write_reg(13u, r13);

    uint16_t c2 = (uint16_t)SRO.thd_c2[idx];
    uint16_t c3 = (uint16_t)SRO.thd_c3[idx];
    uint8_t vals[4];
    vals[0] = (uint8_t)(c2 & 0xffu);
    vals[1] = (uint8_t)(c2 >> 8);
    vals[2] = (uint8_t)(c3 & 0xffu);
    vals[3] = (uint8_t)(c3 >> 8);
    for (uint32_t i = 0u; i < 4u; i++) {
        ESS_REG_SHADOW[22u + i] = vals[i];
        fw_ess_write_reg((uint8_t)(22u + i), vals[i]);
    }
}

__attribute__((section(".sec_code"), noinline))
static void oui_apply_bal(uint32_t master_att, int8_t bal) {
    if (master_att < ST->vol_floor) master_att = ST->vol_floor;
    if (master_att > 255u) master_att = 255u;
    uint32_t att_l = master_att, att_r = master_att;
    /* Cap-safe rule: ALWAYS attenuate opposite channel, NEVER boost above master_att / CAP! */
    if (bal < 0) {
        uint32_t d = (uint32_t)(-bal);
        att_r = (master_att + d > 255u) ? 255u : (master_att + d);
    } else if (bal > 0) {
        uint32_t d = (uint32_t)bal;
        att_l = (master_att + d > 255u) ? 255u : (master_att + d);
    }
    if (ESS_REG_SHADOW[15] != (uint8_t)att_l) {
        ESS_REG_SHADOW[15] = (uint8_t)att_l;
        fw_ess_write_reg(15u, (uint8_t)att_l);
    }
    if (ESS_REG_SHADOW[16] != (uint8_t)att_r) {
        ESS_REG_SHADOW[16] = (uint8_t)att_r;
        fw_ess_write_reg(16u, (uint8_t)att_r);
    }
}

/* ---------- Render All 6 Live OLED UI Themes (Option B Scaled Compact + DIAG HUD!) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_render_theme_fb(uint16_t fb[128], const ovs_t *ovs, uint8_t anim_tick,
                                uint32_t playing, uint32_t rate, uint32_t vol_att) {
    fb_clear(fb);

    char rstr[8];
    uint32_t thm = ovs->thm;

    if (thm == THM_CLASSC) {
        char db16[16];
        for (uint32_t i = 0u; i < 16u; i++) db16[i] = ' ';
        oui_put_db16(db16, vol_att);
        uint32_t rl = oui_fmt_rate(rstr, playing, rate, 0u);
        for (uint32_t i = 0u; i < rl; i++) db16[i] = rstr[i];
        fb_draw_str8(fb, 0u, db16, 16u);
        fb_vol_bar(fb, vol_att, 0u, 0u);
        return;
    }

    if (thm == THM_DIAG) {
        /* Live Hardware Telemetry HUD (4x5 micro telemetry + real ES9038Q2M I2C Reg 64 + 5x8 dB!) */
        uint8_t r64 = 0u;
        fw_ess_read_reg(64u, &r64);

        /* Top row (y=2..6): rate + live silicon lock (LCK/UNL) + prebuf ms */
        char top[16];
        char *p = top;
        uint32_t rl = oui_fmt_rate(p, playing, rate, 1u);
        p += rl;
        *p++ = ' ';
        if (r64 & 1u) { *p++ = 'L'; *p++ = 'C'; *p++ = 'K'; }
        else          { *p++ = 'U'; *p++ = 'N'; *p++ = 'L'; }
        *p++ = ' ';
        uint32_t ms = (uint32_t)SRO.buf[ST->fields[F_BUF] & 3u] >> 3;
        p = oui_put_uint(p, ms);
        *p++ = 'M'; *p = '\0';
        fb_draw_glyphs(fb, 2u, 2u, top, BMP_MICRO_4X5, 4u);

        /* Bottom row (y=9..13): Filter + THD preset + Stream restart count (Rxx) */
        char bot[16];
        p = bot;
        uint32_t fi = ST->fields[F_FLT]; if (fi > 6u) fi = 0u;
        const char *fp = &SRO.flt_mini[fi * 4u];
        *p++ = fp[0]; *p++ = fp[1]; *p++ = fp[2]; *p++ = fp[3]; *p++ = ' ';
        const char *tp = &SRO.thd_mini[(ovs->thd & 3u) * 3u];
        *p++ = tp[0]; *p++ = tp[1]; *p++ = tp[2]; *p++ = ' ';
        *p++ = 'R';
        p = oui_put_uint(p, ovs->stream_cnt);
        *p = '\0';
        fb_draw_glyphs(fb, 2u, 9u, bot, BMP_MICRO_4X5, 4u);

        /* Right: vertical divider + 5x8 dB + optional BAL indicator */
        fb[75] = 0x3ffcu;
        char dstr[10];
        uint32_t dl = oui_fmt_db(dstr, vol_att, 1u);
        uint32_t db_x = 126u - (dl * 6u - 1u);
        if (db_x < 78u) db_x = 78u;
        fb_draw_glyphs(fb, db_x, 3u, dstr, BMP_MED_5X8, 5u);
        if (ovs->bal != 0) {
            for (uint32_t x = 78u; x < 126u; x += 2u) fb[x] |= 0x4000u;
            int32_t bx = 102 + (int32_t)ovs->bal * 2;
            if (bx < 78) bx = 78;
            if (bx > 124) bx = 124;
            fb[bx] |= 0x6000u; fb[bx + 1] |= 0x6000u;
        }
        return;
    }

    if (thm == THM_BIGDB) {
        oui_fmt_rate(rstr, playing, rate, 1u);
        fb_draw_glyphs(fb, 2u, 2u, rstr, BMP_MICRO_4X5, 4u);

        char fstr[5];
        if (ST->vol_floor != 0u && vol_att <= ST->vol_floor) {
            fstr[0] = 'C'; fstr[1] = 'A'; fstr[2] = 'P'; fstr[3] = '!'; fstr[4] = '\0';
        } else {
            uint32_t fi = ST->fields[F_FLT];
            if (fi > 6u) fi = 0u;
            const char *fp = &SRO.flt_mini[fi * 4u];
            fstr[0] = fp[0]; fstr[1] = fp[1]; fstr[2] = fp[2]; fstr[3] = fp[3]; fstr[4] = '\0';
        }
        fb_draw_glyphs(fb, 2u, 9u, fstr, BMP_MICRO_4X5, 4u);
        fb[24] = 0x3ffcu;

        char dstr[8];
        uint32_t dn = oui_fmt_db(dstr, vol_att, 0u);
        uint32_t total_w = 0u;
        for (uint32_t i = 0u; i < dn; i++) {
            uint32_t cw = (dstr[i] == '-') ? 5u : ((dstr[i] == '.') ? 2u : 7u);
            total_w += cw + (i + 1u < dn ? 1u : 0u);
        }
        int32_t x = 112 - (int32_t)total_w;
        for (uint32_t i = 0u; i < dn; i++) {
            char c = dstr[i];
            if (c == '-') {
                for (int32_t k = 0; k < 5; k++) {
                    if (x + k >= 26 && x + k < 128) fb[x + k] |= 0x0180u;
                }
                x += 6;
            } else if (c == '.') {
                for (int32_t k = 0; k < 2; k++) {
                    if (x + k >= 26 && x + k < 128) fb[x + k] |= 0x3000u;
                }
                x += 3;
            } else {
                uint32_t di = (uint32_t)(c - '0');
                fb_blit16(fb, x, 2u, &BMP_BIG_DIGITS[di * 7u], 7u);
                x += 8;
            }
        }
        char db_lbl[3];
        db_lbl[0] = 'd'; db_lbl[1] = 'B'; db_lbl[2] = '\0';
        fb_draw_glyphs(fb, 115u, 6u, db_lbl, BMP_MED_5X8, 5u);
        return;
    }

    /* Compact sleek 5x8 right-aligned dB string (ends cleanly at x=126!) */
    char dstr[10];
    uint32_t dl = oui_fmt_db(dstr, vol_att, 1u);
    uint32_t db_x = 126u - (dl * 6u - 1u);
    fb_draw_glyphs(fb, db_x, 3u, dstr, BMP_MED_5X8, 5u);

    if (thm == THM_ICONS) {
        uint32_t x_rate = 14u;
        if (ST->hw_mute) {
            fb_blit16(fb, 2, 2u, BMP_MUTE_ICON, 9u);
            x_rate = 14u;
        } else {
            uint32_t x_flt = 2u;
            if (ST->fields[F_CAP] != 0u) {
                fb_blit16(fb, 2, 2u, BMP_CAP_SHIELD, 7u);
                x_flt = 11u;
            }
            uint32_t fi = ST->fields[F_FLT];
            if (fi > 6u) fi = 0u;
            fb_blit16(fb, (int32_t)x_flt, 3u, &BMP_FILT_CURVES[fi * 9u], 9u);
            x_rate = x_flt + 12u;
        }
        oui_fmt_rate(rstr, playing, rate, 0u);
        fb_draw_glyphs(fb, x_rate, 3u, rstr, BMP_MED_5X8, 5u);
        fb_vol_bar(fb, vol_att, 1u, 1u);
    } else if (thm == THM_CASSET) {
        uint32_t phase = (playing && !ST->hw_mute) ? ((uint32_t)anim_tick & 3u) : 0u;
        fb_blit16(fb, 2, 2u, &BMP_CASSETTE[phase * 20u], 20u);
        oui_fmt_rate(rstr, playing, rate, 0u);
        fb_draw_glyphs(fb, 25u, 3u, rstr, BMP_MED_5X8, 5u);
        fb_vol_bar(fb, vol_att, 0u, 1u);
    } else { /* THM_STARS */
        uint32_t rl = oui_fmt_rate(rstr, playing, rate, 0u);
        fb_draw_glyphs(fb, 2u, 3u, rstr, BMP_MED_5X8, 5u);
        int32_t sky_l = (int32_t)(2u + rl * 6u + 4u);
        int32_t sky_r = (int32_t)db_x - 5;
        int32_t span = sky_r - sky_l;
        if (span >= 12) {
            uint32_t tk = anim_tick;
            int32_t cx = sky_l + 3 + (int32_t)(tk % (uint32_t)(span - 5));
            fb_star4(fb, cx, 5, 1u);
            if (cx - 2 >= sky_l) fb_put_px(fb, cx - 2, 5);
            if (playing && cx - 3 >= sky_l) fb_put_px(fb, cx - 3, 5);
            int32_t s1x = sky_l + 2 + (int32_t)(((tk >> 2) * 3u) % (uint32_t)(span - 4));
            fb_star4(fb, s1x, 10, (tk & 4u) ? 1u : 0u);
            int32_t s2x = sky_r - 2 - (int32_t)(((tk >> 1) * 2u) % (uint32_t)(span - 4));
            fb_star4(fb, s2x, 3, ((tk + 2u) & 4u) ? 1u : 0u);
            int32_t s3x = sky_l + (int32_t)((span >> 1) + ((int32_t)((tk >> 3) & 3u) - 2));
            fb_put_px(fb, s3x, 8);
        }
        fb_vol_bar(fb, vol_att, 0u, 1u);
    }
}

__attribute__((section(".sec_code"), noinline))
static void oui_draw_theme(const ovs_t *ovs, uint32_t playing, uint32_t rate, uint32_t vol_att) {
    uint16_t fb[128];
    oui_render_theme_fb(fb, ovs, ovs->anim_tick, playing, rate, vol_att);
    oui_flush(fb);
}

__attribute__((section(".sec_code"), noinline))
static void oui_draw_theme_anim(const ovs_t *ovs, uint32_t playing, uint32_t rate, uint32_t vol_att) {
    uint16_t prev_fb[128];
    uint16_t cur_fb[128];
    oui_render_theme_fb(prev_fb, ovs, (uint8_t)(ovs->anim_tick - 1u), playing, rate, vol_att);
    oui_render_theme_fb(cur_fb, ovs, ovs->anim_tick, playing, rate, vol_att);
    oui_flush_diff(cur_fb, prev_fb);
}

/* ---------- Render All 6 Burn-In-Safe Dim Screensavers (3 Built-In + 3 CIN1 QSPI Cinemagraphs!) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_draw_saver(ovs_t *ovs) {
    if (ovs->scr >= SCR_CN_CMT && ovs->scr <= SCR_CN_NIR && ovs->cin_ok) {
        uint32_t slot = (uint32_t)(ovs->scr - SCR_CN_CMT);
        uint32_t nf = ovs->cin_nf[slot];
        if (nf != 0u) {
            uint32_t pg = (uint32_t)ovs->cin_pg[slot] + (uint32_t)ovs->cin_frame;
            ovs->cin_frame = (uint8_t)((ovs->cin_frame + 1u >= nf) ? 0u : (ovs->cin_frame + 1u));
            uint8_t raw[256];
            if (fw_nor_read_page(0u, CIN_NOR_ADDR + (pg << 8), 0u, raw) == 0u) {
                oui_flush_raw256(raw);
                return;
            }
        }
    }

    uint16_t fb[128];
    fb_clear(fb);

    uint32_t tk = ovs->anim_tick;
    int32_t max_x = (ovs->scr == SCR_BOUNCE) ? (128 - 53) : ((ovs->scr == SCR_PHOEBE) ? (128 - 44) : (128 - 47));
    if ((tk & 1u) == 0u) {
        ovs->sav_x += ovs->sav_dx;
        if (ovs->sav_x <= 1) { ovs->sav_x = 1; ovs->sav_dx = 1; ovs->sav_flash = 6u; }
        else if (ovs->sav_x >= max_x - 1) { ovs->sav_x = (int16_t)(max_x - 1); ovs->sav_dx = -1; ovs->sav_flash = 6u; }
    }
    if (ovs->sav_flash != 0u) ovs->sav_flash--;

    if (ovs->scr == SCR_PHOEBE) {
        uint32_t cyc = tk & 63u;
        uint32_t state = 0u;
        if (cyc == 24u || cyc == 27u) state = 1u;
        else if (cyc == 25u || cyc == 26u) state = 2u;
        else if (cyc >= 44u && cyc <= 58u) state = 3u;
        fb_blit16(fb, ovs->sav_x, 1u, &BMP_PHOEBE_EYES[state * 44u], 44u);
        int32_t ls = (ovs->sav_x >= 18) ? (ovs->sav_x - 12) : (ovs->sav_x + 56);
        int32_t rs = (ovs->sav_x <= 66) ? (ovs->sav_x + 54) : (ovs->sav_x - 24);
        fb_star4(fb, ls, 3,  (tk & 8u) ? 1u : 0u);
        fb_star4(fb, rs, 11, (tk & 8u) ? 0u : 1u);
    } else if (ovs->scr == SCR_BOUNCE) {
        int32_t px = ovs->sav_x;
        fb_blit16(fb, px + 3, 3u, BMP_DURZHARS, 47u);
        for (int32_t k = 1; k < 52; k++) {
            if (px + k >= 0 && px + k < 128) fb[px + k] |= 0x4002u;
        }
        if (px >= 0 && px < 128) fb[px] |= 0x3ffcu;
        if (px + 52 >= 0 && px + 52 < 128) fb[px + 52] |= 0x3ffcu;
        if (ovs->sav_flash != 0u) {
            int32_t fx = (ovs->sav_dx > 0) ? (px + 56) : (px - 6);
            fb_star4(fb, fx, 8, (ovs->sav_flash > 3u) ? 2u : 1u);
        }
    } else { /* SCR_STARLT (and fallback if CIN1 unavailable) */
        uint32_t y_bob = ((tk >> 4) & 1u) ? 3u : 2u;
        fb_blit16(fb, ovs->sav_x, y_bob, BMP_DURZHARS, 47u);
        for (uint32_t s = 0u; s < 4u; s++) {
            int32_t sx = (int32_t)((tk * (s + 1u) + s * 31u) & 127u);
            int32_t sy = (int32_t)((s * 5u + ((tk >> 3) & 3u)) % 14u) + 1;
            if (sx < ovs->sav_x - 3 || sx > ovs->sav_x + 50) {
                fb_star4(fb, sx, sy, ((tk + s * 3u) & 7u) < 3u ? 1u : 0u);
            }
        }
    }
    oui_flush(fb);
}

/* ---------- Safe Standalone IEM Test Signal Generator (FlexIO2 48 kHz Pure Sine) ---------- */
__attribute__((section(".sec_code"), noinline))
static int32_t oui_sine256(uint32_t ph32) {
    uint32_t idx = ph32 >> 24; /* 0..255 */
    uint32_t q = idx >> 6;
    uint32_t i = idx & 63u;
    if (q & 1u) i = 63u - i;
    int32_t v = SINE_Q64[i];
    return (q & 2u) ? -v : v;
}

__attribute__((section(".sec_code"), noinline))
static void oui_zero_dma(void) {
    volatile int32_t *p = I2S_DMA_BUF;
    for (uint32_t i = 0u; i < 16384u; i++) p[i] = 0;
}

__attribute__((section(".sec_code"), noinline))
static void oui_draw_tst_ui(uint32_t mode, uint32_t sub_val, uint32_t prog128) {
    char line[16];
    for (uint32_t i = 0u; i < 16u; i++) line[i] = ' ';
    if (mode == 0u) {
        if (sub_val == 0u) {
            /* "<<< LEFT  440Hz " */
            line[0] = '<'; line[1] = '<'; line[2] = '<';
            line[4] = 'L'; line[5] = 'E'; line[6] = 'F'; line[7] = 'T';
            line[10] = '4'; line[11] = '4'; line[12] = '0'; line[13] = 'H'; line[14] = 'z';
        } else {
            /* " 660Hz RIGHT >>>" */
            line[1] = '6'; line[2] = '6'; line[3] = '0'; line[4] = 'H'; line[5] = 'z';
            line[7] = 'R'; line[8] = 'I'; line[9] = 'G'; line[10] = 'H'; line[11] = 'T';
            line[13] = '>'; line[14] = '>'; line[15] = '>';
        }
    } else if (mode == 1u) {
        /* "IEM: 1.0kHz SINE" */
        line[0] = 'I'; line[1] = 'E'; line[2] = 'M'; line[3] = ':';
        line[5] = '1'; line[6] = '.'; line[7] = '0'; line[8] = 'k'; line[9] = 'H'; line[10] = 'z';
        line[12] = 'S'; line[13] = 'I'; line[14] = 'N'; line[15] = 'E';
    } else {
        /* "SWEEP:   1000 Hz" */
        line[0] = 'S'; line[1] = 'W'; line[2] = 'E'; line[3] = 'E'; line[4] = 'P'; line[5] = ':';
        char nb[8];
        char *end = oui_put_uint(nb, sub_val);
        uint32_t nlen = (uint32_t)(end - nb);
        uint32_t pos = (nlen <= 6u) ? (13u - nlen) : 7u;
        for (uint32_t i = 0u; i < nlen && pos + i < 13u; i++) line[pos + i] = nb[i];
        line[14] = 'H'; line[15] = 'z';
    }
    uint16_t fb[128];
    fb_clear(fb);
    fb_draw_str8(fb, 0u, line, 16u);
    if (prog128 > 0u) {
        for (uint32_t x = 0u; x < 128u; x++) {
            if (x < prog128) fb[x] |= 0xc000u;
            else if ((x & 1u) == 0u) fb[x] |= 0x8000u;
        }
    }
    oui_flush(fb);
}

__attribute__((section(".sec_code"), noinline))
static void oui_run_iem_test(const ovs_t *ovs) {
    /* Wait for menu button release first */
    while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);

    /* Never interrupt live USB audio! */
    if (FLEXIO2_SDEN != 0u) {
        oui_draw_str16_bar(SRO.popups[4], -1);
        fw_msleep(T_POPUP_MS);
        return;
    }

    uint8_t saved_r1 = ESS_REG_SHADOW[1];
    uint8_t saved_r10 = ESS_REG_SHADOW[10];
    uint32_t mclk = fw_get_mclk(48000u);

    fw_amp_mute(1u);
    fw_flexio_clk(mclk, 48000u, 1u);
    fw_ess_set_rate(mclk, 48000u);
    fw_flexio_clk(mclk, 48000u, 0u);
    oui_zero_dma();
    oui_apply_bal(ovs->cur_vol, ovs->bal);
    fw_i2s_start(48000u, (void *)0x20203b00u, 0x10000u, (void *)0);
    fw_msleep(15u);
    if (I2S_DMA_CB != 0u) return; /* Host USB started mid-init -> yield immediately! */
    fw_amp_mute(0u);

    uint32_t mode = 0u; /* 0=L/R ID, 1=1kHz Sine, 2=Log Sweep 40..16000 Hz */
    uint32_t wr_idx = (((DMA_TCD1_SADDR - 0x20203b00u) >> 3) + 256u) & 0x1fffu;
    uint32_t ph = 0u, sample_cnt = 0u;
    uint32_t last_ui = 0xffffffffu;
    /* Fixed-point log sweep state: freq_q8 starts at 40*256 = 10240 -> 16000*256 = 4096000 (~7.5s) */
    uint32_t freq_q8 = 40u << 8;

    for (;;) {
        if (I2S_DMA_CB != 0u) return; /* Seamless USB audio takeover */

        uint32_t g = GPIO1_DR & BTN_MASK;
        if (g != BTN_IDLE) {
            uint32_t is_up = ((g & BTN_VOL_UP) == 0u);
            while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);
            fw_msleep(20u);
            if (!is_up) break; /* Vol- exits cleanly! */
            mode = (mode >= 2u) ? 0u : (mode + 1u);
            sample_cnt = 0u;
            freq_q8 = 40u << 8;
            last_ui = 0xffffffffu;
            /* Re-anchor write pointer cleanly ahead of current DMA read cursor */
            wr_idx = (((DMA_TCD1_SADDR - 0x20203b00u) >> 3) + 256u) & 0x1fffu;
        }

        uint32_t rd_idx = ((DMA_TCD1_SADDR - 0x20203b00u) >> 3) & 0x1fffu;
        uint32_t ahead = (wr_idx - rd_idx) & 0x1fffu;
        if (ahead > 6144u) {
            wr_idx = (rd_idx + 256u) & 0x1fffu;
            ahead = 256u;
        }
        uint32_t need = (ahead < 2400u) ? (2400u - ahead) : 0u;

        while (need-- != 0u) {
            int32_t l = 0, r = 0;
            uint32_t inc = 0u;
            uint32_t gain = 128u; /* 0..128 -> -18 dBFS peak when multiplied by SINE_Q64 >> 10 */

            if (mode == 0u) {
                /* 1.2s per channel (57600 samples): 0..38400 tone (440Hz L / 660Hz R), 38400..57600 gap */
                uint32_t cyc = sample_cnt % 115200u;
                uint32_t ch = (cyc >= 57600u) ? 1u : 0u;
                uint32_t pos = cyc - (ch ? 57600u : 0u);
                if (pos < 38400u) {
                    /* 440/48000 * 2^32 = 39370534; 660/48000 * 2^32 = 59055800 */
                    inc = ch ? 59055800u : 39370534u;
                    if (pos < 256u) gain = pos >> 1;
                    else if (pos > 38144u) gain = (38400u - pos) >> 1;
                    ph += inc;
                    int32_t v = (oui_sine256(ph) * (int32_t)gain) >> 10;
                    if (ch == 0u) l = v; else r = v;
                }
            } else if (mode == 1u) {
                /* Pure 1000 Hz stereo sine: 1000/48000 * 2^32 = 89478485 */
                ph += 89478485u;
                if (sample_cnt < 256u) gain = sample_cnt >> 1;
                int32_t v = (oui_sine256(ph) * (int32_t)gain) >> 10;
                l = v; r = v;
            } else {
                /* Smooth exponential 40 -> 16000 Hz sweep over ~7.5s (360,000 samples) */
                if ((sample_cnt & 63u) == 0u) {
                    freq_q8 += (freq_q8 >> 10) + 1u;
                    if (freq_q8 > (16000u << 8)) { freq_q8 = 40u << 8; sample_cnt = 0u; }
                }
                /* inc = freq_hz * 89478 = (freq_q8 >> 8) * 89478 */
                inc = (freq_q8 >> 8) * 89478u;
                ph += inc;
                if (sample_cnt < 256u) gain = sample_cnt >> 1;
                int32_t v = (oui_sine256(ph) * (int32_t)gain) >> 10;
                l = v; r = v;
            }

            I2S_DMA_BUF[wr_idx << 1]        = l << 16;
            I2S_DMA_BUF[(wr_idx << 1) + 1u] = r << 16;
            wr_idx = (wr_idx + 1u) & 0x1fffu;
            sample_cnt++;
        }

        /* Update OLED readout cleanly without busy-redrawing */
        if (mode == 0u) {
            uint32_t ch = ((sample_cnt % 115200u) >= 57600u) ? 1u : 0u;
            if (last_ui != ch) { last_ui = ch; oui_draw_tst_ui(0u, ch, 0u); }
        } else if (mode == 1u) {
            if (last_ui != 1000u) { last_ui = 1000u; oui_draw_tst_ui(1u, 1000u, 0u); }
        } else {
            uint32_t hz = freq_q8 >> 8;
            if (last_ui == 0xffffffffu || (hz > last_ui ? hz - last_ui : last_ui - hz) >= 20u) {
                last_ui = hz;
                uint32_t prog = (sample_cnt >> 11);
                if (prog > 128u) prog = 128u;
                oui_draw_tst_ui(2u, hz, prog);
            }
        }
        fw_msleep(8u);
    }

    /* Clean anti-pop shutdown */
    fw_amp_mute(1u);
    fw_msleep(10u);
    fw_i2s_stop(48000u);
    oui_zero_dma();
    if (ESS_REG_SHADOW[1] != saved_r1) { ESS_REG_SHADOW[1] = saved_r1; fw_ess_write_reg(1u, saved_r1); }
    if (ESS_REG_SHADOW[10] != saved_r10) { ESS_REG_SHADOW[10] = saved_r10; fw_ess_write_reg(10u, saved_r10); }
}

/* ---------- Live 3-Page Hardware Diagnostics Inspector ([F] DGN: STATUS) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_run_diag_viewer(const ovs_t *ovs) {
    while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);
    uint32_t pg = 0u;
    uint32_t last_fr = USB1_FRINDEX & 0x3fffu;

    for (;;) {
        uint16_t fb[128];
        fb_clear(fb);
        char l1[26], l2[26];
        char *p;

        if (pg == 0u) {
            /* Page 1: Real ES9038Q2M I2C Reg 64 status + active rate + FlexIO2 DMA */
            uint8_t r64 = 0u;
            fw_ess_read_reg(64u, &r64);
            p = l1;
            *p++ = '1'; *p++ = ' '; *p++ = 'E'; *p++ = 'S'; *p++ = '9'; *p++ = '0'; *p++ = '3'; *p++ = '8'; *p++ = ' ';
            if (r64 & 1u) { *p++ = 'L'; *p++ = 'O'; *p++ = 'C'; *p++ = 'K'; }
            else          { *p++ = 'U'; *p++ = 'N'; *p++ = 'L'; *p++ = 'K'; }
            *p++ = ' ';
            if (r64 & 2u) { *p++ = 'A'; *p++ = 'M'; *p++ = 'U'; *p++ = 'T'; }
            else          { *p++ = 'L'; *p++ = 'I'; *p++ = 'V'; *p++ = 'E'; }
            *p = '\0';

            p = l2;
            *p++ = 'R'; *p++ = 'A'; *p++ = 'T'; *p++ = 'E'; *p++ = ' ';
            p += oui_fmt_rate(p, ovs->cur_playing, ovs->cur_rate, 0u);
            *p++ = ' '; *p++ = 'D'; *p++ = 'M'; *p++ = 'A'; *p++ = ' ';
            if (FLEXIO2_SDEN != 0u) { *p++ = 'O'; *p++ = 'N'; }
            else                    { *p++ = 'O'; *p++ = 'F'; *p++ = 'F'; }
            *p = '\0';
        } else if (pg == 1u) {
            /* Page 2: Uptime (MM.SS), Stream restarts, Prebuf ms, USB SOF active */
            uint32_t sec = ((TICK_MS - ovs->boot_tick) * 4u) / 5000u; /* 1.25x SysTick compensated */
            uint32_t mm = sec / 60u, ss = sec % 60u;
            uint32_t fr_now = USB1_FRINDEX & 0x3fffu;
            uint32_t sof_ok = (fr_now != last_fr) ? 1u : 0u;
            last_fr = fr_now;

            p = l1;
            *p++ = '2'; *p++ = ' '; *p++ = 'U'; *p++ = 'P'; *p++ = ' ';
            p = oui_put_uint(p, mm); *p++ = 'M';
            if (ss < 10u) *p++ = '0';
            p = oui_put_uint(p, ss); *p++ = 'S'; *p++ = ' ';
            *p++ = 'R'; *p++ = 'S'; *p++ = 'T'; *p++ = ' ';
            p = oui_put_uint(p, ovs->stream_cnt);
            *p = '\0';

            p = l2;
            *p++ = 'B'; *p++ = 'U'; *p++ = 'F'; *p++ = ' ';
            p = oui_put_uint(p, (uint32_t)SRO.buf[ST->fields[F_BUF] & 3u] >> 3);
            *p++ = 'M'; *p++ = 'S'; *p++ = ' '; *p++ = 'S'; *p++ = 'O'; *p++ = 'F'; *p++ = ' ';
            if (sof_ok) { *p++ = 'O'; *p++ = 'K'; }
            else        { *p++ = 'N'; *p++ = 'O'; }
            *p = '\0';
        } else {
            /* Page 3: Live L/R Reg 15/16 dB + THD + NOR wear slots (CFG / OVS / BOOT) */
            p = l1;
            *p++ = '3'; *p++ = ' '; *p++ = 'L';
            p += oui_fmt_db(p, ESS_REG_SHADOW[15], 0u);
            *p++ = ' '; *p++ = 'R';
            p += oui_fmt_db(p, ESS_REG_SHADOW[16], 0u);
            *p++ = ' ';
            const char *tp = &SRO.thd_mini[(ovs->thd & 3u) * 3u];
            *p++ = tp[0]; *p++ = tp[1]; *p++ = tp[2];
            *p = '\0';

            p = l2;
            *p++ = 'C'; p = oui_put_uint(p, ST->next_slot);
            *p++ = ' '; *p++ = 'V'; p = oui_put_uint(p, ovs->ovs_slot);
            *p++ = ' '; *p++ = 'B'; p = oui_put_uint(p, ovs->rot_cnt);
            *p = '\0';
        }

        fb_draw_glyphs(fb, 2u, 2u, l1, BMP_MICRO_4X5, 4u);
        fb_draw_glyphs(fb, 2u, 9u, l2, BMP_MICRO_4X5, 4u);
        oui_flush(fb);

        /* Poll buttons every 20 ms for 400 ms before refreshing live status */
        for (uint32_t w = 0u; w < 20u; w++) {
            uint32_t g = GPIO1_DR & BTN_MASK;
            if (g != BTN_IDLE) {
                uint32_t is_up = ((g & BTN_VOL_UP) == 0u);
                while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);
                fw_msleep(20u);
                if (!is_up) return; /* Vol- returns to menu */
                pg = (pg >= 2u) ? 0u : (pg + 1u);
                break;
            }
            fw_msleep(20u);
        }
    }
}

/* ---------- NOR Persistence for OVS (0x03c000) & Stage 6 Config (0x03e000) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_apply_ess(void) {
    ST->vol_floor = SRO.cap[ST->fields[F_CAP] & 3u];
    ST->prebuf_uf = SRO.buf[ST->fields[F_BUF] & 3u];

    uint8_t fi = ST->fields[F_FLT];
    if (fi > 6u) fi = 0u;
    uint8_t r7 = (uint8_t)((ESS_REG_SHADOW[7] & 0x1fu) | (uint8_t)(SRO.flt[fi] << 5));
    ESS_REG_SHADOW[7] = r7;
    fw_ess_write_reg(7u, r7);

    uint8_t r12 = (uint8_t)((ESS_REG_SHADOW[12] & 0x0fu) | (uint8_t)(SRO.dpll[ST->fields[F_DPLL] & 3u] << 4));
    ESS_REG_SHADOW[12] = r12;
    fw_ess_write_reg(12u, r12);
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_save_cfg(void) {
    if (!ST->dirty) return 0u;
    uint32_t rec[4];
    const volatile uint32_t *src = (const volatile uint32_t *)ST;
    rec[0] = CFG_MAGIC;
    rec[1] = (src[1] & 0xffffff00u) | CFG_VER;
    rec[2] = src[2];
    rec[3] = oui_crc12(rec);

    uint32_t slot = ST->next_slot;
    if (slot >= 256u) {
        if (fw_nor_erase_sec(0u, CFG_NOR_ADDR) != 0u) return 0u;
        slot = 0u;
    }
    if (fw_nor_program(0u, CFG_NOR_ADDR + (slot << 4), 0u, rec, 16u) == 0u) {
        ST->next_slot = (uint16_t)(slot + 1u);
        ST->dirty = 0u;
        return 1u;
    }
    return 0u;
}

__attribute__((section(".sec_code"), noinline))
static uint32_t oui_save_ovs(ovs_t *ovs, uint32_t force_wrap) {
    if (!ovs->dirty && !force_wrap) return 0u;
    uint32_t rec[4];
    rec[0] = OVS_MAGIC;
    rec[1] = 1u | ((uint32_t)ovs->thm << 8) | ((uint32_t)ovs->scr << 16) | ((uint32_t)ovs->spl << 24);
    rec[2] = (uint32_t)(ovs->thd & 3u) | ((uint32_t)(uint8_t)ovs->bal << 8);
    rec[3] = oui_crc12(rec);

    uint32_t slot = ovs->ovs_slot;
    if (slot >= 128u || force_wrap) {
        if (fw_nor_erase_sec(0u, OVS_NOR_ADDR) != 0u) return 0u;
        slot = 0u;
        ovs->rot_cnt = 0u;
    }
    if (fw_nor_program(0u, OVS_NOR_ADDR + (slot << 4), 0u, rec, 16u) == 0u) {
        ovs->ovs_slot = (uint16_t)(slot + 1u);
        ovs->dirty = 0u;
        return 1u;
    }
    return 0u;
}

__attribute__((section(".sec_code"), noinline))
static void oui_load_ovs(ovs_t *ovs) {
    ovs->thm = THM_ICONS;
    ovs->scr = SCR_STARLT;
    ovs->spl = 0u; /* AUTO */
    ovs->thd = 0u; /* CLEAN */
    ovs->bal = 0;  /* CENTER */
    ovs->dirty = 0u;
    ovs->ovs_slot = 0u;
    ovs->rot_cnt = 0u;
    ovs->auto_idx = 0u;
    ovs->anim_tick = 0u;
    ovs->stream_cnt = 0u;
    ovs->boot_tick = TICK_MS;
    ovs->cur_rate = 0u;
    ovs->cur_playing = 0u;
    ovs->cur_vol = (uint8_t)oui_master_vol();
    ovs->cin_ok = 0u;
    ovs->cin_frame = 0u;
    ovs->sav_x = 32;
    ovs->sav_dx = 1;
    ovs->sav_flash = 0u;

    uint32_t page[64];
    /* 1. Scan lower 2 KB (128 x 16B OVS1 records — 100% compatible with legacy rec[2]==0!) */
    uint32_t next = 0u;
    for (uint32_t off = 0u; off < 2048u; off += 256u) {
        if (fw_nor_read_page(0u, OVS_NOR_ADDR + off, 0u, page) != 0u) break;
        for (uint32_t s = 0u; s < 64u; s += 4u) {
            uint32_t *r = &page[s];
            if ((r[0] & r[1] & r[2] & r[3]) == 0xffffffffu) goto ovs_scan_done;
            next++;
            if (r[0] == OVS_MAGIC && (uint8_t)r[1] == 1u && r[3] == oui_crc12(r)) {
                uint8_t t = (uint8_t)(r[1] >> 8);
                uint8_t c = (uint8_t)(r[1] >> 16);
                uint8_t p = (uint8_t)(r[1] >> 24);
                uint8_t th = (uint8_t)(r[2] & 0xffu);
                int8_t  bl = (int8_t)((r[2] >> 8) & 0xffu);
                if (t <= 5u) ovs->thm = t;
                if (c <= 6u) ovs->scr = c;
                if (p <= 13u) ovs->spl = p;
                if (th <= 3u) ovs->thd = th;
                if (bl >= -12 && bl <= 12) ovs->bal = bl;
            }
        }
    }
ovs_scan_done:
    ovs->ovs_slot = (uint16_t)next;

    /* 2. Scan upper 2 KB (2,048 single-byte boot marks in 0x03c800..0x03cfff) */
    uint32_t cnt = 0u;
    const uint8_t *bp = (const uint8_t *)page;
    for (uint32_t off = 0u; off < 2048u; off += 256u) {
        if (fw_nor_read_page(0u, OVS_ROT_ADDR + off, 0u, page) != 0u) break;
        for (uint32_t i = 0u; i < 256u; i++) {
            if (bp[i] == 0xffu) goto rot_scan_done;
            cnt++;
        }
    }
rot_scan_done:
    ovs->rot_cnt = (uint16_t)cnt;

    /* 3. Cache CIN1 dim cinemagraph directory ONCE at boot (zero header reads during sleep!) */
    if (fw_nor_read_page(0u, CIN_NOR_ADDR, 0u, page) == 0u &&
        page[0] == CIN1_MAGIC && bp[4] >= 1u && bp[4] <= 3u) {
        for (uint32_t i = 0u; i < 3u; i++) {
            const uint8_t *e = &bp[16u + (i << 4)];
            ovs->cin_pg[i] = (uint16_t)(e[0] | ((uint16_t)e[1] << 8));
            ovs->cin_nf[i] = (uint16_t)e[2];
        }
        ovs->cin_ok = 1u;
    }
}

/* ---------- 12-Splash Gallery Player ("SPG2" / legacy "SPG1" @ 0x01e000, fallback 0x03d000) ---------- */
__attribute__((section(".sec_code"), noinline))
static void oui_play_splash(ovs_t *ovs, uint32_t is_boot) {
    if (ovs->spl == 13u) return; /* OFF */

    uint8_t dir[256];
    uint8_t frame[256];
    if (fw_nor_read_page(0u, SPG_NOR_ADDR, 0u, dir) == 0u) {
        uint32_t magic = *(uint32_t *)dir;
        uint32_t nspl = dir[4];
        if ((magic == SPG2_MAGIC && nspl >= 1u && nspl <= 15u) ||
            (magic == SPG1_MAGIC && nspl >= 1u && nspl <= 7u)) {
            uint32_t idx;
            if (ovs->spl == 0u) {
                if (is_boot) {
                    idx = (uint32_t)ovs->rot_cnt % nspl;
                    ovs->auto_idx = (uint8_t)idx;
                    if (ovs->rot_cnt >= 2048u) oui_save_ovs(ovs, 1u);
                    uint8_t zero = 0u;
                    if (fw_nor_program(0u, OVS_ROT_ADDR + ovs->rot_cnt, 0u, &zero, 1u) == 0u) {
                        ovs->rot_cnt++;
                    }
                } else {
                    idx = ovs->auto_idx % nspl;
                    ovs->auto_idx = (uint8_t)((idx + 1u) % nspl);
                }
            } else {
                idx = (uint32_t)(ovs->spl - 1u);
                if (idx >= nspl) idx = 0u;
            }

            uint32_t first_pg, nframes, del_off;
            const uint8_t *ent;
            if (magic == SPG2_MAGIC) {
                if (idx < 7u) {
                    ent = &dir[16u + (idx << 5)];
                } else {
                    if (fw_nor_read_page(0u, SPG_NOR_ADDR + 256u, 0u, dir) != 0u) return;
                    ent = &dir[(idx - 7u) << 5];
                }
                first_pg = (uint32_t)ent[0] | ((uint32_t)ent[1] << 8);
                nframes  = ent[2];
                del_off  = 9u;
                if (nframes > 22u) nframes = 22u;
            } else {
                ent      = &dir[16u + (idx << 5)];
                first_pg = ent[0];
                nframes  = ent[1];
                del_off  = 8u;
                if (nframes > 24u) nframes = 24u;
            }

            for (uint32_t f = 0u; f < nframes; f++) {
                if (!is_boot && (GPIO1_DR & BTN_MASK) != BTN_IDLE) break;
                if (fw_nor_read_page(0u, SPG_NOR_ADDR + ((first_pg + f) << 8), 0u, frame) != 0u) break;
                oui_flush_raw256(frame);
                uint32_t dms = (uint32_t)ent[del_off + f] << 4;
                if (is_boot) {
                    if (dms != 0u) fw_msleep(dms);
                } else {
                    while (dms != 0u) {
                        if ((GPIO1_DR & BTN_MASK) != BTN_IDLE) goto prev_done;
                        uint32_t sl = (dms > 20u) ? 20u : dms;
                        fw_msleep(sl);
                        dms -= sl;
                    }
                }
            }
prev_done:
            if (!is_boot) {
                while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);
                fw_msleep(25u);
            }
            return;
        }
    }

    /* Fallback to 0x03d000 SPL1 if SPG2/SPG1 gallery isn't present */
    if (fw_nor_read_page(0u, SPL_NOR_ADDR, 0u, dir) != 0u) return;
    uint32_t n = dir[4];
    if (*(uint32_t *)dir != SPL_MAGIC || n > 15u) return;
    for (uint32_t f = 0u; f < n; f++) {
        if (fw_nor_read_page(0u, SPL_NOR_ADDR + ((f + 1u) << 8), 0u, frame) != 0u) return;
        oui_flush_raw256(frame);
        uint32_t d = dir[5u + f];
        if (d != 0u) fw_msleep(d << 4);
    }
}

/* ---------- 17-Item Persistent OLED Studio Pro Menu ([1]..[9], [A]..[F], [M], [0]) ---------- */
__attribute__((section(".sec_code"), noinline))
static uint32_t oui_menu_handle(ovs_t *ovs, uint32_t ev) {
    if (!ST->menu_open && ev != MENU_EV_ENTER) return 0u;
    uint32_t it = ST->menu_item;
    if (ev == MENU_EV_ENTER) {
        ST->menu_open = 1u;
        it = 0u;
    } else if (ev == MENU_EV_NEXT) {
        it = (it == MI_EXT) ? 0u : (it + 1u);
    } else if (ev == MENU_EV_CHANGE && it < MI_EXT) {
        if (it <= MI_DPL || (it >= MI_BUF && it <= MI_ROT)) {
            uint32_t fi = (it <= MI_DPL) ? it : (it - 2u); /* maps to ST->fields[0..6] */
            uint8_t v = (uint8_t)(ST->fields[fi] + 1u);
            if (v > SRO.maxv[fi]) v = 0u;
            ST->fields[fi] = v;
            ST->dirty = 1u;
            if (fi < 4u) {
                oui_apply_ess();
                uint8_t fl = ST->vol_floor;
                if (fi == F_CAP && ovs->cur_vol < fl) {
                    ovs->cur_vol = fl;
                    oui_apply_bal(fl, ovs->bal);
                }
            } else if (fi == F_BRT) {
                oui_apply_brt();
            }
        } else if (it == MI_THD) {
            ovs->thd = (ovs->thd >= 3u) ? 0u : (uint8_t)(ovs->thd + 1u);
            oui_apply_thd(ovs->thd);
            ovs->dirty = 1u;
        } else if (it == MI_BAL) {
            /* Cycle 0 -> +1..+12 (R0.5..R6.0) -> -12..-1 (L6.0..L0.5) -> 0 */
            int32_t b = (int32_t)ovs->bal + 1;
            if (b > 12) b = -12;
            ovs->bal = (int8_t)b;
            oui_apply_bal(ovs->cur_vol, ovs->bal);
            ovs->dirty = 1u;
        } else if (it == MI_THM) {
            ovs->thm = (ovs->thm >= 5u) ? 0u : (uint8_t)(ovs->thm + 1u);
            ovs->dirty = 1u;
        } else if (it == MI_SCR) {
            uint8_t mx = ovs->cin_ok ? 6u : 3u;
            ovs->scr = (ovs->scr >= mx) ? 0u : (uint8_t)(ovs->scr + 1u);
            ovs->cin_frame = 0u;
            ovs->dirty = 1u;
        } else if (it == MI_SPL) {
            ovs->spl = (ovs->spl >= 13u) ? 0u : (uint8_t)(ovs->spl + 1u);
            ovs->dirty = 1u;
        } else if (it == MI_PRV) {
            oui_play_splash(ovs, 0u);
        } else if (it == MI_TST) {
            oui_run_iem_test(ovs);
        } else if (it == MI_DGN) {
            oui_run_diag_viewer(ovs);
        } else { /* MI_MUT */
            uint8_t m = (uint8_t)(ST->hw_mute ^ 1u);
            ST->hw_mute = m;
            fw_ess_mute(0u, (uint8_t)(m | USB_HOST_MUTE));
        }
    } else {
        /* [0] EXT: & SAVE or 1.5s Hold Vol+ exit */
        ST->menu_open = 0u;
        uint32_t saved = oui_save_cfg() | oui_save_ovs(ovs, 0u);
        if (saved) { oui_draw_str16_bar(SRO.popups[3], -1); return 2u; }
        return 1u;
    }
    ST->menu_item = (uint8_t)it;

    char line[16];
    char tag;
    if (it == MI_EXT) tag = '0';
    else if (it == MI_MUT) tag = 'M';
    else if (it < 9u) tag = (char)('1' + it);
    else tag = (char)('A' + (it - 9u));

    const char *pr = &SRO.menu_pref[it * 3u];
    line[0] = '['; line[1] = tag; line[2] = ']'; line[3] = ' ';
    line[4] = pr[0]; line[5] = pr[1]; line[6] = pr[2];
    line[7] = ':'; line[8] = ' ';
    line[15] = ' ';

    if (it == MI_BAL && ovs->bal != 0) {
        uint32_t mag = (uint32_t)(ovs->bal < 0 ? -ovs->bal : ovs->bal);
        line[9]  = (ovs->bal < 0) ? 'L' : 'R';
        line[10] = (char)('0' + (mag >> 1));
        line[11] = '.';
        line[12] = (mag & 1u) ? '5' : '0';
        line[13] = 'd';
        line[14] = 'B';
    } else {
        uint32_t sub = 0u;
        if (it <= MI_DPL) sub = ST->fields[it];
        else if (it >= MI_BUF && it <= MI_ROT) sub = ST->fields[it - 2u];
        else if (it == MI_THD) sub = ovs->thd;
        else if (it == MI_THM) sub = ovs->thm;
        else if (it == MI_SCR) sub = ovs->scr;
        else if (it == MI_SPL) sub = ovs->spl;
        else if (it == MI_MUT) sub = ST->hw_mute;
        const char *va = &SRO.menu_vals[(uint32_t)(SRO.menu_base[it] + sub) * 6u];
        for (uint32_t i = 0u; i < 6u; i++) line[9u + i] = va[i];
    }
    oui_draw_str16_bar(line, -1);
    return 0u;
}

/* ---------- Main Resident OLED Studio Pro Thread Loop (@ exact 0x0001b000!) ---------- */
__attribute__((section(".sec_entry"), noinline))
uint32_t oui_lcd_thread(uint32_t arg) {
    (void)arg;
    uint32_t q_hdr[8];
    uint32_t q_buf[64];
    uint32_t msg[4];
    ovs_t ovs;

    fw_queue_init(q_hdr, q_buf, 16u);
    oui_load_ovs(&ovs);
    oui_apply_thd(ovs.thd);
    oui_apply_bal(ovs.cur_vol, ovs.bal);
    fw_oled_init();
    OLED_LAST_HASH = 0u;
    oui_apply_brt();
    oui_play_splash(&ovs, 1u);
    fw_set_pcm_led(1u);
    fw_oled_clear(1u);
    OLED_LAST_HASH = 0u;

    uint32_t oled_st = OLED_ACTIVE, playing = 0u, rate = 0u, popup_on = 0u;
    uint32_t vol_att = ovs.cur_vol;
    uint32_t popup_tick = 0u, act_tick = TICK_MS, sav_tick = 0u;
    oui_draw_theme(&ovs, playing, rate, vol_att);

    for (;;) {
        uint32_t timeout = 0xffffffffu;
        uint32_t now = TICK_MS;

        if (!ST->menu_open) {
            if (oled_st == OLED_ACTIVE) {
                if (popup_on) {
                    uint32_t el = now - popup_tick;
                    if (el >= T_POPUP_MS) {
                        popup_on = 0u;
                        vol_att = oui_master_vol();
                        ovs.cur_vol = (uint8_t)vol_att;
                        oui_draw_theme(&ovs, playing, rate, vol_att);
                        now = TICK_MS;
                    } else {
                        timeout = T_POPUP_MS - el;
                    }
                }
                if (!popup_on) {
                    uint32_t slp = (uint32_t)SRO.slp[ST->fields[F_SLP]] * 1000u;
                    if (slp != 0u) {
                        uint32_t el = now - act_tick;
                        if (el >= slp) {
                            /* Audio-Pure rule: while music is playing, sleep straight to OLED_OFF
                             * (0 LPI2C3 traffic, 0 charge-pump switching noise, 0 burn-in).
                             * Animated screensavers run smoothly whenever IDLE / paused. */
                            if (ovs.scr == SCR_BLANK || playing != 0u) {
                                oled_st = OLED_OFF;
                                oui_oled_power(0u);
                            } else {
                                oled_st = OLED_SAVER;
                                sav_tick = now;
                                oui_set_contrast(SAVER_CONTRAST);
                                oui_draw_saver(&ovs);
                            }
                            continue;
                        }
                        timeout = slp - el;
                    }
                    if ((ovs.thm == THM_CASSET && playing && !ST->hw_mute) || ovs.thm == THM_STARS) {
                        if (timeout > T_ANIM_MS) timeout = T_ANIM_MS;
                    } else if (ovs.thm == THM_DIAG) {
                        if (timeout > T_DIAG_MS) timeout = T_DIAG_MS;
                    }
                }
            } else if (oled_st == OLED_SAVER) {
                uint32_t el = now - sav_tick;
                if (el >= T_DEEP_SLP_MS) {
                    oled_st = OLED_OFF;
                    oui_oled_power(0u);
                    continue;
                }
                timeout = T_SAVER_MS;
            }
        }

        if (fw_queue_recv(msg, timeout) != 0u) {
            if (!ST->menu_open && !popup_on) {
                ovs.anim_tick++;
                if (oled_st == OLED_ACTIVE) {
                    if ((ovs.thm == THM_CASSET && playing && !ST->hw_mute) || ovs.thm == THM_STARS) {
                        oui_draw_theme_anim(&ovs, playing, rate, vol_att);
                    } else if (ovs.thm == THM_DIAG) {
                        oui_draw_theme(&ovs, playing, rate, vol_att);
                    }
                } else if (oled_st == OLED_SAVER && !playing) {
                    oui_draw_saver(&ovs);
                }
            }
            continue;
        }

        uint32_t id  = msg[1];
        uint32_t val = msg[2];
        if (id == 0u) { oui_oled_power(0u); return 0u; }
        if (id < 2u || id > 6u) continue;

        /* Same-rate internal stream restart (e.g. USB msg #3 recovery):
         * count it silently in stream_cnt without waking a sleeping OLED
         * or restarting the wake/I2C feedback loop! */
        if (id == 4u && playing != 0u && val == rate) {
            if (ovs.stream_cnt < 999u) ovs.stream_cnt++;
            if (oled_st == OLED_ACTIVE && !ST->menu_open && !popup_on) {
                oui_draw_theme(&ovs, playing, rate, vol_att);
            }
            continue;
        }

        uint32_t woke = 0u;
        if (oled_st != OLED_ACTIVE) {
            if (oled_st == OLED_OFF) oui_oled_power(1u);
            oui_apply_brt();
            oled_st = OLED_ACTIVE;
            woke = 1u;
        }

        if (id == 6u) {
            popup_on = 0u;
            uint32_t res = oui_menu_handle(&ovs, val);
            act_tick = TICK_MS;
            if (res == 2u) {
                popup_on = 1u; popup_tick = act_tick;
            } else if (res == 1u) {
                vol_att = ovs.cur_vol;
                oui_draw_theme(&ovs, playing, rate, vol_att);
            }
        } else if (id == 5u) {
            if (!ST->menu_open) {
                popup_on = 1u; popup_tick = TICK_MS; act_tick = popup_tick;
                oui_draw_str16_bar(SRO.popups[(val == 0x08u) ? 1u : ((val == 0x10u) ? 2u : 0u)], -1);
            }
        } else {
            uint32_t redraw = 1u;
            if (id == 2u) {
                playing = 0u; ovs.cur_playing = 0u;
                fw_set_pcm_led(1u);
            } else if (id == 4u) {
                if (ovs.stream_cnt < 999u) ovs.stream_cnt++;
                playing = 1u; rate = val;
                ovs.cur_playing = 1u; ovs.cur_rate = val;
                fw_set_pcm_led((rate < 0x2b1100u) ? 1u : 0u);
            } else {
                if (val > 255u) val = 255u;
                if (val < ST->vol_floor) val = ST->vol_floor;
                redraw = (val != vol_att || woke || popup_on);
                vol_att = val;
                ovs.cur_vol = (uint8_t)val;
                /* Re-apply cap-safe L/R balance on every master volume update! */
                if (ovs.bal != 0) oui_apply_bal(vol_att, ovs.bal);
                if (redraw && !ST->menu_open) popup_on = 0u;
            }
            if (redraw && !ST->menu_open) {
                act_tick = TICK_MS;
                if (!popup_on) oui_draw_theme(&ovs, playing, rate, vol_att);
            }
        }
    }
}

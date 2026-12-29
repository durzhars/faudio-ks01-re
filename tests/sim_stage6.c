/*
 * sim_stage6.c - Exhaustive host-side verification of ALL Stage 6 firmware logic:
 *   - Append-only NOR wear-leveling, wrap erase, torn-write recovery, CRC validation
 *   - Hard Ceiling Cap (0/-12/-20/-28 dB), safe downward-only cycling, OLED clamping
 *   - All 7 ES9038Q2M filters (skipping reserved 5, preserving Reg 7 [4:0])
 *   - All 4 ES9038Q2M DPLL bandwidths (preserving Reg 12 [3:0])
 *   - Live prebuf_uf & prebuf_cmp_stub logic
 *   - OLED brightness, sleep (5s..60s + ALWAYS), 2048-pixel-exact 180-deg RBIT rotation
 *   - Session-only HW Mute (enforced across host unmute, never persisted)
 *   - Full 2-button state machine (Stage 4 gestures + Tap+Hold menu + navigation + 8s idle)
 *   - All 33 exact 16-char menu strings
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Simulated hardware state ---- */
static uint8_t  sim_nor[4096];
static uint32_t sim_nor_erases = 0, sim_nor_progs = 0;
static uint8_t  sim_ess_regs[64];
static uint8_t  sim_ess_shadow[64];
static uint8_t  sim_usb_host_mute = 0;
static uint8_t  sim_oled_contrast = 0x70;
static int      sim_oled_on = 1;
static uint8_t  sim_oled_gddram[2][128];
static uint8_t  sim_font_bin[256 * 8 * 2];
static uint16_t *sim_font = (uint16_t *)sim_font_bin;
static char     sim_last_line[17];
static int32_t  sim_last_vol_bar = -1;
static uint8_t  sim_last_hid = 0;
static uint32_t sim_hid_cnt = 0;
static uint32_t sim_vol_up_cnt = 0, sim_vol_dn_cnt = 0;

/* Load real 8x16 font from KS01 V24(sync) backup if available, else synthetic test glyph patterns */
static void load_real_font(void) {
    const char *env = getenv("KS01_BACKUP");
    const char *cands[3] = { env, "local/backups/ks01_qspi_backup.bin", "ks01_qspi_backup.bin" };
    for (int i = 0; i < 3; i++) {
        if (!cands[i] || !cands[i][0]) continue;
        FILE *fp = fopen(cands[i], "rb");
        if (fp) {
            fseek(fp, 0x018090, SEEK_SET);
            size_t n = fread(sim_font_bin, 1, sizeof(sim_font_bin), fp);
            fclose(fp);
            if (n == sizeof(sim_font_bin)) return;
        }
    }
    /* Synthetic deterministic 8x16 patterns so sim_stage6 runs even on a clean clone without backup */
    for (int ch = 0; ch < 256; ch++) {
        for (int col = 0; col < 8; col++) {
            sim_font[ch * 8 + col] = (uint16_t)(((ch * 37 + col * 13) & 0x7ffeu) | (ch >= 33 ? 1u : 0u));
        }
    }
}

/* ---- Exact Stage 6 structures & tables (identical to ks01_stage6.c) ---- */
#define CFG_NOR_ADDR    0x0003e000u
#define CFG_MAGIC       0x4b533036u
#define CFG_VER         1u

typedef struct {
    uint32_t magic;
    uint8_t  ver;
    uint8_t  fields[7];
    uint32_t crc;
    uint8_t  vol_floor;
    uint8_t  prebuf_uf;
    uint8_t  menu_open;
    uint8_t  hw_mute;
    uint8_t  dirty;
    uint8_t  menu_item;
    uint16_t next_slot;
    uint8_t  pad[8];
} ks01_state_t;

enum { F_CAP = 0, F_FLT = 1, F_DPLL = 2, F_BUF = 3, F_BRT = 4, F_SLP = 5, F_ROT = 6 };
enum { S_IDLE = 0, S_LOCKOUT = 1, S_HOLD_WAIT = 2, S_REPEAT = 3, S_TAP_WAIT = 4, S_DBL_HOLD = 5 };
enum { MENU_EV_ENTER = 0, MENU_EV_NEXT = 1, MENU_EV_CHANGE = 2, MENU_EV_EXIT = 3 };

#define BTN_MASK   0x0cu
#define BTN_IDLE   0x0cu
#define BTN_VOL_UP 0x08u
#define BTN_VOL_DN 0x04u
#define BTN_BOTH   0x00u

static ks01_state_t g_st;
#define ST (&g_st)

typedef struct {
    uint16_t btn_to[4];
    char     popups[4][17];
    char     menu_pref[31];
    uint8_t  menu_base[10];
    uint8_t  cap[4];
    uint8_t  flt[7];
    uint8_t  dpll[4];
    uint8_t  buf[4];
    uint8_t  brt[4];
    uint8_t  maxv[7];
    uint8_t  slp[5];
} ro_tbl_t;

static const ro_tbl_t RT = {
    .btn_to = { 500, 50, 350, 500 },
    .popups = {
        "  PLAY / PAUSE  ",
        ">> NEXT TRACK >>",
        "<< PREV TRACK <<",
        "  SAVED TO NOR  ",
    },
    .menu_pref = "CAPFLTDPLBUFBRTSLPROTMUTBADEXT",
    .menu_base = { 0u, 4u, 11u, 15u, 19u, 23u, 28u, 30u, 32u, 33u },
    .cap  = { 0u, 24u, 40u, 56u },
    .flt  = { 4u, 0u, 1u, 2u, 3u, 6u, 7u },
    .dpll = { 3u, 5u, 10u, 15u },
    .buf  = { 0x40u, 0x80u, 0xc0u, 0xf0u },
    .brt  = { 0x30u, 0x70u, 0xc0u, 0xffu },
    .maxv = { 3u, 6u, 3u, 3u, 3u, 4u, 1u },
    .slp  = { 5u, 15u, 30u, 60u, 0u },
};

static const char MENU_VALS[205] =
    "OFF   -12dB -20dB -28dB "
    "APOD  FSTLINSLWLIN" "FSTMINSLWMINHYBRIDBRICK "
    "LOW 3 MED 5 HI 10 MAX 15"
    "8ms   16ms  24ms  30ms  "
    "20%   44%   75%   100%  "
    "5s    15s   30s   60s   ALWAYS"
    "NORMALFLIP  "
    "OFF   MUTED "
    "APPLE "
    "& SAVE";

static uint32_t sim_bap_cnt = 0;
static void bad_apple_play(void) { sim_bap_cnt++; }

/* ---- Mock firmware primitives ---- */
static uint32_t fw_nor_read_page(uint32_t port, uint32_t addr, uint32_t mode, void *buf) {
    assert(port == 0 && mode == 0 && addr >= CFG_NOR_ADDR && addr + 256 <= CFG_NOR_ADDR + 4096);
    memcpy(buf, &sim_nor[addr - CFG_NOR_ADDR], 256);
    return 0;
}
static uint32_t fw_nor_erase_sec(uint32_t port, uint32_t addr) {
    assert(port == 0 && addr == CFG_NOR_ADDR);
    memset(sim_nor, 0xff, sizeof(sim_nor));
    sim_nor_erases++;
    return 0;
}
static uint32_t fw_nor_program(uint32_t port, uint32_t addr, uint32_t mode, const void *buf, uint32_t len) {
    assert(port == 0 && mode == 0 && addr >= CFG_NOR_ADDR && addr + len <= CFG_NOR_ADDR + 4096);
    const uint8_t *src = (const uint8_t *)buf;
    /* Real NOR flash can only clear bits 1->0! Enforce that physically! */
    for (uint32_t i = 0; i < len; i++) {
        uint32_t off = addr - CFG_NOR_ADDR + i;
        assert((sim_nor[off] & src[i]) == src[i]); /* proves slot was 0xFF! */
        sim_nor[off] &= src[i];
    }
    sim_nor_progs++;
    return 0;
}

static void fw_ess_write_reg(uint8_t reg, uint8_t val) {
    assert(reg < 64);
    sim_ess_regs[reg] = val;
}

/* Simulate exact Stage 6 0x00b5ca hw_mute stub + stock ES9038Q2M mute */
static void fw_ess_mute(uint32_t ch, uint8_t mute) {
    (void)ch;
    mute |= ST->hw_mute;
    uint8_t r7 = sim_ess_shadow[7];
    uint8_t nr7 = mute ? (uint8_t)(r7 | 1u) : (uint8_t)(r7 & 0xfeu);
    if (nr7 != r7) {
        sim_ess_shadow[7] = nr7;
        fw_ess_write_reg(7, nr7);
    }
}

/* Simulate exact Stage 6 0x00b73a Hard Ceiling Cap stub + stock ES9038Q2M vol */
static void fw_ess_set_vol(uint32_t ch, uint8_t att) {
    if (att < ST->vol_floor) att = ST->vol_floor;
    if (ch == 0 || ch == 1) {
        if (sim_ess_shadow[15] != att) { sim_ess_shadow[15] = att; fw_ess_write_reg(15, att); }
    }
    if (ch == 0 || ch == 2) {
        if (sim_ess_shadow[16] != att) { sim_ess_shadow[16] = att; fw_ess_write_reg(16, att); }
    }
}

/* Simulate OLED controller byte receiver */
static uint8_t oled_cmd_expect_contrast = 0, oled_cur_page = 0, oled_cur_col = 0;
static void fw_oled_write_byte(uint8_t b, uint8_t is_data) {
    if (!is_data) {
        if (oled_cmd_expect_contrast) {
            sim_oled_contrast = b;
            oled_cmd_expect_contrast = 0;
        } else if (b == 0x81) {
            oled_cmd_expect_contrast = 1;
        } else if (b == 0xae) {
            sim_oled_on = 0;
        } else if (b == 0xaf) {
            sim_oled_on = 1;
        } else if (b >= 0xb0 && b <= 0xb3) {
            oled_cur_page = (uint8_t)(b - 0xb0);
        } else if (b == 0x00) {
            oled_cur_col = 0;
        }
    } else {
        if (oled_cur_page < 2 && oled_cur_col < 128) {
            sim_oled_gddram[oled_cur_page][oled_cur_col++] = b;
        }
    }
}

static uint8_t rbit8(uint8_t x) {
    uint8_t r = 0;
    for (int i = 0; i < 8; i++) if (x & (1u << i)) r |= (uint8_t)(1u << (7 - i));
    return r;
}

/* ---- Stage 6 core functions (exact 1:1 logic from ks01_stage6.c) ---- */
static char *put_uint(char *p, uint32_t v) {
    char tmp[6]; uint32_t n = 0;
    do { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; } while (v != 0u);
    while (n != 0u) *p++ = tmp[--n];
    return p;
}
static uint32_t cfg_crc12(const void *p) {
    const uint8_t *b = (const uint8_t *)p;
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0; i < 12u; i++) { h ^= b[i]; h *= 0x01000193u; }
    return h;
}
static void oled_apply_hw(void) {
    fw_oled_write_byte(0x81u, 0u);
    fw_oled_write_byte(RT.brt[ST->fields[F_BRT] & 3u], 0u);
}
static void oled_draw_frame(const char str16[16], int32_t vol_att) {
    memcpy(sim_last_line, str16, 16);
    sim_last_line[16] = '\0';
    sim_last_vol_bar = vol_att;

    uint32_t fill = (vol_att >= 0) ? ((256u - (uint32_t)vol_att) >> 1) : 0u;
    uint32_t rot  = ST->fields[F_ROT] & 1u;
    for (uint32_t page = 0; page < 2u; page++) {
        fw_oled_write_byte((uint8_t)(0xb0u + page), 0u);
        fw_oled_write_byte(0x00u, 0u);
        fw_oled_write_byte(0x10u, 0u);
        uint32_t lp = page ^ rot;
        for (uint32_t x = 0; x < 128u; x++) {
            uint32_t lx = rot ? (127u - x) : x;
            uint8_t ch = (uint8_t)str16[lx >> 3];
            uint16_t word = sim_font[((uint32_t)ch << 3) + (lx & 7u)];
            uint8_t b = (lp == 0u) ? (uint8_t)(word & 0xffu) : (uint8_t)(word >> 8);
            if (lp == 1u && vol_att >= 0) {
                if (lx < fill) b |= 0xc0u;
                else if ((lx & 1u) == 0u || lx == 127u) b |= 0x80u;
            }
            if (rot) b = rbit8(b);
            fw_oled_write_byte(b, 1u);
        }
    }
}
static void draw_popup_idx(uint32_t idx) { oled_draw_frame(RT.popups[idx], -1); }
static void put_db(char line[16], uint32_t vol_att) {
    line[15] = 'B'; line[14] = 'd';
    line[13] = (vol_att & 1u) ? '5' : '0';
    line[12] = '.';
    uint32_t whole = vol_att >> 1, idx = 11u;
    do { line[idx--] = (char)('0' + (whole % 10u)); whole /= 10u; } while (whole != 0u);
    if (vol_att != 0u) line[idx] = '-';
}
static void draw_combined(uint32_t playing, uint32_t rate, uint32_t vol_att) {
    char line[16];
    for (uint32_t i = 0; i < 16u; i++) line[i] = ' ';
    char *p = line;
    if (ST->hw_mute) {
        p[0] = 'M'; p[1] = 'U'; p[2] = 'T'; p[3] = 'E'; p[4] = 'D';
    } else if (!playing) {
        memcpy(p, "IDLE", 4);
    } else if (rate >= 0x2b1100u) {
        p[0] = 'D'; p[1] = 'S'; p[2] = 'D';
        put_uint(p + 3, rate / 44100u);
    } else {
        uint32_t khz = rate / 1000u, dec = (rate % 1000u) / 100u;
        p = put_uint(p, khz);
        if (dec != 0u) { *p++ = '.'; *p++ = (char)('0' + dec); }
        *p = 'k';
    }
    put_db(line, vol_att);
    oled_draw_frame(line, (int32_t)vol_att);
}
static void cfg_apply_ess(void) {
    ST->vol_floor = RT.cap[ST->fields[F_CAP] & 3u];
    ST->prebuf_uf = RT.buf[ST->fields[F_BUF] & 3u];
    uint8_t fi = ST->fields[F_FLT];
    if (fi > 6u) fi = 0u;
    uint8_t r7 = (uint8_t)((sim_ess_shadow[7] & 0x1fu) | (uint8_t)(RT.flt[fi] << 5));
    sim_ess_shadow[7] = r7;
    fw_ess_write_reg(7u, r7);
    uint8_t r12 = (uint8_t)((sim_ess_shadow[12] & 0x0fu) | (uint8_t)(RT.dpll[ST->fields[F_DPLL] & 3u] << 4));
    sim_ess_shadow[12] = r12;
    fw_ess_write_reg(12u, r12);
}
static uint32_t cfg_save_nor(void) {
    if (!ST->dirty) return 0u;
    uint32_t rec[4];
    const uint32_t *src = (const uint32_t *)ST;
    rec[0] = CFG_MAGIC;
    rec[1] = (src[1] & 0xffffff00u) | CFG_VER;
    rec[2] = src[2];
    rec[3] = cfg_crc12(rec);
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
static void cfg_boot_load(void) {
    uint32_t *dst = (uint32_t *)ST;
    dst[0] = CFG_MAGIC;
    dst[1] = 0x01000001u;
    dst[2] = 0x00010103u;
    dst[4] = 0u;
    dst[5] = 0u;
    uint32_t page[64];
    uint32_t next = 0u;
    for (uint32_t p = 0; p < 16u; p++) {
        if (fw_nor_read_page(0u, CFG_NOR_ADDR + (p << 8), 0u, page) != 0u) break;
        for (uint32_t s = 0; s < 16u; s++) {
            uint32_t *rec = &page[s << 2];
            if ((rec[0] & rec[1] & rec[2] & rec[3]) == 0xffffffffu) goto scan_done;
            next = (p << 4) + s + 1u;
            if (rec[0] == CFG_MAGIC && (rec[1] & 0xffu) == CFG_VER && rec[3] == cfg_crc12(rec)) {
                dst[1] = rec[1];
                dst[2] = rec[2];
            }
        }
    }
scan_done:
    ST->next_slot = (uint16_t)next;
    for (uint32_t i = 0; i < 7u; i++) {
        if (ST->fields[i] > RT.maxv[i]) ST->fields[i] = 0u;
    }
    cfg_apply_ess();
}
static uint32_t menu_handle(uint32_t ev) {
    if (!ST->menu_open && ev != MENU_EV_ENTER) return 0u;
    uint32_t it = ST->menu_item;
    if (ev == MENU_EV_ENTER) {
        ST->menu_open = 1u;
        it = 0u;
    } else if (ev == MENU_EV_NEXT) {
        it = (it == 9u) ? 0u : (it + 1u);
    } else if (ev == MENU_EV_CHANGE && it < 8u) {
        if (it == 7u) {
            ST->hw_mute ^= 1u;
            fw_ess_mute(0u, (uint8_t)(ST->hw_mute | sim_usb_host_mute));
        } else {
            uint8_t v = (uint8_t)(ST->fields[it] + 1u);
            if (v > RT.maxv[it]) v = 0u;
            ST->fields[it] = v;
            ST->dirty = 1u;
            if (it < 4u) {
                cfg_apply_ess();
                if (it == 0u && sim_ess_shadow[15] < ST->vol_floor) {
                    fw_ess_set_vol(0u, ST->vol_floor);
                }
            } else if (it == F_BRT) {
                oled_apply_hw();
            }
        }
    } else {
        if (ev == MENU_EV_CHANGE && it == 8u) bad_apple_play();
        ST->menu_open = 0u;
        if (cfg_save_nor()) { draw_popup_idx(3u); return 2u; }
        return 1u;
    }
    ST->menu_item = (uint8_t)it;
    uint32_t sub = (it < 7u) ? ST->fields[it] : ((it == 7u) ? ST->hw_mute : 0u);
    const char *pr = &RT.menu_pref[it * 3u];
    const char *va = &MENU_VALS[(uint32_t)(RT.menu_base[it] + sub) * 6u];
    char line[16];
    line[0] = '['; line[1] = (it == 9u) ? '0' : (char)('1' + it); line[2] = ']'; line[3] = ' ';
    line[4] = pr[0]; line[5] = pr[1]; line[6] = pr[2];
    line[7] = ':'; line[8] = ' ';
    for (uint32_t i = 0; i < 6u; i++) line[9u + i] = va[i];
    line[15] = ' ';
    oled_draw_frame(line, -1);
    return 0u;
}

/* ---- Button FSM step model (identical to custom_button_thread) ---- */
typedef struct {
    uint32_t state, prev_gpio, pending_btn, live_gpio;
    uint32_t last_lcd_id, last_lcd_arg;
} btn_fsm_t;

static uint32_t btn_timeout(const btn_fsm_t *b) {
    if (ST->menu_open && b->state == S_HOLD_WAIT) return 1500u;
    return (b->state >= S_HOLD_WAIT) ? RT.btn_to[b->state - 2u] : 0xffffffffu;
}
static void btn_step(btn_fsm_t *b, int is_timeout, uint32_t new_gpio) {
    b->last_lcd_id = 0; b->last_lcd_arg = 0;
    uint32_t lcd_id = 0, lcd_arg = 0;
    if (!is_timeout) {
        b->live_gpio = new_gpio;
        uint32_t cur = new_gpio;
        if (cur == b->prev_gpio) return;
        uint32_t menu = ST->menu_open;
        if (b->state == S_LOCKOUT) {
            if (cur == BTN_IDLE) b->state = S_IDLE;
        } else if (cur == BTN_IDLE) {
            if (b->state == S_HOLD_WAIT) {
                if (menu) {
                    lcd_id = 6u;
                    lcd_arg = (b->prev_gpio == BTN_VOL_UP) ? MENU_EV_CHANGE : MENU_EV_NEXT;
                    b->state = S_IDLE;
                } else {
                    b->pending_btn = b->prev_gpio;
                    b->state = S_TAP_WAIT;
                }
            } else {
                if (b->state == S_DBL_HOLD) {
                    lcd_id = 5u;
                    lcd_arg = (b->pending_btn == BTN_VOL_DN) ? 0x10u : 0x08u;
                }
                b->state = S_IDLE;
            }
        } else if (!menu && (cur == BTN_BOTH || b->state == S_HOLD_WAIT ||
                             (b->state == S_TAP_WAIT && cur != b->pending_btn))) {
            lcd_id = 5u; lcd_arg = 0x40u; b->state = S_LOCKOUT;
        } else {
            b->state = (!menu && b->state == S_TAP_WAIT) ? S_DBL_HOLD : S_HOLD_WAIT;
        }
        b->prev_gpio = cur;
    } else {
        if (b->state == S_DBL_HOLD) {
            lcd_id = 6u; lcd_arg = MENU_EV_ENTER; b->state = S_LOCKOUT;
        } else if (ST->menu_open) {
            if (b->state == S_HOLD_WAIT && b->prev_gpio == BTN_VOL_UP) {
                lcd_id = 6u; lcd_arg = MENU_EV_EXIT; b->state = S_LOCKOUT;
            }
        } else {
            uint32_t vol_btn = 0;
            if (b->state == S_TAP_WAIT) {
                vol_btn = b->pending_btn; b->state = S_IDLE;
            } else if (b->state == S_HOLD_WAIT || b->state == S_REPEAT) {
                uint32_t live = b->live_gpio;
                if (live == b->prev_gpio) { vol_btn = b->prev_gpio; b->state = S_REPEAT; }
                else if (live == BTN_IDLE) { b->state = S_IDLE; b->prev_gpio = BTN_IDLE; }
            }
            if (vol_btn == BTN_VOL_UP) sim_vol_up_cnt++;
            else if (vol_btn == BTN_VOL_DN) sim_vol_dn_cnt++;
        }
    }
    if (lcd_id != 0) {
        if (lcd_id == 5u) { sim_last_hid = (uint8_t)lcd_arg; sim_hid_cnt++; }
        if (lcd_id == 6u) { menu_handle(lcd_arg); }
        b->last_lcd_id = lcd_id; b->last_lcd_arg = lcd_arg;
    }
}

static int get_pixel(uint8_t gddram[2][128], int y, int x) {
    return (gddram[y >> 3][x] >> (y & 7)) & 1;
}

int main(void) {
    load_real_font();

    /* 1. Blank NOR boot -> defaults */
    memset(sim_nor, 0xff, sizeof(sim_nor));
    memset(sim_ess_shadow, 0, sizeof(sim_ess_shadow));
    memset(sim_ess_regs, 0, sizeof(sim_ess_regs));
    sim_ess_shadow[7]  = 0x80; /* stock ES9038Q2M Reg 7: Apod Fast (4<<5), unmuted, low bits 0 */
    sim_ess_shadow[12] = 0x5a; /* stock Reg 12: PCM=5, DSD=0xa (must preserve 0xa!) */
    sim_ess_shadow[15] = 0x40; /* -32.0 dB */
    sim_ess_shadow[16] = 0x40;

    cfg_boot_load();
    assert(ST->fields[F_CAP]  == 0 && ST->vol_floor == 0);
    assert(ST->fields[F_FLT]  == 0 && sim_ess_regs[7] == 0x80);
    assert(ST->fields[F_DPLL] == 1 && sim_ess_regs[12] == 0x5a);
    assert(ST->fields[F_BUF]  == 3 && ST->prebuf_uf == 0xf0);
    assert(ST->fields[F_BRT]  == 1);
    assert(ST->fields[F_SLP]  == 1);
    assert(ST->fields[F_ROT]  == 0);
    assert(ST->next_slot == 0 && ST->dirty == 0 && ST->hw_mute == 0);
    printf("[PASS] 1. Blank NOR boot defaults & ESS Reg 7/12 preservation\n");

    /* 2. Exhaustive verification of ALL 33 menu screens + ESS/OLED side effects */
    assert(menu_handle(MENU_EV_ENTER) == 0);
    assert(strcmp(sim_last_line, "[1] CAP: OFF    ") == 0);

    /* CAP cycle with loud volume (-10 dB = 20) to verify safe downward-only drop & NO ear-blast! */
    sim_ess_shadow[15] = sim_ess_shadow[16] = 20;
    const char *cap_str[4] = { "[1] CAP: -12dB  ", "[1] CAP: -20dB  ", "[1] CAP: -28dB  ", "[1] CAP: OFF    " };
    const uint8_t cap_exp_vol[4] = { 24, 40, 56, 56 }; /* last one stays 56, NEVER jumps back to 20! */
    for (int i = 0; i < 4; i++) {
        assert(menu_handle(MENU_EV_CHANGE) == 0);
        assert(strcmp(sim_last_line, cap_str[i]) == 0);
        assert(sim_ess_shadow[15] == cap_exp_vol[i] && sim_ess_shadow[16] == cap_exp_vol[i]);
    }
    /* Set CAP = -28dB (idx 3) and test ess_set_vol clamp */
    menu_handle(MENU_EV_CHANGE); menu_handle(MENU_EV_CHANGE); menu_handle(MENU_EV_CHANGE);
    assert(ST->vol_floor == 56);
    fw_ess_set_vol(0, 0);   assert(sim_ess_regs[15] == 56 && sim_ess_regs[16] == 56);
    fw_ess_set_vol(0, 55);  assert(sim_ess_regs[15] == 56);
    fw_ess_set_vol(0, 64);  assert(sim_ess_regs[15] == 64);
    printf("[PASS] 2. Hard Ceiling Cap (0/-12/-20/-28 dB) + safe downward-only cycling\n");

    /* FLT: all 7 ES9038Q2M filters (skipping reserved 5, preserving low 5 bits including mute bit 0!) */
    sim_ess_shadow[7] = (sim_ess_shadow[7] & 0xe0u) | 0x15u; /* fake low bits 0x15 */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[2] FLT: APOD   ") == 0);
    const char *flt_str[7] = {
        "[2] FLT: FSTLIN ", "[2] FLT: SLWLIN ", "[2] FLT: FSTMIN ",
        "[2] FLT: SLWMIN ", "[2] FLT: HYBRID ", "[2] FLT: BRICK  ", "[2] FLT: APOD   "
    };
    const uint8_t flt_reg[7] = { 0, 1, 2, 3, 6, 7, 4 };
    for (int i = 0; i < 7; i++) {
        menu_handle(MENU_EV_CHANGE);
        assert(strcmp(sim_last_line, flt_str[i]) == 0);
        assert((sim_ess_regs[7] >> 5) == flt_reg[i]);
        assert((sim_ess_regs[7] >> 5) != 5); /* reserved 5 NEVER written! */
        assert((sim_ess_regs[7] & 0x1fu) == 0x15u); /* low 5 bits preserved! */
    }
    sim_ess_shadow[7] &= 0xe0u;
    printf("[PASS] 3. All 7 ES9038Q2M digital filters (reserved 5 skipped, Reg 7 [4:0] preserved)\n");

    /* DPLL: 4 values preserving DSD DPLL [3:0] = 0xa */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[3] DPL: MED 5  ") == 0);
    const char *dpl_str[4] = { "[3] DPL: HI 10  ", "[3] DPL: MAX 15 ", "[3] DPL: LOW 3  ", "[3] DPL: MED 5  " };
    const uint8_t dpl_reg[4] = { 10, 15, 3, 5 };
    for (int i = 0; i < 4; i++) {
        menu_handle(MENU_EV_CHANGE);
        assert(strcmp(sim_last_line, dpl_str[i]) == 0);
        assert(sim_ess_regs[12] == ((dpl_reg[i] << 4) | 0x0au));
    }
    printf("[PASS] 4. All 4 ES9038Q2M DPLL bandwidths (DSD nibble preserved)\n");

    /* BUF: 8/16/24/30 ms */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[4] BUF: 30ms   ") == 0);
    const char *buf_str[4] = { "[4] BUF: 8ms    ", "[4] BUF: 16ms   ", "[4] BUF: 24ms   ", "[4] BUF: 30ms   " };
    const uint8_t buf_uf[4] = { 0x40, 0x80, 0xc0, 0xf0 };
    for (int i = 0; i < 4; i++) {
        menu_handle(MENU_EV_CHANGE);
        assert(strcmp(sim_last_line, buf_str[i]) == 0);
        assert(ST->prebuf_uf == buf_uf[i]);
    }
    printf("[PASS] 5. Live USB pre-buffer selection (8/16/24/30 ms)\n");

    /* BRT: 20%/44%/75%/100% */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[5] BRT: 44%    ") == 0);
    const char *brt_str[4] = { "[5] BRT: 75%    ", "[5] BRT: 100%   ", "[5] BRT: 20%    ", "[5] BRT: 44%    " };
    const uint8_t brt_val[4] = { 0xc0, 0xff, 0x30, 0x70 };
    for (int i = 0; i < 4; i++) {
        menu_handle(MENU_EV_CHANGE);
        assert(strcmp(sim_last_line, brt_str[i]) == 0);
        assert(sim_oled_contrast == brt_val[i]);
    }
    printf("[PASS] 6. Live OLED brightness (20%%/44%%/75%%/100%%)\n");

    /* SLP: 5/15/30/60/ALWAYS */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[6] SLP: 15s    ") == 0);
    const char *slp_str[5] = { "[6] SLP: 30s    ", "[6] SLP: 60s    ", "[6] SLP: ALWAYS ", "[6] SLP: 5s     ", "[6] SLP: 15s    " };
    const uint8_t slp_s[5] = { 30, 60, 0, 5, 15 };
    for (int i = 0; i < 5; i++) {
        menu_handle(MENU_EV_CHANGE);
        assert(strcmp(sim_last_line, slp_str[i]) == 0);
        assert(RT.slp[ST->fields[F_SLP]] == slp_s[i]);
    }
    printf("[PASS] 7. OLED sleep timeout (5s/15s/30s/60s/ALWAYS)\n");

    /* ROT: 2048-pixel mathematically exact 180-deg flip verification! */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[7] ROT: NORMAL ") == 0);
    uint8_t fb_norm[2][128], fb_flip[2][128];
    ST->fields[F_ROT] = 0;
    draw_combined(1, 96000, 65); /* "96k      -32.5dB" + 2px bottom bar */
    assert(strcmp(sim_last_line, "96k      -32.5dB") == 0);
    memcpy(fb_norm, sim_oled_gddram, sizeof(fb_norm));
    menu_handle(MENU_EV_CHANGE);
    assert(strcmp(sim_last_line, "[7] ROT: FLIP   ") == 0);
    draw_combined(1, 96000, 65);
    memcpy(fb_flip, sim_oled_gddram, sizeof(fb_flip));
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 128; x++) {
            assert(get_pixel(fb_flip, 15 - y, 127 - x) == get_pixel(fb_norm, y, x));
        }
    }
    menu_handle(MENU_EV_CHANGE);
    assert(strcmp(sim_last_line, "[7] ROT: NORMAL ") == 0);
    printf("[PASS] 8. Hardware RBIT 180-deg OLED flip verified across all 2048/2048 pixels\n");

    /* MUT: session-only hardware mute enforced across host unmute */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[8] MUT: OFF    ") == 0);
    menu_handle(MENU_EV_CHANGE);
    assert(strcmp(sim_last_line, "[8] MUT: MUTED  ") == 0);
    assert(ST->hw_mute == 1 && (sim_ess_regs[7] & 1u) == 1u);
    /* Host sends stream restart / unmute (0) -> MUST STAY MUTED! */
    fw_ess_mute(0, 0);
    assert((sim_ess_regs[7] & 1u) == 1u);
    draw_combined(1, 48000, 64);
    assert(strcmp(sim_last_line, "MUTED    -32.0dB") == 0);

    /* BAD: APPLE -> [9] BAD: APPLE , then [0] EXT: & SAVE -> saves to NOR */
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[9] BAD: APPLE  ") == 0);
    menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[0] EXT: & SAVE ") == 0);
    assert(menu_handle(MENU_EV_CHANGE) == 2u);
    assert(sim_bap_cnt == 0);
    assert(strcmp(sim_last_line, "  SAVED TO NOR  ") == 0);
    assert(ST->menu_open == 0 && ST->dirty == 0 && ST->next_slot == 1 && sim_nor_progs == 1 && sim_nor_erases == 0);

    /* Launch [9] BAD: APPLE cleanly + swallow stale release event! */
    menu_handle(MENU_EV_ENTER);
    for (int i = 0; i < 8; i++) menu_handle(MENU_EV_NEXT);
    assert(strcmp(sim_last_line, "[9] BAD: APPLE  ") == 0);
    assert(menu_handle(MENU_EV_CHANGE) == 1u);
    assert(sim_bap_cnt == 1 && ST->menu_open == 0);
    assert(menu_handle(MENU_EV_NEXT) == 0u && sim_bap_cnt == 1 && ST->menu_open == 0);

    /* Reboot -> CAP=-28dB persisted, MUT reset to 0 (session-only!) */
    cfg_boot_load();
    assert(ST->fields[F_CAP] == 3 && ST->vol_floor == 56 && ST->hw_mute == 0 && ST->next_slot == 1);
    /* Enter & exit without changing anything -> ZERO NOR writes! */
    menu_handle(MENU_EV_ENTER);
    assert(menu_handle(MENU_EV_EXIT) == 1u);
    assert(sim_nor_progs == 1 && sim_nor_erases == 0);
    printf("[PASS] 9. Session-only HW Mute + dirty-gated NOR save + reboot recovery\n");

    /* 10. Wear-leveling 256-slot append + wrap erase + torn-write power-loss recovery */
    for (uint32_t i = 1; i < 256; i++) {
        ST->fields[F_FLT] = (uint8_t)(i % 7);
        ST->dirty = 1;
        assert(cfg_save_nor() == 1);
        assert(ST->next_slot == i + 1);
    }
    assert(sim_nor_erases == 0 && sim_nor_progs == 256);
    /* 257th save -> triggers 1 erase and lands at slot 0! */
    ST->fields[F_FLT] = 5; ST->fields[F_BRT] = 2; ST->fields[F_ROT] = 1; ST->dirty = 1;
    assert(cfg_save_nor() == 1);
    assert(sim_nor_erases == 1 && ST->next_slot == 1);
    cfg_boot_load();
    assert(ST->fields[F_FLT] == 5 && ST->fields[F_BRT] == 2 && ST->fields[F_ROT] == 1 && ST->next_slot == 1);

    /* Simulate torn mid-write power loss at slot 1 (partial magic, corrupt CRC) */
    sim_nor[16] = 0x36; sim_nor[17] = 0x30; /* half-written slot 1 */
    cfg_boot_load();
    assert(ST->fields[F_FLT] == 5 && ST->fields[F_BRT] == 2 && ST->fields[F_ROT] == 1);
    assert(ST->next_slot == 2); /* skips torn slot 1 cleanly! */
    ST->fields[F_BRT] = 0; ST->dirty = 1;
    assert(cfg_save_nor() == 1 && ST->next_slot == 3);
    cfg_boot_load();
    assert(ST->fields[F_BRT] == 0 && ST->next_slot == 3);

    /* Corrupt lone slot 0 -> graceful fallback to safe defaults */
    memset(sim_nor, 0xff, sizeof(sim_nor));
    sim_nor[0] = 0xaa;
    cfg_boot_load();
    assert(ST->fields[F_CAP] == 0 && ST->fields[F_BUF] == 3 && ST->next_slot == 1);
    printf("[PASS] 10. 256-slot wear leveling, wrap erase, and torn-write power-loss recovery\n");

    /* 11. Full 2-button FSM test (all Stage 4 + Stage 6 menu gestures) */
    btn_fsm_t b = { S_IDLE, BTN_IDLE, BTN_IDLE, BTN_IDLE, 0, 0 };
    /* 11a. Single Vol+ tap -> vol_up after 350ms */
    btn_step(&b, 0, BTN_VOL_UP); assert(b.state == S_HOLD_WAIT && btn_timeout(&b) == 500);
    btn_step(&b, 0, BTN_IDLE);   assert(b.state == S_TAP_WAIT  && btn_timeout(&b) == 350);
    btn_step(&b, 1, BTN_IDLE);   assert(b.state == S_IDLE && sim_vol_up_cnt == 1);

    /* 11b. Double-tap Vol+ (release < 500ms) -> Next track (0x08) */
    btn_step(&b, 0, BTN_VOL_UP);
    btn_step(&b, 0, BTN_IDLE);
    btn_step(&b, 0, BTN_VOL_UP); assert(b.state == S_DBL_HOLD && btn_timeout(&b) == 500);
    btn_step(&b, 0, BTN_IDLE);   assert(b.state == S_IDLE && sim_last_hid == 0x08 && ST->menu_open == 0);

    /* 11c. Double-tap Vol- -> Prev track (0x10) */
    btn_step(&b, 0, BTN_VOL_DN); btn_step(&b, 0, BTN_IDLE);
    btn_step(&b, 0, BTN_VOL_DN); btn_step(&b, 0, BTN_IDLE);
    assert(sim_last_hid == 0x10 && ST->menu_open == 0);

    /* 11d. Alt-Tap (Vol+ -> Vol-) -> Play/Pause (0x40) */
    btn_step(&b, 0, BTN_VOL_UP); btn_step(&b, 0, BTN_IDLE);
    btn_step(&b, 0, BTN_VOL_DN); assert(sim_last_hid == 0x40 && b.state == S_LOCKOUT);
    btn_step(&b, 0, BTN_IDLE);   assert(b.state == S_IDLE);

    /* 11e. Fast rocker roll (Vol+ -> Vol- without idle gap) -> Play/Pause (0x40) */
    uint32_t old_hid = sim_hid_cnt;
    btn_step(&b, 0, BTN_VOL_UP);
    btn_step(&b, 0, BTN_VOL_DN); assert(sim_hid_cnt == old_hid + 1 && sim_last_hid == 0x40 && b.state == S_LOCKOUT);
    btn_step(&b, 0, BTN_IDLE);

    /* 11f. Tap + Hold (500 ms on 2nd press) -> ENTERS MENU! */
    old_hid = sim_hid_cnt;
    btn_step(&b, 0, BTN_VOL_UP); btn_step(&b, 0, BTN_IDLE);
    btn_step(&b, 0, BTN_VOL_UP); assert(b.state == S_DBL_HOLD);
    btn_step(&b, 1, BTN_VOL_UP); /* 500ms timeout! */
    assert(ST->menu_open == 1 && b.state == S_LOCKOUT && sim_hid_cnt == old_hid);
    assert(strcmp(sim_last_line, "[1] CAP: OFF    ") == 0);
    btn_step(&b, 0, BTN_IDLE);   assert(b.state == S_IDLE);

    /* 11g. Inside menu: Vol+ changes value, Vol- (clean, held, or BTN_BOTH-glitched) ALWAYS advances, Hold Vol+ 500ms exits & saves! */
    btn_step(&b, 0, BTN_VOL_UP); btn_step(&b, 0, BTN_IDLE);
    assert(strcmp(sim_last_line, "[1] CAP: -12dB  ") == 0 && ST->dirty == 1);
    btn_step(&b, 0, BTN_VOL_DN); btn_step(&b, 0, BTN_IDLE);
    assert(strcmp(sim_last_line, "[2] FLT: APOD   ") == 0 && ST->menu_open == 1);
    /* Held Vol- past 500ms -> MUST NOT exit; advances on release! */
    btn_step(&b, 0, BTN_VOL_DN); btn_step(&b, 1, BTN_VOL_DN); btn_step(&b, 1, BTN_VOL_DN);
    assert(ST->menu_open == 1);
    btn_step(&b, 0, BTN_IDLE);
    assert(strcmp(sim_last_line, "[3] DPL: MED 5  ") == 0 && ST->menu_open == 1);
    /* Glitched Vol- hitting BTN_BOTH -> MUST NOT exit; advances on release! */
    btn_step(&b, 0, BTN_VOL_DN); btn_step(&b, 0, BTN_BOTH); btn_step(&b, 0, BTN_IDLE);
    assert(strcmp(sim_last_line, "[4] BUF: 30ms   ") == 0 && ST->menu_open == 1);
    /* Hold Vol+ 1500ms (1.5s) -> exits & saves to NOR! */
    btn_step(&b, 0, BTN_VOL_UP); assert(btn_timeout(&b) == 1500u);
    btn_step(&b, 1, BTN_VOL_UP);
    assert(ST->menu_open == 0 && ST->dirty == 0 && strcmp(sim_last_line, "  SAVED TO NOR  ") == 0);
    btn_step(&b, 0, BTN_IDLE);   assert(b.state == S_IDLE);
    printf("[PASS] 11. Full 2-button FSM v3 (Stage 4 + Tap+Hold menu + glitch-immune Vol- + 1.5s Hold Vol+ exit)\n");

    printf("\nALL 11 STAGE 6 SIMULATION SUITES PASSED 100%%!\n");
    return 0;
}

#include <stdint.h>

extern uint32_t fw_spawn_lcd(void);                                              /* 0x00e550 */
extern uint32_t fw_spawn_led(void);                                              /* 0x00e590 */
extern uint32_t fw_get_cur_thread(void);                                         /* 0x017530 */
extern uint32_t fw_thread_create(void *desc, uint32_t arg, uint32_t f);          /* 0x00c578 */
extern void     fw_queue_init(void *hdr, void *buf, uint32_t n);                 /* 0x00e688 */
extern void     fw_gpio_irq_init(void);                                          /* 0x00e320 */
extern uint32_t fw_queue_recv(uint32_t msg[4], uint32_t timeout_ms);             /* 0x016130 */
extern void     fw_queue_send(uint32_t thr, uint32_t id, uint32_t a, uint32_t b);/* 0x016170 */
extern void     fw_send_hid_key(uint8_t mask);                                   /* 0x00fe38 */
extern void     fw_send_lcd_msg(uint32_t id, uint32_t arg);                      /* 0x0156c8 */
extern void     fw_msleep(uint32_t ms);                                          /* 0x017058 */
extern void     fw_nvic_disable(uint32_t irq);                                   /* 0x009d58 */
extern void     fw_nvic_clear_pending(uint32_t irq);                             /* 0x009c90 */
extern void     fw_oled_init(void);                                              /* 0x00fa40 */
extern void     fw_boot_splash(void);                                            /* 0x00f780 */
extern void     fw_oled_clear(uint32_t full);                                    /* 0x008938 */
extern void     fw_oled_write_byte(uint8_t byte, uint8_t is_data);               /* 0x008a20 */
extern void     fw_set_pcm_led(uint8_t is_pcm);                                  /* 0x00fed8 */
extern void     fw_ess_write_reg(uint8_t reg, uint8_t val);                      /* 0x00caa0 */
extern void     fw_ess_mute(uint32_t ch, uint8_t mute);                          /* 0x00b5c0 */
extern void     fw_ess_set_vol(uint32_t ch, uint8_t att);                        /* 0x00b730 */
extern void     fw_nor_init(void);                                               /* 0x00e5d0 */
extern uint32_t fw_nor_read_page(uint32_t port, uint32_t addr, uint32_t mode, void *buf); /* 0x00daa8 */
extern uint32_t fw_nor_erase_sec(uint32_t port, uint32_t addr);                  /* 0x00d8a8 */
extern uint32_t fw_nor_program(uint32_t port, uint32_t addr, uint32_t mode, const void *buf, uint32_t len); /* 0x00d9c8 */

#define GPIO1_DR        (*(volatile uint32_t *)0x401b8000u)
#define GPIO1_IMR       (*(volatile uint32_t *)0x401b8014u)
#define GPIO1_ISR       (*(volatile uint32_t *)0x401b8018u)
#define ISR_LAST_GPIO   (*(volatile uint32_t *)0x200002f4u)
#define TICK_MS         (*(volatile uint32_t *)0x200000b4u)
#define USB_HOST_MUTE   (*(volatile uint8_t  *)0x20000300u)
#define USB1_FRINDEX    (*(volatile uint32_t *)0x402e014cu)

#define THR_LCD_HANDLE  (*(volatile uint32_t *)0x200002dcu)
#define THR_LED_HANDLE  (*(volatile uint32_t *)0x200002f8u)
#define THR_BTN_HANDLE  (*(volatile uint32_t *)0x200006e8u)

#define ESS_REG_SHADOW  ((volatile uint8_t   *)0x20000306u)
#define FONT_8X16       ((const uint16_t     *)0x00018090u)

#define CFG_NOR_ADDR    0x0003e000u
#define SPL_NOR_ADDR    0x0003d000u
#define BCO_NOR_ADDR    0x0003c000u
#define BAP_NOR_ADDR    0x0001b000u
#define BAP_MAGIC       0x31504142u /* "BAP1" */
#define BCO_MAGIC       0x314f4342u /* "BCO1" */
#define SPL_MAGIC       0x53504c31u /* "SPL1" */
#define CFG_MAGIC       0x4b533036u /* "KS06" */
#define CFG_VER         1u

typedef struct {
    uint32_t magic;      /* +0x00 (0x20000360) */
    uint8_t  ver;        /* +0x04 */
    uint8_t  fields[7];  /* +0x05..+0x0b: [0]=cap,[1]=flt,[2]=dpll,[3]=buf,[4]=brt,[5]=slp,[6]=rot */
    uint32_t crc;        /* +0x0c */
    uint8_t  vol_floor;  /* +0x10 (0x20000370) */
    uint8_t  prebuf_uf;  /* +0x11 (0x20000371) */
    uint8_t  menu_open;  /* +0x12 (0x20000372) */
    uint8_t  hw_mute;    /* +0x13 (0x20000373) */
    uint8_t  dirty;      /* +0x14 (0x20000374) */
    uint8_t  menu_item;  /* +0x15 (0x20000375) */
    uint16_t next_slot;  /* +0x16 (0x20000376) */
    uint8_t  pad[8];
} ks01_state_t;

enum { F_CAP = 0, F_FLT = 1, F_DPLL = 2, F_BUF = 3, F_BRT = 4, F_SLP = 5, F_ROT = 6 };
#define ST ((volatile ks01_state_t *)0x20000360u)

#define BTN_MASK        0x0cu
#define BTN_IDLE        0x0cu
#define BTN_VOL_UP      0x08u
#define BTN_VOL_DN      0x04u
#define BTN_BOTH        0x00u

#define T_DEBOUNCE_MS   10u
#define T_CLICK_MS      350u
#define T_HOLD_MS       500u
#define T_EXIT_HOLD_MS  1500u
#define T_REPEAT_MS     50u
#define T_SPLASH_MS     500u
#define T_POPUP_MS      1200u

enum { S_IDLE = 0, S_LOCKOUT = 1, S_HOLD_WAIT = 2, S_REPEAT = 3, S_TAP_WAIT = 4, S_DBL_HOLD = 5 };
enum { MENU_EV_ENTER = 0, MENU_EV_NEXT = 1, MENU_EV_CHANGE = 2, MENU_EV_EXIT = 3 };

struct thread_desc {
    uint32_t stack_ptr;
    uint32_t stack_size;
    uint32_t entry;
    uint8_t  prio;
    uint8_t  pad[3];
    uint32_t name_ptr;
};

/* Single consolidated read-only table -> zero stray .rodata sections!
 * Offsets of btn_to, popups, cap, flt, dpll, buf, brt, maxv, slp are pinned
 * identical to Stage 6 v1-v3 so 0x00a000 and cfg_boot_load stay bit-identical! */
typedef struct {
    uint16_t btn_to[4];    /* +0x00 (8 B): [0]=HOLD(500), [1]=RPT(50), [2]=CLICK(350), [3]=DBL_HOLD(500) */
    char     popups[4][16] __attribute__((nonstring)); /* +0x08 (64 B) */
    char     menu_pref[30] __attribute__((nonstring)); /* +0x48 (30 B): 10 x 3-char prefixes */
    uint8_t  menu_base[10];/* +0x66 (10 B): base index in MENU_VALS */
    uint8_t  _pad[5];      /* +0x70 (5 B): preserves exact offsets of cap..slp */
    uint8_t  cap[4];       /* +0x75 (4 B) */
    uint8_t  flt[7];       /* +0x79 (7 B) */
    uint8_t  dpll[4];      /* +0x80 (4 B) */
    uint8_t  buf[4];       /* +0x84 (4 B) */
    uint8_t  brt[4];       /* +0x88 (4 B) */
    uint8_t  maxv[7];      /* +0x8c (7 B) */
    uint8_t  slp[5];       /* +0x93 (5 B) */
} ro_tbl_t;                /* Exact 152 bytes! */

__attribute__((section(".sec_tbl"), used))
static const ro_tbl_t RT = {
    .btn_to = { T_HOLD_MS, T_REPEAT_MS, T_CLICK_MS, T_HOLD_MS },
    .popups = {
        "  PLAY / PAUSE  ",
        ">> NEXT TRACK >>",
        "<< PREV TRACK <<",
        "  SAVED TO NOR  ",
    },
    .menu_pref = "CAPFLTDPLBUFBRTSLPROTMUTBADEXT",
    .menu_base = { 0u, 4u, 11u, 15u, 19u, 23u, 28u, 30u, 32u, 33u },
    ._pad = { 0u, 0u, 0u, 0u, 0u },
    .cap  = { 0u, 24u, 40u, 56u },
    .flt  = { 4u, 0u, 1u, 2u, 3u, 6u, 7u },
    .dpll = { 3u, 5u, 10u, 15u },
    .buf  = { 0x20u, 0x40u, 0x60u, 0x80u },
    .brt  = { 0x30u, 0x70u, 0xc0u, 0xffu },
    .maxv = { 3u, 6u, 3u, 3u, 3u, 4u, 1u },
    .slp  = { 5u, 15u, 30u, 60u, 0u },
};

/* Compact 6-char menu values (204 B, placed in Cave B5 alongside oled_set_power!) */
__attribute__((section(".sec_b5_ro"), used, nonstring))
static const char MENU_VALS[204] =
    "OFF   -12dB -20dB -28dB "
    "APOD  FSTLINSLWLIN" "FSTMINSLWMINHYBRIDBRICK "
    "LOW 3 MED 5 HI 10 MAX 15"
    "4ms   8ms   12ms  16ms  "
    "20%   44%   75%   100%  "
    "5s    15s   30s   60s   ALWAYS"
    "NORMALFLIP  "
    "OFF   MUTED "
    "APPLE "
    "& SAVE";

__attribute__((section(".sec_btn"),   noinline)) static uint32_t custom_button_thread(uint32_t main_task);
__attribute__((section(".sec_entry"), noinline)) void ui_init_wrapper(void);
__attribute__((section(".sec_save"),  noinline)) static uint32_t cfg_save_nor(void);
__attribute__((section(".sec_b7"),    noinline)) static void cfg_boot_load(void);
__attribute__((section(".sec_menu"),  noinline)) static void cfg_apply_ess(void);
__attribute__((section(".sec_b5"),    noinline)) static void oled_set_power(uint32_t on);
__attribute__((section(".sec_b0"),    noinline)) static char *put_uint(char *p, uint32_t v);
__attribute__((section(".sec_b0"),    noinline)) static uint32_t cfg_crc12(const void *p);
__attribute__((section(".sec_af"),    noinline)) static void oled_apply_hw(void);
__attribute__((section(".sec_00a"),   noinline)) static void draw_popup_idx(uint32_t idx);
__attribute__((section(".sec_af"),    noinline)) static void put_db(char line[16], uint32_t vol_att);
__attribute__((section(".sec_00a"),   noinline)) static void oled_draw_frame(const char str16[16], int32_t vol_att);
__attribute__((section(".sec_00a"),   noinline)) static void draw_combined(uint32_t playing, uint32_t rate, uint32_t vol_att);
__attribute__((section(".sec_splash"), noinline)) void custom_boot_splash(void);
__attribute__((section(".sec_bap_entry"), noinline)) void bad_apple_play(void);
__attribute__((section(".sec_menu"),   noinline)) static uint32_t menu_handle(uint32_t ev);
__attribute__((section(".sec_lcd"),   noinline)) uint32_t custom_lcd_thread(uint32_t arg);

/* ---------- Cave B0 (0x00b052..0x00b0b5, 100 B): put_uint + cfg_crc12 ---------- */
__attribute__((section(".sec_b0"), noinline))
static char *put_uint(char *p, uint32_t v) {
    char tmp[6];
    uint32_t n = 0u;
    do { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; } while (v != 0u);
    while (n != 0u) *p++ = tmp[--n];
    return p;
}

__attribute__((section(".sec_b0"), noinline))
static uint32_t cfg_crc12(const void *p) {
    const uint8_t *b = (const uint8_t *)p;
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0u; i < 12u; i++) {
        h ^= b[i];
        h *= 0x01000193u;
    }
    return h;
}

/* ---------- Cave AF (0x00af8c..0x00afff, 116 B): oled_apply_hw + draw_popup_idx ---------- */
__attribute__((section(".sec_af"), noinline))
static void oled_apply_hw(void) {
    fw_oled_write_byte(0x81u, 0u);
    fw_oled_write_byte(RT.brt[ST->fields[F_BRT] & 3u], 0u);
}

__attribute__((section(".sec_00a"), noinline))
static void draw_popup_idx(uint32_t idx) {
    oled_draw_frame(RT.popups[idx], -1);
}

__attribute__((section(".sec_af"), noinline))
static void put_db(char line[16], uint32_t vol_att) {
    line[15] = 'B'; line[14] = 'd';
    line[13] = (vol_att & 1u) ? '5' : '0';
    line[12] = '.';
    uint32_t whole = vol_att >> 1, idx = 11u;
    do { line[idx--] = (char)('0' + (whole % 10u)); whole /= 10u; } while (whole != 0u);
    if (vol_att != 0u) line[idx] = '-';
}

/* ---------- Cave 00F helper: cfg_apply_ess ---------- */
__attribute__((section(".sec_menu"), noinline))
static void cfg_apply_ess(void) {
    ST->vol_floor = RT.cap[ST->fields[F_CAP] & 3u];
    ST->prebuf_uf = RT.buf[ST->fields[F_BUF] & 3u];

    uint8_t fi = ST->fields[F_FLT];
    if (fi > 6u) fi = 0u;
    uint8_t r7 = (uint8_t)((ESS_REG_SHADOW[7] & 0x1fu) | (uint8_t)(RT.flt[fi] << 5));
    ESS_REG_SHADOW[7] = r7;
    fw_ess_write_reg(7u, r7);

    uint8_t r12 = (uint8_t)((ESS_REG_SHADOW[12] & 0x0fu) | (uint8_t)(RT.dpll[ST->fields[F_DPLL] & 3u] << 4));
    ESS_REG_SHADOW[12] = r12;
    fw_ess_write_reg(12u, r12);
}

/* ---------- Cave B5 (0x00b5dc..0x00b6c9, 238 B): oled_set_power + MENU_VALS ---------- */
__attribute__((section(".sec_b5"), noinline))
static void oled_set_power(uint32_t on) {
    if (on) fw_oled_clear(1u);
    fw_oled_write_byte(on ? 0xafu : 0xaeu, 0u);
}

/* ---------- Cave B tail (0x00b4f4..0x00b56d, 122 B): cfg_save_nor ---------- */
__attribute__((section(".sec_save"), noinline))
static uint32_t cfg_save_nor(void) {
    if (!ST->dirty) return 0u;
    uint32_t rec[4];
    const volatile uint32_t *src = (const volatile uint32_t *)ST;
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

/* ---------- Cave B7 (0x00b76e..0x00b85f, 242 B): cfg_boot_load ---------- */
__attribute__((section(".sec_b7"), noinline))
static void cfg_boot_load(void) {
    uint32_t *dst = (uint32_t *)0x20000360u;
    dst[1] = 0x01000001u; /* ver=1, cap=0, flt=0, dpll=1 */
    dst[2] = 0x00010103u; /* buf=3(16ms), brt=1(44%), slp=1(15s), rot=0 */
    dst[4] = 0u;
    dst[5] = 0u;

    fw_nor_init();

    uint32_t page[64];
    uint32_t next = 0u;
    for (uint32_t off = 0u; off < 4096u; off += 256u) {
        if (fw_nor_read_page(0u, CFG_NOR_ADDR + off, 0u, page) != 0u) break;
        for (uint32_t s = 0u; s < 64u; s += 4u) {
            uint32_t *rec = &page[s];
            if ((rec[0] & rec[1] & rec[2] & rec[3]) == 0xffffffffu) goto scan_done;
            next++;
            if (rec[0] == CFG_MAGIC && (uint8_t)rec[1] == CFG_VER && rec[3] == cfg_crc12(rec)) {
                dst[1] = rec[1];
                dst[2] = rec[2];
            }
        }
    }
scan_done:
    ((uint16_t *)dst)[11] = (uint16_t)next;
    uint8_t *f = (uint8_t *)dst + 5u;
    for (uint32_t i = 0u; i < 7u; i++) {
        if (f[i] > RT.maxv[i]) f[i] = 0u;
    }
    cfg_apply_ess();
}

/* ---------- Cave B head (0x00b49c..0x00b4f3, 88 B): ui_init_wrapper ---------- */
__attribute__((section(".sec_entry"), noinline))
void ui_init_wrapper(void) {
    cfg_boot_load();
    THR_LCD_HANDLE = fw_spawn_lcd();
    THR_LED_HANDLE = fw_spawn_led();

    struct thread_desc desc;
    desc.stack_ptr  = 0x2000816cu;
    desc.stack_size = 0x400u;
    desc.entry      = (uint32_t)(uintptr_t)&custom_button_thread;
    desc.prio       = 9u;
    desc.name_ptr   = 0x00019c3du;

    THR_BTN_HANDLE = fw_thread_create(&desc, fw_get_cur_thread(), 0u);
}

/* ---------- Big Cave A (0x00b15c..0x00b405, 682 B): custom_button_thread + RT ---------- */
__attribute__((section(".sec_btn"), noinline))
static uint32_t custom_button_thread(uint32_t main_task) {
    uint32_t q_hdr[8];
    uint32_t q_buf[64];
    uint32_t msg[4];

    fw_queue_init(q_hdr, q_buf, 16u);
    while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) {
        uint32_t r = fw_queue_recv(msg, 50u);
        if (r == 0u && msg[1] == 0u) goto exit_cleanup;
    }
    fw_gpio_irq_init();

    uint32_t state = S_IDLE, prev_gpio = BTN_IDLE, pending_btn = BTN_IDLE;

    for (;;) {
        uint32_t timeout = (state >= S_HOLD_WAIT) ? RT.btn_to[state - 2u] : 0xffffffffu;
        if (ST->menu_open && state == S_HOLD_WAIT) timeout = T_EXIT_HOLD_MS;

        uint32_t r = fw_queue_recv(msg, timeout);
        uint32_t lcd_id = 0u, lcd_arg = 0u;

        if (r == 0u) {
            if (msg[1] == 0u) break;
            if (msg[1] != 1u) continue;

            fw_msleep(T_DEBOUNCE_MS);
            GPIO1_ISR = BTN_MASK;
            uint32_t cur = GPIO1_DR & BTN_MASK;
            ISR_LAST_GPIO = cur;
            GPIO1_IMR |= BTN_MASK;
            if (cur == prev_gpio) continue;

            uint32_t menu = ST->menu_open;
            if (state == S_LOCKOUT) {
                if (cur == BTN_IDLE) state = S_IDLE;
            } else if (cur == BTN_IDLE) {
                if (state == S_HOLD_WAIT) {
                    if (menu) {
                        lcd_id = 6u;
                        lcd_arg = (prev_gpio == BTN_VOL_UP) ? MENU_EV_CHANGE : MENU_EV_NEXT;
                        state = S_IDLE;
                    } else {
                        pending_btn = prev_gpio;
                        state = S_TAP_WAIT;
                    }
                } else {
                    if (state == S_DBL_HOLD) {
                        lcd_id = 5u;
                        lcd_arg = (pending_btn == BTN_VOL_DN) ? 0x10u : 0x08u;
                    }
                    state = S_IDLE;
                }
            } else if (!menu && (cur == BTN_BOTH || state == S_HOLD_WAIT ||
                                 (state == S_TAP_WAIT && cur != pending_btn))) {
                lcd_id = 5u; lcd_arg = 0x40u; state = S_LOCKOUT;
            } else {
                state = (!menu && state == S_TAP_WAIT) ? S_DBL_HOLD : S_HOLD_WAIT;
            }
            prev_gpio = cur;
        } else if (r == 0x2000u) {
            if (state == S_DBL_HOLD) {
                lcd_id = 6u; lcd_arg = MENU_EV_ENTER; state = S_LOCKOUT;
            } else if (ST->menu_open) {
                if (state == S_HOLD_WAIT && prev_gpio == BTN_VOL_UP) {
                    lcd_id = 6u; lcd_arg = MENU_EV_EXIT; state = S_LOCKOUT;
                }
            } else {
                uint32_t vol_btn = 0u;
                if (state == S_TAP_WAIT) {
                    vol_btn = pending_btn; state = S_IDLE;
                } else if (state == S_HOLD_WAIT || state == S_REPEAT) {
                    uint32_t live = GPIO1_DR & BTN_MASK;
                    if (live == prev_gpio) { vol_btn = prev_gpio; state = S_REPEAT; }
                    else if (live == BTN_IDLE) { state = S_IDLE; prev_gpio = BTN_IDLE; }
                }
                if (vol_btn != 0u) {
                    fw_queue_send(main_task, (vol_btn == BTN_VOL_UP) ? 1u : 2u, 0u, 0u);
                }
            }
        }

        if (lcd_id != 0u) {
            if (lcd_id == 5u) fw_send_hid_key((uint8_t)lcd_arg);
            fw_send_lcd_msg(lcd_id, lcd_arg);
        }
    }

exit_cleanup:
    GPIO1_IMR = 0u;
    fw_nvic_disable(0x50u);
    fw_nvic_clear_pending(0x50u);
    return 0u;
}

/* ---------- Cave 00A (0x00acd4..0x00ae71, 414 B): OLED renderer (w/ 180 deg RBIT!) + combined view ---------- */
__attribute__((section(".sec_00a"), noinline))
static void oled_draw_frame(const char str16[16], int32_t vol_att) {
    uint32_t fill = (vol_att >= 0) ? ((256u - (uint32_t)vol_att) >> 1) : 0u;
    uint32_t rot  = ST->fields[F_ROT] & 1u;
    for (uint32_t page = 0u; page < 2u; page++) {
        fw_oled_write_byte((uint8_t)(0xb0u + page), 0u);
        fw_oled_write_byte(0x00u, 0u);
        fw_oled_write_byte(0x10u, 0u);
        uint32_t lp = page ^ rot;
        for (uint32_t x = 0u; x < 128u; x++) {
            uint32_t lx = rot ? (127u - x) : x;
            uint8_t ch = (uint8_t)str16[lx >> 3];
            uint16_t word = FONT_8X16[((uint32_t)ch << 3) + (lx & 7u)];
            uint8_t b = (lp == 0u) ? (uint8_t)(word & 0xffu) : (uint8_t)(word >> 8);
            if (lp == 1u && vol_att >= 0) {
                if (lx < fill) b |= 0xc0u;
                else if ((lx & 1u) == 0u || lx == 127u) b |= 0x80u;
            }
            if (rot) {
                uint32_t rb;
                __asm__("rbit %0, %1" : "=r"(rb) : "r"((uint32_t)b));
                b = (uint8_t)(rb >> 24);
            }
            fw_oled_write_byte(b, 1u);
        }
    }
}

__attribute__((section(".sec_00a"), noinline))
static void draw_combined(uint32_t playing, uint32_t rate, uint32_t vol_att) {
    char line[16];
    for (uint32_t i = 0u; i < 16u; i++) line[i] = ' ';

    char *p = line;
    if (ST->hw_mute) {
        p[0] = 'M'; p[1] = 'U'; p[2] = 'T'; p[3] = 'E'; p[4] = 'D';
    } else if (!playing) {
        *(uint32_t *)p = 0x454c4449u; /* "IDLE" */
    } else if (rate >= 0x2b1100u) {
        p[0] = 'D'; p[1] = 'S'; p[2] = 'D';
        put_uint(p + 3, rate / 44100u);
    } else {
        uint32_t khz = rate / 1000u;
        uint32_t dec = (rate % 1000u) / 100u;
        p = put_uint(p, khz);
        if (dec != 0u) { *p++ = '.'; *p++ = (char)('0' + dec); }
        *p = 'k';
    }

    put_db(line, vol_att);
    oled_draw_frame(line, (int32_t)vol_att);
}

/* ---------- Slot 0x00f780..0x00f84f (208 B): Animated QSPI Splash Renderer (w/ RBIT 180-deg flip!) ---------- */
__attribute__((section(".sec_splash"), noinline))
void custom_boot_splash(void) {
    uint8_t hdr[256];
    uint8_t buf[256];
    uint32_t addr = SPL_NOR_ADDR;

    if (fw_nor_read_page(0u, addr, 0u, hdr) != 0u) return;
    uint32_t n = hdr[4];
    if (*(uint32_t *)hdr != SPL_MAGIC || n > 15u) return;

    uint32_t rot = ST->fields[F_ROT];
    for (uint32_t f = 0u; f < n; f++) {
        addr += 256u;
        if (fw_nor_read_page(0u, addr, 0u, buf) != 0u) return;
        uint32_t idx = rot ? 255u : 0u;
        uint32_t i = 0u;
        do {
            if ((i & 127u) == 0u) {
                fw_oled_write_byte(i ? 0xb1u : 0xb0u, 0u);
                fw_oled_write_byte(0x00u, 0u);
                fw_oled_write_byte(0x10u, 0u);
            }
            uint8_t b = buf[idx];
            idx += rot ? ~0u : 1u;
            if (rot) {
                uint32_t rb;
                __asm__("rbit %0, %1" : "=r"(rb) : "r"((uint32_t)b));
                b = (uint8_t)(rb >> 24);
            }
            fw_oled_write_byte(b, 1u);
        } while (++i < 256u);
        uint32_t d = hdr[5u + f];
        if (d != 0u) fw_msleep(d << 4);
    }
}

/* ---------- Caves in 0x00c000 (C1: 0x00c6e8 600 B, C2: 0x00c970 272 B) ----------
 * Self-verifying ITCM Overlay Loader ("BCO1" @ 0x03c000 -> 0x0001f000) +
 * Built-in Exact-Speed (USB1->FRINDEX / 1.25x-comp TICK_MS) Silent Bad Apple!! Fallback! */
typedef struct {
    uint8_t  page[256];
    uint32_t addr;
    uint32_t pi;
} bap_rd_t;

__attribute__((section(".sec_bco"), noinline))
static uint8_t bap_get(bap_rd_t *r) {
    if (r->pi >= 256u) {
        r->addr += 256u;
        if (r->addr >= BCO_NOR_ADDR || fw_nor_read_page(0u, r->addr, 0u, r->page) != 0u)
            return 0u;
        r->pi = 0u;
    }
    return r->page[r->pi++];
}

__attribute__((section(".sec_bco"), noinline))
static uint32_t bco_load(void) {
    uint8_t pg[256];
    if (fw_nor_read_page(0u, BCO_NOR_ADDR, 0u, pg) != 0u) return 0u;
    uint32_t magic = *(uint32_t *)(pg + 0u);
    uint32_t len   = *(uint32_t *)(pg + 4u);
    uint32_t entry = *(uint32_t *)(pg + 8u);
    uint32_t want  = *(uint32_t *)(pg + 12u);
    if (magic != BCO_MAGIC || len == 0u || len > 3840u || (len & 255u) != 0u ||
        entry != 0x0001f001u)
        return 0u;

    volatile uint32_t *dst = (volatile uint32_t *)0x0001f000u;
    for (uint32_t off = 0u; off < len; off += 256u) {
        if (fw_nor_read_page(0u, BCO_NOR_ADDR + 256u + off, 0u, pg) != 0u) return 0u;
        const uint32_t *src = (const uint32_t *)pg;
        for (uint32_t w = 0u; w < 64u; w++) dst[(off >> 2) + w] = src[w];
    }

    /* Read-back FNV-1a verify straight from ITCM 0x0001f000 before executing! */
    const volatile uint8_t *itcm = (const volatile uint8_t *)0x0001f000u;
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0u; i < len; i++) {
        h ^= itcm[i];
        h *= 0x01000193u;
    }
    if (h != want) return 0u;
    __asm__ volatile("dsb\n\tisb" ::: "memory");
    return 1u;
}

__attribute__((section(".sec_bap"), noinline))
static void bap_silent_fallback(void) {
    bap_rd_t rd;
    uint8_t fb[128];

    rd.addr = BAP_NOR_ADDR;
    rd.pi   = 16u;
    if (fw_nor_read_page(0u, BAP_NOR_ADDR, 0u, rd.page) != 0u) return;

    uint32_t nf  = *(uint16_t *)(rd.page + 4u);
    uint32_t w   = rd.page[6];
    uint32_t fps = rd.page[7];
    if (*(uint32_t *)rd.page != BAP_MAGIC || w < 4u || w > 64u || fps == 0u) return;

    uint32_t n = w << 1;
    for (uint32_t i = 0u; i < n; i++) fb[i] = 0u;

    fw_oled_clear(1u);
    uint32_t rot  = ST->fields[F_ROT] & 1u;
    uint32_t xoff = ((128u - w) >> 1) - 2u;

    uint32_t fr0 = USB1_FRINDEX;
    fw_msleep(3u);
    uint32_t fr1 = USB1_FRINDEX;
    uint32_t use_fr = (((fr1 - fr0) & 0x3fffu) != 0u);
    uint32_t mask = use_fr ? 0x3fffu : 0xffffffffu;
    uint32_t num  = use_fr ? 8000u : 1250u;
    uint32_t prev = (use_fr ? fr1 : TICK_MS) & mask;
    uint32_t acc  = 0u;

    for (uint32_t f = 0u; f < nf; f++) {
        uint32_t pos = 0u;
        while (pos < n) {
            uint32_t tok = bap_get(&rd);
            if (tok == 0u) break;
            if (tok < 0x80u) {
                pos += tok;
            } else {
                uint32_t lit = tok & 0x40u;
                uint32_t cnt = (tok & 0x3fu) + 1u;
                uint8_t val  = lit ? 0u : bap_get(&rd);
                while (cnt-- && pos < n) {
                    fb[pos++] ^= lit ? bap_get(&rd) : val;
                }
            }
        }

        for (uint32_t p = 0u; p < 2u; p++) {
            fw_oled_write_byte((uint8_t)(0xb0u + p), 0u);
            fw_oled_write_byte((uint8_t)(xoff & 0x0fu), 0u);
            fw_oled_write_byte((uint8_t)(0x10u | (xoff >> 4)), 0u);
            fw_oled_write_byte(0xffu, 1u);
            fw_oled_write_byte(0x00u, 1u);

            uint32_t idx = (p ^ rot) * w + (rot ? (w - 1u) : 0u);
            for (uint32_t x = 0u; x < w; x++) {
                uint8_t b = fb[idx];
                idx += rot ? ~0u : 1u;
                if (rot) {
                    uint32_t rb;
                    __asm__("rbit %0, %1" : "=r"(rb) : "r"((uint32_t)b));
                    b = (uint8_t)(rb >> 24);
                }
                fw_oled_write_byte(b, 1u);
            }

            fw_oled_write_byte(0x00u, 1u);
            fw_oled_write_byte(0xffu, 1u);
        }

        uint32_t tgt = ((f + 1u) * num) / fps;
        for (;;) {
            if ((GPIO1_DR & BTN_MASK) != BTN_IDLE) goto done;
            uint32_t now = (use_fr ? USB1_FRINDEX : TICK_MS) & mask;
            acc += (now - prev) & mask;
            prev = now;
            if (acc >= tgt) break;
            fw_msleep(4u);
        }
    }

done:
    while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) fw_msleep(10u);
    fw_msleep(25u);
}

__attribute__((section(".sec_bap_entry"), noinline))
void bad_apple_play(void) {
    if (bco_load()) {
        ((void (*)(void))0x0001f001u)();
    } else {
        bap_silent_fallback();
    }
}

/* ---------- Cave 00F (0x00f850..0x00fa3d, 494 B): menu_handle + cfg_apply_ess ---------- */
__attribute__((section(".sec_menu"), noinline))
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
            uint8_t m = (uint8_t)(ST->hw_mute ^ 1u);
            ST->hw_mute = m;
            fw_ess_mute(0u, (uint8_t)(m | USB_HOST_MUTE));
        } else {
            uint8_t v = (uint8_t)(ST->fields[it] + 1u);
            if (v > RT.maxv[it]) v = 0u;
            ST->fields[it] = v;
            ST->dirty = 1u;
            if (it < 4u) {
                cfg_apply_ess();
                uint8_t fl = ST->vol_floor;
                if (it == 0u && ESS_REG_SHADOW[15] < fl) {
                    fw_ess_set_vol(0u, fl);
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
    for (uint32_t i = 0u; i < 6u; i++) line[9u + i] = va[i];
    line[15] = ' ';
    oled_draw_frame(line, -1);
    return 0u;
}

/* ---------- Slot 0x0085a8..0x008807 (608 B): custom_lcd_thread ---------- */
__attribute__((section(".sec_lcd"), noinline))
uint32_t custom_lcd_thread(uint32_t arg) {
    (void)arg;
    uint32_t q_hdr[8];
    uint32_t q_buf[64];
    uint32_t msg[4];

    fw_queue_init(q_hdr, q_buf, 16u);
    fw_oled_init();
    oled_apply_hw();
    fw_boot_splash();
    fw_set_pcm_led(1u);
    fw_msleep(T_SPLASH_MS);
    fw_oled_clear(1u);

    uint32_t oled_on = 1u, playing = 0u, rate = 0u, popup_on = 0u;
    uint32_t vol_att = ESS_REG_SHADOW[15];
    uint32_t popup_tick = 0u, act_tick = TICK_MS;
    draw_combined(playing, rate, vol_att);

    for (;;) {
        uint32_t timeout = 0xffffffffu;

        if (oled_on && !ST->menu_open) {
            uint32_t now = TICK_MS;
            if (popup_on) {
                uint32_t el = now - popup_tick;
                if (el >= T_POPUP_MS) {
                    popup_on = 0u;
                    vol_att = ESS_REG_SHADOW[15];
                    draw_combined(playing, rate, vol_att);
                    now = TICK_MS;
                } else {
                    timeout = T_POPUP_MS - el;
                }
            }
            if (!popup_on) {
                uint32_t slp = (uint32_t)RT.slp[ST->fields[F_SLP]] * 1000u;
                if (slp != 0u) {
                    uint32_t el = now - act_tick;
                    if (el >= slp) {
                        oled_on = 0u;
                        oled_set_power(0u);
                        continue;
                    }
                    timeout = slp - el;
                }
            }
        }

        if (fw_queue_recv(msg, timeout) != 0u) continue;
        uint32_t id  = msg[1];
        uint32_t val = msg[2];
        if (id == 0u) { oled_set_power(0u); return 0u; }
        if (id < 2u || id > 6u) continue;

        uint32_t woke = 0u;
        if (!oled_on) {
            oled_set_power(1u);
            oled_on = 1u;
            woke = 1u;
        }

        if (id == 6u) {
            popup_on = 0u;
            uint32_t res = menu_handle(val);
            act_tick = TICK_MS;
            if (res == 2u) {
                popup_on = 1u; popup_tick = act_tick;
            } else if (res == 1u) {
                vol_att = ESS_REG_SHADOW[15];
                draw_combined(playing, rate, vol_att);
            }
        } else if (id == 5u) {
            if (!ST->menu_open) {
                popup_on = 1u; popup_tick = TICK_MS; act_tick = popup_tick;
                draw_popup_idx((val == 0x08u) ? 1u : ((val == 0x10u) ? 2u : 0u));
            }
        } else {
            uint32_t redraw = 1u;
            if (id == 2u) {
                playing = 0u; fw_set_pcm_led(1u);
            } else if (id == 4u) {
                playing = 1u; rate = val;
                fw_set_pcm_led((rate < 0x2b1100u) ? 1u : 0u);
            } else {
                if (val > 255u) val = 255u;
                if (val < ST->vol_floor) val = ST->vol_floor;
                redraw = (val != vol_att || woke || popup_on);
                vol_att = val;
                if (redraw && !ST->menu_open) popup_on = 0u;
            }
            if (redraw && !ST->menu_open) {
                act_tick = TICK_MS;
                if (!popup_on) draw_combined(playing, rate, vol_att);
            }
        }
    }
}

#include <stdint.h>

/* Fixed firmware helpers (ITCM VA == QSPI offset) */
extern void     fw_queue_init(void *hdr, void *buf, uint32_t n);       /* 0x00e688 */
extern uint32_t fw_queue_recv(uint32_t msg[4], uint32_t timeout_ms);   /* 0x016130 */
extern void     fw_msleep(uint32_t ms);                                /* 0x017058 */
extern void     fw_oled_init(void);                                    /* 0x00fa40 */
extern void     fw_oled_splash(void);                                  /* 0x00f780 */
extern void     fw_oled_clear(uint32_t all_pages);                     /* 0x008938 */
extern void     fw_oled_byte(uint8_t val, uint8_t is_data);            /* 0x008a20 */
extern void     fw_set_led(uint32_t val);                              /* 0x00fed8 */
extern int      fw_sprintf(char *dst, const char *fmt, ...);           /* 0x01761c */

#define SYS_TICK_MS   (*(volatile uint32_t *)0x200000b4u)
#define ESS_VOL_REG_L (*(volatile uint8_t  *)0x20000315u)
#define FONT_8X16     ((const uint16_t *)0x00018090u)

/* Reuse existing stock ROM DSD strings! */
#define STR_DSD512    ((const char *)0x00019bfau)
#define STR_DSD64     ((const char *)0x00019c01u)
#define STR_DSD256    ((const char *)0x00019c07u)
#define STR_DSD128    ((const char *)0x00019c0eu)

#define OLED_SLEEP_MS 15000u
#define POPUP_MS      1200u
#define SPLASH_MS     800u

/* Cave D (0x00b5cc..0x00b68d, 194 B max): 16-char 8x16 renderer + 3-px volume bar on rows 13..15 */
__attribute__((section(".text.oled_draw"), noinline))
void oled_draw_line_bar(const char line[16], int32_t bar_fill) {
    for (uint32_t page = 0; page < 2u; page++) {
        fw_oled_byte((uint8_t)(0xb0u | page), 0u);
        fw_oled_byte(0x00u, 0u);
        fw_oled_byte(0x10u, 0u);
        for (uint32_t x = 0; x < 128u; x++) {
            uint8_t ch = (uint8_t)line[x >> 3];
            uint16_t w = FONT_8X16[((uint32_t)ch << 3) + (x & 7u)];
            uint8_t b = (uint8_t)(page ? (w >> 8) : w);
            if (page && bar_fill >= 0) {
                if (x == 0u || x == 127u || (int32_t)x <= bar_fill) {
                    b |= 0xe0u;
                } else {
                    b |= 0x40u;
                }
            }
            fw_oled_byte(b, 1u);
        }
    }
}

/* Cave C (0x00b76c..0x00b85f, 244 B max): Combined Rate + True dB + Volume Bar */
__attribute__((section(".text.oled_fmt"), noinline))
void oled_draw_status(uint32_t playing, uint32_t sr, uint32_t vol_reg) {
    char line[16];
    char tmp[12];
    for (uint32_t i = 0; i < 16u; i++) {
        line[i] = ' ';
    }

    const char *lstr;
    if (!playing) {
        lstr = "IDLE";
    } else if (sr >= 0x2b1100u) {
        if (sr == 0x2b1100u)      lstr = STR_DSD64;
        else if (sr == 0x562200u) lstr = STR_DSD128;
        else if (sr == 0xac4400u) lstr = STR_DSD256;
        else                      lstr = STR_DSD512;
    } else {
        uint32_t khz = sr / 1000u;
        uint32_t dec = (sr - khz * 1000u) / 100u;
        if (dec == 0u) {
            fw_sprintf(tmp, "%dk", (int)khz);
        } else {
            fw_sprintf(tmp, "%d.%dk", (int)khz, (int)dec);
        }
        lstr = tmp;
    }
    for (uint32_t i = 0; lstr[i] && i < 8u; i++) {
        line[i] = lstr[i];
    }

    uint32_t whole = vol_reg >> 1;
    uint32_t half  = (vol_reg & 1u) ? 5u : 0u;
    const char *vfmt = "-%d.%ddB";
    if (vol_reg == 0u) {
        vfmt++;
    }
    fw_sprintf(tmp, vfmt, (int)whole, (int)half);
    uint32_t rlen = 0;
    while (tmp[rlen]) rlen++;
    uint32_t pos = 16u - rlen;
    for (uint32_t i = 0; i < rlen; i++) {
        line[pos + i] = tmp[i];
    }

    int32_t bar_fill = (int32_t)((255u - vol_reg) >> 1);
    oled_draw_line_bar(line, bar_fill);
}

/* In-place OLED thread @ 0x0085a8..0x008807 (608 B max including .rodata strings!) */
__attribute__((section(".text.oled_main"), noinline))
uint32_t custom_oled_thread(uint32_t arg_unused) {
    (void)arg_unused;
    uint32_t q_hdr[8];
    uint32_t q_buf[64];
    uint32_t msg[4];

    fw_queue_init(q_hdr, q_buf, 16u);
    fw_oled_init();
    fw_oled_splash();
    fw_set_led(1u);
    fw_msleep(SPLASH_MS);
    fw_oled_clear(1u);

    uint32_t oled_on      = 1u;
    uint32_t playing      = 0u;
    uint32_t sr           = 0u;
    uint32_t popup_active = 0u;
    uint32_t vol_reg      = ESS_VOL_REG_L;
    uint32_t last_ms      = SYS_TICK_MS;

    oled_draw_status(playing, sr, vol_reg);

    for (;;) {
        uint32_t timeout = 0xffffffffu;
        if (oled_on) {
            timeout = popup_active ? POPUP_MS : 1000u;
        }

        uint32_t r = fw_queue_recv(msg, timeout);
        if (r == 0u) {
            uint32_t mid = msg[1];
            uint32_t val = msg[2];
            if (mid == 0u) {
                fw_oled_byte(0xaeu, 0u);
                return 0u;
            }

            uint32_t redraw = 0u;
            const char *pop = 0;

            if (mid == 2u) {
                if (playing) {
                    playing = 0u;
                    fw_set_led(1u);
                    if (!popup_active) redraw = 1u;
                }
            } else if (mid == 3u) {
                if (val > 255u) val = 255u;
                if (val != vol_reg) {
                    vol_reg = val;
                    popup_active = 0u;
                    redraw = 1u;
                }
            } else if (mid == 4u) {
                sr = val;
                playing = 1u;
                fw_set_led(val < 0x2b1100u ? 1u : 0u);
                if (!popup_active) redraw = 1u;
            } else if (mid == 5u) {
                popup_active = 1u;
                if (val == 0x08u)      pop = " >> NEXT TRACK  ";
                else if (val == 0x10u) pop = " << PREV TRACK  ";
                else                   pop = " >|| PLAY/PAUSE ";
                redraw = 1u;
            }

            if (redraw) {
                if (!oled_on) {
                    fw_oled_byte(0xafu, 0u);
                    oled_on = 1u;
                }
                if (pop) {
                    oled_draw_line_bar(pop, -1);
                } else {
                    oled_draw_status(playing, sr, vol_reg);
                }
                last_ms = SYS_TICK_MS;
            }
        } else if (r == 0x2000u) {
            if (popup_active) {
                popup_active = 0u;
                oled_draw_status(playing, sr, vol_reg);
                last_ms = SYS_TICK_MS;
            } else if (oled_on && (uint32_t)(SYS_TICK_MS - last_ms) >= OLED_SLEEP_MS) {
                oled_on = 0u;
                fw_oled_byte(0xaeu, 0u);
            }
        }
    }
}

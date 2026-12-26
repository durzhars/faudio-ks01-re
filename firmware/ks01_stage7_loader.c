/*
 * ks01_stage7_loader.c - Minimal Stage 7 Boot Loader Hook:
 *   - .sec_lcd_entry + .sec_lcd_fb (0x0085a8..0x008807, <= 608 B in 0x008000):
 *       Tries oui_try_run(arg) first (zero stack overhead); falls back cleanly to
 *       Stage 6 built-in OLED thread if 0x01b000 is blank/non-OUI1/corrupt.
 *   - .sec_oui_entry + .sec_oui (0x00c970..0x00ca7f, <= 272 B in 0x00c000):
 *       Reads QSPI 0x01b000..0x01dfff ("OUI1") into ITCM 0x0001b000..0x0001deff,
 *       verifies FNV-1a 32-bit CRC directly by reading back from ITCM, runs dsb/isb,
 *       and enters oui_lcd_thread(arg) at 0x0001b001.
 *
 * ZERO touches to 0x00a000, 0x00b000, 0x00d000, 0x00f000, 0x011000!
 */
#include <stdint.h>

extern void     fw_queue_init(void *hdr, void *buf, uint32_t n);                 /* 0x00e688 */
extern uint32_t fw_queue_recv(uint32_t msg[4], uint32_t timeout_ms);             /* 0x016130 */
extern void     fw_msleep(uint32_t ms);                                          /* 0x017058 */
extern void     fw_oled_init(void);                                              /* 0x00fa40 */
extern void     fw_boot_splash(void);                                            /* 0x00f780 */
extern void     fw_oled_clear(uint32_t full);                                    /* 0x008938 */
extern void     fw_set_pcm_led(uint8_t is_pcm);                                  /* 0x00fed8 */
extern uint32_t fw_nor_read_page(uint32_t port, uint32_t addr, uint32_t mode, void *buf); /* 0x00daa8 */

/* Stable Stage 6 helper addresses (identical across Stage 6 v3, v4, and v5!) */
extern void     s6_oled_apply_hw(void);                                          /* 0x00af8c */
extern void     s6_oled_set_power(uint32_t on);                                  /* 0x00b5dc */
extern void     s6_draw_combined(uint32_t playing, uint32_t rate, uint32_t vol); /* 0x00acd4 */
extern void     s6_draw_popup_idx(uint32_t idx);                                 /* 0x00ad78 */
extern uint32_t s6_menu_handle(uint32_t ev);                                     /* 0x00f850 */

#define TICK_MS         (*(volatile uint32_t *)0x200000b4u)
#define ESS_REG_SHADOW  ((volatile uint8_t   *)0x20000306u)
#define ST_BASE         ((volatile uint8_t   *)0x20000360u)
#define RT_SLP_TBL      ((const uint8_t      *)0x0000b3fbu) /* RT @ 0x00b368 + 0x93 */

#define OUI_NOR_ADDR    0x0001b000u
#define OUI_ITCM_BASE   0x0001b000u
#define OUI_MAGIC       0x3149554fu /* "OUI1" */
#define OUI_MAX_LEN     12032u      /* 47 x 256 B pages (3 sectors - 256 B header) */

#define T_SPLASH_MS     500u
#define T_POPUP_MS      1200u

__attribute__((section(".sec_oui"), noinline))
static uint32_t oui_load(void) {
    uint8_t pg[256];
    if (fw_nor_read_page(0u, OUI_NOR_ADDR, 0u, pg) != 0u) return 0u;
    uint32_t magic = *(uint32_t *)(pg + 0u);
    uint32_t len   = *(uint32_t *)(pg + 4u);
    uint32_t entry = *(uint32_t *)(pg + 8u);
    uint32_t want  = *(uint32_t *)(pg + 12u);
    if (magic != OUI_MAGIC || len == 0u || len > OUI_MAX_LEN || (len & 255u) != 0u ||
        entry != (OUI_ITCM_BASE | 1u))
        return 0u;

    volatile uint32_t *dst = (volatile uint32_t *)OUI_ITCM_BASE;
    for (uint32_t off = 0u; off < len; off += 256u) {
        if (fw_nor_read_page(0u, OUI_NOR_ADDR + 256u + off, 0u, pg) != 0u) return 0u;
        const uint32_t *src = (const uint32_t *)pg;
        for (uint32_t w = 0u; w < 64u; w++) dst[(off >> 2) + w] = src[w];
    }

    const volatile uint8_t *itcm = (const volatile uint8_t *)OUI_ITCM_BASE;
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0u; i < len; i++) {
        h ^= itcm[i];
        h *= 0x01000193u;
    }
    if (h != want) return 0u;
    __asm__ volatile("dsb\n\tisb" ::: "memory");
    return 1u;
}

__attribute__((section(".sec_oui_entry"), noinline))
uint32_t oui_try_run(uint32_t arg) {
    if (!oui_load()) return 0u;
    ((uint32_t (*)(uint32_t))(OUI_ITCM_BASE | 1u))(arg);
    return 1u;
}

__attribute__((section(".sec_lcd_fb"), noinline))
static uint32_t custom_lcd_fallback(uint32_t arg) {
    (void)arg;
    uint32_t q_hdr[8];
    uint32_t q_buf[64];
    uint32_t msg[4];

    fw_queue_init(q_hdr, q_buf, 16u);
    fw_oled_init();
    s6_oled_apply_hw();
    fw_boot_splash();
    fw_set_pcm_led(1u);
    fw_msleep(T_SPLASH_MS);
    fw_oled_clear(1u);

    uint32_t oled_on = 1u, playing = 0u, rate = 0u, popup_on = 0u;
    uint32_t vol_att = ESS_REG_SHADOW[15];
    uint32_t popup_tick = 0u, act_tick = TICK_MS;
    volatile uint8_t *const st = ST_BASE;
    s6_draw_combined(playing, rate, vol_att);

    for (;;) {
        uint32_t timeout = 0xffffffffu;
        if (oled_on && !st[0x12]) {
            uint32_t now = TICK_MS;
            if (popup_on) {
                uint32_t el = now - popup_tick;
                if (el >= T_POPUP_MS) {
                    popup_on = 0u;
                    vol_att = ESS_REG_SHADOW[15];
                    s6_draw_combined(playing, rate, vol_att);
                    now = TICK_MS;
                } else {
                    timeout = T_POPUP_MS - el;
                }
            }
            if (!popup_on) {
                uint32_t slp = (uint32_t)RT_SLP_TBL[st[0x0a]] * 1000u;
                if (slp != 0u) {
                    uint32_t el = now - act_tick;
                    if (el >= slp) {
                        oled_on = 0u;
                        s6_oled_set_power(0u);
                        continue;
                    }
                    timeout = slp - el;
                }
            }
        }

        if (fw_queue_recv(msg, timeout) != 0u) continue;
        uint32_t id = msg[1], val = msg[2];
        if (id == 0u) { s6_oled_set_power(0u); return 0u; }
        if (id < 2u || id > 6u) continue;

        uint32_t woke = !oled_on;
        if (woke) { s6_oled_set_power(1u); oled_on = 1u; }

        if (id == 6u) {
            popup_on = 0u;
            uint32_t res = s6_menu_handle(val);
            act_tick = TICK_MS;
            if (res == 2u) { popup_on = 1u; popup_tick = act_tick; }
            else if (res == 1u) { vol_att = ESS_REG_SHADOW[15]; s6_draw_combined(playing, rate, vol_att); }
        } else if (id == 5u) {
            if (!st[0x12]) {
                popup_on = 1u; popup_tick = act_tick = TICK_MS;
                s6_draw_popup_idx((val == 0x08u) ? 1u : ((val == 0x10u) ? 2u : 0u));
            }
        } else {
            if (id == 2u) { playing = 0u; fw_set_pcm_led(1u); }
            else if (id == 4u) { playing = 1u; rate = val; fw_set_pcm_led(rate < 0x2b1100u); }
            else {
                if (val > 255u) val = 255u;
                if (val < st[0x10]) val = st[0x10];
                if (val == vol_att && !woke && !popup_on) continue;
                vol_att = val;
                popup_on = 0u;
            }
            if (!st[0x12]) {
                act_tick = TICK_MS;
                if (!popup_on) s6_draw_combined(playing, rate, vol_att);
            }
        }
    }
}

__attribute__((section(".sec_lcd_entry"), noinline))
uint32_t custom_lcd_thread(uint32_t arg) {
    if (oui_try_run(arg)) return 0u;
    return custom_lcd_fallback(arg);
}

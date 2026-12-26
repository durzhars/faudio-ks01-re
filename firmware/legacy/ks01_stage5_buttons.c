#include <stdint.h>

/* Fixed firmware entry points (linked at exact ITCM addresses) */
extern uint32_t fw_spawn_lcd(void);                                    /* 0x00e550 */
extern uint32_t fw_spawn_led(void);                                    /* 0x00e590 */
extern uint32_t fw_get_cur_thread(void);                               /* 0x017530 */
extern uint32_t fw_thread_create(void *desc, uint32_t arg, uint32_t f);/* 0x00c578 */
extern void     fw_queue_init(void *hdr, void *buf, uint32_t n);       /* 0x00e688 */
extern void     fw_gpio_irq_init(void);                                /* 0x00e320 */
extern uint32_t fw_queue_recv(uint32_t msg[4], uint32_t timeout_ms);   /* 0x016130 */
extern void     fw_queue_send(uint32_t thr, uint32_t id, uint32_t a, uint32_t b); /* 0x016170 */
extern void     fw_send_hid_key(uint8_t mask);                         /* 0x00fe38 */
extern void     fw_send_lcd_msg(uint32_t id, uint32_t arg);            /* 0x0156c8 */
extern void     fw_msleep(uint32_t ms);                                /* 0x017058 */
extern void     fw_nvic_disable(uint32_t irq);                         /* 0x009d58 */
extern void     fw_nvic_clear_pending(uint32_t irq);                   /* 0x009c90 */

#define GPIO1_DR       (*(volatile uint32_t *)0x401b8000u)
#define GPIO1_IMR      (*(volatile uint32_t *)0x401b8014u)
#define GPIO1_ISR      (*(volatile uint32_t *)0x401b8018u)
#define ISR_LAST_GPIO  (*(volatile uint32_t *)0x200002f4u)

#define THR_LCD_HANDLE (*(volatile uint32_t *)0x200002dcu)
#define THR_LED_HANDLE (*(volatile uint32_t *)0x200002f8u)
#define THR_BTN_HANDLE (*(volatile uint32_t *)0x200006e8u)

#define BTN_MASK       0x0cu
#define BTN_IDLE       0x0cu
#define BTN_VOL_UP     0x08u
#define BTN_VOL_DN     0x04u
#define BTN_BOTH       0x00u

#define T_DEBOUNCE_MS  10u
#define T_CLICK_MS     350u
#define T_HOLD_MS      500u
#define T_REPEAT_MS    50u

enum {
    S_IDLE      = 0,
    S_LOCKOUT   = 1,
    S_HOLD_WAIT = 2,
    S_REPEAT    = 3,
    S_TAP_WAIT  = 4,
};

struct thread_desc {
    uint32_t stack_ptr;
    uint32_t stack_size;
    uint32_t entry;
    uint8_t  prio;
    uint8_t  pad[3];
    uint32_t name_ptr;
};

static uint32_t custom_button_thread(uint32_t main_task);

/* Placed in Cave B (0x00b49c): replaces call to 0x00ee08 from MainTask @ 0x00f24e */
__attribute__((section(".text.entry"), noinline))
void ui_init_wrapper(void) {
    THR_LCD_HANDLE = fw_spawn_lcd();
    THR_LED_HANDLE = fw_spawn_led();

    struct thread_desc desc;
    desc.stack_ptr  = 0x2000816cu;
    desc.stack_size = 0x400u;
    desc.entry      = (uint32_t)(uintptr_t)&custom_button_thread;
    desc.prio       = 9u;
    desc.name_ptr   = 0x00019c3du; /* "volume key ctrl" */

    THR_BTN_HANDLE = fw_thread_create(&desc, fw_get_cur_thread(), 0u);
}

/* Placed in Cave A (0x00b288): <= 382 bytes */
__attribute__((section(".text.btn"), noinline))
static uint32_t custom_button_thread(uint32_t main_task) {
    uint32_t q_hdr[8];      /* 32 B  */
    uint32_t q_buf[64];     /* 256 B */
    uint32_t msg[4];        /* 16 B  */

    fw_queue_init(q_hdr, q_buf, 16u);

    /* Wait until both buttons are released at boot (matches stock) */
    while ((GPIO1_DR & BTN_MASK) != BTN_IDLE) {
        uint32_t r = fw_queue_recv(msg, 50u);
        if (r == 0u && msg[1] == 0u) {
            goto exit_cleanup;
        }
    }

    fw_gpio_irq_init();

    uint32_t state       = S_IDLE;
    uint32_t prev_gpio   = BTN_IDLE;
    uint32_t pending_btn = BTN_IDLE;

    for (;;) {
        uint32_t timeout = 0xffffffffu;
        if (state == S_HOLD_WAIT) {
            timeout = T_HOLD_MS;
        } else if (state == S_REPEAT) {
            timeout = T_REPEAT_MS;
        } else if (state == S_TAP_WAIT) {
            timeout = T_CLICK_MS;
        }

        uint32_t r = fw_queue_recv(msg, timeout);

        if (r == 0u) {
            if (msg[1] == 0u) {
                break;
            }
            if (msg[1] != 1u) {
                continue;
            }

            /* Race-free 10 ms software debounce + IRQ re-arm */
            fw_msleep(T_DEBOUNCE_MS);
            GPIO1_ISR = BTN_MASK;
            uint32_t cur = GPIO1_DR & BTN_MASK;
            ISR_LAST_GPIO = cur;
            GPIO1_IMR |= BTN_MASK;

            if (cur == prev_gpio) {
                continue;
            }

            if (state == S_LOCKOUT) {
                if (cur == BTN_IDLE) {
                    state = S_IDLE;
                }
            } else if (cur == BTN_IDLE) {
                if (state == S_HOLD_WAIT) {
                    pending_btn = prev_gpio;
                    state = S_TAP_WAIT;
                } else {
                    state = S_IDLE;
                }
            } else {
                /* Button pressed: BTN_BOTH, BTN_VOL_UP, or BTN_VOL_DN */
                uint32_t hid = 0u;
                if (cur == BTN_BOTH || state == S_HOLD_WAIT) {
                    /* Simultaneous press OR fast rocker roll Vol+<->Vol- -> Play/Pause */
                    hid = 0x40u;
                } else if (state == S_TAP_WAIT) {
                    if (cur != pending_btn) {
                        hid = 0x40u; /* Alternating tap -> Play/Pause */
                    } else {
                        hid = (cur == BTN_VOL_DN) ? 0x10u : 0x08u; /* Prev / Next */
                    }
                } else {
                    state = S_HOLD_WAIT;
                }

                if (hid != 0u) {
                    fw_send_hid_key((uint8_t)hid);
                    fw_send_lcd_msg(5u, hid);
                    state = S_LOCKOUT;
                }
            }
            prev_gpio = cur;
        } else if (r == 0x2000u) {
            uint32_t vol_btn = 0u;
            if (state == S_TAP_WAIT) {
                vol_btn = pending_btn;
                state = S_IDLE;
            } else if (state == S_HOLD_WAIT || state == S_REPEAT) {
                uint32_t live = GPIO1_DR & BTN_MASK;
                if (live == prev_gpio) {
                    vol_btn = prev_gpio;
                    state = S_REPEAT;
                } else if (live == BTN_IDLE) {
                    state = S_IDLE;
                    prev_gpio = BTN_IDLE;
                }
            }
            if (vol_btn != 0u) {
                fw_queue_send(main_task, (vol_btn == BTN_VOL_UP) ? 1u : 2u, 0u, 0u);
            }
        }
    }

exit_cleanup:
    GPIO1_IMR = 0u;
    fw_nvic_disable(0x50u);
    fw_nvic_clear_pending(0x50u);
    return 0u;
}

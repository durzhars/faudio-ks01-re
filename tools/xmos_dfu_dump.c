/*
 * Read-only XMOS USB Audio DFU probe & upgrade-image uploader.
 *
 * Uses documented XMOS sw_usb_audio / lib_dfu control requests:
 *   - XMOS_DFU_RESETINTODFU (0xf2): switch from runtime audio mode to DFU mode
 *   - USB DFU 1.1 DFU_GETSTATUS (0x03), DFU_GETSTATE (0x05), DFU_CLRSTATUS (0x04)
 *   - USB DFU 1.1 DFU_UPLOAD (0x02): read upgrade image from flash (read-only)
 *   - XMOS_DFU_RESETFROMDFU (0xf3): exit DFU mode back to runtime audio mode
 *
 * Never issues DFU_DNLOAD or XMOS_DFU_REVERTFACTORY.
 */

#include <errno.h>
#include <libusb-1.0/libusb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define XMOS_VID                0x20b1

#define DFU_REQUEST_TO_DEV      0x21  /* OUT | CLASS | INTERFACE */
#define DFU_REQUEST_FROM_DEV    0xa1  /* IN  | CLASS | INTERFACE */

/* Standard USB DFU 1.1 requests (read-only subset) */
#define DFU_UPLOAD              0x02
#define DFU_GETSTATUS           0x03
#define DFU_CLRSTATUS           0x04
#define DFU_GETSTATE            0x05
#define DFU_ABORT               0x06

/* XMOS extended DFU requests */
#define XMOS_DFU_RESETINTODFU   0xf2
#define XMOS_DFU_RESETFROMDFU   0xf3

#define DFU_STATE_ERROR         10
#define USB_TIMEOUT_MS          2000

struct dfu_target {
    libusb_device *dev;
    uint16_t vid;
    uint16_t pid;
    uint16_t bcd_device;
    uint8_t bus;
    uint8_t addr;
    int iface_num;
    int alt_setting;
    uint8_t iface_proto; /* 1 = runtime, 2 = DFU mode */
    uint8_t bm_attributes;
    uint16_t transfer_size;
    uint16_t bcd_dfu;
};

static const char *dfu_state_name(uint8_t s) {
    static const char *names[] = {
        "appIDLE", "appDETACH", "dfuIDLE", "dfuDNLOAD-SYNC",
        "dfuDNBUSY", "dfuDNLOAD-IDLE", "dfuMANIFEST-SYNC", "dfuMANIFEST",
        "dfuMANIFEST-WAIT-RESET", "dfuUPLOAD-IDLE", "dfuERROR"
    };
    return (s < sizeof(names) / sizeof(names[0])) ? names[s] : "unknown";
}

static int find_xmos_dfu(libusb_context *ctx, struct dfu_target *out) {
    libusb_device **list = NULL;
    ssize_t cnt = libusb_get_device_list(ctx, &list);
    if (cnt < 0) {
        fprintf(stderr, "libusb_get_device_list failed: %s\n", libusb_error_name((int)cnt));
        return -1;
    }

    int found = 0;
    for (ssize_t i = 0; i < cnt && !found; i++) {
        libusb_device *dev = list[i];
        struct libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(dev, &desc) != 0)
            continue;
        if (desc.idVendor != XMOS_VID)
            continue;

        struct libusb_config_descriptor *cfg = NULL;
        if (libusb_get_active_config_descriptor(dev, &cfg) != 0)
            continue;

        for (uint8_t if_idx = 0; if_idx < cfg->bNumInterfaces && !found; if_idx++) {
            const struct libusb_interface *iface = &cfg->interface[if_idx];
            for (int a = 0; a < iface->num_altsetting && !found; a++) {
                const struct libusb_interface_descriptor *alt = &iface->altsetting[a];
                if (alt->bInterfaceClass == 0xfe && alt->bInterfaceSubClass == 0x01) {
                    memset(out, 0, sizeof(*out));
                    out->dev = libusb_ref_device(dev);
                    out->vid = desc.idVendor;
                    out->pid = desc.idProduct;
                    out->bcd_device = desc.bcdDevice;
                    out->bus = libusb_get_bus_number(dev);
                    out->addr = libusb_get_device_address(dev);
                    out->iface_num = alt->bInterfaceNumber;
                    out->alt_setting = alt->bAlternateSetting;
                    out->iface_proto = alt->bInterfaceProtocol;
                    out->transfer_size = 64;

                    /* Parse DFU functional descriptor (type 0x21) if present */
                    const unsigned char *ex = alt->extra;
                    int ex_len = alt->extra_length;
                    while (ex_len >= 2) {
                        uint8_t len = ex[0];
                        uint8_t type = ex[1];
                        if (len == 0 || len > ex_len)
                            break;
                        if (type == 0x21 && len >= 9) {
                            out->bm_attributes = ex[2];
                            out->transfer_size = (uint16_t)(ex[5] | (ex[6] << 8));
                            out->bcd_dfu = (uint16_t)(ex[7] | (ex[8] << 8));
                        }
                        ex += len;
                        ex_len -= len;
                    }
                    found = 1;
                }
            }
        }
        libusb_free_config_descriptor(cfg);
    }

    libusb_free_device_list(list, 1);
    return found ? 0 : 1;
}

static void print_target(const struct dfu_target *t) {
    printf("Found XMOS DFU device: %04x:%04x (bcdDevice=%04x) bus=%u addr=%u\n",
           t->vid, t->pid, t->bcd_device, t->bus, t->addr);
    printf("  DFU interface=%d alt=%d proto=%u (%s) bmAttributes=0x%02x wTransferSize=%u bcdDFU=%04x\n",
           t->iface_num, t->alt_setting, t->iface_proto,
           t->iface_proto == 1 ? "Run-Time" : (t->iface_proto == 2 ? "DFU Mode" : "Other"),
           t->bm_attributes, t->transfer_size, t->bcd_dfu);
}

static int dfu_get_status(libusb_device_handle *h, int iface, uint8_t buf[6]) {
    int r = libusb_control_transfer(h, DFU_REQUEST_FROM_DEV, DFU_GETSTATUS,
                                    0, (uint16_t)iface, buf, 6, USB_TIMEOUT_MS);
    if (r == 6) {
        uint32_t poll_ms = (uint32_t)buf[1] | ((uint32_t)buf[2] << 8) | ((uint32_t)buf[3] << 16);
        printf("  DFU_GETSTATUS: status=%u state=%u (%s) poll=%ums\n",
               buf[0], buf[4], dfu_state_name(buf[4]), poll_ms);
    } else {
        printf("  DFU_GETSTATUS failed: %d (%s)\n", r, libusb_error_name(r));
    }
    return r;
}

static int dfu_get_state(libusb_device_handle *h, int iface, uint8_t *state) {
    int r = libusb_control_transfer(h, DFU_REQUEST_FROM_DEV, DFU_GETSTATE,
                                    0, (uint16_t)iface, state, 1, USB_TIMEOUT_MS);
    if (r == 1) {
        printf("  DFU_GETSTATE: state=%u (%s)\n", *state, dfu_state_name(*state));
    } else {
        printf("  DFU_GETSTATE failed: %d (%s)\n", r, libusb_error_name(r));
    }
    return r;
}

static int wait_for_proto(libusb_context *ctx, uint8_t wanted_proto, int timeout_sec, struct dfu_target *out) {
    for (int i = 0; i < timeout_sec * 4; i++) {
        usleep(250000);
        struct dfu_target t;
        if (find_xmos_dfu(ctx, &t) == 0) {
            if (t.iface_proto == wanted_proto) {
                *out = t;
                return 0;
            }
            libusb_unref_device(t.dev);
        }
    }
    return -1;
}

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage: sudo %s [options] [output.bin]\n"
            "Options:\n"
            "  --probe        Inspect DFU interface and status without changing mode\n"
            "  --stay-in-dfu  Do not send XMOS_DFU_RESETFROMDFU after upload\n"
            "  --exit-dfu     Send XMOS_DFU_RESETFROMDFU if device is currently in DFU mode\n"
            "Default: enter DFU via XMOS_DFU_RESETINTODFU (0xf2), run DFU_UPLOAD to output.bin\n"
            "         (default: xmos_upgrade_dump.bin), then exit back to audio mode.\n",
            prog);
}

int main(int argc, char **argv) {
    int probe_only = 0;
    int stay_in_dfu = 0;
    int exit_only = 0;
    const char *out_path = "xmos_upgrade_dump.bin";

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--probe") == 0) {
            probe_only = 1;
        } else if (strcmp(argv[i], "--stay-in-dfu") == 0) {
            stay_in_dfu = 1;
        } else if (strcmp(argv[i], "--exit-dfu") == 0) {
            exit_only = 1;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else if (argv[i][0] != '-') {
            out_path = argv[i];
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    libusb_context *ctx = NULL;
    int r = libusb_init(&ctx);
    if (r != 0) {
        fprintf(stderr, "libusb_init failed: %s\n", libusb_error_name(r));
        return 1;
    }

    struct dfu_target target;
    r = find_xmos_dfu(ctx, &target);
    if (r != 0) {
        fprintf(stderr, "No XMOS (VID 0x%04x) DFU-capable device found.\n", XMOS_VID);
        libusb_exit(ctx);
        return 1;
    }
    print_target(&target);

    libusb_device_handle *h = NULL;
    r = libusb_open(target.dev, &h);
    if (r != 0) {
        fprintf(stderr, "libusb_open failed: %s (run with sudo?)\n", libusb_error_name(r));
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 1;
    }

    libusb_set_auto_detach_kernel_driver(h, 1);
    r = libusb_claim_interface(h, target.iface_num);
    if (r != 0) {
        fprintf(stderr, "libusb_claim_interface(%d) failed: %s\n", target.iface_num, libusb_error_name(r));
        libusb_close(h);
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 1;
    }

    if (probe_only) {
        uint8_t status[6] = {0};
        uint8_t state = 0;
        dfu_get_status(h, target.iface_num, status);
        dfu_get_state(h, target.iface_num, &state);
        libusb_release_interface(h, target.iface_num);
        libusb_close(h);
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 0;
    }

    if (exit_only) {
        if (target.iface_proto != 2) {
            printf("Device is not in DFU mode (proto=%u); nothing to exit.\n", target.iface_proto);
        } else {
            printf("Sending XMOS_DFU_RESETFROMDFU (0x21, 0xf3, iface=%d)...\n", target.iface_num);
            r = libusb_control_transfer(h, DFU_REQUEST_TO_DEV, XMOS_DFU_RESETFROMDFU,
                                        0, (uint16_t)target.iface_num, NULL, 0, USB_TIMEOUT_MS);
            printf("  result: %d (%s)\n", r, r < 0 ? libusb_error_name(r) : "OK");
        }
        libusb_release_interface(h, target.iface_num);
        libusb_close(h);
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 0;
    }

    /* Step 1: Enter DFU mode if currently in Runtime mode */
    if (target.iface_proto == 1) {
        printf("Device is in Run-Time mode. Sending XMOS_DFU_RESETINTODFU (0x21, 0xf2, iface=%d)...\n",
               target.iface_num);
        r = libusb_control_transfer(h, DFU_REQUEST_TO_DEV, XMOS_DFU_RESETINTODFU,
                                    0, (uint16_t)target.iface_num, NULL, 0, USB_TIMEOUT_MS);
        printf("  XMOS_DFU_RESETINTODFU result: %d (%s)\n", r, r < 0 ? libusb_error_name(r) : "OK");

        if (r == LIBUSB_ERROR_PIPE) {
            fprintf(stderr,
                    "Device STALLED XMOS_DFU_RESETINTODFU (0xf2).\n"
                    "This firmware either disables runtime DFU entry or uses a non-standard/vendor-locked DFU trigger.\n");
            libusb_release_interface(h, target.iface_num);
            libusb_close(h);
            libusb_unref_device(target.dev);
            libusb_exit(ctx);
            return 2;
        }

        libusb_release_interface(h, target.iface_num);

        struct dfu_target dfu_dev;
        printf("Waiting for device to re-enumerate in DFU mode (proto=2)...\n");
        if (wait_for_proto(ctx, 2, 2, &dfu_dev) != 0) {
            if (r == 0) {
                printf("Device ACKed 0xf2 but did not self-detach; issuing USB bus reset...\n");
                int rr = libusb_reset_device(h);
                printf("  libusb_reset_device result: %d (%s)\n", rr, rr < 0 ? libusb_error_name(rr) : "OK");
            }
            libusb_close(h);
            libusb_unref_device(target.dev);
            h = NULL;

            if (wait_for_proto(ctx, 2, 5, &dfu_dev) != 0) {
                /* Check if still present in runtime mode */
                struct dfu_target cur;
                if (find_xmos_dfu(ctx, &cur) == 0) {
                    fprintf(stderr, "Device did not switch to DFU mode (still proto=%u).\n", cur.iface_proto);
                    print_target(&cur);
                    libusb_unref_device(cur.dev);
                } else {
                    fprintf(stderr, "Timed out waiting for XMOS device to re-enumerate.\n");
                }
                libusb_exit(ctx);
                return 3;
            }
        } else {
            libusb_close(h);
            libusb_unref_device(target.dev);
            h = NULL;
        }
        target = dfu_dev;

        print_target(&target);
        r = libusb_open(target.dev, &h);
        if (r != 0) {
            fprintf(stderr, "libusb_open (DFU mode) failed: %s\n", libusb_error_name(r));
            libusb_unref_device(target.dev);
            libusb_exit(ctx);
            return 1;
        }
        libusb_set_auto_detach_kernel_driver(h, 1);
        r = libusb_claim_interface(h, target.iface_num);
        if (r != 0) {
            fprintf(stderr, "libusb_claim_interface(%d) in DFU mode failed: %s\n",
                    target.iface_num, libusb_error_name(r));
            libusb_close(h);
            libusb_unref_device(target.dev);
            libusb_exit(ctx);
            return 1;
        }
    }

    /* Step 2: Query DFU status & perform DFU_UPLOAD */
    uint8_t status[6] = {0};
    if (dfu_get_status(h, target.iface_num, status) == 6 && status[4] == DFU_STATE_ERROR) {
        printf("Clearing dfuERROR state...\n");
        libusb_control_transfer(h, DFU_REQUEST_TO_DEV, DFU_CLRSTATUS,
                                0, (uint16_t)target.iface_num, NULL, 0, USB_TIMEOUT_MS);
        dfu_get_status(h, target.iface_num, status);
    }

    uint16_t xfer = target.transfer_size ? target.transfer_size : 64;
    uint8_t *buf = malloc(xfer);
    if (!buf) {
        fprintf(stderr, "Out of memory\n");
        libusb_release_interface(h, target.iface_num);
        libusb_close(h);
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 1;
    }

    FILE *fp = fopen(out_path, "wb");
    if (!fp) {
        fprintf(stderr, "Failed to open %s: %s\n", out_path, strerror(errno));
        free(buf);
        libusb_release_interface(h, target.iface_num);
        libusb_close(h);
        libusb_unref_device(target.dev);
        libusb_exit(ctx);
        return 1;
    }

    printf("Starting DFU_UPLOAD (wTransferSize=%u) -> %s\n", xfer, out_path);
    size_t total_bytes = 0;
    uint16_t block = 0;
    int upload_err = 0;

    for (;;) {
        r = libusb_control_transfer(h, DFU_REQUEST_FROM_DEV, DFU_UPLOAD,
                                    block, (uint16_t)target.iface_num, buf, xfer, USB_TIMEOUT_MS);
        if (r < 0) {
            fprintf(stderr, "  DFU_UPLOAD block %u failed: %d (%s)\n",
                    block, r, libusb_error_name(r));
            upload_err = r;
            break;
        }
        if (r > 0) {
            if (fwrite(buf, 1, (size_t)r, fp) != (size_t)r) {
                fprintf(stderr, "Write error to %s\n", out_path);
                upload_err = -1;
                break;
            }
            total_bytes += (size_t)r;
        }
        if (r < xfer) {
            /* Short or zero-length packet marks end of upload */
            break;
        }
        block++;
        if ((block % 256) == 0) {
            printf("  ... %zu bytes read\n", total_bytes);
        }
    }

    fclose(fp);
    free(buf);

    if (upload_err == 0) {
        printf("DFU_UPLOAD complete: %zu bytes written to %s\n", total_bytes, out_path);
        if (total_bytes == 0) {
            printf("Note: 0 bytes means no upgrade image is currently present in the XMOS upgrade flash slot\n"
                   "      (only the factory image exists; XMOS DFU_UPLOAD only exposes the upgrade partition).\n");
        }
    }

    /* Step 3: Return device to normal runtime audio mode */
    if (!stay_in_dfu) {
        printf("Sending XMOS_DFU_RESETFROMDFU (0x21, 0xf3, iface=%d) to return to audio mode...\n",
               target.iface_num);
        r = libusb_control_transfer(h, DFU_REQUEST_TO_DEV, XMOS_DFU_RESETFROMDFU,
                                    0, (uint16_t)target.iface_num, NULL, 0, USB_TIMEOUT_MS);
        printf("  XMOS_DFU_RESETFROMDFU result: %d (%s)\n", r, r < 0 ? libusb_error_name(r) : "OK");
        libusb_release_interface(h, target.iface_num);

        struct dfu_target back;
        printf("Waiting for device to return to Run-Time audio mode...\n");
        if (wait_for_proto(ctx, 1, 2, &back) == 0) {
            libusb_close(h);
            libusb_unref_device(target.dev);
            print_target(&back);
            libusb_unref_device(back.dev);
        } else {
            if (r == 0) {
                int rr = libusb_reset_device(h);
                printf("  libusb_reset_device (exit DFU) result: %d (%s)\n",
                       rr, rr < 0 ? libusb_error_name(rr) : "OK");
            }
            libusb_close(h);
            libusb_unref_device(target.dev);
            if (wait_for_proto(ctx, 1, 5, &back) == 0) {
                print_target(&back);
                libusb_unref_device(back.dev);
            } else {
                printf("Device did not automatically return to Run-Time mode; power-cycle/replug USB if needed.\n");
            }
        }
    } else {
        libusb_release_interface(h, target.iface_num);
        libusb_close(h);
        libusb_unref_device(target.dev);
    }

    libusb_exit(ctx);
    return upload_err == 0 ? 0 : 4;
}

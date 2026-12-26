/*
 * ks01_qspi_dump.c - Strictly READ-ONLY QSPI NOR flash backup tool for F.Audio KS01
 *
 * Performs ZERO flash erases and ZERO flash writes.
 * 1. Triggers V19 VDFU mode (RAM-only) via GET_DESCRIPTOR(STRING, 0xD9, len=0x0234)
 *    on 20b1:0008, which re-enumerates as NXP HID SDP 1fc9:0130.
 * 2. Sends 0xa015 (FlexSPI NOR init + Read ID 0x90).
 * 3. Reads QSPI NOR flash via 0xa615 (seqIndex=0, standard 0x03 SPI read, 4 KB chunks)
 *    and writes the full backup image to the output file.
 * 4. Sends 0x0c0c (NVIC_SystemReset) to return to normal stock V19 audio mode.
 */

#include <errno.h>
#include <libusb-1.0/libusb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define AUDIO_VID 0x20b1
#define AUDIO_PID 0x0008

#define ADFU_VID  0x1fc9
#define ADFU_PID  0x0130

#define EP_IN     0x81
#define CHUNK_SZ  4096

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

static int sdp_send_cmd(libusb_device_handle *h, uint16_t cmd, uint32_t addr,
                        uint8_t fmt, uint32_t count, uint32_t data) {
    uint8_t pkt[17];
    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x01; /* HID Report ID 1 */
    put_be16(&pkt[1], cmd);
    put_be32(&pkt[3], addr);
    pkt[7] = fmt;
    put_be32(&pkt[8], count);
    put_le32(&pkt[12], data);
    pkt[16] = 0x00;

    /* HID SET_REPORT: bmRequestType=0x21, bRequest=0x09, wValue=0x0201 (Out, ID 1) */
    return libusb_control_transfer(h, 0x21, 0x09, 0x0201, 0, pkt, sizeof(pkt), 3000);
}

static int sdp_read_report3(libusb_device_handle *h, uint32_t *hab_status) {
    uint8_t buf[65];
    int xfer = 0;
    int r = libusb_interrupt_transfer(h, EP_IN, buf, sizeof(buf), &xfer, 3000);
    if (r < 0) return r;
    if (xfer < 5 || buf[0] != 0x03) {
        fprintf(stderr, "Unexpected Report 3: xfer=%d id=0x%02x\n", xfer, xfer > 0 ? buf[0] : 0);
        return -1;
    }
    if (hab_status) {
        *hab_status = ((uint32_t)buf[1] << 24) | ((uint32_t)buf[2] << 16) |
                      ((uint32_t)buf[3] << 8) | (uint32_t)buf[4];
    }
    return 0;
}

static int sdp_read_report4(libusb_device_handle *h, uint8_t *out64) {
    uint8_t buf[65];
    int xfer = 0;
    int r = libusb_interrupt_transfer(h, EP_IN, buf, sizeof(buf), &xfer, 3000);
    if (r < 0) return r;
    if (xfer < 2 || buf[0] != 0x04) {
        fprintf(stderr, "Unexpected Report 4: xfer=%d id=0x%02x\n", xfer, xfer > 0 ? buf[0] : 0);
        return -1;
    }
    int copy_len = xfer - 1;
    if (copy_len > 64) copy_len = 64;
    memset(out64, 0, 64);
    memcpy(out64, &buf[1], (size_t)copy_len);
    return copy_len;
}

static int trigger_vdfu(libusb_context *ctx) {
    libusb_device_handle *h = libusb_open_device_with_vid_pid(ctx, AUDIO_VID, AUDIO_PID);
    if (!h) {
        return 0; /* Not in audio mode; maybe already in ADFU mode */
    }
    printf("Found KS01 in audio mode (%04x:%04x). Sending VDFU switch request...\n",
           AUDIO_VID, AUDIO_PID);

    uint8_t dummy[0x0234];
    /* V19 VDFU trigger: GET_DESCRIPTOR(STRING, index=0xD9, wLength=0x0234) */
    int r = libusb_control_transfer(h, 0x80, 0x06, 0x03D9, 0x0000, dummy, sizeof(dummy), 2000);
    printf("  VDFU trigger returned %d (%s) [STALL/-9 is expected]\n",
           r, r < 0 ? libusb_error_name(r) : "OK");
    libusb_close(h);
    return 1;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <output.bin> [size_kb]\n", argv[0]);
        return 1;
    }
    const char *out_path = argv[1];
    uint32_t user_size_kb = (argc >= 3) ? (uint32_t)strtoul(argv[2], NULL, 0) : 0;

    libusb_context *ctx = NULL;
    if (libusb_init(&ctx) < 0) {
        fprintf(stderr, "libusb_init failed\n");
        return 1;
    }

    /* Step 1: Switch to ADFU if currently in audio mode */
    if (trigger_vdfu(ctx)) {
        printf("Waiting for KS01 to re-enumerate as %04x:%04x (ADFU/SDP)...\n",
               ADFU_VID, ADFU_PID);
    }

    libusb_device_handle *h = NULL;
    for (int tries = 0; tries < 30; tries++) {
        h = libusb_open_device_with_vid_pid(ctx, ADFU_VID, ADFU_PID);
        if (h) break;
        usleep(200000);
    }
    if (!h) {
        fprintf(stderr, "ERROR: Could not open ADFU device %04x:%04x.\n", ADFU_VID, ADFU_PID);
        libusb_exit(ctx);
        return 1;
    }

    libusb_set_auto_detach_kernel_driver(h, 1);
    int r = libusb_claim_interface(h, 0);
    if (r < 0) {
        fprintf(stderr, "ERROR: claim_interface(0) failed: %s\n", libusb_error_name(r));
        libusb_close(h);
        libusb_exit(ctx);
        return 1;
    }
    printf("Connected to KS01 ADFU (%04x:%04x).\n", ADFU_VID, ADFU_PID);

    /* Step 2: 0xa015 - Init FlexSPI NOR & Read Manufacturer/Device ID (0x90) */
    r = sdp_send_cmd(h, 0xa015, 0, 0, 0, 0);
    if (r < 0) {
        fprintf(stderr, "ERROR: 0xa015 send failed: %s\n", libusb_error_name(r));
        goto fail;
    }
    uint32_t hab = 0;
    if (sdp_read_report3(h, &hab) < 0) goto fail;
    uint8_t id_rep[64];
    if (sdp_read_report4(h, id_rep) < 0) goto fail;

    uint32_t init_status = (uint32_t)id_rep[0] | ((uint32_t)id_rep[1] << 8) |
                           ((uint32_t)id_rep[2] << 16) | ((uint32_t)id_rep[3] << 24);
    uint8_t mfg_id = id_rep[4];
    uint8_t dev_id = id_rep[5];
    printf("FlexSPI NOR init: HAB=0x%08x status=%u MfgID=0x%02x DevID=0x%02x\n",
           hab, init_status, mfg_id, dev_id);
    if (init_status != 0) {
        fprintf(stderr, "ERROR: FlexSPI NOR init returned non-zero status %u\n", init_status);
        goto fail;
    }

    /* Deduce flash size from SPI 0x90 REMS Device ID (e.g. 0x13=1MB, 0x14=2MB, 0x15=4MB) */
    uint32_t dump_bytes = 0;
    if (user_size_kb > 0) {
        dump_bytes = user_size_kb * 1024u;
    } else if (dev_id >= 0x10 && dev_id <= 0x17) {
        dump_bytes = 1u << (dev_id + 1);
    } else {
        dump_bytes = 1024u * 1024u; /* safe 1 MB fallback */
    }
    if (dump_bytes > 16u * 1024u * 1024u) dump_bytes = 16u * 1024u * 1024u;
    printf("Dumping %u bytes (%u KB) read-only to %s ...\n",
           dump_bytes, dump_bytes / 1024u, out_path);

    FILE *fp = fopen(out_path, "wb");
    if (!fp) {
        fprintf(stderr, "ERROR: fopen(%s): %s\n", out_path, strerror(errno));
        goto fail;
    }

    uint8_t chunk[CHUNK_SZ];
    for (uint32_t addr = 0; addr < dump_bytes; addr += CHUNK_SZ) {
        uint32_t len = (dump_bytes - addr >= CHUNK_SZ) ? CHUNK_SZ : (dump_bytes - addr);
        /* Round up to 256-byte page boundary if needed */
        if (len & 0xff) len = (len + 0xff) & ~0xffu;

        /* 0xa615: READ NOR FLASH, fmt=0 -> FlexSPI LUT seq 0 (standard 0x03 SPI read) */
        r = sdp_send_cmd(h, 0xa615, addr, 0x00, len, 0);
        if (r < 0) {
            fprintf(stderr, "\nERROR: 0xa615 at 0x%06x failed: %s\n", addr, libusb_error_name(r));
            fclose(fp);
            goto fail;
        }
        if (sdp_read_report3(h, &hab) < 0) {
            fclose(fp);
            goto fail;
        }

        uint32_t got = 0;
        while (got < len) {
            uint8_t rep4[64];
            int n = sdp_read_report4(h, rep4);
            if (n < 0) {
                fprintf(stderr, "\nERROR: read_report4 at 0x%06x+%u failed\n", addr, got);
                fclose(fp);
                goto fail;
            }
            uint32_t take = (len - got < (uint32_t)n) ? (len - got) : (uint32_t)n;
            memcpy(&chunk[got], rep4, take);
            got += take;
        }

        if (fwrite(chunk, 1, len, fp) != len) {
            fprintf(stderr, "\nERROR: fwrite failed\n");
            fclose(fp);
            goto fail;
        }

        if (addr == 0) {
            printf("  Header @ 0x000000: %02x %02x %02x %02x  %02x %02x %02x %02x (FCFB expected)\n",
                   chunk[0], chunk[1], chunk[2], chunk[3],
                   chunk[4], chunk[5], chunk[6], chunk[7]);
        }
        if ((addr & 0xffff) == 0 || addr + len >= dump_bytes) {
            printf("\r  Progress: %u / %u KB (%u%%)",
                   (addr + len) / 1024u, dump_bytes / 1024u,
                   (unsigned)((uint64_t)(addr + len) * 100u / dump_bytes));
            fflush(stdout);
        }
    }
    printf("\nDump complete! Wrote %u bytes to %s\n", dump_bytes, out_path);
    fclose(fp);

    /* Step 4: Try clean reboot via 0x0c0c (if it stays in ADFU, replug USB to return to audio mode) */
    printf("Requesting clean reboot (0x0c0c)...\n");
    r = sdp_send_cmd(h, 0x0c0c, 0, 0, 0, 0);
    if (r >= 0) {
        sdp_read_report3(h, &hab);
    }
    printf("Done. If the KS01 stays in ADFU mode, simply unplug and replug USB.\n");

    libusb_release_interface(h, 0);
    libusb_close(h);
    libusb_exit(ctx);
    return 0;

fail:
    libusb_release_interface(h, 0);
    libusb_close(h);
    libusb_exit(ctx);
    return 1;
}

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define main ks01_flasher_main
#include "../tools/ks01_patch_flash.c"
#undef main

int main(int argc, char **argv) {
    const char *dump_path = (argc >= 2) ? argv[1] : "local/backups/ks01_qspi_current.bin";
    const char *bak_path  = (argc >= 3) ? argv[2] : "local/backups/ks01_qspi_backup.bin";

    static uint8_t backup[QSPI_SIZE];
    static uint8_t cur[QSPI_SIZE];
    assert(load_and_validate_backup(bak_path, backup));

    FILE *f = fopen(dump_path, "rb");
    if (!f) {
        fprintf(stderr, "ERROR: cannot open dump %s\nUsage: %s [dump.bin] [stock_backup.bin]\n", dump_path, argv[0]);
        return 1;
    }
    assert(fread(cur, 1, QSPI_SIZE, f) == QSPI_SIZE);
    fclose(f);

    int errors = 0;

    printf("=== 1. Untouched Stock Boot/ITCM/ADFU Sectors (0x000000..0x01afff) ===\n");
    int untouched_ok = 0;
    for (uint32_t s = 0; s < 27; s++) {
        uint32_t addr = s * SECTOR_SZ;
        if (addr == SEC_PREBUF || addr == SEC_VOLCVT || addr == SEC_ESS ||
            addr == SEC_BAP_CODE || addr == SEC_PINPOL || addr == SEC_SWAP ||
            addr == SEC_CLOCK) continue;
        if (memcmp(&cur[addr], &backup[addr], SECTOR_SZ) == 0) {
            untouched_ok++;
        } else {
            printf("  [CORRUPT] 0x%06x differs from stock backup!\n", addr);
            errors++;
        }
    }
    printf("  20/20 untouched stock sectors (incl. 0x000000 FCFB, 0x001000 IVT, 0x002000 VecTbl, 0x012000..0x01afff ADFU/USB): %d/20 EXACT MATCH\n\n", untouched_ok);

    printf("=== 2. Patched ITCM Sectors (Exact 4096/4096-byte Recognizers) ===\n");
    uint8_t uf = 0; int om = -1;
    bool ok8 = identify_sec_008000(&cur[SEC_PREBUF], backup, &uf, &om);
    printf("  0x008000: %s -> prebuf=%s, OLED=%s\n", ok8 ? "EXACT MATCH" : "CORRUPT!",
           ok8 ? uframes_str(uf) : "?", ok8 ? oled_mode_str(om) : "?");
    if (!ok8) errors++;

    bool a_s3 = false; int a_ui = -1;
    bool oka = identify_sec_00a000(&cur[SEC_VOLCVT], backup, &a_s3, &a_ui);
    printf("  0x00a000: %s -> vol=%s, helpers=%s\n", oka ? "EXACT MATCH" : "CORRUPT!",
           a_s3 ? "PATCHED (0.5dB)" : "STOCK", oka ? a000_ui_str(a_ui) : "?");
    if (!oka) errors++;

    bool b_s3 = false; int b_bm = -1;
    bool okb = identify_sec_00b000(&cur[SEC_ESS], backup, &b_s3, &b_bm);
    printf("  0x00b000: %s -> ESS=%s, UI=%s\n", okb ? "EXACT MATCH" : "CORRUPT!",
           b_s3 ? "PATCHED (0.5dB+automute)" : "STOCK", okb ? btn_mode_str(b_bm) : "?");
    if (!okb) errors++;

    int c_bap = identify_sec_00c000(&cur[SEC_BAP_CODE], backup);
    printf("  0x00c000: %s -> %s\n", c_bap >= 0 ? "EXACT MATCH" : "CORRUPT!", c000_mode_str(c_bap));
    if (c_bap < 0) errors++;

    int d_lvl = identify_sector_level(SEC_PINPOL, &cur[SEC_PINPOL], backup);
    printf("  0x00d000: %s -> %s\n", d_lvl >= 0 ? "EXACT MATCH" : "CORRUPT!", level_label(d_lvl));
    if (d_lvl < 0) errors++;

    int f_base = -1, f_hook = -1;
    bool okf = identify_sec_00f000(&cur[SEC_SWAP], backup, &f_base, &f_hook);
    printf("  0x00f000: %s -> %s, ui=%s\n", okf ? "EXACT MATCH" : "CORRUPT!",
           okf ? level_label(f_base) : "?", okf ? f000_hook_str(f_hook) : "?");
    if (!okf) errors++;

    int clk_lvl = identify_sector_level(SEC_CLOCK, &cur[SEC_CLOCK], backup);
    printf("  0x011000: %s -> %s\n\n", clk_lvl >= 0 ? "EXACT MATCH" : "CORRUPT!", level_label(clk_lvl));
    if (clk_lvl < 0) errors++;

    printf("=== 3. Non-ITCM & Persistent Sectors ===\n");
    uint32_t bap_secs = print_bap_sector_status(&cur[SEC_OUI_START]);
    uint32_t spg_secs = print_spg_sector_status(&cur[SEC_SPG_START]);
    uint32_t cin_secs = print_cin_sector_status(&cur[SEC_CIN_START]);
    bool pack_ok = validate_oled_studio_pack(&cur[SEC_OUI_START], SEC_OUI_PACK_SZ);
    printf("  %-42s : %s\n", "validate_oled_studio_pack (110,592 B)", pack_ok ? "PASS (CRC + SPG2 + CIN1 valid)" : "FAIL!");
    if (!pack_ok || bap_secs != 3 || spg_secs != 12 || cin_secs != 12) errors++;

    /* Check free pool 0x036000..0x03bfff + scratch 0x03f000 are pristine 0xFF */
    int free_bad = 0;
    for (uint32_t a = 0x036000u; a < 0x03c000u; a++) if (cur[a] != 0xff) free_bad++;
    for (uint32_t a = 0x03f000u; a < 0x040000u; a++) if (cur[a] != 0xff) free_bad++;
    printf("  %-42s : %s (%d stray bytes)\n", "0x036000..0x03bfff + 0x03f000 (free/tmp)",
           free_bad == 0 ? "PRISTINE 0xFF (28 KB clean)" : "DIRTY!", free_bad);
    if (free_bad != 0) errors++;

    print_ovs_sector_status(&cur[SEC_OVS_ADDR]);
    print_splash_sector_status(&cur[SEC_SPLASH]);
    print_cfg_sector_status_ex(&cur[SEC_CFG], (a_ui >= 3 || b_bm >= 7));

    print_space_summary(om, a_ui, b_bm, c_bap, f_hook, bap_secs, spg_secs + cin_secs, 1u, &cur[SEC_SPLASH], &cur[SEC_CFG]);

    printf("\nTOTAL CORRUPTION / ANOMALY ERRORS ACROSS ALL 64 SECTORS (262,144 B): %d\n", errors);
    return errors == 0 ? 0 : 1;
}

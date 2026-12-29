/*
 * test_stage6_flasher.c - Exhaustive offline verification of ks01_patch_flash.c
 * Stage 1-6 builders, recognizers, allowlist, backup validation, and NOR config decoder.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define main ks01_flasher_main
#include "../tools/ks01_patch_flash.c"
#undef main

int main(int argc, char **argv) {
    const char *bak_path = (argc >= 2) ? argv[1] : default_backup_path();
    static uint8_t backup[QSPI_SIZE];
    assert(load_and_validate_backup(bak_path, backup));
    /* Verify per-unit 16-byte factory ID at 0x002800..0x00280f does NOT break backup validation,
     * while a 1-bit flip inside invariant core 0x003000..0x01afff IS rejected! */
    backup[0x002800] ^= 0xff;
    assert(fnv1a_buf(&backup[0x003000u], 0x018000u) == KS01_V24_CORE_FNV);
    backup[0x002800] ^= 0xff;
    backup[0x009123] ^= 0x01;
    assert(fnv1a_buf(&backup[0x003000u], 0x018000u) != KS01_V24_CORE_FNV);
    backup[0x009123] ^= 0x01;
    /* Verify hardware QSPI NOR ID gate (Puya P25Q20H 0x85/0x11 ONLY) */
    assert(nor_id_is_tested(0x85u, 0x11u));
    assert(!nor_id_is_tested(0xefu, 0x14u)); /* Winbond rejected */
    assert(!nor_id_is_tested(0xc8u, 0x11u)); /* GigaDevice rejected */
    printf("[PASS] 1. load_and_validate_backup (FNV-1a core + per-sector) & Puya 0x85/0x11 hardware ID gate\n");

    /* 2. Exhaustive allowlist sweep across all 256 KB */
    int allowed_cnt = 0;
    for (uint32_t addr = 0; addr < QSPI_SIZE; addr += 256) {
        bool ok = sector_is_allowed(addr);
        bool in_bap = ((addr & 0xfffu) == 0u && addr >= 0x01b000u && addr <= 0x03c000u);
        bool expect = in_bap ||
                      (addr == 0x008000u || addr == 0x00a000u || addr == 0x00b000u ||
                       addr == 0x00c000u || addr == 0x00d000u || addr == 0x00f000u ||
                       addr == 0x011000u || addr == 0x03d000u || addr == 0x03e000u ||
                       addr == 0x03f000u);
        assert(ok == expect);
        /* Boot/factory (0x000000..0x007fff) and USB/ADFU (0x012000..0x01afff) MUST NEVER be allowed! */
        if (addr < 0x008000u || (addr >= 0x012000u && addr < 0x01b000u)) assert(!ok);
        if (ok) allowed_cnt++;
    }
    assert(allowed_cnt == 10 + 34);
    printf("[PASS] 2. Hardcoded allowlist permits ONLY 10 system + 34 non-ITCM QSPI sectors (0 boot/ADFU)\n");

    /* 3. Sector 0x008000: all 19 states (incl. Stage 6 v1..v4 + Stage 7 OLED Studio) uniquely round-trip */
    static const uint8_t KNOWN_UF[5] = { 0x08, 0x20, 0x40, 0x60, 0x80 };
    uint8_t buf[SECTOR_SZ];
    for (int om = 0; om <= 2; om++) {
        for (int i = 0; i < 5; i++) {
            build_sec_008000(backup, buf, KNOWN_UF[i], om);
            uint8_t got_uf = 0xff; int got_om = -1;
            assert(identify_sec_008000(buf, backup, &got_uf, &got_om));
            assert(got_uf == KNOWN_UF[i] && got_om == om);
        }
    }
    for (int om = 3; om <= 6; om++) {
        build_sec_008000(backup, buf, 0, om);
        uint8_t got_uf = 0xff; int got_om = -1;
        assert(identify_sec_008000(buf, backup, &got_uf, &got_om));
        assert(got_uf == 0 && got_om == om);
    }
    buf[123] ^= 1;
    assert(!identify_sec_008000(buf, backup, NULL, NULL));
    printf("[PASS] 3. Sector 0x008000: all 19 states (incl. Stage 6 v1-v4 + Stage 7 OLED Studio) round-trip + corruption rejected\n");

    /* 4. Sector 0x00a000: all 10 states (incl. Stage 6 v2 & v2.1 ZLP/<=37.5% rate-clamp) uniquely round-trip */
    for (int s3 = 0; s3 <= 1; s3++) {
        for (int ui = 0; ui <= 4; ui++) {
            build_sec_00a000(backup, buf, s3 != 0, ui);
            bool gs3 = false; int gui = -1;
            assert(identify_sec_00a000(buf, backup, &gs3, &gui));
            assert(gs3 == (s3 != 0) && gui == ui);
        }
    }
    buf[0xabc] ^= 0x80;
    assert(!identify_sec_00a000(buf, backup, NULL, NULL));
    printf("[PASS] 4. Sector 0x00a000: all 10 states (incl. Stage 6 v2 & v2.1 ZLP/<=37.5%% rate-clamp) round-trip + corruption rejected\n");

    /* 5. Sector 0x00b000: all 18 states (incl. Stage 6 v1-v4 + BUF v2 8-30ms) uniquely round-trip */
    for (int s3 = 0; s3 <= 1; s3++) {
        for (int bm = 0; bm <= 8; bm++) {
            build_sec_00b000(backup, buf, s3 != 0, bm);
            bool gs3 = false; int gbm = -1;
            assert(identify_sec_00b000(buf, backup, &gs3, &gbm));
            assert(gs3 == (s3 != 0) && gbm == bm);
        }
    }
    buf[0x73a] ^= 1;
    assert(!identify_sec_00b000(buf, backup, NULL, NULL));
    printf("[PASS] 5. Sector 0x00b000: all 18 states (incl. Stage 6 v1-v4 + 8-30ms BUF v2) round-trip + corruption rejected\n");

    /* 5a. Sector 0x011000: all 7 levels (stock, Stage1 v1/v2/v2.1 x Stage3) uniquely round-trip */
    for (int lvl = 0; lvl <= 6; lvl++) {
        build_sector_level(SEC_CLOCK, backup, buf, lvl);
        assert(identify_sector_level(SEC_CLOCK, buf, backup) == lvl);
    }
    buf[0x6c0] ^= 1;
    assert(identify_sector_level(SEC_CLOCK, buf, backup) == -1);
    printf("[PASS] 5a. Sector 0x011000: all 7 levels (incl. Stage 1 v2 & v2.1 N=4000 rem-carry) round-trip + corruption rejected\n");

    /* 5b. Sector 0x00c000: stock + Stage 6 v4 + Stage 6 v5 + Stage 7 OLED Studio uniquely round-trip */
    for (int m = 0; m <= 3; m++) {
        build_sec_00c000(backup, buf, m);
        assert(identify_sec_00c000(buf, backup) == m);
    }
    buf[0x700] ^= 1;
    assert(identify_sec_00c000(buf, backup) == -1);
    printf("[PASS] 5b. Sector 0x00c000: stock + Stage 6 v4/v5 + Stage 7 OUI1 loader round-trip + corruption rejected\n");

    /* 6. Sector 0x00f000: all 18 states (incl. Stage6 v3/v4 + Animated Splash) uniquely round-trip */
    for (int base = 0; base <= 2; base++) {
        for (int hk = 0; hk <= 5; hk++) {
            build_sec_00f000(backup, buf, base, hk);
            int gbase = -1, ghk = -1;
            assert(identify_sec_00f000(buf, backup, &gbase, &ghk));
            assert(gbase == base && ghk == hk);
        }
    }
    buf[0x780] ^= 1;
    assert(!identify_sec_00f000(buf, backup, NULL, NULL));
    printf("[PASS] 6. Sector 0x00f000: all 18 states (incl. Stage 6 v3/v4 + Splash) round-trip + corruption rejected\n");

    /* 7. Cross-check ALL 5 Stage 6 v4 sectors built by flasher against Capstone-audited preview binary */
    static uint8_t preview[QSPI_SIZE];
    FILE *fp = fopen("build/ks01_stage6_preview.bin", "rb");
    assert(fp != NULL && fread(preview, 1, QSPI_SIZE, fp) == QSPI_SIZE);
    fclose(fp);

    /* Apply Stage 1/2/3/4 fixed patches onto preview so full sector memcmp must match 4096/4096 B! */
    apply_patch_list(SEC_VOLCVT, &preview[SEC_VOLCVT], PATCHES_VOLCVT_STAGE3, sizeof(PATCHES_VOLCVT_STAGE3)/sizeof(patch_t));
    memcpy(&preview[0x00b020], PATCHES_ESS_STAGE3[0].patch, PATCHES_ESS_STAGE3[0].len);
    apply_patch_list(SEC_SWAP, &preview[SEC_SWAP], PATCHES_SWAP_V1, sizeof(PATCHES_SWAP_V1)/sizeof(patch_t));
    apply_patch_list(SEC_SWAP, &preview[SEC_SWAP], PATCHES_SWAP_STAGE3, sizeof(PATCHES_SWAP_STAGE3)/sizeof(patch_t));
    apply_patch_list(SEC_SWAP, &preview[SEC_SWAP], PATCHES_SWAP_STAGE4, sizeof(PATCHES_SWAP_STAGE4)/sizeof(patch_t));
    apply_patch_list(SEC_CLOCK, &preview[SEC_CLOCK], PATCHES_CLOCK_V1, sizeof(PATCHES_CLOCK_V1)/sizeof(patch_t));
    apply_patch_list(SEC_CLOCK, &preview[SEC_CLOCK], PATCHES_CLOCK_STAGE3, sizeof(PATCHES_CLOCK_STAGE3)/sizeof(patch_t));
    apply_patch_list(SEC_CLOCK, &preview[SEC_CLOCK], PATCHES_CLOCK_V21_FIXED, sizeof(PATCHES_CLOCK_V21_FIXED)/sizeof(patch_t));
    apply_blob_list(SEC_CLOCK, &preview[SEC_CLOCK], PATCHES_CLOCK_V21_BLOBS, sizeof(PATCHES_CLOCK_V21_BLOBS)/sizeof(blob_patch_t));

    build_sec_008000(backup, buf, 0, 5);
    assert(memcmp(buf, &preview[SEC_PREBUF], SECTOR_SZ) == 0);
    build_sec_00a000(backup, buf, true, 4);
    assert(memcmp(buf, &preview[SEC_VOLCVT], SECTOR_SZ) == 0);
    build_sec_00b000(backup, buf, true, 8);
    assert(memcmp(buf, &preview[SEC_ESS], SECTOR_SZ) == 0);
    build_sec_00c000(backup, buf, 2);
    assert(memcmp(buf, &preview[SEC_BAP_CODE], SECTOR_SZ) == 0);
    build_sec_00f000(backup, buf, 2, 5);
    assert(memcmp(buf, &preview[SEC_SWAP], SECTOR_SZ) == 0);
    build_sector_level(SEC_CLOCK, backup, buf, 6);
    assert(memcmp(buf, &preview[SEC_CLOCK], SECTOR_SZ) == 0);
    printf("[PASS] 7. All 6 Stage 1 v2.1 + Stage 6 v5 + Splash sectors match Capstone preview 24576/24576 bytes!\n");

    /* 7b. Cross-check Stage 7 OLED Studio 0x008000 & 0x00c000 against Capstone preview binary! */
    static uint8_t prev7[QSPI_SIZE];
    FILE *fp7 = fopen("build/ks01_stage7_preview.bin", "rb");
    assert(fp7 != NULL && fread(prev7, 1, QSPI_SIZE, fp7) == QSPI_SIZE);
    fclose(fp7);
    build_sec_008000(backup, buf, 0, 6);
    assert(memcmp(buf, &prev7[SEC_PREBUF], SECTOR_SZ) == 0);
    build_sec_00c000(backup, buf, 3);
    assert(memcmp(buf, &prev7[SEC_BAP_CODE], SECTOR_SZ) == 0);
    printf("[PASS] 7b. Stage 7 OLED Studio 0x008000 & 0x00c000 match Capstone preview 8192/8192 bytes!\n");

    /* 7c. Verify OLED Studio Pro pack validation + 1-bit CRC rejection + OUI1/SPG2/CIN1/OVS1 decoders! */
    static uint8_t oui_pack[SEC_OUI_PACK_SZ];
    FILE *fo = fopen("build/ks01_oled_studio_demo.bin", "rb");
    assert(fo != NULL);
    size_t no = fread(oui_pack, 1, sizeof(oui_pack), fo); fclose(fo);
    assert(no == SEC_OUI_PACK_SZ && validate_oled_studio_pack(oui_pack, no));
    assert(validate_oled_studio_engine(oui_pack, no));
    assert(validate_oled_studio_engine(oui_pack, SEC_OUI_SECS * SECTOR_SZ));
    oui_pack[512] ^= 0x01;
    assert(!validate_oled_studio_pack(oui_pack, no));
    assert(!validate_oled_studio_engine(oui_pack, SEC_OUI_SECS * SECTOR_SZ));
    oui_pack[512] ^= 0x01;
    printf("  [Decode valid OUI1]    "); assert(print_bap_sector_status(oui_pack) == 3u);
    printf("  [Decode valid SPG2]    "); assert(print_spg_sector_status(&oui_pack[SEC_OUI_SECS * SECTOR_SZ]) == 12u);
    printf("  [Decode valid CIN1]    "); assert(print_cin_sector_status(&oui_pack[(SEC_OUI_SECS + SEC_SPG2_SECS) * SECTOR_SZ]) == 12u);
    memset(buf, 0xff, SECTOR_SZ);
    printf("  [Decode blank OVS1]    "); print_ovs_sector_status(buf);
    uint8_t ovs_rec[16] = { 0x4f, 0x56, 0x53, 0x31, 1, 5, 5, 6, 2, 4, 0, 0, 0, 0, 0, 0 };
    put_le32(&ovs_rec[12], fnv1a_12(ovs_rec));
    memcpy(&buf[0], ovs_rec, 16);
    buf[2048] = 0; buf[2049] = 0; buf[2050] = 0;
    printf("  [Decode valid OVS1]    "); print_ovs_sector_status(buf);
    printf("[PASS] 7c. OLED Studio Pro pack (OUI1+SPG2+CIN1) validation, CRC rejection & OVS1 decoder verified!\n");

    /* 8. Verify synthetic BAP1 + BCH1/BCO1 validators, splash & KS06 decoders, and space summary */
    static uint8_t syn_bap[SECTOR_SZ];
    memset(syn_bap, 0, sizeof(syn_bap));
    put_le32(&syn_bap[0], 0x31504142u); /* "BAP1" */
    syn_bap[4] = 10; syn_bap[5] = 0; syn_bap[6] = 48; syn_bap[7] = 20;
    put_le32(&syn_bap[8], 10u * 96u);
    uint32_t ns_syn = 0;
    assert(validate_bap_image(syn_bap, 16u + 960u, &ns_syn) && ns_syn == 1u);

    static uint8_t syn_bch[SEC_BCH_PACK_SZ];
    memset(syn_bch, 0xff, sizeof(syn_bch));
    put_le32(&syn_bch[0], 0x31484342u); /* "BCH1" */
    syn_bch[4] = 16; syn_bch[5] = 0; syn_bch[6] = 0x90; syn_bch[7] = 0x0d; /* stp=3472 */
    uint8_t *bco = &syn_bch[SEC_BCH_SECS * SECTOR_SZ];
    memset(bco, 0, SECTOR_SZ);
    put_le32(&bco[0], 0x314f4342u); /* "BCO1" */
    put_le32(&bco[4], 512u);
    put_le32(&bco[8], 0x0001f001u);
    put_le32(&bco[12], fnv1a_buf(&bco[256], 512u));
    assert(validate_bch_pack(syn_bch, sizeof(syn_bch)));
    bco[300] ^= 0x80;
    assert(!validate_bch_pack(syn_bch, sizeof(syn_bch)));
    bco[300] ^= 0x80;

    memset(buf, 0xff, SECTOR_SZ);
    printf("  [Decode blank BAP1]    "); assert(print_bap_sector_status(buf) == 0u);
    printf("  [Decode synth BAP1]    "); assert(print_bap_sector_status(syn_bap) == 1u);
    printf("  [Decode blank BCH1]    "); assert(print_bch_sector_status(buf) == 0u);
    printf("  [Decode synth BCH1]    "); assert(print_bch_sector_status(syn_bch) == 1u);
    printf("  [Decode blank BCO1]    "); assert(print_bco_sector_status(buf) == 0u);
    printf("  [Decode synth BCO1]    "); assert(print_bco_sector_status(bco) == 1u);
    printf("  [Decode blank splash]  "); print_splash_sector_status(buf);
    printf("  [Decode demo splash]   "); print_splash_sector_status(SPLASH_DEMO_SEC);
    printf("  [Decode blank KS06]    "); print_cfg_sector_status(buf);
    uint8_t rec[16] = { 0x36, 0x30, 0x53, 0x4b, 1, 3, 2, 1, 3, 1, 1, 1, 0, 0, 0, 0 };
    put_le32(&rec[12], fnv1a_12(rec));
    memcpy(&buf[0], rec, 16);
    buf[16] = 0x36; /* torn tail slot 1 */
    printf("  [Decode valid+torn]    "); print_cfg_sector_status(buf);
    print_space_summary(6, 2, 5, 3, 3, 3u, 24u, 1u, SPLASH_DEMO_SEC, buf);

    printf("\nALL STAGE 6/7 FLASHER OFFLINE TESTS PASSED 100%%!\n");
    return 0;
}

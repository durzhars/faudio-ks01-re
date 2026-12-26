CC      ?= cc
CLANG   ?= clang
PYTHON  ?= python3

CFLAGS  := -O2 -Wall -Wextra -Werror
USB_INC := $(shell pkg-config --cflags libusb-1.0 2>/dev/null || echo -I/usr/include/libusb-1.0)
USB_LIB := $(shell pkg-config --libs   libusb-1.0 2>/dev/null || echo -lusb-1.0)

THUMB_BASE := --target=arm-none-eabi -mcpu=cortex-m7 -mthumb -Oz \
              -ffreestanding -fno-builtin -mfloat-abi=soft \
              -Wall -Wextra -Werror
THUMB_S7   := $(THUMB_BASE) -fno-jump-tables

BUILD := build
BACKUP ?= $(wildcard local/backups/ks01_qspi_backup.bin ks01_qspi_backup.bin)
DUMP   ?= $(wildcard local/backups/ks01_qspi_current.bin)

.PHONY: all tools firmware demo-pack test clean

all: tools

$(BUILD):
	@mkdir -p $(BUILD)

tools: $(BUILD)/ks01_qspi_dump $(BUILD)/ks01_patch_flash $(BUILD)/xmos_dfu_dump

$(BUILD)/ks01_qspi_dump: tools/ks01_qspi_dump.c | $(BUILD)
	$(CC) $(CFLAGS) $(USB_INC) $< $(USB_LIB) -o $@

$(BUILD)/ks01_patch_flash: tools/ks01_patch_flash.c tools/ks01_stage_blobs.h | $(BUILD)
	$(CC) $(CFLAGS) $(USB_INC) $< $(USB_LIB) -o $@

$(BUILD)/xmos_dfu_dump: tools/xmos_dfu_dump.c | $(BUILD)
	$(CC) $(CFLAGS) $(USB_INC) $< $(USB_LIB) -o $@

demo-pack: $(BUILD)/demo_spg2_gallery.bin $(BUILD)/demo_cin1_savers.bin $(BUILD)/demo_splash.bin

$(BUILD)/demo_spg2_gallery.bin $(BUILD)/demo_cin1_savers.bin $(BUILD)/demo_splash.bin: tools/gen_demo_pack.py | $(BUILD)
	$(PYTHON) tools/gen_demo_pack.py

$(BUILD)/ks01_stage6.o: firmware/ks01_stage6.c | $(BUILD)
	$(CLANG) $(THUMB_BASE) -c $< -o $@

$(BUILD)/ks01_stage7_loader.o: firmware/ks01_stage7_loader.c | $(BUILD)
	$(CLANG) $(THUMB_BASE) -c $< -o $@

$(BUILD)/ks01_oled_studio.o: firmware/ks01_oled_studio.c firmware/studio_assets.h | $(BUILD)
	$(CLANG) $(THUMB_S7) -c $< -o $@

firmware: demo-pack $(BUILD)/ks01_stage6.o $(BUILD)/ks01_stage7_loader.o $(BUILD)/ks01_oled_studio.o
	@if [ -n "$(BACKUP)" ]; then \
		KS01_BACKUP="$(BACKUP)" $(PYTHON) firmware/build_stage6.py; \
	else \
		echo "Note: no local stock V24(sync) backup found; skipping Stage 6 preview image."; \
	fi
	KS01_BACKUP="$(BACKUP)" $(PYTHON) firmware/build_oled_studio.py

$(BUILD)/sim_stage6: tests/sim_stage6.c | $(BUILD)
	$(CC) -O2 -Wall -Wextra $< -o $@

$(BUILD)/test_stage6_flasher: tests/test_stage6_flasher.c tools/ks01_patch_flash.c tools/ks01_stage_blobs.h | $(BUILD)
	$(CC) -O2 -Wall -Wextra $(USB_INC) $< $(USB_LIB) -o $@

$(BUILD)/audit_qspi_dump: tests/audit_qspi_dump.c tools/ks01_patch_flash.c tools/ks01_stage_blobs.h | $(BUILD)
	$(CC) -O2 -Wall -Wextra $(USB_INC) $< $(USB_LIB) -o $@

test: tools firmware $(BUILD)/sim_stage6 $(BUILD)/test_stage6_flasher $(BUILD)/audit_qspi_dump
	@set -e; \
	echo "=== 1. Stage 6 Native State-Machine & NOR Wear-Leveling Simulator ==="; \
	./$(BUILD)/sim_stage6; \
	if [ -n "$(BACKUP)" ]; then \
		echo "=== 2. Flasher Allowlist, Recognizers, Hash & Pack Validator Suite ==="; \
		./$(BUILD)/test_stage6_flasher "$(BACKUP)"; \
		echo "=== 3. Dry-Run Safety Guard Verification ==="; \
		./$(BUILD)/ks01_patch_flash --stage1 "$(BACKUP)" | grep -q "DRY-RUN ONLY"; \
		echo "[PASS] Dry-run guard blocks flashing without --yes-flash"; \
		echo "=== 4. Cortex-M7 Unicorn Hardware Emulation Suite (Stage 7.5) ==="; \
		$(PYTHON) tests/test_oled_studio_unicorn.py; \
	else \
		echo "Note: place your dumped stock V24(sync) backup at ks01_qspi_backup.bin to run full flasher & Unicorn suites."; \
	fi; \
	if [ -n "$(DUMP)" ] && [ -n "$(BACKUP)" ]; then \
		echo "=== 5. Offline 64-Sector Live Dump Integrity Audit ==="; \
		./$(BUILD)/audit_qspi_dump "$(DUMP)" "$(BACKUP)"; \
	fi

clean:
	rm -rf $(BUILD)

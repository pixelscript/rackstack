# =============================================================================
# Rackstack — stereo guitar amp, cab and room for the Hermetic Modular
# Alchemy Lab (V2).
#
# Built on alchemy-template (standard Daisy workflow, libDaisy core Makefile):
#   ./setup.sh          — fetch the SDK + libDaisy into lib/ and build libDaisy
#   make                — build firmware → build/rackstack.bin
#   make program-dfu    — flash over USB (module in DFU mode: hold B3 at boot)
#   make program-live   — reboot the running module over USB and flash it
#   make test           — host-side DSP checks (no hardware)
#   make clean          — remove the build tree
# =============================================================================

TARGET = rackstack

# Rackstack uses V2-only hardware (calibrated CV on J3..J8).
BOARD = v2

ALCHEMY_DIR  = lib/alchemy-sdk
LIBDAISY_DIR = lib/libDaisy

# ── App sources ─────────────────────────────────────────────────────────────
CPP_SOURCES = \
    src/rackstack.cpp \
    src/rack_dsp.cpp \
    src/tuner.cpp \
    src/crashlog.cpp

# ── Alchemy SDK, compiled straight from the submodule ───────────────────────
CPP_SOURCES += $(sort $(shell find $(ALCHEMY_DIR)/framework/src -name '*.cpp'))
CPP_SOURCES += $(sort $(wildcard $(ALCHEMY_DIR)/hardware/alchemy-lab/$(BOARD)/src/*.cpp))

C_INCLUDES += \
    -Isrc \
    -I$(ALCHEMY_DIR)/framework/include \
    -I$(ALCHEMY_DIR)/hardware/include \
    -I$(ALCHEMY_DIR)/hardware/alchemy-lab/$(BOARD)/include

C_DEFS += -DALCHEMY_BOARD_V2

# ── Version stamp (HostLink HELLO + descriptor) ─────────────────────────────
RACKSTACK_VERSION  := $(shell cat version.txt 2>/dev/null || echo 0.0.0)
RACKSTACK_GIT_HASH := $(shell git describe --always --dirty --abbrev=7 --exclude '*' 2>/dev/null || echo dev)
C_DEFS += -DRACKSTACK_VERSION='"$(RACKSTACK_VERSION)"' -DRACKSTACK_GIT_HASH='"$(RACKSTACK_GIT_HASH)"'

OPT = -O2

# ── Daisy bootloader build (BOOT_SRAM) ──────────────────────────────────────
APP_TYPE = BOOT_SRAM
# The SDK's script plus an .axi_bss section (presets, SD card buffers).
LDSCRIPT = rackstack.lds

# Cab IRs from the SD card.
USE_FATFS = 1

# The Alchemy SDK requires C++17 (libDaisy's default is gnu++14).
CPP_STANDARD = -std=gnu++17

# ── libDaisy core Makefile does the rest ────────────────────────────────────
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile

.PHONY: libdaisy
libdaisy:
	$(MAKE) -C $(LIBDAISY_DIR)

# ── Flash without touching the module ───────────────────────────────────────
USBPID ?= df11

.PHONY: program-live
program-live: all
	node $(ALCHEMY_DIR)/tools/hostlink-cli/hostlink.mjs reboot bootloader
	dfu-util -w -a 0 -s $(FLASH_ADDRESS):leave -D $(BUILD_DIR)/$(TARGET_BIN) -d ,0483:$(USBPID)

# ── Host-side DSP tests (no hardware, native compiler) ──────────────────────
HOST_CXX ?= g++
.PHONY: test
test:
	@mkdir -p build
	$(HOST_CXX) -O2 -std=c++17 -Wall -Wextra -Isrc tests/host_test.cpp src/rack_dsp.cpp -o build/host_test
	./build/host_test

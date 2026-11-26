# Builds the eCPU assembler and assembles the eCPU code for the RX_CFG set in upstream/kiwi.config.
# Outputs go to build/. The assembler also regenerates upstream/verilog/kiwi.{cfg,gen}.vh and other.gen.vh.
BUILD := build
ASM   := $(BUILD)/tools/asm

all: ecode

$(ASM): $(wildcard upstream/e_cpu/asm/*.cpp upstream/e_cpu/asm/*.h)
	@mkdir -p $(BUILD)/tools
	g++ -Iupstream/e_cpu -Iupstream/e_cpu/asm -Iupstream -D_GNU_SOURCE -O1 -w upstream/e_cpu/asm/*.cpp -o $@

ecode: $(ASM)
	@mkdir -p $(BUILD)/gen
	cd upstream/e_cpu && ../../$(ASM) -2 -o ../../$(BUILD)/gen

clean:
	rm -rf $(BUILD)

.PHONY: all ecode clean

# Beagle-side bridge (static ARMv7 binary; the Kiwi runs Debian 11 / older glibc)
CROSS ?= arm-linux-gnueabihf-
bridge: $(BUILD)/arm/kbridge
$(BUILD)/arm/kbridge: bridge/kbridge.c bridge/kwf.c bridge/ksnap.c bridge/kgps.c bridge/kgps_run.c bridge/kgps_core.h bridge/kgeoid.h bridge/kleds.c bridge/khw.c bridge/klanes_dec.h bridge/kshm.h bridge/kconf.h bridge/kw888.c bridge/kw888_kb.c bridge/kw888_gps.c bridge/kw888_clk.c bridge/kw888_front.c bridge/kattn.h $(BUILD)/arm/pffft.o
	@mkdir -p $(BUILD)/arm
	$(CROSS)gcc -O2 -Wall -Wextra -static -march=armv7-a -mtune=cortex-a8 -mfpu=neon -mfloat-abi=hard -Ithird_party/pffft \
		-o $@ $< $(BUILD)/arm/pffft.o -lm -pthread
# kctl: the board's `kiwi-offload` command (status, GPS, a Web-888's mode); kctl_test: its health verdict against made-up faults
kctl: $(BUILD)/arm/kiwi-offload
$(BUILD)/arm/kiwi-offload: bridge/kctl.c bridge/kshm.h bridge/kconf.h
	@mkdir -p $(BUILD)/arm
	$(CROSS)gcc -O2 -Wall -Wextra -static -march=armv7-a -mfpu=neon -mfloat-abi=hard -o $@ $< -lrt
kctl_test: $(BUILD)/kctl_test
	$(BUILD)/kctl_test
$(BUILD)/kctl_test: tools/kctl_test.c bridge/kctl.c bridge/kshm.h bridge/kconf.h
	@mkdir -p $(BUILD)
	gcc -O1 -g -Wall -Wextra -Wno-unused-function -fsanitize=address,undefined -fno-sanitize-recover=undefined -o $@ tools/kctl_test.c
.PHONY: kctl kctl_test
# kgps_test: the GPS maths (bridge/kgps_core.h) on the build machine
kgps_test: $(BUILD)/kgps_test
	$(BUILD)/kgps_test
$(BUILD)/kgps_test: tools/kgps_test.c bridge/kgps_core.h bridge/kgeoid.h third_party/pffft/pffft.c
	@mkdir -p $(BUILD)
	gcc -O2 -Wall -Wextra -Ithird_party/pffft -o $@ tools/kgps_test.c third_party/pffft/pffft.c -lm
# kattn_test: the automatic attenuator (bridge/kattn.h) against made-up bands
kattn_test: $(BUILD)/kattn_test
	$(BUILD)/kattn_test
$(BUILD)/kattn_test: tools/kattn_test.c bridge/kattn.h
	@mkdir -p $(BUILD)
	gcc -O2 -Wall -Wextra -o $@ tools/kattn_test.c -lm
# kwf_test: kbridge's group framing (bridge/kwf.c) on the build machine, under the sanitizers
kwf_test: $(BUILD)/kwf_test
	$(BUILD)/kwf_test
$(BUILD)/kwf_test: tools/kwf_test.c bridge/kwf.c bridge/kshm.h bridge/klanes_dec.h third_party/pffft/pffft.c
	@mkdir -p $(BUILD)
	gcc -O1 -g -Wall -Wextra -Wno-unused-function -fsanitize=address,undefined -fno-sanitize-recover=undefined \
		-Ithird_party/pffft -o $@ tools/kwf_test.c third_party/pffft/pffft.c -lm -pthread
.PHONY: kwf_test
# kshm_probe: exercises kbridge's shared-memory interface (bridge/kshm.h) on the Beagle
kshm_probe: $(BUILD)/arm/kshm_probe
$(BUILD)/arm/kshm_probe: tools/kshm_probe.c bridge/kshm.h
	@mkdir -p $(BUILD)/arm
	$(CROSS)gcc -O2 -Wall -Wextra -static -march=armv7-a -mfpu=neon -mfloat-abi=hard -Ibridge -o $@ $< -lrt
.PHONY: kshm_probe
# pffft (third_party/pffft, FFTPACK licence): NEON real FFT for the waterfall computed on the Beagle
$(BUILD)/arm/pffft.o: third_party/pffft/pffft.c third_party/pffft/pffft.h
	@mkdir -p $(BUILD)/arm
	$(CROSS)gcc -O3 -march=armv7-a -mtune=cortex-a8 -mfpu=neon -mfloat-abi=hard -c -o $@ $<

.PHONY: bridge

# The HPSDR bridge for a FlyDog's Raspberry Pi (tools/install.sh puts it there, and only there, with its service
# installed but off): static armhf like kbridge, so it runs on Raspberry Pi OS 11 (glibc 2.31) whatever glibc built it
hpsdr-pi: $(BUILD)/arm/kiwi-hpsdr-bridge_armhf
$(BUILD)/arm/kiwi-hpsdr-bridge_armhf: $(wildcard host/hpsdr/*.c host/hpsdr/*.h) host/hpsdr/Makefile
	@mkdir -p $(BUILD)/arm
	$(MAKE) -C host/hpsdr static CC=$(CROSS)gcc ARCH=armhf STATIC_OUT=$(abspath $@)
.PHONY: hpsdr-pi

# PRU0 firmware (GNU PRU toolchain in vendor/gnupru, see README.md)
PRU_CC ?= vendor/gnupru/pru-elf/bin/pru-gcc
pru: $(BUILD)/pru/kpru.elf $(BUILD)/pru/kpru1.elf $(BUILD)/pru/klanes.elf
$(BUILD)/pru/kpru.elf: pru/kpru.c
	@mkdir -p $(BUILD)/pru
	$(PRU_CC) -O2 -mmcu=am335x.pru0 -Wall -Wno-array-bounds -o $@ $<
$(BUILD)/pru/kpru1.elf: pru/kpru.c
	@mkdir -p $(BUILD)/pru
	$(PRU_CC) -O2 -mmcu=am335x.pru1 -Wall -Wno-array-bounds -o $@ $<
$(BUILD)/pru/klanes.elf: pru/klanes.c
	@mkdir -p $(BUILD)/pru
	$(PRU_CC) -O2 -mmcu=am335x.pru0 -Wall -Wno-array-bounds -o $@ $<

.PHONY: pru

# Digital decoders for the web page (FT8, FT4, FT2: jt9; WSPR: wsprd), WebAssembly from ubersdr_wsprd's latest release:
# fetched once into build/wasm-dl/ ('make wasm-update' fetches again), unpacked into build/wasm/ (ft.mjs, ft.wasm,
# wspr.mjs, wspr.wasm, their licence). kweb serves them as /wasm/ (dist and deploys put them in kweb-www/wasm/).
WASM_URL := https://github.com/madpsy/ubersdr_wsprd/releases/download/latest
WASM_OUT := $(BUILD)/wasm
wasm: $(WASM_OUT)/ft.wasm $(WASM_OUT)/wspr.wasm
$(BUILD)/wasm-dl/%-wasm.tgz:
	@mkdir -p $(BUILD)/wasm-dl
	curl -fsSL -o $@.part $(WASM_URL)/$*-wasm.tgz && mv $@.part $@
$(WASM_OUT)/ft.wasm: $(BUILD)/wasm-dl/jt9-wasm.tgz
	@mkdir -p $(WASM_OUT)
	tar -xzf $< -C $(WASM_OUT) --strip-components=1 package/ft.mjs package/ft.wasm package/LICENSE
	mv $(WASM_OUT)/LICENSE $(WASM_OUT)/LICENSE-ubersdr_wsprd.txt; touch $@
$(WASM_OUT)/wspr.wasm: $(BUILD)/wasm-dl/wsprd-wasm.tgz
	@mkdir -p $(WASM_OUT)
	tar -xzf $< -C $(WASM_OUT) --strip-components=1 package/wspr.mjs package/wspr.wasm
	touch $@
wasm-update:
	rm -rf $(BUILD)/wasm-dl $(WASM_OUT)
	$(MAKE) wasm
.PHONY: wasm wasm-update

# Release for the Kiwi's Beagle and the FlyDog's Pi (one tarball: tools/install.sh finds the board): everything
# tools/install.sh needs, in the repository's own layout (so the same script also runs from a checkout with the ARM
# artifacts in build/). Result: build/dist/kiwi-offload-<version>/ and build/kiwi-offload-<version>.tar.gz; copy the
# tarball over, unpack, sudo ./tools/install.sh (README.md). The FlyDog's FPGA image goes in when firmware/ has it
# (without it install.sh refuses a FlyDog and the Beagle is unaffected).
DIST_VER   := $(shell git describe --always --dirty 2>/dev/null || echo unknown)
DIST_NAME  := kiwi-offload-$(DIST_VER)
DIST_DIR   := $(BUILD)/dist/$(DIST_NAME)
DIST_SRC   := tools/install.sh tools/kiwi-offload.sh kweb/www kmod/kodma.c kmod/Makefile \
              config/kiwi-offload.conf.example config/chrony-kiwi-offload.conf config/kiwi-offload.target \
              config/kiwi-offload-kbridge.service config/kiwi-offload-kweb.service config/watchdog-kiwi-offload.conf \
              config/kiwi-offload-pps.service config/kiwi-offload-pps.dts config/journald-kiwi-offload.conf \
              config/avahi-kiwi-offload.service config/motd-kiwi-offload \
              config/kiwi-offload-pps-rpi.service config/watchdog-kiwi-offload-rpi.conf config/kiwi-offload-hpsdr.service \
              config/kiwi-offload-hpsdr.default bridge/w8ring/w8ring.c bridge/w8ring/Kbuild bridge/w8ring/Makefile \
              firmware/kiwi-offload.bit upstream/bitstreams/KiwiSDR.rx8.wf3.aout README.md
DIST_OPT   := $(wildcard firmware/kiwi-offload-flydog.bit firmware/kiwi-offload-web888.bit firmware/kiwi-offload-web888-slices.bit)
DIST_BUILT := $(BUILD)/arm/kbridge $(BUILD)/arm/kiwi-offload $(BUILD)/arm/kweb/kweb $(BUILD)/pru/kpru.elf $(BUILD)/pru/kpru1.elf $(BUILD)/pru/klanes.elf \
              $(BUILD)/arm/kiwi-hpsdr-bridge_armhf
dist: bridge kctl pru wasm hpsdr-pi
	$(MAKE) -C kweb
	rm -rf $(DIST_DIR)
	mkdir -p $(DIST_DIR)
	cp -r --parents $(DIST_SRC) $(DIST_OPT) $(DIST_BUILT) $(DIST_DIR)/
	$(if $(DIST_OPT),,@echo "dist: NOTE: no firmware/kiwi-offload-flydog.bit: this release installs on a KiwiSDR only")
	mkdir -p $(DIST_DIR)/kweb/www/wasm && cp $(WASM_OUT)/* $(DIST_DIR)/kweb/www/wasm/
	echo $(DIST_VER) > $(DIST_DIR)/VERSION
	tar -C $(BUILD)/dist -czf $(BUILD)/$(DIST_NAME).tar.gz $(DIST_NAME)
	@echo "dist: $(BUILD)/$(DIST_NAME).tar.gz (on the Beagle: tar xzf, then sudo ./$(DIST_NAME)/tools/install.sh)"
.PHONY: dist

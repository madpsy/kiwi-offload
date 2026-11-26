PREFIX=/usr/local

CC = gcc
CFLAGS = -std=gnu11 -Wall -Wextra -O3 -D_GNU_SOURCE=1
# -lrt: shm_open before glibc 2.34; -latomic: 64-bit atomics on 32-bit ARM (armhf). Both harmless elsewhere.
LIBS = -lm -lrt -latomic
LDFLAGS =

BINARY = kradio

# The binary lands in build/, named after the architecture (from `uname -m`: a native build, for the PC kradio runs
# on). sharedmem.h is the consumers' half too (radiod's sharedmem driver): it needs nothing beyond libc.
OUT = build
ARCH = $(shell uname -m | sed -e s/x86_64/amd64/ -e s/aarch64/arm64/)
TARGET = $(OUT)/$(BINARY)_$(ARCH)
PROBE = $(OUT)/kr_probe_$(ARCH)

# kr_probe: a sharedmem consumer for trying kradio (or any producer) out
all: $(TARGET) $(PROBE)

$(PROBE): kr_probe.c sharedmem.h
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) kr_probe.c $(LDFLAGS) $(LIBS) -o $(PROBE)

$(TARGET): kradio.c sharedmem.h ../../bridge/klanes_dec.h
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) kradio.c $(LDFLAGS) $(LIBS) -o $(TARGET)

test: $(TARGET)
	test/run.sh

install: $(TARGET)
	install -m 755 $(TARGET) $(PREFIX)/bin/$(BINARY)

clean:
	rm -f $(TARGET) $(PROBE)

.PHONY: all test install clean

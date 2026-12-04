# Build pluto_snr for host (x86_64) and PlutoSky R2 (ARMv7 Cortex-A9 + NEON, glibc 2.25)
#
# Cross-compilation:
#   Uses ZIG (`zig cc -target arm-linux-gnueabihf.2.25 -mcpu=cortex_a9`) when available,
#   which targets Pluto's exact glibc 2.25 ABI without needing a sysroot or root privileges.
#   Alternatively set ARM_CC=arm-linux-gnueabihf-gcc.

CC      ?= gcc
ZIG     ?= $(shell command -v zig 2>/dev/null)
ARM_CC  ?= $(shell command -v arm-linux-gnueabihf-gcc 2>/dev/null)

COMMON_CFLAGS = -std=c99 -O3 -Wall -Wextra -fno-math-errno
COMMON_LIBS   = -lm -ldl -lpthread

.PHONY: all host pluto clean

all: host

host: pluto_snr_host

pluto_snr_host: pluto_snr.c
	$(CC) $(COMMON_CFLAGS) -march=native -o $@ $< $(COMMON_LIBS)

pluto: pluto_snr_arm

pluto_snr_arm: pluto_snr.c
ifneq ($(ZIG),)
	$(ZIG) cc -target arm-linux-gnueabihf.2.25 -mcpu=cortex_a9 $(COMMON_CFLAGS) -o $@ $< $(COMMON_LIBS)
else ifneq ($(ARM_CC),)
	$(ARM_CC) $(COMMON_CFLAGS) -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ftree-vectorize -o $@ $< $(COMMON_LIBS)
else
	$(error No ARM cross-compiler found. Install zig (ZIG=/path/to/zig) or gcc-arm-linux-gnueabihf)
endif

clean:
	rm -f pluto_snr_host pluto_snr_arm

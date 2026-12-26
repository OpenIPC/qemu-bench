# AArch64 development ROM used only by the hi3519dv500 QEMU machine.
CROSS_COMPILE ?= aarch64-linux-gnu-
OUT ?= .
CFLAGS := -ffreestanding -fno-stack-protector -fno-pic -mgeneral-regs-only \
          -mstrict-align -Os -Wall -Wextra -Werror

$(OUT)/dv500-rom.elf: entry.S rom.c rom.ld
	mkdir -p $(OUT)
	$(CROSS_COMPILE)gcc $(CFLAGS) -nostdlib -static -Wl,--build-id=none \
	    -T rom.ld -o $@ entry.S rom.c

# SPDX-License-Identifier: GPL-2.0-only
# Build PM8011-HBA 16-bit Legacy BIOS Option ROM (<= 32 KiB during POST, <= 16 KiB
# after it) and host unit tests.

CC		?= gcc
OBJCOPY		?= objcopy
NM		?= nm
PYTHON		?= python3
VERSION		?= 0.3.1

GCC_INC		:= $(shell $(CC) -print-file-name=include)

# Without SSE nothing needs a 16-byte aligned stack, and the padding around every
# call costs ROM space. Switch conversion would emit DS-relative .rodata tables.
# Arguments in registers save about 6 bytes for each one that a 16-bit code
# segment would have to load from the stack; head.S relies on -mregparm=3.
# LTO inlines across files, which keeps the part that stays in shadow RAM small.
ROM_CFLAGS	:= -m16 -mregparm=3 -Os -std=c11 -ffreestanding -nostdinc -isystem $(GCC_INC) \
		   -Wall -Wextra -Werror \
		   -mpreferred-stack-boundary=2 -fno-tree-switch-conversion \
		   -DPM8011_ROM_VERSION=\"$(VERSION)\" \
		   -fno-pic -fno-pie -fno-stack-protector -fno-jump-tables \
		   -fno-asynchronous-unwind-tables -fno-unwind-tables \
		   -fno-delete-null-pointer-checks -fno-strict-aliasing \
		   -mno-sse -mno-mmx -mno-80387 -fomit-frame-pointer \
		   -ffunction-sections -fdata-sections -flto=auto

ROM_ASFLAGS	:= -m32 -Wa,--32
# With LTO the code is generated here: the ABI flags must be the same as above
ROM_LDFLAGS	:= -m16 -mregparm=3 -Os -flto=auto -no-pie -fno-pie -nostdlib \
		   -Wl,-m,elf_i386,-T,rom.ld,--gc-sections,-z,noexecstack,--build-id=none

HOST_CFLAGS	:= -std=c11 -O1 -g -Wall -Wextra -Werror \
		   -fsanitize=address,undefined -fno-omit-frame-pointer \
		   -DPM8011_ROM_VERSION=\"$(VERSION)\" \
		   -DPM8011_BIOS_HOST_TEST

ROM_OBJS	:= head.o pm8011_hw.o disk.o int13.o
ROM_ELF		:= pm8011-legacy.elf
ROM_BIN		:= pm8011-legacy.bin
ROM_IMG		:= pm8011-legacy.rom
TEST_BIN	:= tests/test_legacy_proto

# Expanded in recipes, after the ELF is linked: the size after POST, see rom.ld
RUNTIME_BLOCKS	= $$($(NM) $(ROM_ELF) | awk '$$3 == "__runtime_blocks" { print "0x" $$1 }')

.PHONY: all verify test clean

all: $(ROM_IMG)

head.o: head.S
	$(CC) $(ROM_ASFLAGS) -c $< -o $@

%.o: %.c pm8011_bios.h
	$(CC) $(ROM_CFLAGS) -c $< -o $@

$(ROM_ELF): $(ROM_OBJS) rom.ld
	$(CC) $(ROM_LDFLAGS) $(ROM_OBJS) -o $@

$(ROM_BIN): $(ROM_ELF)
	$(OBJCOPY) -O binary $< $@

$(ROM_IMG): $(ROM_BIN) fixrom.py
	$(PYTHON) fixrom.py --runtime-blocks "$(RUNTIME_BLOCKS)" $< $@

verify: $(ROM_IMG)
	$(PYTHON) fixrom.py --runtime-blocks "$(RUNTIME_BLOCKS)" --verify $(ROM_IMG)

$(TEST_BIN): tests/test_legacy_proto.c pm8011_hw.c disk.c int13.c pm8011_bios.h ../../driver/linux/pm8011_proto.h
	$(CC) $(HOST_CFLAGS) -I. -I../../driver/linux \
		tests/test_legacy_proto.c pm8011_hw.c disk.c int13.c -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -f $(ROM_OBJS) $(ROM_ELF) $(ROM_BIN) $(ROM_IMG) $(TEST_BIN)

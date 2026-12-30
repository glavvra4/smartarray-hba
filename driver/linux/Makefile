# SPDX-License-Identifier: GPL-2.0-only
# The module is built by the kernel from Kbuild; this file is the entry point for a human.

KDIR ?= /lib/modules/$(shell uname -r)/build
# driver/build/ is ignored by git.
TEST_DIR := $(CURDIR)/../build
TEST_CFLAGS := -std=gnu11 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all

.PHONY: modules modules_install clean test test-abi test-probe test-satl sparse

modules:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

modules_install:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules_install
	@if [ -z "$(INSTALL_MOD_PATH)" ]; then depmod -a; fi

sparse:
	$(MAKE) -C $(KDIR) M=$(CURDIR) C=2 modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	$(RM) $(TEST_DIR)/test_proto_abi $(TEST_DIR)/test_probe $(TEST_DIR)/test_satl

test: test-abi test-probe test-satl

test-abi:
	mkdir -p $(TEST_DIR)
	$(CC) $(TEST_CFLAGS) -o $(TEST_DIR)/test_proto_abi tests/test_proto_abi.c
	$(TEST_DIR)/test_proto_abi

test-probe:
	mkdir -p $(TEST_DIR)
	$(CC) $(TEST_CFLAGS) -o $(TEST_DIR)/test_probe tests/test_probe.c
	$(TEST_DIR)/test_probe

test-satl:
	mkdir -p $(TEST_DIR)
	$(CC) $(TEST_CFLAGS) -o $(TEST_DIR)/test_satl tests/test_satl.c pm8011_satl.c
	$(TEST_DIR)/test_satl

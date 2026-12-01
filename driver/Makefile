# SPDX-License-Identifier: GPL-2.0
# Toshiba SpursEngine driver, out of tree: make KDIR=<prepared kernel build>
ifneq ($(KERNELRELEASE),)
obj-m := spurs.o
spurs-y := spurs_main.o spurs_boot.o spurs_cmd.o
ccflags-y := -I$(src)/../include
else
KDIR ?= /lib/modules/$(shell uname -r)/build
all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules
clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
.PHONY: all clean
endif

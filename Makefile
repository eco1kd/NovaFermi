# NovaFermi 1.0.1
# Makefile for building the out-of-tree NovaFermi module (kbuild)

obj-m += nv_fermi_drv.o

# Phase 3 source tree: PCI glue, VBIOS/DCB/GPIO table decoding and the
# bit-banged I2C engine.  There is no clock/voltage/power-management code,
# no hardware abstraction layer and no display code in this tree.
nv_fermi_drv-objs := core.o vbios.o gpio.o i2c.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)
MODDIR := /lib/modules/$(shell uname -r)/extra

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

load:
	sudo insmod nv_fermi_drv.ko

unload:
	sudo rmmod nv_fermi_drv

install: all
	sudo $(MAKE) -C $(KDIR) M=$(PWD) modules_install
	sudo mkdir -p $(MODDIR)
	sudo cp nv_fermi_drv.ko $(MODDIR)/
	sudo depmod -a

log:
	sudo dmesg -w | grep nv_fermi_drv

# Host tests (no kernel headers or GPU needed).
test:
	sh tests/run_host_tests.sh

help:
	@echo "Targets:"
	@echo "  all     - build the kernel module"
	@echo "  clean   - remove build artifacts"
	@echo "  load    - insmod the built module"
	@echo "  unload  - rmmod the module"
	@echo "  install - modules_install + copy the module and run depmod"
	@echo "  test    - build and run the host tests"
	@echo "  log     - tail dmesg for driver output"

.PHONY: all clean load unload install log test help

# NovaFermi 1.0.2
# Makefile for building the out-of-tree NovaFermi module (kbuild)

obj-m += nv_fermi_drv.o

# Phase 4 (1.0.2): read-only monitor layer on top of the Phase 3 core.
#   core.o      PCI glue, probe/suspend/resume
#   nv_hw.o     hardware abstraction layer (read-only GF108 operation table)
#   vbios.o gpio.o i2c.o   VBIOS/DCB/GPIO tables, bit-banged I2C engine
#   pstate.o    VBIOS PERF/P-state parser
#   clk.o       clock monitor (core/GPC/memory, PLL and divider status)
#   voltbios.o  VBIOS vmap/voltage table parser (read-only)
#   volt.o      voltage monitor (VID/PWM -> uV, no voltage writes)
#   therm.o     thermal monitor, fuse read, read-only fan table decode
#   sysfs.o     read-only telemetry attributes
nv_fermi_drv-objs := core.o nv_hw.o vbios.o gpio.o i2c.o pstate.o clk.o \
	voltbios.o volt.o therm.o sysfs.o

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

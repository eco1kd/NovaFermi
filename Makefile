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
#   pmu.o       PPWR busyness counters
#   gov.o       Phase 5a auto governor (P-states + fan curve)
#   disp.o      Phase 5b.1 DCB 0x40 display output & connector parser
#   drm.o       Phase 5b.1 DRM/KMS skeleton & EDID DDC
#   sysfs.o     read-only telemetry attributes
nv_fermi_drv-objs := core.o nv_hw.o vbios.o gpio.o i2c.o pstate.o clk.o \
	voltbios.o volt.o therm.o pmu.o gov.o disp.o drm.o sysfs.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)
BUILD_DIR := $(PWD)/build
MODDIR := /lib/modules/$(shell uname -r)/extra
SRCS := $(wildcard $(PWD)/*.c $(PWD)/*.h)

all:
	mkdir -p $(BUILD_DIR)
	ln -sf $(PWD)/Makefile $(BUILD_DIR)/Makefile
	for f in $(SRCS); do ln -sf "$$f" $(BUILD_DIR)/; done
	$(MAKE) -C $(KDIR) M=$(BUILD_DIR) modules

clean:
	rm -rf $(BUILD_DIR)

load:
	sudo insmod $(BUILD_DIR)/nv_fermi_drv.ko

unload:
	sudo rmmod nv_fermi_drv

install: all
	sudo $(MAKE) -C $(KDIR) M=$(BUILD_DIR) modules_install
	sudo mkdir -p $(MODDIR)
	sudo cp $(BUILD_DIR)/nv_fermi_drv.ko $(MODDIR)/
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

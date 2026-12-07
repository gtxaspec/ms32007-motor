# MS32006/MS32007 pan/tilt stepper + IR-cut driver. The module is named
# motor.ko so it replaces the SDK motor modules without changes to
# thingino-motors.
obj-m += motor.o
motor-y := ms32007_motor.o

# --- out-of-tree convenience targets ---
# Usage: make KDIR=/path/to/kernel ARCH=mips CROSS_COMPILE=mipsel-linux-
KDIR ?= /lib/modules/$(shell uname -r)/build

modules modules_install clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) $@

.PHONY: modules modules_install clean

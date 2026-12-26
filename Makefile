#
# Makefile -- Silicon Image SiI3512 SATA driver for Solaris 9 SPARC
#
# Build environment: Solaris 9 SPARC with Sun Studio 8+ (or compatible gcc)
# Output:            sparcv9 kernel module, loaded into /kernel/drv/sparcv9/
#
# Usage:
#   make                    # build the module
#   make install            # copy to /kernel/drv and register with add_drv
#   make reinstall          # unload running driver, copy new binary, reload
#   make update             # update_drv alias (if driver already installed)
#   make clean              # remove build artefacts

MODULE  = sii3512
SRCS    = sii3512.c
OBJS    = $(SRCS:.c=.o)

# ---------- Compiler selection ----------------------------------------
# Default to the TGCware gcc 4.9 on this Ultra.  Override with:
#   make CC=cc CFLAGS="$(CFLAGS_SUN)"     # Sun Studio
CC      = /usr/tgcware/gcc49/bin/gcc

# ---------- Compiler flags --------------------------------------------
# Common CPP defines are in CPPFLAGS below.
#
# gcc (sparcv9 loadable kernel module):
#   -m64 -mcpu=v9        generate 64-bit sparcv9 code
#   -mcmodel=medany      medium/anywhere code model (module loaded high in KVA)
#   -mno-app-regs        DO NOT use %g2-%g4 -- the Solaris kernel reserves them;
#                        using them silently corrupts kernel state
#   -fno-pic             kernel modules are not position-independent (krtld
#                        relocates them)
#   -ffreestanding       no hosted libc assumptions
#   -fno-builtin         don't substitute libc builtins (memcpy, etc.)
#   -mno-fpu             kernel code must not use FP/%f regs (Sun cc's
#                        -xmodel=kernel disables FP implicitly)
#   -fno-stack-protector no __stack_chk_fail in the kernel
#   -O2                  optimise (avoid -O3 with kernel code)
CFLAGS_SUN  = -xarch=v9 -xmodel=kernel -xO2
CFLAGS_GCC  = -m64 -mcpu=v9 -mcmodel=medany -mno-app-regs -mno-fpu \
              -fno-pic -ffreestanding -fno-builtin -fno-stack-protector -O2

CFLAGS  ?= $(CFLAGS_GCC)

CPPFLAGS = \
    -D_KERNEL \
    -D_SYSCALL32 \
    -D_SYSCALL32_COMPAT \
    -I/usr/include \
    -I.

# ---------- Linker flags -----------------------------------------------
# -r          relocatable output (kernel module, not executable)
# -dy         dynamic linking
LD      = /usr/ccs/bin/ld
LDFLAGS = -r -dy

# ---------- Install paths ----------------------------------------------
DRV_DIR  = /kernel/drv/sparcv9
CONF_DIR = /kernel/drv

# ======================================================================
.PHONY: all install reinstall update clean

all: $(MODULE)

$(MODULE): $(OBJS)
	$(LD) $(LDFLAGS) -o $@ $(OBJS)
	@echo "Built kernel module: $(MODULE)"

%.o: %.c sii3512.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -c -o $@ $<

# Install: copy module + conf, then register with add_drv.
# Run as root.
install: $(MODULE)
	@echo "Installing $(MODULE) to $(DRV_DIR) ..."
	cp $(MODULE) $(DRV_DIR)/
	cp $(MODULE).conf $(CONF_DIR)/
	add_drv -m '* 0640 root sys' \
	        -i '"pci1095,3512"' \
	        $(MODULE)
	devfsadm -v
	@echo "Done.  Check /dev/dsk/ for new disk devices."

# Reinstall: unload running module, copy new binary, reload.
# Unmount any filesystems on the device first.
# Run as root.
reinstall: $(MODULE)
	@echo "Reinstalling $(MODULE) ..."
	@MOD_ID=`modinfo | grep $(MODULE) | awk '{print $$1}'`; \
	if [ -n "$$MOD_ID" ]; then \
		echo "Unloading module ID $$MOD_ID ..."; \
		modunload -i $$MOD_ID; \
	else \
		echo "Module not currently loaded."; \
	fi
	cp $(MODULE) $(DRV_DIR)/
	cp $(MODULE).conf $(CONF_DIR)/
	devfsadm -v
	@echo "Done.  New $(MODULE) binary is in place."

# Update alias on an already-installed driver (e.g., after reinstall).
update:
	update_drv -a -i '"pci1095,3512"' $(MODULE)
	devfsadm -v

clean:
	rm -f $(OBJS) $(MODULE)

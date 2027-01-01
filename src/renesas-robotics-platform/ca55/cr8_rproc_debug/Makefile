# DEBUG-ONLY out-of-tree CR8 remoteproc module.
# Build with ./build.sh (or: make -C <KDIR> M=$(PWD) ARCH=arm64 CROSS_COMPILE=<prefix> modules)
obj-m += rz_cr8_rproc.o

# The poky gcc (8.3) doesn't support the arm64 per-task (sysreg) stack-protector the
# kernel selects, so it falls back to a global __stack_chk_guard that isn't exported to
# modules. Disable stack-protector for this TU to avoid the undefined symbol.
ccflags-y += -fno-stack-protector

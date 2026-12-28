YOSYS ?= yosys
PYTHON ?= python3
NETLIST ?= build/netlist.json
VERILATOR ?= verilator
CLANG ?= clang
JOBS ?= 2
RTL := sim/sim_xc7_prims.v $(sort $(wildcard rtl/core/*.v rtl/soc/*.v))
TOP := --top-module zynqooo_linuxsoc_top
TESTS := build/test_linux_coherency.elf build/test_sec_v5.elf
.PHONY: all lint sim clean synth audit-dups
all: lint sim

lint:
	$(VERILATOR) --lint-only -Wall -Wno-DECLFILENAME $(TOP) $(RTL)
	$(VERILATOR) --lint-only -Wall -Wno-DECLFILENAME -DSYNTHESIS $(TOP) $(RTL)

sim: build/sim_soc $(TESTS)
	@set -e; for test in $(TESTS); do $< $$test --l2-pl310 --max-cycles 2000000; done

build/sim_soc: $(RTL) sim/tb_linuxsoc.cpp Makefile
	mkdir -p build
	$(VERILATOR) --cc --exe --build -j $(JOBS) $(TOP) --Mdir build/obj_dir -o ../sim_soc $(RTL) sim/tb_linuxsoc.cpp

build/%.elf: sim/tests/%.c sim/tests/linux_test.ld Makefile
	mkdir -p build
	$(CLANG) --target=riscv32-unknown-elf -march=rv32ima_zicsr_zifencei -mabi=ilp32 -O2 -ffreestanding -nostdlib -fuse-ld=lld -Wl,-T,sim/tests/linux_test.ld,--no-relax $< -o $@

synth:
	mkdir -p build
	$(YOSYS) -l build/netlist.log -s scripts/synth_xc7.ys
	$(MAKE) audit-dups

audit-dups:
	$(PYTHON) scripts/audit_lut_dups.py $(NETLIST)

clean:
	rm -rf build

.PHONY: firmware test-mmu
firmware: build/sbi.bin build/linux.dtb

build/sbi.bin: firmware/zynqooo_sbi.S firmware/sbi.ld
	mkdir -p build
	$(CLANG) --target=riscv32-unknown-elf -march=rv32ima_zicsr_zifencei -mabi=ilp32 -nostdlib -fuse-ld=lld -Wl,-T,firmware/sbi.ld,--oformat=binary $< -o $@

build/linux.dtb: firmware/zynqooo_bench_v5_40mhz.dts
	mkdir -p build
	dtc -I dts -O dtb -o $@ $<

test-mmu: build/mmu_test
	$<

build/mmu_test: rtl/soc/mmu_sv32.v sim/tb_mmu_stale_ptw.cpp
	mkdir -p build
	$(VERILATOR) --cc --exe --build -j $(JOBS) --top-module mmu_sv32 --Mdir build/obj_mmu -o ../mmu_test $^

KERNEL_SRC ?= build/linux-6.12.123
.PHONY: kernel
kernel:
	mkdir -p build/kernel
	cp firmware/linux-6.12.123.config build/kernel/.config
	$(MAKE) -C "$(KERNEL_SRC)" ARCH=riscv LLVM=1 O="$(CURDIR)/build/kernel" olddefconfig
	$(MAKE) -C "$(KERNEL_SRC)" ARCH=riscv LLVM=1 O="$(CURDIR)/build/kernel" -j$(JOBS) Image

IMAGE ?= build/kernel/arch/riscv/boot/Image
.PHONY: linux
linux: build/sim_soc build/sbi.bin build/initramfs.cpio
	cp "$(IMAGE)" build/Image
	sed "s/linux,initrd-end = <.*>;/linux,initrd-end = <$$(printf '0x%x' $$((0x81000000 + $$(wc -c <build/initramfs.cpio))))>;/" firmware/zynqooo_bench_v5_40mhz.dts | dtc -I dts -O dtb -o build/sim.dtb
	$(CLANG) --target=riscv32-unknown-elf -march=rv32ima -mabi=ilp32 -nostdlib -fuse-ld=lld -Wl,-T,sim/tests/boot.ld sim/tests/boot.S -o build/boot.elf
	build/sim_soc build/boot.elf --l2-pl310 --max-cycles 150000000 >build/boot.log || { tail -40 build/boot.log; exit 1; }
	grep -F 'NullCoreLinux userspace OK' build/boot.log
	grep -F 'reboot: Power down' build/boot.log
	! grep -E 'Kernel panic|BUG:|WARNING:|Oops:' build/boot.log

build/initramfs.cpio: sim/tests/init.S Makefile
	mkdir -p build/root
	$(CLANG) --target=riscv32-unknown-elf -march=rv32ima -mabi=ilp32 -nostdlib -fuse-ld=lld -Wl,-s $< -o build/root/init
	cd build/root && echo init | cpio --quiet -o -H newc --owner=0:0 > ../initramfs.cpio

.PHONY: coremark
coremark:
	SYSROOT="$(SYSROOT)" bench/coremark/build.sh

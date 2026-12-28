# NullCoreLinux

NullCoreLinux is a two-wide, out-of-order RV32IMA processor that boots Linux on
the HLT-ZYNQ_ZERO (XC7Z010-1). The RISC-V hart runs the SBI firmware, kernel
and userspace in programmable logic. The Zynq processing system supplies the
DDR3 controller and access to its 512 KiB PL310 cache through the accelerator
coherency port (ACP).

**Try it without an FPGA.** [Boot Linux in Verilator](#boot-linux-in-verilator)
or [read a complete board log](results/linux-40mhz-run2.log) from reset through
SBI shutdown. The RTL and logs retain the development name Moonshot-Lite v5e.

![Instruction flow, Sv32 translation and the path from both L1 caches to DDR3](docs/assets/architecture.svg)

## Run the hardware tests

Use GNU Make, Verilator 5, a C++ compiler, Clang with the RISC-V backend and
LLD. Development used Verilator 5.054 and Clang 23.1.4 on Linux.

```sh
make lint
make sim
make test-mmu
```

Lint covers the simulation and synthesis branches of the SoC top. The board
wrapper uses Xilinx primitives and is built separately. The two simulation
programs exercise atomics, traps, cache coherency and custom security controls.
The simulator checks the guest exit status and ACP transactions.
The [MMU test](sim/tb_mmu_stale_ptw.cpp) checks ten cases including a page walk
that finishes after a privilege change or a translation fence.

## Boot Linux in Verilator

Install the kernel build prerequisites including LLVM tools, Flex, Bison, bc,
OpenSSL development headers, GNU cpio and the device tree compiler. Start with
a clean Linux 6.12.123 source tree. The example below uses a local tarball.

```sh
mkdir -p build
tar -xf linux-6.12.123.tar.xz -C build
make kernel JOBS=4
make linux
```

If you already have a compatible uncompressed RV32 kernel, run
`make linux IMAGE=/absolute/path/to/Image`. Use the supplied
[kernel configuration](firmware/linux-6.12.123.config) as a reference.
This core has no compressed-instruction or floating-point support.
`make clean` deletes the entire build directory, including any sources unpacked there.

The [SBI firmware](firmware/zynqooo_sbi.S) enters supervisor mode at
`0x80400000`. Linux mounts a small initramfs and starts a
[freestanding PID 1](sim/tests/init.S). A successful run prints both lines below
and exits with status zero. The complete console is in `build/boot.log`. See the [reference boot](results/verilator-linux.log).

```text
NullCoreLinux userspace OK
reboot: Power down
```

The simulation models memory latency and L2 tags. It does not execute the Zynq
processing system. The board runs used a separate BusyBox benchmark image.

## What ran on the board

Both boots used Linux 6.12.123, BusyBox 1.36.1 and a 40 MHz core clock.
Each ran CoreMark for 6,000 iterations with Clang 23.1.4,
`-O3 -march=rv32ima_zba_zbb_zbs_zicond` and heap allocation.

| Live FPGA result | [Run 1](results/linux-40mhz-run1.log) | [Run 2](results/linux-40mhz-run2.log) |
|---|---:|---:|
| CoreMark iterations/s | 241.974512 | 242.042841 |
| CoreMark seconds | 24.795999 | 24.789000 |
| Dhrystone 2.1 DMIPS, inlining disabled | 52.00 | 51.99 |
| Directed security checks | 5/5 | 5/5 |
| SBI shutdown status | 0 | 0 |

The [memory sweep](bench/linux_bench_suite.c) follows a chain of dependent
loads. At 16 KiB that chain fits in the L1 data cache. The increase at 64 KiB
shows the cost of going through the ACP. At 1 MiB the working set also exceeds
the capacity of the PL310. These are end-to-end loop measurements.

![Cycles per dependent load for six working sets in the second FPGA run](docs/assets/benchmarks.svg)

## Implementation limits

The [route report](results/xc7.log) shows 14,472 estimated logic cells and
43.10 MHz for the core clock. The original 75 MHz routing goal failed. At
45 MHz Linux reported bad RSS counters during process teardown. Use **40 MHz**
for the documented build. The directed security tests cover specific cases
and do not establish general side-channel resistance or ISA compliance.

![Flip-flop, block RAM and DSP usage from nextpnr-xilinx](docs/assets/resources.svg)

See [board integration](docs/board.md) for the clock patch, memory map and
external dependencies. Run `python3 scripts/figures.py` to redraw the two
measurement charts from the logs. The architecture drawing is an editable SVG.

[MIT license](LICENSE). Linux and BusyBox are external projects under their own licenses.

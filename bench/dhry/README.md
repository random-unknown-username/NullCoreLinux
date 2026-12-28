# Dhrystone C 2.2 under Linux

The [v5e simulation log](../../results/dhry-baseline.log) covers one boot of
Linux 6.12.123 in Verilator with the PL310 model enabled. PID 1 runs each
static binary once in the order below. Each child checks the final global,
record, array and local values before exiting. All eight passed.

## Compiler and library comparison

| Variant | Cycles | Instructions | DMIPS/MHz | vs strict |
|:--|--:|--:|--:|--:|
| strict | 915,392 | 1,043,464 | 1.244 | 1.000× |
| inline | 736,319 | 721,667 | 1.546 | 1.243× |
| copy | 932,228 | 1,283,857 | 1.221 | 0.982× |
| compare | 898,011 | 1,027,864 | 1.268 | 1.019× |
| strings | 933,223 | 1,275,453 | 1.220 | 0.981× |
| both | 678,875 | 669,546 | 1.677 | 1.348× |
| lto | 132,376 | 170,029 | 8.599 | 6.915× |
| tuned | 146,314 | 96,027 | 7.780 | 6.256× |

The first six builds use separate translation units and `-O3 -fno-inline`.
The **inline** variant lets LLVM expand fixed-size copies with
`-mllvm --max-store-memcpy=32`. Function inlining stays disabled.
The limit counts stores, not bytes. The **copy** and **compare** variants
replace musl calls to `memcpy` and `strcmp` individually via linker wrapping.
**strings** wraps both. **both** combines those wrappers with copy expansion.

The aligned copy loop moves 16 bytes at a time. Mismatched alignments use
halfword or byte stores. The aligned comparison uses Zbb `orc.b` to detect
a zero byte and resolves differences in byte order. The standalone copy
wrapper ran slower than musl here, so it remains opt-in.

**lto** replaces `-fno-inline` with `-flto`. **tuned** adds both wrappers
and the copy threshold at link time. Whole-program optimization removes much
of the measured work. Compare retired instructions before interpreting these
two scores. Neither belongs in a strict Dhrystone comparison.

## Measurement limits

Each row uses 2,000 iterations and reports
`2,000 × 1,000,000 / (1,757 × elapsed cycles)`. The timer reads RV32
`cycle` and `instret` around the loop, including timer overhead and any
interrupts. The short run replaces the normal minimum-duration check.
Process order, cache state, interrupts and code layout can affect the
results. These single samples cannot establish small differences. The
[40 MHz board results](../../README.md#processor-comparison) remain separate.

## Reproduction

Use Clang and LLD 23.1.4, an RV32 ILP32 musl sysroot with static libc,
CRT objects and libgcc, GNU cpio, dtc and the kernel Image from the main
README. The test uses `rv32ima_zba_zbb_zbs_zicond`. Supply the riscv-tests
Dhrystone C 2.2 sources (`dhrystone.c`, `dhrystone_main.c`, `dhrystone.h`).
The script adapts only the local build copies. The original loop stays intact.

```sh
export DHRY_SRC=/path/to/riscv-tests/benchmarks/dhrystone
export SYSROOT=/path/to/rv32-musl
make build/sim_soc build/sbi.bin
bench/dhry/build.sh
build/sim_soc build/dhry/boot.elf --l2-pl310 --max-cycles 180000000 > build/dhry/run.log
python3 bench/dhry/report.py build/dhry/run.log
```

Set `IMAGE` to reuse an existing kernel. The source hashes below identify
the input used to reproduce the eight user executables byte for byte.

```
11eb8a10d14d4a0b2e087f7d5e9ab67f76b1e9b1fd682457b5ed3ac1e7534e97  dhrystone.c
45f1aeb092b50ccbd2f37782e5b054b446c93c49771a45a36c940386f72d338d  dhrystone_main.c
a66aa6e73b38afb85021b2ac751402c8b27d47e48beffed852afb36aa94a2af5  dhrystone.h
```

### Check the assembly routines independently

Exercise lengths 0 through 128 across all 16 source and destination
alignment pairs. Check copy bounds, return pointers, equality and both
directions of unsigned comparison.

```sh
clang --target=riscv32-unknown-elf -march=rv32ima_zba_zbb_zbs_zicond -O2 -DBARE \
  -mabi=ilp32 -ffreestanding -nostdlib -fuse-ld=lld -Wl,-T,sim/tests/linux_test.ld,--no-relax \
  bench/dhry/strings.S bench/dhry/test_strings.c -o build/check-strings.elf
build/sim_soc build/check-strings.elf --max-cycles 10000000 --l2-pl310
```

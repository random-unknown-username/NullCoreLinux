# CoreMark 1.0 on RV32 Linux

This directory contains the unmodified benchmark sources and POSIX port
from [EEMBC CoreMark at 96a71e4](https://github.com/eembc/coremark/tree/96a71e474305e2ba177bcc5427a46f5429582bc8).
The upstream [license and terms](LICENSE.md) apply to those files.

## Build on the host

From the repository root, use Clang and LLD with an RV32 ILP32 musl
sysroot containing the CRT objects, static libc and libgcc. The target
checks the six upstream source hashes and builds only the benchmark.

```sh
make coremark SYSROOT=/path/to/rv32-musl
sha256sum build/coremark
```

Clang 23.1.4 and the board sysroot reproduced the archived static Linux
executable with SHA-256
`758367e1d50712d9e050ec9c7ec10000dd58e28092b7db35b1ab2a6111d1f54d`.
Other toolchains or libraries can change the binary.

## Run on the board

Install `build/coremark` as `/bin/coremark` in the Linux root filesystem.
Run the same single-process, heap-allocated workload as the 40 MHz board logs.

```sh
/bin/coremark 0x0 0x0 0x66 6000 7 1 2000
```

| Live FPGA run | Seconds | Iterations/s |
|:--|--:|--:|
| [Run 1](../../results/linux-40mhz-run1.log) | 24.795999 | 241.974512 |
| [Run 2](../../results/linux-40mhz-run2.log) | 24.789000 | 242.042841 |

Both runs printed `Correct operation validated`. The expected CRCs for
6,000 iterations are `0xe9f5` (seed), `0xe714` (list), `0x1fd7` (matrix),
`0x8e3a` (state) and `0xa14c` (final). The final CRC depends on the iteration
count. Runs shorter than ten seconds fail the benchmark duration check.

#!/usr/bin/env bash
set -euo pipefail
: "${SYSROOT:?Set SYSROOT to an RV32 ILP32 musl sysroot with static libc and libgcc}"
src=bench/coremark
(cd "$src" && md5sum -c coremark.md5)
mkdir -p build
arch=rv32ima_zba_zbb_zbs_zicond
clang --target=riscv32-unknown-linux-musl -march="$arch" -mabi=ilp32 \
    -O3 -fomit-frame-pointer --sysroot="$SYSROOT" -nostdinc \
    -isystem "$SYSROOT/include" -isystem "$(clang -print-resource-dir)/include" \
    -I"$src" -I"$src/posix" -DFLAGS_STR="\"-O3 -march=$arch\"" \
    -static -nostdlib -fuse-ld=lld -L"$SYSROOT/lib" \
    "$SYSROOT/lib/crt1.o" "$SYSROOT/lib/crti.o" \
    "$src"/core_{list_join,main,matrix,state,util}.c "$src/posix/core_portme.c" \
    -Wl,--start-group -lc -lgcc -Wl,--end-group "$SYSROOT/lib/crtn.o" \
    -o build/coremark

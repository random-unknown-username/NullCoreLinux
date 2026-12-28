#!/usr/bin/env bash
set -euo pipefail
: "${DHRY_SRC:?Path to the riscv-tests Dhrystone C 2.2 source directory}"
: "${SYSROOT:?Path to RV32 ILP32 musl sysroot}"
n=2000
out=build/dhry
mkdir -p "$out/root"
cp "$DHRY_SRC"/{dhrystone_main.c,dhrystone.c,dhrystone.h} "$out/"
# Keep the timed loop intact. Replace the wall-clock cutoff and score printer.
cp bench/dhry/util.h "$out/"
sed -i '/^#define NUMBER_OF_RUNS[[:space:]]/d' "$out/dhrystone.h"
grep -q '^Proc_1 (Ptr_Val_Par)' "$out/dhrystone_main.c"
# Both supported score printers follow the last debug print.
grep -qE '^  Microseconds =|^    double secs =' "$out/dhrystone_main.c"
sed -i '/^  Microseconds =/,$d; /^    double secs =/,$d' "$out/dhrystone_main.c"
if grep -q '^  Microseconds =' "$DHRY_SRC/dhrystone_main.c"; then
    echo '  {' >>"$out/dhrystone_main.c"
fi
cat >>"$out/dhrystone_main.c" <<'END'
    return !(Int_Glob == 5 && Bool_Glob == 1 && Ch_1_Glob == 'A' &&
      Ch_2_Glob == 'B' && Arr_1_Glob[8] == 7 && Arr_2_Glob[8][7] == NUMBER_OF_RUNS+10 &&
      Ptr_Glob->Ptr_Comp == Next_Ptr_Glob && Next_Ptr_Glob->Ptr_Comp == Next_Ptr_Glob &&
      Ptr_Glob->Discr == 0 && Next_Ptr_Glob->Discr == 0 &&
      Ptr_Glob->variant.var_1.Enum_Comp == 2 && Next_Ptr_Glob->variant.var_1.Enum_Comp == 1 &&
      Ptr_Glob->variant.var_1.Int_Comp == 17 && Next_Ptr_Glob->variant.var_1.Int_Comp == 18 &&
      !strcmp(Ptr_Glob->variant.var_1.Str_Comp,"DHRYSTONE PROGRAM, SOME STRING") &&
      !strcmp(Next_Ptr_Glob->variant.var_1.Str_Comp,"DHRYSTONE PROGRAM, SOME STRING") &&
      Int_1_Loc == 5 && Int_2_Loc == 13 && Int_3_Loc == 7 && Enum_Loc == 1 &&
      !strcmp(Str_1_Loc,"DHRYSTONE PROGRAM, 1'ST STRING") &&
      !strcmp(Str_2_Loc,"DHRYSTONE PROGRAM, 2'ND STRING"));
  }
}
END
sed -n '/^Proc_1 (Ptr_Val_Par)/,$p' "$DHRY_SRC/dhrystone_main.c" >>"$out/dhrystone_main.c"

cc=(clang --target=riscv32-unknown-linux-musl -march=rv32ima_zba_zbb_zbs_zicond -mabi=ilp32
    --sysroot="$SYSROOT" -nostdinc -isystem "$SYSROOT/include" -isystem "$(clang -print-resource-dir)/include"
    -O3 -std=gnu99 -Wno-return-type -Wno-macro-redefined -Wno-deprecated-non-prototype
    -Wno-implicit-int -Wno-implicit-function-declaration)
link() {
    "${cc[@]}" -static -nostdlib -fuse-ld=lld "$SYSROOT/lib/crt1.o" "$SYSROOT/lib/crti.o" "$@" -Wl,--start-group "$SYSROOT/lib/libc.a" "$SYSROOT/lib/libgcc.a" -Wl,--end-group "$SYSROOT/lib/crtn.o"
}
link bench/dhry/init.c -o "$out/root/init"
"${cc[@]}" -c bench/dhry/port.c -o "$out/port.o"
"${cc[@]}" -c bench/dhry/strings.S -o "$out/strings.o"
for test in strict inline copy compare strings both lto tuned; do
    flags=(-fno-inline)
    case $test in lto|tuned) flags=(-flto);; esac
    case $test in inline|both) flags+=(-mllvm --max-store-memcpy=32);; tuned) flags+=(-Wl,-mllvm,--max-store-memcpy=32);; esac
    case $test in copy) flags+=("$out/strings.o" -Wl,--wrap=memcpy);; compare) flags+=("$out/strings.o" -Wl,--wrap=strcmp);; esac
    case $test in strings|both|tuned) flags+=("$out/strings.o" -Wl,--wrap=memcpy,--wrap=strcmp);; esac
    link -DNUMBER_OF_RUNS="$n" "$out"/dhrystone{,_main}.c "$out/port.o" "${flags[@]}" -o "$out/root/$test"
done
(cd "$out/root" && printf '%s\n' init strict inline copy compare strings both lto tuned | cpio -o --quiet -H newc --owner=0:0 > ../suite.cpio)
echo "Iterations per test: $n"
image=${IMAGE:-build/kernel/arch/riscv/boot/Image}
ln -sf "$(realpath -e "$image")" "$out/Image"
end=$(printf '0x%x' $((0x81000000 + $(wc -c <"$out/suite.cpio"))))
sed "s/linux,initrd-end = <.*>;/linux,initrd-end = <$end>;/" firmware/zynqooo_bench_v5_40mhz.dts |
    dtc -I dts -O dtb -o "$out/sim.dtb"
sed 's@build/sim.dtb@build/dhry/sim.dtb@;s@build/Image@build/dhry/Image@;s@build/initramfs.cpio@build/dhry/suite.cpio@' sim/tests/boot.S > "$out/boot.S"
clang --target=riscv32-unknown-elf -march=rv32ima -mabi=ilp32 -nostdlib -fuse-ld=lld -Wl,-T,sim/tests/boot.ld "$out/boot.S" -o "$out/boot.elf"

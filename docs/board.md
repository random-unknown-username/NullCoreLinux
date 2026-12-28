# HLT-ZYNQ_ZERO board notes

The v5e build targets the XC7Z010-1CLG400C with a 50 MHz oscillator.
The [pin constraints](../rtl/board/hlt_zynq_zero.xdc) and the PS7 interface are
board-specific. Leave the RV32 hart in reset until PS DDR initialization and
image loading are complete.

## From RTL to the 40 MHz image

Use Yosys with XC7 support, nextpnr-xilinx, a matching XC7Z010 chip database,
the Project X-Ray Zynq-7000 database and the openXC7 frame tools. Set
`CHIPDB` to the chip database file and `XRAY_DB` to the zynq7 directory.
These commands describe the flow from the repository root. A new placement
can give different timing and requires its own review.

```sh
make lint
make synth
nextpnr-xilinx --chipdb "$CHIPDB" --xdc rtl/board/hlt_zynq_zero.xdc \
  --json build/netlist.json --router router2 --freq 75 --timing-allow-fail \
  --fasm build/raw.fasm > build/route.log 2>&1
grep -E 'Max frequency|Max delay' build/route.log
```

The historical run missed 75 MHz. The flag above lets the router emit FASM
even on a miss. Check both clock domains and their half-cycle crossings before
using the output. The [timing excerpt](../results/xc7.log) applies only to the
archived placement. The separate clock reports alone cannot certify the crossings.

The RTL parameter stays at **50**. The mapped MMCM initially uses ×20 with
output divisors 20 and 10. The [FASM step](../scripts/fix_fasm_linuxsoc.py)
changes the feedback multiplier to 16, giving 40 and 80 MHz. Setting the
parameter directly to 40 would truncate the integer second divider. The JTAG
ID still ends in `0032` because it encodes the synthesis parameter.
The same script repairs the feedback connection and BRAM register clocks.
It expects the v5e openXC7 feature layout and should only be used on raw FASM.

```sh
python3 scripts/fix_fasm_linuxsoc.py build/raw.fasm build/fixed_40mhz.fasm
part=xc7z010clg400-1
fasm2frames --part "$part" --db-root "$XRAY_DB" build/fixed_40mhz.fasm > build/linuxsoc.frames
xc7frames2bit --part_file "$XRAY_DB/$part/part.yaml" --part_name "$part" \
  --frm_file build/linuxsoc.frames --output_file build/linuxsoc_v5e_40mhz.bit
```

## Boot layout

The [AXI arbiter](../rtl/soc/axi4_arb_2to1.v) translates the 128 MiB guest
memory window into PS DDR. The board wrapper enables this translation.
Simulation uses the guest addresses directly.

| Payload | RV32 physical address | PS DDR address |
|---|---|---|
| SBI firmware | `0x80000000` | `0x01000000` |
| Device tree | `0x80100000` | `0x01100000` |
| Linux Image | `0x80400000` | `0x01400000` |
| Initramfs | `0x81000000` | `0x02000000` |

`make firmware` builds the board SBI and device tree. The archived DTB
assumes the benchmark initramfs ends at `0x810a4c00`. For the minimal
userspace, use the matching `build/sim.dtb` and `build/initramfs.cpio`
created by `make linux`. The end address is exclusive.

Supply your own PS bootloader, DDR setup and image loader. Reserve the DDR
ranges above. The [OpenOCD procedure](../scripts/ps7_acp_pl310_init.tcl)
changes PS registers and invalidates shared L2 state. Use it only on a
dedicated board with the ARM side quiescent. After loading the four payloads
and ensuring they are visible through the ACP, the [JTAG reader](../scripts/stream_linux_jtag.py)
can release reset and collect the console with `--timeout 120`. It expects an
FTDI adapter and starts OpenOCD. Its optional `--inv-pl310` writes through a
U-Boot console on `/dev/ttyUSB1`. Review the setup before using it.

## Evidence and scope

[SHA-256 hashes](../results/board.sha256) identify the original images.
The two console captures normalize line endings and banner encoding and redact
the build host. The FPGA logs use a BusyBox 1.36.1 initramfs with additional
programs. That archive, CoreMark and Dhrystone are external to this release.
The [Linux workload source](../bench/linux_bench_suite.c) is a separate
userspace program. Compile it with an RV32 Linux toolchain and an ILP32
soft-float libc built without compressed instructions. The default run uses
the full working-set sweep. The simulator smoke image intentionally contains
only PID 1.

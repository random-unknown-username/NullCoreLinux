#!/usr/bin/env python3
"""Apply proven XC7Z010 openXC7 FASM real-silicon fixes for LinuxSoC:
1. MMCM CLKFBIN internal loopback fix (CMT_LR_LOWER_B_CLKFBOUT2IN).
2. RAMB18E1/RAMB36E1 DOA_REG=1 & DOB_REG=1 REGCLK routing + ZINV_REGCLK* fix.
"""
import re, sys

def fix_fasm(in_fasm, out_fasm):
    reg_re = re.compile(r"^(BRAM_[LR]_X\d+Y\d+)\.RAMB18_Y([01])\.(DOA_REG|DOB_REG)$")
    raw_lines = open(in_fasm).readlines()

    doa_halves = set()
    dob_halves = set()
    int_clk_lines = {}
    int_gclk_lines = {}
    existing_lines = set()

    for line in raw_lines:
        s = line.strip()
        existing_lines.add(s)
        rm = reg_re.match(s)
        if rm:
            tile, yhalf, kind = rm.group(1), int(rm.group(2)), rm.group(3)
            if kind == "DOA_REG": doa_halves.add((tile, yhalf))
            else:                 dob_halves.add((tile, yhalf))
        elif s.startswith("INT_") and ".CLK" in s:
            int_clk_lines.setdefault(s.split(".")[0], []).append(s)
        elif s.startswith("INT_") and ".GCLK" in s:
            int_gclk_lines.setdefault(s.split(".")[0], []).append(s)

    out_lines = []
    mmcm_fixed = 0
    for line in raw_lines:
        if "CMT_LR_LOWER_B_MMCM_CLKFBIN.CMT_L_LOWER_B_CLK_IN" in line:
            line = re.sub(
                r"CMT_LR_LOWER_B_MMCM_CLKFBIN\.CMT_L_LOWER_B_CLK_IN\d+_(INT|HCLK)",
                "CMT_LR_LOWER_B_MMCM_CLKFBIN.CMT_LR_LOWER_B_CLKFBOUT2IN",
                line,
            )
            mmcm_fixed += 1
        out_lines.append(line)

    def copy_clk_pin(lr, tx, ty, yhalf, src_dy, alt_dy, dst_dy):
        clk_tok = f".CLK_L{yhalf}." if lr == "L" else f".CLK{yhalf}."
        dst_int = f"INT_{lr}_X{tx}Y{ty + dst_dy}"
        copied = False
        def copy_backing_gclk(src_int, cl):
            gclk_src = cl.split(".")[-1]
            for gl in int_gclk_lines.get(src_int, []):
                if f".{gclk_src}." in gl:
                    ngl = gl.replace(src_int + ".", dst_int + ".")
                    if ngl not in existing_lines:
                        out_lines.append(ngl + "\n")
                        existing_lines.add(ngl)
        for dy in (src_dy, alt_dy):
            src_int = f"INT_{lr}_X{tx}Y{ty + dy}"
            for cl in int_clk_lines.get(src_int, []):
                if clk_tok in cl:
                    nl = cl.replace(src_int + ".", dst_int + ".")
                    if nl not in existing_lines:
                        out_lines.append(nl + "\n")
                        existing_lines.add(nl)
                    copy_backing_gclk(src_int, cl)
                    copied = True
            if copied:
                break
        if not copied:
            alt_tok = f".CLK_L{1 - yhalf}." if lr == "L" else f".CLK{1 - yhalf}."
            for dy in (src_dy, alt_dy):
                src_int = f"INT_{lr}_X{tx}Y{ty + dy}"
                for cl in int_clk_lines.get(src_int, []):
                    if alt_tok in cl:
                        nl = cl.replace(src_int + ".", dst_int + ".").replace(alt_tok, clk_tok)
                        if nl not in existing_lines:
                            out_lines.append(nl + "\n")
                            existing_lines.add(nl)
                        copy_backing_gclk(src_int, cl)
                        copied = True
                if copied:
                    break
        if not copied:
            raise ValueError(f"No source clock for {dst_int} {clk_tok}")

    regclk_fixed = 0
    for tile, yhalf in sorted(doa_halves):
        tm = re.match(r"BRAM_([LR])_X(\d+)Y(\d+)", tile)
        if not tm: continue
        lr, tx, ty = tm.group(1), int(tm.group(2)), int(tm.group(3))
        copy_clk_pin(lr, tx, ty, yhalf, src_dy=3, alt_dy=1, dst_dy=4)
        feat = f"{tile}.RAMB18_Y{yhalf}.ZINV_REGCLKARDRCLK"
        if feat not in existing_lines:
            out_lines.append(feat + "\n")
            existing_lines.add(feat)
        regclk_fixed += 1

    for tile, yhalf in sorted(dob_halves):
        tm = re.match(r"BRAM_([LR])_X(\d+)Y(\d+)", tile)
        if not tm: continue
        lr, tx, ty = tm.group(1), int(tm.group(2)), int(tm.group(3))
        copy_clk_pin(lr, tx, ty, yhalf, src_dy=1, alt_dy=3, dst_dy=0)
        feat = f"{tile}.RAMB18_Y{yhalf}.ZINV_REGCLKB"
        if feat not in existing_lines:
            out_lines.append(feat + "\n")
            existing_lines.add(feat)
        regclk_fixed += 1

    if mmcm_fixed != 1:
        raise ValueError(f"Expected one MMCM feedback path, found {mmcm_fixed}")

    # v5e was mapped with 50 MHz input, x20 feedback and /20, /10 outputs.
    # Only change feedback to x16. A /25 and /12 pair would lose phase alignment.
    data = "".join(out_lines)
    for output, ticks in (("CLKOUT0", 10), ("CLKOUT1", 5), ("CLKFBOUT", 10)):
        for edge in ("HIGH", "LOW"):
            key = f".MMCME2_ADV.{output}_CLKOUT1_{edge}_TIME[5:0] = 6'b"
            field = key + format(ticks, "06b")
            if data.count(key) != 1 or data.count(field) != 1:
                raise ValueError(f"Unexpected MMCM configuration at {key}")
            if output == "CLKFBOUT":
                data = data.replace(field, key + "001000")
    with open(out_fasm, "w") as output:
        output.write(data)
    print(f"40/80 MHz clock pair, {regclk_fixed} BRAM register clock fixes")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: fix_fasm_linuxsoc.py raw.fasm fixed_40mhz.fasm")
    fix_fasm(sys.argv[1], sys.argv[2])

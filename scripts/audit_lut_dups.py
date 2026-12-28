#!/usr/bin/env python3
"""Permanent nextpnr-xilinx FASM safety gate:
Rejects ANY LUT1..LUT6 cell in a Yosys JSON netlist whose input pins I0..I5
share duplicate nets (which causes nextpnr-xilinx to drop BEL pins without
collapsing the LUT INIT truth table, silently corrupting silicon!).
"""
import json, sys

def audit_lut_dups(json_path):
    d = json.load(open(json_path))
    bad = []
    const_bad = []
    total_luts = 0
    for mname, mod in d.get("modules", {}).items():
        for cn, c in mod.get("cells", {}).items():
            t = c.get("type", "")
            if t not in ("LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6"):
                continue
            total_luts += 1
            n = int(t[3])
            conns = c.get("connections", {})
            nets = []
            for k in range(n):
                pin = f"I{k}"
                bits = conns.get(pin, [])
                if len(bits) != 1:
                    bad.append((mname, cn, t, f"pin {pin} width={len(bits)}"))
                    continue
                nets.append(bits[0])
            if len(nets) != len(set(nets)):
                bad.append((mname, cn, t, f"duplicate input nets: {nets}"))
            # Also flag constant-tied inputs on explicit LUTs (only safe if non-duplicate, warn/check)
            consts = [x for x in nets if not isinstance(x, int)]
            if len(consts) > 1:
                const_bad.append((mname, cn, t, f"multiple constant inputs: {nets}"))
    print(f"LUT Duplicate-Input Audit ({json_path}): checked {total_luts} LUT1..6 cells | duplicate_errors={len(bad)} multi_const={len(const_bad)}")
    for b in bad[:20]:
        print(f"  FAIL: {b[0]}.{b[1]} ({b[2]}): {b[3]}")
    if bad:
        sys.exit(1)
    print("LUT DUPLICATE-INPUT AUDIT: PASS (0 violations)")

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: audit_lut_dups.py <netlist.json>", file=sys.stderr)
        sys.exit(2)
    audit_lut_dups(sys.argv[1])

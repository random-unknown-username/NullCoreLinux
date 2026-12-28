"""Validate one complete 2,000-iteration suite and print its Markdown table."""
import re
import sys
from pathlib import Path

names = "strict inline copy compare strings both lto tuned".split()
log = Path(sys.argv[1]).read_text()
uart = "\n".join(line for line in log.splitlines() if line.startswith(("START /", "DHRY ")))
rows = re.findall(r"^START /(\w+)\nDHRY cycles=(\d+) instret=(\d+)$", uart, re.M)
if ([r[0] for r in rows] != names or log.count("DHRY cycles=") != len(names)
        or "DHRY FAIL" in log or log.count("DHRY PASS") != 1
        or "reboot: Power down" not in log or "exited=1 exit_code=0 " not in log
        or not re.search(r"acp_err=0\b", log)):
    sys.exit("Incomplete or failed Linux run")
print("| Variant | Cycles | Instructions | DMIPS/MHz | vs strict |")
print("|:--|--:|--:|--:|--:|")
for name, cycles, inst in rows:
    c = int(cycles)
    if not c or not int(inst):
        sys.exit("Invalid counters")
    score = 2000 * 1e6 / (1757 * c)
    print(f"| {name} | {c:,} | {int(inst):,} | {score:.3f} | {int(rows[0][1])/c:.3f}× |")

"""Regenerate the benchmark and resource charts with Python's standard library."""
import re
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/assets"
OUT.mkdir(parents=True, exist_ok=True)
INK, BLUE, TEAL, AMBER, SLATE = "#18181B", "#2563EB", "#0F766E", "#D97706", "#475569"
svg = []


def rect(x, y, width, height, color, radius=0):
    svg.append(f'<rect x="{x}" y="{y}" width="{width:.2f}" height="{height}" rx="{radius}" fill="{color}"/>')


def text(x, y, value, size=17, color=INK, weight=400, anchor="start"):
    svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
               f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(value))}</text>')


def start(title, tag, height):
    svg.clear()
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 {height}" '
               f'width="1200" height="{height}" role="img" font-family="DejaVu Sans Mono, monospace">'
               f'<title>{escape(title)} — {escape(tag)}</title>')
    rect(0, 0, 1200, height, "#FAFAFA")
    rect(40, 31, 6, 32, BLUE)
    text(62, 56, title, 26, INK, 700)
    text(1160, 53, tag, 16, TEAL, 700, "end")
    rect(40, 83, 1120, 1, "#CBD5E1")


def save(name):
    (OUT / f"{name}.svg").write_text("\n".join(svg + ["</svg>", ""]))


def chart(name, title, tag, rows, foot):
    height = 178 + 60 * len(rows)
    start(title, tag, height)
    for i, (label, value, limit, display, color) in enumerate(rows):
        assert 0 <= value <= limit and limit > 0
        y = 124 + i*60
        text(40, y+6, label, 18)
        rect(322, y-10, 573, 20, "#E2E8F0", 3)
        rect(322, y-10, 573*value/limit, 20, color, 3)
        text(1160, y+6, display, 18, INK, 700, "end")
    text(40, height-26, foot, 15, SLATE)
    save(name)


results = ROOT / "results"
run = (results / "linux-40mhz-run2.log").read_text()
samples = re.findall(r"Size\s+(\d+) KiB .*?\(\s*([\d.]+) cyc\)", run)
assert len(samples) == 6
chart("benchmarks", "Pointer chase / working set", "LIVE FPGA  ·  Linux  ·  40 MHz", [
    (f"{int(kib):,} KiB", float(cycles), 40, f"{cycles} cycles / hop", BLUE)
    for kib, cycles in samples
], "Run 2  ·  Single RV32 hart  ·  Each load supplies the next address. Shorter bars mean fewer cycles.")

route = (results / "xc7.log").read_text()
rows = []
for kind, label, color in [
    ("SLICE_FFX", "Flip-flops", BLUE), ("RAMB36E1", "36 Kb block RAM", TEAL),
    ("RAMB18E1", "18 Kb block RAM", TEAL), ("DSP48E1", "DSP slices", SLATE),
]:
    used, total = map(int, re.search(kind + r": (\d+)/\s*(\d+)", route).groups())
    rows.append((label, used, total, f"{used:,} / {total:,}", color))
chart("resources", "XC7Z010-1 / mapped resources", "v5e  ·  nextpnr-xilinx", rows,
      "The two RAM rows share capacity. Two 18 Kb blocks use one 36 Kb site. See results/xc7.log for timing.")

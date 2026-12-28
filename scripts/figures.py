"""Render the two README charts from the board and routing logs."""
from html import escape
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/assets"
RESULTS = ROOT / "results"
BLUE = ("#1d2a3e", "#405f91")
AMBER = ("#312809", "#814307")
PLUM = ("#392e40", "#704e68")


def chart(name, title, subtitle, headings, groups, scale, unit, note):
    height = 175 + sum(54 * len(rows) + 22 for _, _, rows in groups)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="{height}" '
           f'viewBox="0 0 1100 {height}" role="img" aria-labelledby="title desc" '
           'font-family="Liberation Sans, Arial, sans-serif">',
           f'<title id="title">{escape(title)} — {escape(subtitle)}</title>',
           f'<desc id="desc">{escape(note)}</desc>']

    def rect(x, y, w, h, fill, radius=0, stroke="none"):
        svg.append(f'<rect x="{x}" y="{y}" width="{w:.2f}" height="{h}" rx="{radius}" '
                   f'fill="{fill}" stroke="{stroke}"/>')

    def text(x, y, value, size=19, anchor="start", weight=400, color="#ffffff"):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" '
                   f'font-weight="{weight}" font-size="{size}">{escape(value)}</text>')

    rect(0, 0, 1100, height, "#131416")
    rect(10, 10, 1080, height-20, "#1b1c1f", 18, "#a5a7aa")
    text(36, 51, title, 28, weight=700)
    text(1063, 49, subtitle, 19, "end")
    for x, label, anchor in [(52, headings[0], "start"), (325, headings[1], "end"),
                             (1045, headings[2], "end")]:
        text(x, 94, label, 17, anchor, 700, "#dce1e9")

    left, width = 362, 505
    for i in range(5):
        text(left + width*i/4, 94, f"{i*scale//4}{unit}", 16, "middle", color="#dce1e9")
    y = 109
    for group, (panel, bar), rows in groups:
        h = 54 * len(rows) + 12
        rect(30, y, 1040, h, panel, 18)
        text(52, y+h/2+7, group, 21, weight=700)
        for i, (label, ratio, value) in enumerate(rows):
            assert 0 <= ratio <= 1
            mid = y + 33 + i*54
            text(325, mid+7, label, 19, "end")
            rect(left, mid-13, width, 26, "#15191f", stroke="#737b87")
            for tick in range(1, 4):
                rect(left+width*tick/4, mid-12, 1, 24, "#49505b")
            rect(left, mid-13, width*ratio, 26, bar, stroke="#c4c9d1")
            text(1045, mid+7, value, 21, "end", 700)
        y += h + 10
    text(39, height-31, note, 17, color="#dce1e9")
    (OUT / f"{name}.svg").write_text("\n".join(svg + ["</svg>", ""]))


run = (RESULTS / "linux-40mhz-run2.log").read_text()
samples = re.findall(r"Size\s+(\d+) KiB .*?\(\s*([\d.]+) cyc\)", run)
assert [int(k) for k, _ in samples] == [4, 16, 64, 256, 1024, 4096]
loads = [(f"{int(k):,} KiB", float(c)/40, c) for k, c in samples]
chart("benchmarks", "Dependent load latency", "Live FPGA   /   Linux   /   40 MHz   /   Run 2",
      ("Capacity range", "Working set", "Cycles per hop"),
      [("Fits in L1D", BLUE, loads[:2]), ("Fits in L2 only", PLUM, loads[2:4]),
       ("Exceeds L2", AMBER, loads[4:])], 40, "",
      "Each load supplies the next address. The ranges reflect cache capacity. Each bar shows end-to-end latency.")

route = (RESULTS / "xc7.log").read_text()


def resource(kind):
    used, total = map(int, re.search(kind + r": (\d+)/\s*(\d+)", route).groups())
    return kind, used/total, f"{used:,} / {total:,}"


chart("resources", "FPGA resource usage", "XC7Z010-1   /   v5e   /   nextpnr-xilinx",
      ("Resource", "Primitive", "Used / available"),
      [("Flip-flops", BLUE, [resource("SLICE_FFX")]),
       ("Block RAM", AMBER, [resource("RAMB36E1"), resource("RAMB18E1")]),
       ("DSP slices", PLUM, [resource("DSP48E1")])], 100, "%",
      "The two block RAM rows share physical sites. One 36 Kb site can hold two 18 Kb blocks.")

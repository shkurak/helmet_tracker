#!/usr/bin/env python3
"""Draw the PlutoSky R2 power pins (JP5) and an RF switch on RX1 as SVG.

JP5 pin 1 = VCC5V, pin 2 = GND (vendor schematic OpenSourceSDRLab/PlutoSky-R2, hardware/PlutoSky-R2-schematic.pdf).
VCC5V is the same rail as the DEBUG USB-C 5 V: no fuse, straight into the MP2145 bucks, keep it <= 5.5 V.
The Pi already takes 5 V from JP5, so the switch shares the rail (Pi pin 4 is the same net).
Run: python3 docs/hardware/wiring/pluto_switch_wiring.py
"""
from pathlib import Path

W, H = 1320, 700
out = []
C = {"5v": "#d62728", "gnd": "#222222", "usb": "#7f7f7f", "rf": "#a0522d", "ctl": "#2ca02c"}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=13, anchor="start", weight="normal", fill="#111", italic=False):
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" '
               f'fill="{fill}"{st}>{esc(s)}</text>')


def box(x, y, w, h, title, sub=()):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="#fff" stroke="#222" stroke-width="1.6"/>')
    text(x + w / 2, y + 26, title, 15, "middle", "bold")
    for i, s in enumerate(sub):
        text(x + w / 2, y + 44 + 15 * i, s, 11, "middle", fill="#444")


def pin(x, y, label, anchor="start", dx=8, dy=4, square=False):
    if square:
        out.append(f'<rect x="{x-5}" y="{y-5}" width="10" height="10" fill="#222"/>')
    else:
        out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="#222"/>')
    text(x + dx, y + dy, label, 12, anchor)


def wire(pts, kind, width=3, dash=None):
    d = " ".join(f"{x},{y}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<polyline points="{d}" fill="none" stroke="{C[kind]}" stroke-width="{width}" '
               f'stroke-linejoin="round"{da}/>')


def note(x, y, lines, size=11):
    for i, s in enumerate(lines):
        text(x, y + i * (size + 4), s, size, fill="#444", italic=True)


text(20, 32, "PlutoSky R2: 5 V / GND (JP5) and an RF switch on RX1", 17, weight="bold", fill="#333")

# Pluto
box(380, 60, 280, 230, "PlutoSky R2", ["AD9363, 2 RX"])
pin(380, 140, "RX1", dx=10)
pin(380, 220, "RX2", dx=10)
pin(660, 130, "DEBUG USB-C (5 V in)", "end", dx=-10)
pin(660, 170, "USB (data, to Pi OTG)", "end", dx=-10)
# JP5 header
out.append('<rect x="480" y="268" width="80" height="34" rx="3" fill="#e8e8e8" stroke="#666"/>')
pin(500, 285, "", square=True)
pin(540, 285, "")
text(490, 290, "pin 1 VCC5V", 12, "end", "bold", C["5v"])
text(570, 290, "pin 2 GND", 12, "start", "bold", C["gnd"])
text(520, 262, "JP5 (24-pin header), pins 1 + 2", 12, "middle", "bold")

# power bank
box(740, 70, 220, 70, "Power bank", ["5 V USB"])
wire([(660, 130), (700, 130), (700, 110), (740, 110)], "usb", 6)

# antennas
box(20, 60, 150, 50, "Antenna A")
box(20, 125, 150, 50, "Antenna B")
box(20, 195, 150, 50, "Antenna C (RX2)")

# switch
box(200, 330, 150, 150, "RF switch", ["(SPDT example)"])
pin(200, 380, "RF1", dx=10)
pin(200, 430, "RF2", dx=10)
pin(350, 380, "RFC", "end", dx=-10)
pin(240, 480, "", dx=0)
pin(280, 480, "", dx=0)
pin(320, 480, "", dx=0)
text(240, 500, "VCC", 11, "middle"); text(280, 500, "GND", 11, "middle"); text(320, 500, "CTRL", 11, "middle")

wire([(170, 85), (185, 85), (185, 380), (200, 380)], "rf", 4)
wire([(170, 150), (178, 150), (178, 430), (200, 430)], "rf", 4)
wire([(350, 380), (365, 380), (365, 140), (380, 140)], "rf", 4)
wire([(170, 220), (380, 220)], "rf", 4)

# power to switch from JP5
wire([(500, 285), (500, 400), (440, 400), (440, 530), (240, 530), (240, 480)], "5v")
wire([(540, 285), (540, 420), (460, 420), (460, 545), (280, 545), (280, 480)], "gnd")
wire([(500, 360), (600, 360)], "5v"); text(608, 364, "to Pi pin 2 (5 V)", 12, fill=C["5v"])
wire([(540, 390), (600, 390)], "gnd"); text(608, 394, "to Pi pin 6 (GND)", 12, fill=C["gnd"])
wire([(320, 480), (320, 575), (360, 575)], "ctl", 3, "6 4"); text(368, 579, "CTRL: from Pi GPIO (3.3 V), depends on the part", 11, fill=C["ctl"])

note(600, 440, ["Which end is pin 1: see the pinout on the right,",
                "and confirm with a meter before wiring.",
                "VCC5V = DEBUG USB-C 5 V rail, no fuse, <= 5.5 V.",
                "Pi pin 4 is the same 5 V net if JP5 is crowded.",
                "Switch must accept 5 V: if it is a 3.3 V part,",
                "feed it from Pi pin 1/17 (3V3) instead."], 11)

# JP5 pinout panel (vendor schematic sheet 16)
PX, PY = 1000, 60
out.append(f'<rect x="{PX}" y="{PY}" width="300" height="620" rx="6" fill="#fafafa" stroke="#bbb"/>')
text(PX + 150, PY + 24, "JP5 pinout (2 x 12)", 14, "middle", "bold")
text(PX + 150, PY + 42, "1.8 V I/O, from the vendor schematic", 10, "middle", fill="#444")
odd = {1: ("VCC5V", "5v"), 3: ("IO1_P", None), 5: ("IO1_N", None), 7: ("IO3_P", None), 9: ("IO3_N", None),
       11: ("IO5_P", None), 13: ("IO5_N", None), 15: ("IO7_P", None), 17: ("IO7_N", None), 19: ("IO9_P", None),
       21: ("IO0", None), 23: ("CLK_SEL", None)}
even = {2: ("GND", "gnd"), 4: ("IO2_P", None), 6: ("IO2_N", None), 8: ("IO4_P", None), 10: ("IO4_N", None),
        12: ("IO6_P", None), 14: ("IO6_N", None), 16: ("IO8_P", None), 18: ("IO8_N", None), 20: ("IO9_N", None),
        22: ("GND", "gnd"), 24: ("GND", "gnd")}
HX1, HX2 = PX + 130, PX + 170
def hy(n): return PY + 80 + 34 * ((n - 1) // 2)
out.append(f'<rect x="{HX1-16}" y="{hy(1)-16}" width="{HX2-HX1+32}" height="{hy(23)-hy(1)+32}" rx="3" fill="#333"/>')
for n, (lab, k) in list(odd.items()) + list(even.items()):
    x = HX1 if n % 2 else HX2
    fill = C[k] if k else "#ccc"
    if k == "gnd":
        fill = "#fff"
    if n == 1:
        out.append(f'<rect x="{x-6}" y="{hy(n)-6}" width="12" height="12" fill="{fill}" stroke="#fff"/>')
    else:
        out.append(f'<circle cx="{x}" cy="{hy(n)}" r="6" fill="{fill}" stroke="#fff"/>')
    col = C[k] if k == "5v" else ("#111" if k else "#999")
    w = "bold" if k else "normal"
    if n % 2:
        text(HX1 - 22, hy(n) + 4, f"{lab}  {n}", 12, "end", w, col)
    else:
        text(HX2 + 22, hy(n) + 4, f"{n}  {lab}", 12, "start", w, col)
note(PX + 14, hy(23) + 40, ["Pins 1 and 2 share one end (row 1);",
                            "22 and 24 (both GND) are the other end.",
                            "Find the end with a meter, Pluto powered:",
                            "black on the USB-C shell, red on the corner",
                            "pins: 5 V there = pin 1, its neighbour = pin 2.",
                            "Far end: two GND side by side (22, 24)."], 11)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       f'font-family="DejaVu Sans, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
       + "\n".join(out) + "\n</svg>\n")
p = Path(__file__).with_name("pluto_switch_wiring.svg")
p.write_text(svg)
print("wrote", p)

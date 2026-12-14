#!/usr/bin/env python3
"""Draw the active fixed-antenna 3-antenna helmet wiring (as of 30 Nov 2026) as SVG.

No motors, no C3, no OLED on the helmet:
  3 patch antennas -> 2x HMC849A SPDT RF switches -> PlutoSky R2 RX1 (RX2 dead)
  Pi Zero 2 W + PlutoSky R2 (OTG data, 5 V from JP5) + FPV OSD module (UART MSP) + BMI160 (I2C 0x68).
The Pi header is drawn in its physical pin order; modules show pins where they read best (wire by the printed
labels). The old motor head (C3, servos, SPI) is docs/hardware/wiring/helmet_wiring.py.
Run: python3 docs/hardware/wiring/helmet_fixed_wiring.py
"""
from pathlib import Path

W, H = 1360, 900
out = []
C = {"5v": "#d62728", "gnd": "#222222", "3v3": "#9467bd", "sda": "#1f77b4", "scl": "#17becf",
     "uart": "#2ca02c", "ctl": "#ff7f0e", "usb": "#7f7f7f", "rf": "#a0522d"}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=13, anchor="start", weight="normal", fill="#111", italic=False, rot=None):
    tr = f' transform="rotate({rot} {x} {y})"' if rot is not None else ""
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" '
               f'fill="{fill}"{st}{tr}>{esc(s)}</text>')


def box(x, y, w, h, title, sub=(), tx=None, ty=None):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="#fff" stroke="#222" stroke-width="1.6"/>')
    tx = x + w / 2 if tx is None else tx
    ty = y + 24 if ty is None else ty
    text(tx, ty, title, 15, "middle", "bold")
    for i, s in enumerate(sub):
        text(tx, ty + 18 + 15 * i, s, 11, "middle", fill="#444")


def pin(x, y, label, side, fill="#222", tfill="#111"):
    out.append(f'<circle cx="{x}" cy="{y}" r="4" fill="{fill}"/>')
    if side == "l":
        text(x + 8, y + 4, label, 12, fill=tfill)
    elif side == "r":
        text(x - 8, y + 4, label, 12, "end", fill=tfill)
    elif side == "t":
        text(x + 4, y + 8, label, 11, "end", rot=-90, fill=tfill)
    else:
        text(x + 4, y - 8, label, 11, "start", rot=-90, fill=tfill)


def wire(pts, kind, width=2.4, dash=None):
    d = " ".join(f"{x},{y}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<polyline points="{d}" fill="none" stroke="{C[kind]}" stroke-width="{width}" '
               f'stroke-linejoin="round"{da}/>')


def dot(x, y, kind):
    out.append(f'<circle cx="{x}" cy="{y}" r="4.8" fill="{C[kind]}"/>')


def note(x, y, lines, size=11, anchor="start"):
    for i, s in enumerate(lines):
        text(x, y + i * (size + 4), s, size, anchor, fill="#444", italic=True)


out.append(f'<rect x="10" y="10" width="{W-20}" height="{H-20}" rx="10" fill="#f4f8ef" stroke="#999" '
           f'stroke-dasharray="6 4"/>')
text(24, 34, "FIXED HELMET  (3 antennas via 2× HMC849A → Pluto RX1; no motors, no C3, no OLED)", 16,
     weight="bold", fill="#333")

# 3 patch antennas (DC-grounded 0 ohm)
box(24, 52, 146, 50, "El patch", ["+20° up"], tx=82, ty=72)
box(24, 148, 146, 50, "Right patch", ["az0 (worn right)"], tx=82, ty=168)
box(24, 210, 146, 50, "Left patch", ["az1 (worn left)"], tx=82, ty=230)
pin(170, 77, "SMA", "r")
pin(170, 173, "SMA", "r")
pin(170, 235, "SMA", "r")
note(24, 280, ["Patch antennas measure 0 Ω DC:", "never apply bias-tee / DC on coax."], 10)

# SW2: azimuth HMC849A (GPIO24)
box(202, 114, 146, 152, "SW2 (HMC849A)", ["azimuth, EN→GND"], tx=275, ty=134)
pin(202, 173, "0", "l")
pin(202, 235, "1", "l")
pin(348, 198, "RFC", "r")
for x, lab in [(236, "VCC"), (272, "GND"), (308, "CTRL")]:
    pin(x, 266, lab, "b")

# SW1: RX1 / elevation HMC849A (GPIO17, --el-ctrl 0)
box(384, 52, 146, 182, "SW1 (HMC849A)", ["--el-ctrl 0", "EN → GND"], tx=457, ty=72)
pin(384, 128, "0", "l")
pin(384, 198, "1", "l")
pin(530, 118, "RFC", "r")
for x, lab in [(422, "VCC"), (456, "GND"), (490, "CTRL")]:
    pin(x, 234, lab, "b")

# RF coax routing
wire([(170, 77), (366, 77), (366, 128), (384, 128)], "rf", 4)
wire([(170, 173), (202, 173)], "rf", 4)
wire([(170, 235), (202, 235)], "rf", 4)
wire([(348, 198), (384, 198)], "rf", 4)

# PlutoSky R2
box(568, 52, 266, 182, "PlutoSky R2", ["AD9363 (RX1 only)"], tx=701, ty=74)
pin(568, 118, "RX1", "l")
pin(568, 152, "RX2 (dead −23 dB)", "l", fill="#bbb", tfill="#888")
wire([(530, 118), (568, 118)], "rf", 4)
pin(640, 234, "USB (OTG)", "b")
pin(834, 104, "DEBUG USB-C", "r")
pin(734, 234, "JP5 1 VCC5V", "b")
pin(784, 234, "JP5 2 GND", "b")

# Power bank
box(896, 66, 166, 76, "Power bank", ["5 V USB", "back of helmet"], ty=88)
wire([(834, 104), (896, 104)], "usb", 6)
text(865, 96, "USB-C", 10, "middle", fill="#555")
note(896, 158, ["Pluto powered on DEBUG:", "never via Pi (USB brownout).",
                "Pi takes 5 V from Pluto JP5", "(≤ 5.5 V, no fuse)."], 10)

# Legend
lx, ly = 1082, 50
out.append(f'<rect x="{lx}" y="{ly}" width="252" height="176" rx="6" fill="#fff" stroke="#bbb"/>')
text(lx + 12, ly + 22, "Wire colours", 14, weight="bold")
for i, (k, lab) in enumerate([("5v", "5 V"), ("gnd", "GND"), ("3v3", "3.3 V"), ("ctl", "RF CTRL"),
                              ("sda", "I2C SDA"), ("scl", "I2C SCL"), ("uart", "UART"), ("usb", "USB cable"),
                              ("rf", "SMA coax")]):
    cx, cy = lx + 12 + (i % 2) * 122, ly + 44 + (i // 2) * 22
    wire([(cx, cy), (cx + 28, cy)], k, 4 if k in ("usb", "rf") else 3)
    text(cx + 35, cy + 4, lab, 11)
note(lx + 12, ly + 164, ["Dot = joined; crossing without dot = not joined."], 9.5)

# Pi Zero 2 W header (physical pin order)
box(510, 310, 300, 396, "Pi Zero 2 W", [], tx=572, ty=336)
note(802, 330, ["pin 1 = square pad (SD end)", "pins 27–40 unused"], 10, anchor="end")
OX, EX = 670, 700
def ry(n): return 378 + 25 * ((n - 1) // 2)
out.append(f'<rect x="{OX-10}" y="{ry(1)-14}" width="{EX-OX+20}" height="{ry(25)-ry(1)+28}" rx="3" '
           f'fill="#e8e8e8" stroke="#666"/>')
pi_pins = {1: "3V3", 2: "5V in", 3: "GPIO2 SDA", 4: "5V", 5: "GPIO3 SCL", 6: "GND", 7: "GPIO4",
           8: "GPIO14 TXD", 9: "GND", 10: "GPIO15 RXD", 11: "GPIO17", 12: "GPIO18", 13: "GPIO27", 14: "GND",
           15: "GPIO22", 16: "GPIO23", 17: "3V3", 18: "GPIO24", 19: "GPIO10", 20: "GND", 21: "GPIO9",
           22: "GPIO25", 23: "GPIO11", 24: "GPIO8", 25: "GND", 26: "GPIO7"}
used = {1, 2, 3, 5, 6, 8, 10, 11, 14, 17, 18, 20}
for n, lab in pi_pins.items():
    x = OX if n % 2 else EX
    if n in used:
        out.append(f'<circle cx="{x}" cy="{ry(n)}" r="5" fill="#222"/>')
    else:
        out.append(f'<circle cx="{x}" cy="{ry(n)}" r="5" fill="#fff" stroke="#999" stroke-width="1.5"/>')
    col = "#111" if n in used else "#999"
    if n % 2:
        text(OX - 14, ry(n) - 5, f"{lab}  {n}", 11, "end", fill=col)
    else:
        text(EX + 14, ry(n) - 5, f"{n}  {lab}", 11, fill=col)
pin(640, 310, "USB", "t")
wire([(640, 234), (640, 310)], "usb", 6)

# Pi power from Pluto JP5
wire([(734, 234), (734, 276), (846, 276), (846, ry(2)), (EX, ry(2))], "5v", 3)
wire([(784, 234), (784, 260), (864, 260), (864, ry(6)), (EX, ry(6))], "gnd", 3)

# RF switches: 3V3 (Pi pin 1), CTRL (GPIO17 -> SW1, GPIO24 -> SW2), GND (joined with pin 20 bus)
wire([(OX, ry(1)), (422, ry(1)), (422, 234)], "3v3")
wire([(422, ry(1)), (236, ry(1)), (236, 266)], "3v3")
dot(422, ry(1), "3v3")

wire([(OX, ry(11)), (490, ry(11)), (490, 234)], "ctl")
wire([(EX, ry(18)), (834, ry(18)), (834, 730), (308, 730), (308, 266)], "ctl")

wire([(456, 234), (456, 354), (272, 354), (272, 266)], "gnd")
wire([(272, 354), (272, 744), (792, 744)], "gnd")
dot(272, 354, "gnd")

note(24, 580, ["RF switch control (3.3 V):",
               "  SW1 CTRL = Pi pin 11 (GPIO17)",
               "    0 = el patch (+20° up), 1 = SW2",
               "  SW2 CTRL = Pi pin 18 (GPIO24)",
               "    0 = az0 (right), 1 = az1 (left)",
               "  Both switches: VCC = 3V3 (pin 1),",
               "    EN + GND = GND (pin 20)."], 11)

# BMI160 (bottom right): Pi pins 17 3V3, 20 GND, 3 SDA, 5 SCL
BX, BY = 680, 776
box(BX, BY, 480, 94, "BMI160 (helmet IMU)", ["GY-BMI160, I2C 0x68: CS → 3V3, SAO → GND on module",
                                             "--mount=-y+x+z (fixed flat to antenna bracket)"],
    tx=BX + 295, ty=BY + 30)
for x, lab in [(708, "3V3"), (736, "SDA"), (764, "SCL"), (792, "GND")]:
    pin(x, BY, lab, "t")
wire([(OX, ry(17)), (544, ry(17)), (544, 716), (708, 716), (708, BY)], "3v3")
wire([(OX, ry(3)), (362, ry(3)), (362, 754), (736, 754), (736, BY)], "sda")
wire([(OX, ry(5)), (382, ry(5)), (382, 764), (764, 764), (764, BY)], "scl")
wire([(EX, ry(20)), (856, ry(20)), (856, 744), (792, 744), (792, BY)], "gnd")
dot(792, 744, "gnd")
note(880, 690, ["BMI160: Pi pins 17 3V3, 20 GND, 3 SDA, 5 SCL;",
                "Pi has 1.8 kΩ I2C pull-ups (OLED dropped 25 Nov)."], 11)

# FPV OSD module (UART MSP)
box(930, 290, 404, 118, "FPV OSD module", ["MSP 115200, /dev/serial0 (RAM only)",
                                           "CRSF buttons via MSP_RC (50 Hz):",
                                           "B1 = CH10 (SF, next), B2 = CH5 (SE, lock)"], tx=1150, ty=314)
pin(930, 352, "RX", "l")
pin(930, 378, "TX", "l")
pin(1020, 408, "GND", "b")
wire([(EX, ry(8)), (884, ry(8)), (884, 352), (930, 352)], "uart")
wire([(EX, ry(10)), (904, ry(10)), (904, 378), (930, 378)], "uart")
wire([(EX, ry(14)), (1020, ry(14)), (1020, 408)], "gnd")
note(930, 560, ["Pi TXD (pin 8) → OSD RX, OSD TX → Pi RXD (pin 10),",
                "Pi pin 14 GND → OSD GND."], 11)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       f'font-family="DejaVu Sans, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
       + "\n".join(out) + "\n</svg>\n")
p = Path(__file__).with_name("helmet_fixed_wiring.svg")
p.write_text(svg)
print("wrote", p)
try:
    import cairo
    import gi
    gi.require_version("Rsvg", "2.0")
    from gi.repository import Rsvg

    h = Rsvg.Handle.new_from_file(str(p))
    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H)
    ctx = cairo.Context(surf)
    vp = Rsvg.Rectangle()
    vp.x, vp.y, vp.width, vp.height = 0, 0, W, H
    h.render_document(ctx, vp)
    png = p.with_suffix(".png")
    surf.write_to_png(str(png))
    print("wrote", png)
except Exception as e:
    print("skipped PNG render:", e)

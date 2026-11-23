#!/usr/bin/env python3
"""Draw the fixed-antenna helmet wiring (from 18 Nov 2026; helmet BMI160 on the Pi from 20 Nov) as SVG.

No motors, no C3 on the helmet: Pi Zero 2 W + PlutoSky R2 + 2 Maples + OLED + OSD module + BMI160.
The Pi header is drawn in its physical pin order; modules show pins where they read best (wire by the printed
labels). The old motor head (C3, servos, SPI) is docs/hardware/wiring/helmet_wiring.py. Run: python3 docs/hardware/wiring/helmet_fixed_wiring.py
"""
from pathlib import Path

W, H = 1180, 880
out = []
C = {"5v": "#d62728", "gnd": "#222222", "3v3": "#9467bd", "sda": "#1f77b4", "scl": "#17becf",
     "uart": "#2ca02c", "usb": "#7f7f7f", "rf": "#a0522d"}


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
    ty = y + 26 if ty is None else ty
    text(tx, ty, title, 15, "middle", "bold")
    for i, s in enumerate(sub):
        text(tx, ty + 18 + 15 * i, s, 11, "middle", fill="#444")


def pin(x, y, label, side):
    out.append(f'<circle cx="{x}" cy="{y}" r="4" fill="#222"/>')
    if side == "l":
        text(x + 8, y + 4, label, 12)
    elif side == "r":
        text(x - 8, y + 4, label, 12, "end")
    elif side == "t":
        text(x + 4, y + 8, label, 11, "end", rot=-90)
    else:
        text(x + 4, y - 8, label, 11, "start", rot=-90)


def wire(pts, kind, width=2.4, dash=None):
    d = " ".join(f"{x},{y}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<polyline points="{d}" fill="none" stroke="{C[kind]}" stroke-width="{width}" '
               f'stroke-linejoin="round"{da}/>')


def dot(x, y, kind):
    out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{C[kind]}"/>')


def note(x, y, lines, size=11, anchor="start"):
    for i, s in enumerate(lines):
        text(x, y + i * (size + 3), s, size, anchor, fill="#444", italic=True)


out.append(f'<rect x="10" y="10" width="{W-20}" height="{H-20}" rx="10" fill="#f4f8ef" stroke="#999" '
           f'stroke-dasharray="6 4"/>')
text(24, 34, "FIXED HELMET  (no motors; antennas, Pluto, Pi and IMU all fixed to the helmet)", 16, weight="bold",
     fill="#333")

# antennas + Pluto
box(30, 60, 140, 60, "Maple A", ["left panel"])
box(30, 140, 140, 60, "Maple B", ["right panel"])
pin(170, 90, "SMA", "r"); pin(170, 170, "SMA", "r")
box(210, 55, 270, 175, "PlutoSky R2", ["AD9363, 2 RX"])
pin(210, 90, "RX1", "l"); pin(210, 170, "RX2", "l")
wire([(170, 90), (210, 90)], "rf", 4); wire([(170, 170), (210, 170)], "rf", 4)
pin(300, 230, "USB (OTG)", "b")
pin(480, 110, "DEBUG USB-C", "r")
pin(400, 230, "JP5 1 VCC5V", "b")
pin(440, 230, "JP5 2 GND", "b")

box(560, 70, 190, 80, "Power bank", ["5 V USB, back of helmet"])
wire([(480, 110), (560, 110)], "usb", 6)
text(520, 102, "USB-C", 10, "middle", fill="#555")
note(560, 168, ["Pluto powered on DEBUG: never through", "the Pi (it browns out). The Pi takes 5 V",
                "from the Pluto's JP5 (≤ 5.5 V, no fuse)"], 11)

# legend
lx, ly = 800, 50
out.append(f'<rect x="{lx}" y="{ly}" width="350" height="140" rx="6" fill="#fff" stroke="#bbb"/>')
text(lx + 12, ly + 22, "Wire colours", 14, weight="bold")
for i, (k, lab) in enumerate([("5v", "5 V"), ("gnd", "GND"), ("3v3", "3.3 V"), ("sda", "I2C SDA"),
                              ("scl", "I2C SCL"), ("uart", "UART"), ("usb", "USB cable"), ("rf", "SMA coax")]):
    cx, cy = lx + 14 + (i % 2) * 170, ly + 46 + (i // 2) * 22
    wire([(cx, cy), (cx + 36, cy)], k, 4 if k in ("usb", "rf") else 3)
    text(cx + 44, cy + 4, lab, 12)
note(lx + 12, ly + 132, ["A dot = joined; crossing without a dot = not joined."], 10)

# Pi header, physical order (labels sit just above their wire)
box(170, 290, 300, 400, "Pi Zero 2 W", [], tx=230, ty=316)
note(462, 312, ["pin 1 = square pad (SD end)", "pins 27–40 unused"], 10, anchor="end")
OX, EX = 330, 360
def ry(n): return 360 + 26 * ((n - 1) // 2)
out.append(f'<rect x="{OX-10}" y="{ry(1)-14}" width="{EX-OX+20}" height="{ry(25)-ry(1)+28}" rx="3" '
           f'fill="#e8e8e8" stroke="#666"/>')
pi_pins = {1: "3V3", 2: "5V in", 3: "GPIO2 SDA", 4: "5V", 5: "GPIO3 SCL", 6: "GND", 7: "GPIO4",
           8: "GPIO14 TXD", 9: "GND", 10: "GPIO15 RXD", 11: "GPIO17", 12: "GPIO18", 13: "GPIO27", 14: "GND",
           15: "GPIO22", 16: "GPIO23", 17: "3V3", 18: "GPIO24", 19: "GPIO10", 20: "GND", 21: "GPIO9",
           22: "GPIO25", 23: "GPIO11", 24: "GPIO8", 25: "GND", 26: "GPIO7"}
used = {1, 2, 3, 5, 6, 8, 9, 10, 14, 17, 20}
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
pin(300, 290, "USB", "t")
wire([(300, 230), (300, 290)], "usb", 6)

# Pi power from Pluto JP5
wire([(400, 230), (400, 262), (520, 262), (520, ry(2)), (EX, ry(2))], "5v", 3)
wire([(440, 230), (440, 250), (540, 250), (540, ry(6)), (EX, ry(6))], "gnd", 3)

# OLED (bottom left)
box(20, 770, 210, 90, "OLED", ["SSD1306 0x3C, read the labels"], tx=135, ty=822)
for x, lab in [(50, "VCC"), (90, "SDA"), (130, "SCL"), (170, "GND")]:
    pin(x, 770, lab, "t")
wire([(OX, ry(1)), (50, ry(1)), (50, 770)], "3v3")
wire([(OX, ry(3)), (90, ry(3)), (90, 770)], "sda")
wire([(OX, ry(5)), (130, ry(5)), (130, 770)], "scl")
wire([(OX, ry(9)), (150, ry(9)), (150, 700), (170, 700), (170, 770)], "gnd")

# BMI160 (bottom right): SDA/SCL branch off the OLED's wires, own 3V3 (pin 17) and GND (pin 20)
BX, BY = 560, 770
box(BX, BY, 420, 90, "BMI160 (helmet IMU)", ["GY-BMI160, I2C 0x68: CS → 3V3, SAO → GND on the module",
                                              "fix it flat to the antenna bracket (turns with the antennas)"],
    tx=BX + 240, ty=BY + 30)
for x, lab in [(580, "3V3"), (600, "GND"), (620, "SDA"), (640, "SCL")]:
    pin(x, BY, lab, "t")
wire([(90, 720), (620, 720), (620, BY)], "sda"); dot(90, 720, "sda")
wire([(130, 740), (640, 740), (640, BY)], "scl"); dot(130, 740, "scl")
wire([(OX, ry(17)), (240, ry(17)), (240, 705), (580, 705), (580, BY)], "3v3")
wire([(EX, ry(20)), (600, ry(20)), (600, BY)], "gnd")
note(670, 715, ["Pi pins 17 3V3, 20 GND, 3 SDA, 5 SCL;",
                "the Pi has 1.8 kΩ pull-ups: no resistors"], 11)

# OSD module (UART)
box(760, 240, 390, 110, "FPV OSD module", ["STM32F722, MSP 115200, /dev/serial0",
                                            "3.3 V UART: its TX may go to the Pi RX",
                                            "power: as before (link dead since 16 Nov: check)"], tx=980, ty=262)
pin(760, 300, "RX", "l"); pin(760, 325, "TX", "l"); pin(860, 350, "GND", "b")
wire([(EX, ry(8)), (700, ry(8)), (700, 300), (760, 300)], "uart")
wire([(EX, ry(10)), (720, ry(10)), (720, 325), (760, 325)], "uart")
wire([(EX, ry(14)), (860, ry(14)), (860, 350)], "gnd")
note(700, 560, ["Pi TXD (pin 8) → OSD RX, OSD TX → Pi RXD (pin 10),", "Pi pin 14 GND → OSD GND"], 11)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       f'font-family="DejaVu Sans, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
       + "\n".join(out) + "\n</svg>\n")
p = Path(__file__).with_name("helmet_fixed_wiring.svg")
p.write_text(svg)
print("wrote", p)

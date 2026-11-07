#!/usr/bin/env python3
"""Draw the helmet DF head wiring diagram as SVG (wiring/helmet_wiring.svg).

Layout: three zones by what moves (tilt platform, yoke, base) plus the power row.
Pin positions are chosen for a readable drawing, not the physical header order:
the labels carry the real pin names. Run: python3 wiring/helmet_wiring.py
"""
from pathlib import Path

W, H = 1560, 1250
out = []

C = {  # wire colours
    "5v": "#d62728", "12v": "#ff7f0e", "gnd": "#222222", "3v3": "#9467bd",
    "sda": "#1f77b4", "scl": "#17becf", "uart": "#2ca02c", "step": "#8c564b",
    "ssi": "#e377c2", "servo": "#bcbd22", "usb": "#7f7f7f", "rf": "#a0522d", "coil": "#555555",
}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=13, anchor="start", weight="normal", rot=None, fill="#111", italic=False):
    tr = f' transform="rotate({rot} {x} {y})"' if rot is not None else ""
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
               f'font-weight="{weight}" fill="{fill}"{st}{tr}>{esc(s)}</text>')


def zone(y0, y1, title, fill):
    out.append(f'<rect x="10" y="{y0}" width="{W-20}" height="{y1-y0}" rx="10" fill="{fill}" '
               f'stroke="#999" stroke-dasharray="6 4"/>')
    text(24, y0 + 22, title, 16, weight="bold", fill="#333")


def axis(y, label):
    out.append(f'<line x1="10" y1="{y}" x2="{W-10}" y2="{y}" stroke="#555" stroke-width="2" stroke-dasharray="14 6"/>')
    text(24, y - 4, label, 12, fill="#555", italic=True)


def box(x, y, w, h, title, sub=None, fill="#fff", tx=None, ty=None):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{fill}" stroke="#222" stroke-width="1.6"/>')
    ty = ty if ty is not None else y + h / 2 - (6 if sub else -5)
    tx = tx if tx is not None else x + w / 2
    text(tx, ty, title, 15, "middle", "bold")
    if sub:
        for i, line in enumerate(sub if isinstance(sub, list) else [sub]):
            text(tx, ty + 18 + 15 * i, line, 11, "middle", fill="#444")


def pin(x, y, label, side):
    """Pin dot on a box edge, label inside the box. side: l r t b."""
    out.append(f'<circle cx="{x}" cy="{y}" r="4" fill="#222"/>')
    if side == "l":
        text(x + 8, y + 4, label, 12)
    elif side == "r":
        text(x - 8, y + 4, label, 12, "end")
    elif side == "t":
        text(x + 4, y + 8, label, 11, "end", rot=-90)
    elif side == "b":
        text(x + 4, y - 8, label, 11, "start", rot=-90)


def wire(pts, kind, width=2.4, dash=None):
    d = " ".join(f"{x},{y}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<polyline points="{d}" fill="none" stroke="{C[kind]}" stroke-width="{width}" '
               f'stroke-linejoin="round"{da}/>')


def dot(x, y, kind):
    out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{C[kind]}"/>')


def cap(x1, x2, y, label):
    """Capacitor between two vertical wires at x1 (+) and x2 (-)."""
    xm = (x1 + x2) / 2
    wire([(x1, y), (xm - 4, y)], "gnd", 1.6)
    wire([(xm + 4, y), (x2, y)], "gnd", 1.6)
    out.append(f'<line x1="{xm-4}" y1="{y-9}" x2="{xm-4}" y2="{y+9}" stroke="#222" stroke-width="2.4"/>')
    out.append(f'<line x1="{xm+4}" y1="{y-9}" x2="{xm+4}" y2="{y+9}" stroke="#222" stroke-width="2.4"/>')
    dot(x1, y, "5v" if "1000" in label else "12v")
    dot(x2, y, "gnd")
    text(xm, y - 14, label, 11, "middle", fill="#333")


def note(x, y, lines, size=11, fill="#444", anchor="start"):
    for i, s in enumerate(lines):
        text(x, y + i * (size + 3), s, size, anchor, fill=fill, italic=True)


# ---------------------------------------------------------------- zones
zone(20, 250, "TILT PLATFORM  (moves with pan + tilt)", "#eef5ff")
axis(258, "tilt axis")
zone(266, 398, "YOKE  (moves with pan only)", "#f3f0ff")
note(24, 350, ["slack loop around the foot,", "pan limit ±120°"], 11)
axis(406, "pan axis")
zone(414, 1180, "BASE  (fixed to the helmet)", "#f4f8ef")

# ---------------------------------------------------------------- platform
box(30, 60, 150, 70, "Maple A", "left panel")
box(30, 150, 150, 70, "Maple B", "right panel")
pin(180, 95, "SMA", "r")
pin(180, 185, "SMA", "r")
box(220, 50, 260, 180, "PlutoSky R2", ["AD9363, 2 RX", "on its holder"])
pin(220, 95, "RX1", "l")
pin(220, 185, "RX2", "l")
pin(300, 230, "USB (OTG port)", "b")
note(330, 222, ["not the DEBUG port"], 10)
wire([(180, 95), (220, 95)], "rf", 4)
wire([(180, 185), (220, 185)], "rf", 4)

box(600, 40, 280, 185, "BMI160", ["GY-BMI160, I2C addr 0x68", "CS → 3V3, SAO → GND on the module", "stiff mount near the tilt axis"])
for x, lab in [(650, "3V3"), (700, "GND"), (750, "SCL"), (800, "SDA")]:
    pin(x, 225, lab, "b")

# legend
lx, ly = 930, 40
out.append(f'<rect x="{lx}" y="{ly}" width="610" height="200" rx="6" fill="#fff" stroke="#bbb"/>')
text(lx + 12, ly + 22, "Wire colours", 14, weight="bold")
leg = [("5v", "5 V"), ("12v", "12 V"), ("gnd", "GND"), ("3v3", "3.3 V"), ("sda", "I2C SDA"), ("scl", "I2C SCL"),
       ("uart", "UART"), ("step", "STEP / DIR / EN"), ("ssi", "MT6701 SSI"), ("servo", "servo signal"),
       ("usb", "USB cable"), ("rf", "SMA coax"), ("coil", "motor coils")]
for i, (k, lab) in enumerate(leg):
    cx = lx + 14 + (i % 3) * 200
    cy = ly + 48 + (i // 3) * 26
    wire([(cx, cy), (cx + 36, cy)], k, 4 if k in ("usb", "rf") else 3)
    text(cx + 44, cy + 4, lab, 12)
note(lx + 14, ly + 186, ["A dot = joined. Lines that cross without a dot are not connected."], 11)

# ---------------------------------------------------------------- yoke
box(1120, 285, 330, 95, "DS3218MG", ["tilt servo + pushrod"], tx=1290)
pin(1120, 335, "SIG (orange)", "l")
pin(1450, 315, "V+ (red)", "r")
pin(1450, 355, "GND (brown)", "r")

# ---------------------------------------------------------------- base: Pi + OLED
box(40, 470, 300, 320, "Pi Zero 2 W", ["df_live, OLED, tracking logic", "UART: disable BT (dtoverlay)"], tx=160, ty=530)
pin(300, 470, "USB + OTG adapter", "t")
pin(340, 600, "pin 8  GPIO14 TXD", "r")
pin(340, 634, "pin 10  GPIO15 RXD", "r")
for x, lab in [(80, "pin 1  3V3"), (120, "pin 3  SDA"), (160, "pin 5  SCL"), (200, "pin 6  GND"),
               (260, "pin 2  5V in"), (300, "pin 9  GND")]:
    pin(x, 790, lab, "b")

box(40, 860, 200, 110, "OLED", ["SSD1306 0.96\", 0x3C", "pin order varies: read labels"])
for x, lab in [(80, "VCC"), (120, "SDA"), (160, "SCL"), (200, "GND")]:
    pin(x, 860, lab, "t")
wire([(80, 790), (80, 860)], "3v3")
wire([(120, 790), (120, 860)], "sda")
wire([(160, 790), (160, 860)], "scl")
wire([(200, 790), (200, 860)], "gnd")

# Pluto USB down across both axes
wire([(300, 230), (300, 470)], "usb", 6)
note(310, 300, ["soft silicone USB, 0.5–1 m,", "right-angle plug at the Pluto,", "cable-tie it 2–3 cm from the plug"], 11)

# ---------------------------------------------------------------- base: ESP32-C3
box(600, 470, 280, 360, "ESP32-C3", ["fast loop"], ty=690)
for x, lab in [(650, "3V3"), (700, "GND"), (750, "GPIO9 SCL"), (800, "GPIO8 SDA"), (850, "GPIO0 servo")]:
    pin(x, 470, lab, "t")
pin(600, 600, "GPIO20 RX", "l")
pin(600, 634, "GPIO21 TX", "l")
for y, lab in [(600, "GPIO4 EN"), (640, "GPIO5 STEP"), (680, "GPIO6 DIR"), (720, "3V3")]:
    pin(880, y, lab, "r")
for x, lab in [(620, "5V in"), (650, "GND"), (700, "GPIO7 CS"), (740, "GPIO3 CLK"), (780, "GPIO10 DO"), (820, "3V3")]:
    pin(x, 830, lab, "b")

# IMU straight down across both axes
for x, k in [(650, "3v3"), (700, "gnd"), (750, "scl"), (800, "sda")]:
    wire([(x, 225), (x, 470)], k)
note(812, 285, ["IMU: 4 thin wires, I2C ≤ 400 kHz,", "2.2 kΩ pull-ups to 3V3 at the C3"], 11)

# UART
wire([(340, 600), (600, 600)], "uart")
wire([(340, 634), (600, 634)], "uart")
text(470, 594, "TX → RX", 11, "middle", fill="#2ca02c")
text(470, 652, "RX ← TX", 11, "middle", fill="#2ca02c")

# servo signal
wire([(1120, 335), (850, 335), (850, 470)], "servo")

# ---------------------------------------------------------------- base: TMC2209 + motor + encoder
box(1000, 520, 220, 280, "TMC2209", ["MS1, MS2 → GND (1/32)", "PDN/UART open, Vref ~0.6 V"], ty=545)
for y, lab in [(600, "EN"), (640, "STEP"), (680, "DIR"), (720, "VDD")]:
    pin(1000, y, lab, "l")
    wire([(880, y), (1000, y)], "3v3" if lab == "VDD" else "step")
for y, lab in [(600, "1A"), (640, "1B"), (680, "2A"), (720, "2B")]:
    pin(1220, y, lab, "r")
    wire([(1220, y), (1290, y)], "coil", 3)
pin(1060, 800, "VM", "b")
pin(1120, 800, "GND", "b")

box(1290, 560, 150, 200, "NEMA17", ["17HS4401", "dual-shaft version", "for the encoder"])
for y, lab in [(600, "A"), (640, "A"), (680, "B"), (720, "B")]:
    pin(1290, y, lab, "l")
note(1290, 778, ["pair the coils with a meter"], 10)

box(1290, 850, 180, 140, "MT6701", ["under the motor,", "magnet on", "the rear shaft"], tx=1415, ty=900)
for y, lab in [(875, "CS"), (900, "CLK"), (925, "DO"), (950, "VDD 3V3")]:
    pin(1290, y, lab, "l")
pin(1440, 990, "GND", "b")
for x, y, k in [(700, 875, "ssi"), (740, 900, "ssi"), (780, 925, "ssi"), (820, 950, "3v3")]:
    wire([(x, 830), (x, y), (1290, y)], k)

# ---------------------------------------------------------------- power row
Y5, YG = 1010, 1040
wire([(60, Y5), (1520, Y5)], "5v", 4)
wire([(60, YG), (1520, YG)], "gnd", 4)
text(64, Y5 - 6, "5 V bus", 12, fill=C["5v"], weight="bold")
text(64, YG + 16, "GND bus (star at the buck)", 12, fill=C["gnd"], weight="bold")

# consumers to buses
wire([(260, 790), (260, Y5)], "5v"); dot(260, Y5, "5v")
wire([(300, 790), (300, YG)], "gnd"); dot(300, YG, "gnd")
wire([(620, 830), (620, Y5)], "5v"); dot(620, Y5, "5v")
wire([(650, 830), (650, YG)], "gnd"); dot(650, YG, "gnd")
wire([(1120, 800), (1120, YG)], "gnd"); dot(1120, YG, "gnd")
wire([(1440, 990), (1440, YG)], "gnd"); dot(1440, YG, "gnd")
# servo power, own wires to the buses
wire([(1450, 315), (1490, 315), (1490, Y5)], "5v"); dot(1490, Y5, "5v")
wire([(1450, 355), (1515, 355), (1515, YG)], "gnd"); dot(1515, YG, "gnd")
cap(1490, 1515, 975, "1000 µF")

# 12 V and supply devices
box(420, 1080, 230, 90, "Buck 12 → 5 V", ["≥ 5 A, set 5.15 V"], tx=545, ty=1140)
pin(470, 1080, "OUT+", "t")
pin(560, 1080, "GND", "t")
pin(650, 1125, "IN+", "r")
wire([(470, 1080), (470, Y5)], "5v", 3); dot(470, Y5, "5v")
wire([(560, 1080), (560, YG)], "gnd", 3); dot(560, YG, "gnd")

box(760, 1080, 200, 90, "12 V PD trigger", ["plug into the bank first"], tx=860, ty=1140)
pin(760, 1125, "12V+", "l")
pin(860, 1080, "GND", "t")
wire([(860, 1080), (860, YG)], "gnd", 3); dot(860, YG, "gnd")
wire([(760, 1125), (650, 1125)], "12v", 3)
dot(700, 1125, "12v")
wire([(700, 1125), (700, 1062), (1060, 1062), (1060, 800)], "12v", 3)
cap(1060, 1120, 835, "470 µF ≥25 V")

box(1080, 1080, 230, 90, "Power bank", ["USB-C PD, 12 V ≥ 2 A", "back of the helmet"])
wire([(960, 1122), (1080, 1122)], "usb", 6)
text(1020, 1114, "USB-C", 11, "middle", fill="#555")

note(1330, 1100, ["ESP32 on laptop USB for", "flashing: unplug its 5 V", "wire first (no back-feed)"], 11)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       f'font-family="DejaVu Sans, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
       + "\n".join(out) + "\n</svg>\n")
Path(__file__).with_name("helmet_wiring.svg").write_text(svg)
print("wrote", Path(__file__).with_name("helmet_wiring.svg"))

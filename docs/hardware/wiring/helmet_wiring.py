#!/usr/bin/env python3
"""Draw the helmet DF head wiring diagram as SVG (docs/hardware/wiring/helmet_wiring.svg).

Layout: three zones by what moves (tilt platform, yoke, base) plus the power row.
The Pi header and the ESP32-C3 SuperMini rows are drawn in their physical pin order;
other modules show pins where they read best (wire by the printed labels). Run: python3 docs/hardware/wiring/helmet_wiring.py
"""
from pathlib import Path

W, H = 1560, 1250
out = []

C = {  # wire colours
    "5v": "#d62728", "12v": "#ff7f0e", "gnd": "#222222", "3v3": "#9467bd",
    "sda": "#1f77b4", "scl": "#17becf", "uart": "#2ca02c", "6v": "#8b0000",
    "servo": "#bcbd22", "usb": "#7f7f7f", "rf": "#a0522d", "spi": "#e377c2",
    "mosi": "#e377c2", "miso": "#6a3d9a", "sclk": "#00897b", "cs": "#d4a017", "rdy": "#000080",
}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def tag(x, y, s, kind):
    """Wire name on a white label, centred on (x, y)."""
    w = 7 * len(s) + 8
    out.append(f'<rect x="{x - w / 2}" y="{y - 8}" width="{w}" height="16" rx="3" fill="#fff" '
               f'stroke="{C[kind]}" stroke-width="1.5"/>')
    text(x, y + 4, s, 10, "middle", "bold", fill=C[kind])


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


def cap(x1, x2, y, label, kind="5v"):
    """Capacitor between two vertical wires at x1 (+) and x2 (-)."""
    xm = (x1 + x2) / 2
    wire([(x1, y), (xm - 4, y)], "gnd", 1.6)
    wire([(xm + 4, y), (x2, y)], "gnd", 1.6)
    out.append(f'<line x1="{xm-4}" y1="{y-9}" x2="{xm-4}" y2="{y+9}" stroke="#222" stroke-width="2.4"/>')
    out.append(f'<line x1="{xm+4}" y1="{y-9}" x2="{xm+4}" y2="{y+9}" stroke="#222" stroke-width="2.4"/>')
    dot(x1, y, kind)
    dot(x2, y, "gnd")
    text(xm, y - 14, label, 11, "middle", fill="#333")


def note(x, y, lines, size=11, fill="#444", anchor="start"):
    for i, s in enumerate(lines):
        text(x, y + i * (size + 3), s, size, anchor, fill=fill, italic=True)


# ---------------------------------------------------------------- zones
zone(20, 250, "TILT PLATFORM  (moves with pan + tilt)", "#eef5ff")
axis(258, "tilt axis")
zone(266, 398, "YOKE  (moves with pan only)", "#f3f0ff")
note(24, 350, ["slack loop around the foot,", "pan ±180° max (servo travel 360°)"], 11)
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
pin(350, 230, "USB (OTG port)", "b")
note(380, 222, ["not the DEBUG port"], 10)
wire([(180, 95), (220, 95)], "rf", 4)
wire([(180, 185), (220, 185)], "rf", 4)

box(600, 40, 320, 185, "BMI160", ["GY-BMI160, I2C addr 0x68", "CS → 3V3, SAO → GND on the module", "stiff mount near the tilt axis"])
for x, lab in [(660, "SCL"), (680, "SDA"), (880, "GND"), (900, "3V3")]:
    pin(x, 225, lab, "b")

# legend
lx, ly = 930, 40
out.append(f'<rect x="{lx}" y="{ly}" width="610" height="200" rx="6" fill="#fff" stroke="#bbb"/>')
text(lx + 12, ly + 22, "Wire colours", 14, weight="bold")
leg = [("5v", "5 V"), ("12v", "12 V"), ("gnd", "GND"), ("3v3", "3.3 V"), ("sda", "I2C SDA"), ("scl", "I2C SCL"),
       ("uart", "UART"), ("mosi", "SPI (each tagged)"), ("6v", "servo power 5–6 V"), ("servo", "servo signal"),
       ("usb", "USB cable"), ("rf", "SMA coax")]
for i, (k, lab) in enumerate(leg):
    cx = lx + 14 + (i % 3) * 200
    cy = ly + 48 + (i // 3) * 26
    wire([(cx, cy), (cx + 36, cy)], k, 4 if k in ("usb", "rf") else 3)
    text(cx + 44, cy + 4, lab, 12)
note(lx + 14, ly + 190, ["A dot = joined. Lines that cross without a dot are not connected."], 11)

# ---------------------------------------------------------------- yoke
box(960, 295, 210, 90, "FT6335M", ["PAN servo, rides on the head", "360°, 500–2500 µs"], tx=1065, ty=325)
pin(990, 385, "SIG (1)", "b")
pin(1040, 295, "GND (3)", "t")
pin(1100, 295, "V+ (2)", "t")
box(1200, 295, 250, 90, "DS3218MG", ["TILT servo + pushrod", "180°, 500–2500 µs"], tx=1310, ty=325)
pin(1300, 385, "SIG (orange)", "b")
pin(1450, 320, "V+ (red)", "r")
pin(1450, 360, "GND (brown)", "r")


def hdr_pin(x, y, used):
    if used:
        out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="#222"/>')
    else:
        out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="#fff" stroke="#999" stroke-width="1.5"/>')


# ---------------------------------------------------------------- base: Pi header (physical order)
box(40, 470, 360, 410, "Pi Zero 2 W", None, tx=110, ty=500)
pin(350, 470, "USB + OTG", "t")
OX, EX = 250, 280                       # odd / even column
def ry(n): return 540 + 26 * ((n - 1) // 2)
out.append(f'<rect x="{OX-10}" y="{ry(1)-14}" width="{EX-OX+20}" height="{ry(25)-ry(1)+28}" rx="3" '
           f'fill="#e8e8e8" stroke="#666"/>')
pi_pins = {1: "3V3", 2: "5V in", 3: "GPIO2 SDA", 4: "5V", 5: "GPIO3 SCL", 6: "GND", 7: "GPIO4",
           8: "GPIO14 TXD", 9: "GND", 10: "GPIO15 RXD n.c.", 11: "GPIO17", 12: "GPIO18", 13: "GPIO27", 14: "GND",
           15: "GPIO22", 16: "GPIO23", 17: "3V3", 18: "GPIO24", 19: "MOSI", 20: "GND", 21: "MISO",
           22: "GPIO25 RDY", 23: "SCLK", 24: "CE0 = CS", 25: "GND", 26: "CE1"}
used = {1, 2, 3, 5, 6, 8, 9, 19, 21, 22, 23, 24, 25}
PI_SPI = {19: "mosi", 21: "miso", 23: "sclk", 24: "cs", 22: "rdy"}
for n, lab in pi_pins.items():
    x = OX if n % 2 else EX
    hdr_pin(x, ry(n), n in used)
    col = C[PI_SPI[n]] if n in PI_SPI else ("#111" if n in used else "#999")
    if n % 2:
        text(OX - 14, ry(n) - 5, f"{lab}  {n}", 11, "end", fill=col)
    else:
        text(EX + 14, ry(n) - 5, f"{n}  {lab}", 11, fill=col)
note(178, 492, ["header from the top,", "pin 1 = square pad", "(SD end); 27–40 unused"], 10)
text(110, 516, "UART: disable-bt", 10, "middle", fill="#444")
text(110, 530, "SPI: dtparam=spi=on", 10, "middle", fill="#444")

box(40, 900, 200, 90, "OLED", ["SSD1306 0.96\", 0x3C", "pin order varies: read labels"], ty=945)
for x, lab in [(80, "VCC"), (120, "SDA"), (160, "SCL"), (200, "GND")]:
    pin(x, 900, lab, "t")
for n, x, k in [(1, 80, "3v3"), (3, 120, "sda"), (5, 160, "scl"), (9, 200, "gnd")]:
    wire([(OX, ry(n)), (x, ry(n)), (x, 900)], k)

# Pluto USB down across both axes
wire([(350, 230), (350, 470)], "usb", 6)
note(360, 300, ["soft silicone USB, 0.5–1 m,", "right-angle plug at the Pluto,", "cable-tie it 2–3 cm from the plug"], 11)

# ---------------------------------------------------------------- base: ESP32-C3 SuperMini (physical order)
CL, CR = 700, 860
out.append(f'<rect x="{CL}" y="490" width="{CR-CL}" height="340" rx="6" fill="#fff" stroke="#222" stroke-width="1.6"/>')
out.append('<rect x="752" y="472" width="56" height="26" rx="4" fill="#ccc" stroke="#555"/>')
text(780, 489, "USB-C", 10, "middle")
text(780, 805, "ESP32-C3 SuperMini", 13, "middle", "bold")
text(780, 820, "chip side up, USB at the top", 10, "middle", fill="#444")
def cy(k): return 540 + 34 * k
left = ["GPIO5 MISO", "GPIO6 SCLK", "GPIO7 MOSI", "GPIO8 SDA", "GPIO9 SCL", "GPIO10 CS", "GPIO20 rdy", "GPIO21"]
right = ["5V", "GND", "3V3", "GPIO4", "GPIO3", "GPIO2", "GPIO1 pan", "GPIO0 tilt"]
lused = {0, 1, 2, 3, 4, 5, 6}; rused = {0, 1, 2, 6, 7}
for k, lab in enumerate(left):
    hdr_pin(CL, cy(k), k in lused)
    text(CL + 9, cy(k) + 4, lab, 11, fill="#111" if k in lused else "#999")
for k, lab in enumerate(right):
    hdr_pin(CR, cy(k), k in rused)
    text(CR - 9, cy(k) + 4, lab, 11, "end", fill="#111" if k in rused else "#999")

# IMU down across both axes into the C3 rows
wire([(680, 225), (680, cy(3)), (CL, cy(3))], "sda")
wire([(660, 225), (660, cy(4)), (CL, cy(4))], "scl")
wire([(900, 225), (900, cy(2)), (CR, cy(2))], "3v3")
wire([(880, 225), (880, 1040)], "gnd"); wire([(CR, cy(1)), (880, cy(1))], "gnd"); dot(880, cy(1), "gnd")
note(360, 365, ["IMU: 4 thin wires, I2C ≤ 400 kHz,", "2.2 kΩ pull-ups to 3V3 at the C3"], 11)

# SPI Pi (master) <-> C3 (slave), plus the ready line. Odd-column pins jog down between rows.
def pi_out(n):
    return [(OX, ry(n)), (OX + 15, ry(n)), (OX + 15, ry(n) + 9)] if n % 2 else [(EX, ry(n)), (EX, ry(n))]
spi = [(21, 0, 545, "miso", "MISO"), (23, 1, 570, "sclk", "SCLK"), (19, 2, 595, "mosi", "MOSI"),
       (24, 5, 620, "cs", "CS"), (22, 6, 645, "rdy", "RDY")]
for n, k, xv, kind, name in spi:
    pts = pi_out(n)
    yh = pts[-1][1]
    wire(pts + [(xv, yh), (xv, cy(k)), (CL, cy(k))], kind, 2.8)
for n, k, xv, kind, name in spi:          # tags on top of all wires: at the C3 end and near the Pi
    tag(672, cy(k), name, kind)
text(600, cy(0) - 14, "SPI0 → C3 SPI slave", 10, "middle", fill="#555")
note(535, 846, ["+ GND: Pi pin 25 → C3 GND in the", "same 7-pin cable (pins 19–25)"], 10)

# MinimOSD on the freed UART
box(252, 900, 160, 90, "MinimOSD", ["MAX7456, 9600 in", "video in → out: TBD"], ty=945)
pin(385, 900, "RX", "t")
pin(290, 990, "5V", "b")
pin(320, 990, "GND", "b")
wire([(EX, ry(8)), (520, ry(8)), (520, 885), (385, 885), (385, 900)], "uart")
text(470, 880, "TXD → RX", 10, "middle", fill=C["uart"])
wire([(290, 990), (290, Y5 if False else 1010)], "5v"); dot(290, 1010, "5v")
wire([(320, 990), (320, 1040)], "gnd"); dot(320, 1040, "gnd")

# servo signals
wire([(CR, cy(6)), (990, cy(6)), (990, 385)], "servo")
wire([(CR, cy(7)), (1300, cy(7)), (1300, 385)], "servo")

# ---------------------------------------------------------------- base: Pi board top view (orientation help)
# Pi Zero 2 W 65 x 30 mm, turned like the header in the Pi box: microSD end up, header on the right edge.
# Landscape coords (lx 0..65 from the SD end, ly 0..30 from the header edge) -> drawing.
KX, KY0, KS = 1060, 468, 3.3
def bx(ly): return KX + (30 - ly) * KS
def by(lx): return KY0 + lx * KS
def brect(lx0, lx1, ly0, ly1, fill, stroke="#333"):
    x0, x1 = sorted((bx(ly0), bx(ly1))); y0, y1 = by(lx0), by(lx1)
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1-x0}" height="{y1-y0}" rx="2" fill="{fill}" stroke="{stroke}"/>')
text(KX + 50, 438, "Pi Zero 2 W from the top,", 11, "middle", "bold")
text(KX + 50, 450, "turned like the header", 11, "middle", "bold", fill="#444")
brect(0, 65, 0, 30, "#2e7d32", "#1b5e20")                     # board
brect(-2, 12, 9, 21, "#bbb")                                   # microSD (sticks out of the end)
text(bx(21) - 4, by(4) + 4, "microSD", 10, "end", "bold")
brect(6.8, 18, 25, 32, "#ccc"); text(bx(32) - 4, by(12.4) + 4, "mini-HDMI", 10, "end")
brect(37.4, 45.4, 25, 31.5, "#ccc"); text(bx(32) - 4, by(41.4) + 4, "USB → Pluto", 10, "end")
brect(50, 58, 25, 31.5, "#ccc"); text(bx(32) - 4, by(54) + 4, "PWR (not used)", 10, "end")
brect(62, 66, 9, 23, "#ddd"); text(bx(16), by(66) + 14, "camera", 10, "middle")
brect(7, 58.6, 1, 6.1, "#222")                                 # header
for n in range(1, 41):
    r = (n - 1) // 2
    lx = 8.37 + 2.54 * r
    ly = 2.27 if n % 2 == 0 else 4.81                          # even row on the board edge
    x, y = bx(ly), by(lx)
    col = C[PI_SPI[n]] if n in PI_SPI else ("#ffd54f" if n in used else "#888")
    if n == 1:
        out.append(f'<rect x="{x-2.5}" y="{y-2.5}" width="5" height="5" fill="{col}"/>')
    else:
        out.append(f'<circle cx="{x}" cy="{y}" r="2.2" fill="{col}"/>')
text(bx(0) + 6, by(8.4) + 4, "← pin 1", 10)
text(bx(0) + 6, by(8.4 + 2.54 * 9) + 4, "← 19–25 (SPI)", 10)
note(bx(0) + 6, by(37), ["even pins: the row", "on the board edge;", "odd pins: the inner", "row (towards the", "chips and ports)"], 10)

# ---------------------------------------------------------------- base: servo buck
box(1200, 800, 260, 100, "Servo buck 12 → 6 V", ["XL4015 5 A, set 5–6 V", "servos only"], tx=1310, ty=840)
pin(1460, 830, "OUT+", "r")
pin(1460, 870, "GND", "r")
pin(1200, 850, "IN+", "l")
XS, XG = 1490, 1515  # servo power bus (vertical, right edge)
wire([(1460, 830), (XS, 830), (XS, 284)], "6v", 3); dot(XS, 830, "6v")
wire([(1460, 870), (XG, 870)], "gnd", 3); dot(XG, 870, "gnd")
wire([(XG, 274), (XG, 1040)], "gnd", 3)
wire([(1100, 295), (1100, 284), (XS, 284)], "6v"); dot(XS, 284, "6v")
wire([(1040, 295), (1040, 274), (XG, 274)], "gnd"); dot(XG, 274, "gnd")
wire([(1450, 320), (XS, 320)], "6v"); dot(XS, 320, "6v")
wire([(1450, 360), (XG, 360)], "gnd"); dot(XG, 360, "gnd")
cap(XS, XG, 500, "", "6v")
text(1478, 504, "1000–2200 µF", 11, "end", fill="#333")
note(1320, 545, ["at the servo plugs; servos never", "on the 5 V bus (stall 3–4 A)"], 10)

# ---------------------------------------------------------------- power row
Y5, YG = 1010, 1040
wire([(60, Y5), (1460, Y5)], "5v", 4)
wire([(60, YG), (1520, YG)], "gnd", 4)
text(64, Y5 - 6, "5 V bus", 12, fill=C["5v"], weight="bold")
text(64, YG + 16, "GND bus (star at the buck)", 12, fill=C["gnd"], weight="bold")
dot(XG, YG, "gnd")

# consumers to buses
wire([(EX, ry(2)), (430, ry(2)), (430, Y5)], "5v"); dot(430, Y5, "5v")
wire([(EX, ry(6)), (460, ry(6)), (460, YG)], "gnd"); dot(460, YG, "gnd")
wire([(CR, cy(0)), (930, cy(0)), (930, Y5)], "5v"); dot(930, Y5, "5v")
dot(880, YG, "gnd")
note(500, 990, ["5 V bus: Pi pin 2, Pluto DEBUG USB-C (or JP5), C3 5V, MinimOSD 5V"], 11)

# 12 V and supply devices
box(420, 1080, 230, 90, "Buck 12 → 5 V", ["≥ 3 A, set 5.15 V"], tx=545, ty=1140)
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
wire([(700, 1125), (700, 1062), (1170, 1062), (1170, 850), (1200, 850)], "12v", 3)

box(1080, 1080, 230, 90, "Power bank", ["USB-C PD, 12 V ≥ 3 A", "back of the helmet"])
wire([(960, 1122), (1080, 1122)], "usb", 6)
text(1020, 1114, "USB-C", 11, "middle", fill="#555")

note(1330, 1100, ["ESP32 on laptop USB for", "flashing: unplug its 5 V", "wire first (no back-feed)"], 11)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
       f'font-family="DejaVu Sans, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
       + "\n".join(out) + "\n</svg>\n")
Path(__file__).with_name("helmet_wiring.svg").write_text(svg)
print("wrote", Path(__file__).with_name("helmet_wiring.svg"))

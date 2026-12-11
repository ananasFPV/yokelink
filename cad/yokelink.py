"""
YokeLink v0.1 -- parametric enclosure + assembly (CadQuery).

Standalone adapter: flight-sim yoke / joystick / pedals (USB HID)
-> RP2350 (Raspberry Pi Pico 2 W) -> CRSF -> ExpressLRS TX module.

Coordinates (mm):  X = width (left->right), Y = depth (front->rear),
Z = height. Front face (USB ports) is at Y = 0.

Run:  python3 yokelink.py          -> exports STEP / STL into ../out
All dimensions marked as measured parameters must be checked with calipers against
the real part you bought before printing.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import cadquery as cq

# --------------------------------------------------------------------------
# Global parameters
# --------------------------------------------------------------------------
L = 150.0          # enclosure width  (X)
W = 110.0          # enclosure depth  (Y)
H_BASE = 32.0      # bottom tray height
H_LID = 12.0       # lid height
WALL = 2.4         # wall thickness (6 perimeters @0.4)
FLOOR = 2.4        # floor / top thickness
R_CORNER = 7.0     # vertical corner radius
CLR = 0.25         # print clearance for mating parts

SCREW_INSET = 7.0  # M3 screw position from outer corner
BOSS_D = 8.5
M3_CLEAR = 3.4
M3_HEAD_D = 6.2
INSERT_D = 4.2     # M3 heat-set insert hole (заміряти під свої вставки)
INSERT_DEPTH = 5.5

# Electronics placement (XY of lower-left corner)
HUB = dict(x=13.0, y=WALL + 1.0, w=70.0, d=30.0, standoff=5.0)      # 4-port USB hub
MAIN = dict(x=86.0, y=36.0, w=52.0, d=64.0, standoff=5.0)          # carrier PCB
BATT = dict(x=WALL + 3.0, y=57.0, w=77.0, d=41.0, h=21.0)  # 2x18650 holder, cells along X # заміряти

# ELRS TX module dock (Micro/"Lite" bay size, parametric)
MOD_W, MOD_D, MOD_H = 46.0, 24.0, 64.0   # module body  # заміряти на реальному модулі
DOCK_X = 112.0                          # dock centre X
DOCK_FLOOR_Z = 6.0
DOCK_WALL = 2.4
DOCK_TOP_Z = H_BASE + H_LID - 2.0

# Top-panel layout (centre XY)
OLED_C = (42.0, 66.0)
OLED_WIN = (31.0, 17.0)            # visible window  # заміряти (1.3" SH1106)
ENC_C = (120.0, 74.0)
ARM_C = (126.0, 30.0)
BTN_C = [(82.0, 28.0), (99.0, 28.0)]
LED_C = [(30.0, 36.0), (42.0, 36.0), (54.0, 36.0)]

FONT = "DejaVu Sans"


def screw_points():
    s = SCREW_INSET
    return [(s, s), (L - s, s), (s, W - s), (L - s, W - s)]


def rounded_box(x, y, z, r, z0=0.0):
    return (cq.Workplane("XY").workplane(offset=z0)
            .rect(x, y, centered=False).extrude(z)
            .edges("|Z").fillet(r))


# --------------------------------------------------------------------------
# Printed part 1: bottom tray with integrated ELRS module dock
# --------------------------------------------------------------------------
def make_base():
    outer = rounded_box(L, W, H_BASE, R_CORNER).edges("<Z").fillet(2.0)
    inner = (cq.Workplane("XY").workplane(offset=FLOOR)
             .center(WALL, WALL).rect(L - 2 * WALL, W - 2 * WALL, centered=False)
             .extrude(H_BASE).edges("|Z").fillet(R_CORNER - WALL))
    base = outer.cut(inner)

    # --- corner screw bosses (screw from below into lid inserts)
    for (x, y) in screw_points():
        boss = (cq.Workplane("XY").workplane(offset=FLOOR - 0.01)
                .center(x, y).circle(BOSS_D / 2).extrude(H_BASE - FLOOR - 0.01))
        base = base.union(boss)
        hole = cq.Workplane("XY").center(x, y).circle(M3_CLEAR / 2).extrude(H_BASE + 1)
        cbore = cq.Workplane("XY").workplane(offset=-0.01).center(x, y).circle(M3_HEAD_D / 2).extrude(3.2)
        base = base.cut(hole).cut(cbore)

    # --- PCB standoffs (M2.5 self-tapping, 2.2 mm pilot)
    def standoffs(b, h):
        pts = [(b["x"] + 3.5, b["y"] + 3.5), (b["x"] + b["w"] - 3.5, b["y"] + 3.5),
               (b["x"] + 3.5, b["y"] + b["d"] - 3.5), (b["x"] + b["w"] - 3.5, b["y"] + b["d"] - 3.5)]
        s = (cq.Workplane("XY").workplane(offset=FLOOR - 0.01)
             .pushPoints(pts).circle(3.0).extrude(h)
             .faces(">Z").workplane().pushPoints(pts).hole(2.2, h - 0.5))
        return s
    base = base.union(standoffs(HUB, HUB["standoff"]))
    base = base.union(standoffs(MAIN, MAIN["standoff"]))

    # --- battery holder retaining ribs + strap slots
    bx, by, bw, bd = BATT["x"], BATT["y"], BATT["w"], BATT["d"]
    for (rx, ry, rw, rd) in [(bx + 10, by - 2.0, bw - 20, 2.0), (bx + bw, by + 8, 2.0, bd - 16)]:
        rib = (cq.Workplane("XY").workplane(offset=FLOOR - 0.01)
               .center(rx, ry).rect(rw, rd, centered=False).extrude(8))
        base = base.union(rib)
    for sx in (bx + 16, bx + bw - 19):   # velcro strap slots through floor
        slot = (cq.Workplane("XY").workplane(offset=-1)
                .center(sx, by + bd / 2 - 10).rect(3.0, 20, centered=False).extrude(FLOOR + 2))
        base = base.cut(slot)

    # --- front panel: 4x USB-A + USB-C charge + light pipe
    usb_z = FLOOR + HUB["standoff"] + 1.6 + 3.2
    usbA = (cq.Workplane("XZ").workplane(offset=1)
            .pushPoints([(HUB["x"] + 11 + i * 16.0, usb_z) for i in range(4)])
            .rect(14.2, 7.0).extrude(-WALL - 2))
    base = base.cut(usbA)
    usbc = (cq.Workplane("XZ").workplane(offset=1).center(132.0, FLOOR + 7.0)
            .slot2D(10.0, 4.2).extrude(-WALL - 2))
    base = base.cut(usbc)

    # --- right side: mini rocker power switch (KCD11, 10x15 cutout)  # заміряти
    rocker = (cq.Workplane("YZ").workplane(offset=L - WALL - 1).center(24.0, 17.0)
              .rect(15.0, 10.2).extrude(WALL + 2))
    base = base.cut(rocker)

    # --- left side: 3.5 mm trainer jack (PPM/SBUS out)
    jack = (cq.Workplane("YZ").workplane(offset=-1).center(46.0, 16.0)
            .circle(3.3).extrude(WALL + 2))
    base = base.cut(jack)

    # --- ELRS module dock (open-top pocket on the rear wall)
    dw = MOD_W + 2 * CLR + 2 * DOCK_WALL
    dd = MOD_D + 2 * CLR + DOCK_WALL
    dock = (cq.Workplane("XY").center(DOCK_X - dw / 2, W - 0.01)
            .rect(dw, dd, centered=False).extrude(DOCK_TOP_Z)
            .edges("|Z and >Y").fillet(4.0).edges("<Z").fillet(1.5))
    pocket = (cq.Workplane("XY").workplane(offset=DOCK_FLOOR_Z)
              .center(DOCK_X - MOD_W / 2 - CLR, W)
              .rect(MOD_W + 2 * CLR, MOD_D + 2 * CLR, centered=False).extrude(DOCK_TOP_Z))
    notch = (cq.Workplane("XZ").workplane(offset=-W - dd - 1).center(DOCK_X, DOCK_TOP_Z)
             .rect(22.0, 30.0).extrude(-DOCK_WALL - 2))   # thumb notch at the back
    dock = dock.cut(pocket).cut(notch)
    # chamfer-like lead-in
    base = base.union(dock)
    # pass-through slot for 5-pin header between tray and dock
    slot = (cq.Workplane("XY").workplane(offset=DOCK_FLOOR_Z - 0.01)
            .center(DOCK_X - 8.0, W - WALL - 1).rect(16.0, WALL + 2, centered=False).extrude(6.0))
    base = base.cut(slot)
    # dock floor: header seat (16 x 5 x 3 pocket)
    seat = (cq.Workplane("XY").workplane(offset=DOCK_FLOOR_Z - 3.0)
            .center(DOCK_X - 7.0, W + 2.0).rect(14.0, 5.0, centered=False).extrude(3.1))
    base = base.cut(seat)

    # --- bottom: vent slots under the carrier PCB, foot recesses, label
    vents = (cq.Workplane("XY").workplane(offset=-1)
             .pushPoints([(MAIN["x"] + 8 + i * 6.5, MAIN["y"] + 14) for i in range(6)])
             .rect(3.0, 36.0, centered=False).extrude(FLOOR + 2))
    base = base.cut(vents)
    feet = (cq.Workplane("XY").workplane(offset=-0.01)
            .pushPoints([(20, 20), (L - 20, 20), (20, W - 20), (L - 20, W - 20)])
            .circle(5.3).extrude(1.0))
    base = base.cut(feet)
    label = (cq.Workplane("XY").workplane(offset=-0.01).center(40, 24)
             .text("YokeLink v0.1  /  TechExplorers 2026", 5.0, 0.6, kind="bold",
                   font=FONT, halign="left", valign="center"))
    label = label.mirror("YZ", basePointVector=(40, 0, 0)).translate((0, 0, 0))
    base = base.cut(label)
    return base


# --------------------------------------------------------------------------
# Printed part 2: lid / control panel
# --------------------------------------------------------------------------
def make_lid():
    z0 = H_BASE
    outer = rounded_box(L, W, H_LID, R_CORNER, z0).edges(">Z").fillet(3.0)
    inner = (cq.Workplane("XY").workplane(offset=z0 - 0.01)
             .center(WALL, WALL).rect(L - 2 * WALL, W - 2 * WALL, centered=False)
             .extrude(H_LID - FLOOR).edges("|Z").fillet(R_CORNER - WALL))
    lid = outer.cut(inner)

    # locating lip that drops 3 mm into the tray
    lo = WALL + CLR
    lip_o = (cq.Workplane("XY").workplane(offset=z0 - 3.0).center(lo, lo)
             .rect(L - 2 * lo, W - 2 * lo, centered=False).extrude(3.0)
             .edges("|Z").fillet(R_CORNER - lo))
    li = lo + 1.2
    lip_i = (cq.Workplane("XY").workplane(offset=z0 - 3.1).center(li, li)
             .rect(L - 2 * li, W - 2 * li, centered=False).extrude(3.2)
             .edges("|Z").fillet(R_CORNER - li))
    lip = lip_o.cut(lip_i)
    for (x, y) in screw_points():
        lip = lip.cut(cq.Workplane("XY").workplane(offset=z0 - 4).center(x, y).circle(BOSS_D / 2 + 1.0).extrude(5))
    lid = lid.union(lip)

    top_in = z0 + H_LID - FLOOR
    # screw bosses with heat-set inserts
    for (x, y) in screw_points():
        boss = (cq.Workplane("XY").workplane(offset=z0).center(x, y)
                .circle(BOSS_D / 2).extrude(H_LID - FLOOR + 0.01))
        lid = lid.union(boss)
        lid = lid.cut(cq.Workplane("XY").workplane(offset=z0 - 0.01).center(x, y)
                      .circle(INSERT_D / 2).extrude(INSERT_DEPTH))

    ztop = z0 + H_LID
    def through(wp):
        return wp.extrude(-(FLOOR + 1.0))
    top = lambda: cq.Workplane("XY").workplane(offset=ztop + 0.5)

    # OLED window + recessed bezel for 1 mm acrylic cover
    lid = lid.cut(through(top().center(*OLED_C).rect(*OLED_WIN)))
    lid = lid.cut(cq.Workplane("XY").workplane(offset=ztop - 1.0).center(*OLED_C)
                  .rect(OLED_WIN[0] + 8, OLED_WIN[1] + 8).extrude(2.0)
                  .edges("|Z").fillet(2.0))
    # encoder, ARM toggle, buttons, LEDs
    lid = lid.cut(through(top().center(*ENC_C).circle(3.6)))
    lid = lid.cut(through(top().center(*ARM_C).circle(3.1)))
    # anti-rotation key for the switch guard
    lid = lid.cut(cq.Workplane("XY").workplane(offset=ztop - 1.0).center(ARM_C[0], ARM_C[1] + 9.0)
                  .rect(3.0, 3.0).extrude(2.0))
    for c in BTN_C:
        lid = lid.cut(through(top().center(*c).circle(4.6)))
    for c in LED_C:
        lid = lid.cut(through(top().center(*c).circle(1.6)))

    # engraved labels (0.6 mm)
    def label(txt, x, y, size, bold=False):
        return (cq.Workplane("XY").workplane(offset=ztop - 0.6).center(x, y)
                .text(txt, size, 1.0, kind="bold" if bold else "regular", font=FONT,
                      halign="center", valign="center"))
    for t in [("YokeLink", 42, 94, 8.0, True), ("ELRS / CRSF", 42, 86, 3.6, False),
              ("LINK", 30, 30.5, 3.0, False), ("USB", 42, 30.5, 3.0, False), ("BAT", 54, 30.5, 3.0, False),
              ("MODE", 82, 19.5, 3.2, False), ("BIND", 99, 19.5, 3.2, False),
              ("ARM", 126, 9.5, 3.6, True), ("MENU / TRIM", 120, 53.5, 3.2, False)]:
        lid = lid.cut(label(*t))
    # encoder scale ticks
    import math
    for a in range(-135, 136, 27):
        r = 15.0
        x = ENC_C[0] + r * math.sin(math.radians(a))
        y = ENC_C[1] + r * math.cos(math.radians(a))
        tick = (cq.Workplane("XY").workplane(offset=ztop - 0.6).center(x, y)
                .rect(1.0, 3.0).extrude(1.0)
                .rotate((x, y, 0), (x, y, 1), -a))
        lid = lid.cut(tick)
    return lid


# --------------------------------------------------------------------------
# Printed small parts
# --------------------------------------------------------------------------
def make_knob():
    k = (cq.Workplane("XY").circle(10.0).extrude(14.0)
         .edges(">Z").fillet(2.0))
    for i in range(24):
        import math
        a = i * 15
        g = (cq.Workplane("XY").workplane(offset=2.0)
             .center(10.0 * math.cos(math.radians(a)), 10.0 * math.sin(math.radians(a)))
             .circle(0.9).extrude(12.5))
        k = k.cut(g)
    shaft = (cq.Workplane("XY").workplane(offset=-0.01).circle(3.1).extrude(11.0)
             .cut(cq.Workplane("XY").center(2.6 + 1.5, 0).rect(3.0, 8).extrude(12)))
    k = k.cut(shaft)
    k = k.cut(cq.Workplane("XY").workplane(offset=14.0 - 0.6).center(0, 6.5).circle(1.1).extrude(1))
    k = k.cut(cq.Workplane("XY").workplane(offset=-0.01).circle(7.0).extrude(2.0))   # nut clearance
    return k.translate((ENC_C[0], ENC_C[1], H_BASE + H_LID + 1.0))


def make_button_cap(c):
    cap = (cq.Workplane("XY").circle(5.2).extrude(1.2)
           .faces(">Z").workplane().circle(4.2).extrude(4.8)
           .edges(">Z").fillet(1.2))
    cap = cap.cut(cq.Workplane("XY").workplane(offset=-0.01).rect(3.6, 3.6).extrude(3.0))
    return cap.translate((c[0], c[1], H_BASE + H_LID - FLOOR - 1.2))


def make_switch_guard():
    """Flip-up 'missile' guard over the ARM toggle (printed in red PETG)."""
    x, y = ARM_C
    zt = H_BASE + H_LID
    base = (cq.Workplane("XY").workplane(offset=zt).center(x, y)
            .rect(20.0, 30.0).extrude(2.0).edges("|Z").fillet(3.0))
    base = base.cut(cq.Workplane("XY").workplane(offset=zt - 1).center(x, y).circle(3.2).extrude(4))
    key = cq.Workplane("XY").workplane(offset=zt - 1.0).center(x, y + 9.0).rect(2.6, 2.6).extrude(1.01)
    base = base.union(key)
    hinge = (cq.Workplane("YZ").workplane(offset=x - 9.0).center(y + 12.5, zt + 4.0)
             .circle(2.5).extrude(18.0))
    hinge = hinge.cut(cq.Workplane("YZ").workplane(offset=x - 10.0).center(y + 12.5, zt + 4.0)
                      .circle(0.9).extrude(20.0))
    cover = (cq.Workplane("XY").workplane(offset=zt + 2.0).center(x, y - 1.5)
             .rect(18.0, 26.0).extrude(18.0).edges("|Z").fillet(3.0).edges(">Z").fillet(2.5))
    cover = cover.cut(cq.Workplane("XY").workplane(offset=zt + 1.9).center(x, y - 1.5)
                      .rect(14.0, 22.0).extrude(16.0).edges("|Z").fillet(2.0))
    return base.union(hinge).union(cover)


# --------------------------------------------------------------------------
# Purchased parts (simplified for visualisation / fit checks)
# --------------------------------------------------------------------------
def box(x, y, z, w, d, h, fillet=0.0):
    b = cq.Workplane("XY").workplane(offset=z).center(x, y).rect(w, d, centered=False).extrude(h)
    if fillet:
        b = b.edges("|Z").fillet(fillet)
    return b


def make_hub_board():
    z = FLOOR + HUB["standoff"]
    pcb = box(HUB["x"], HUB["y"], z, HUB["w"], HUB["d"], 1.6, 1.0)
    pcb = pcb.cut(cq.Workplane("XY").workplane(offset=z - 1)
                  .pushPoints([(HUB["x"] + 3.5, HUB["y"] + 3.5), (HUB["x"] + HUB["w"] - 3.5, HUB["y"] + 3.5),
                               (HUB["x"] + 3.5, HUB["y"] + HUB["d"] - 3.5), (HUB["x"] + HUB["w"] - 3.5, HUB["y"] + HUB["d"] - 3.5)])
                  .circle(1.4).extrude(4))
    chip = box(HUB["x"] + 30, HUB["y"] + 20, z + 1.6, 7, 7, 1.0)
    return pcb, chip


def make_usb_a():
    z = FLOOR + HUB["standoff"] + 1.6
    out = None
    for i in range(4):
        cx = HUB["x"] + 11 + i * 16.0
        shell = box(cx - 6.6, HUB["y"] - 1.0, z, 13.2, 14.0, 6.4)
        shell = shell.cut(box(cx - 6.0, HUB["y"] - 1.1, z + 0.6, 12.0, 12.0, 5.2))
        tongue = box(cx - 5.5, HUB["y"] - 0.5, z + 3.6, 11.0, 10.0, 1.4)
        part = shell.union(tongue)
        out = part if out is None else out.union(part)
    return out


def make_main_board():
    z = FLOOR + MAIN["standoff"]
    m = MAIN
    pcb = box(m["x"], m["y"], z, m["w"], m["d"], 1.6, 1.5)
    pcb = pcb.cut(cq.Workplane("XY").workplane(offset=z - 1)
                  .pushPoints([(m["x"] + 3.5, m["y"] + 3.5), (m["x"] + m["w"] - 3.5, m["y"] + 3.5),
                               (m["x"] + 3.5, m["y"] + m["d"] - 3.5), (m["x"] + m["w"] - 3.5, m["y"] + m["d"] - 3.5)])
                  .circle(1.4).extrude(4))
    return pcb


def make_pico():
    """Raspberry Pi Pico 2 W on 2.54 mm headers, on the carrier PCB."""
    z = FLOOR + MAIN["standoff"] + 1.6 + 2.5
    x, y = MAIN["x"] + 5.0, MAIN["y"] + 6.0          # long axis along Y, USB facing front
    pcb = box(x, y, z, 21.0, 51.0, 1.0)
    for px in [x + 2, x + 19]:
        for py in [y + 2, y + 49]:
            pcb = pcb.cut(cq.Workplane("XY").workplane(offset=z - 1).center(px, py).circle(1.05).extrude(3))
    headers = (box(x + 0.2, y + 1.0, z - 2.5, 2.5, 49.0, 2.5)
               .union(box(x + 18.3, y + 1.0, z - 2.5, 2.5, 49.0, 2.5)))
    chip = box(x + 7.0, y + 22.0, z + 1.0, 7.0, 7.0, 0.9)
    rf = box(x + 4.0, y + 36.0, z + 1.0, 11.0, 11.0, 1.6)
    usb = box(x + 6.5, y - 1.3, z + 1.0, 8.0, 5.5, 2.8)
    return pcb, headers, chip.union(usb), rf


def make_carrier_parts():
    z = FLOOR + MAIN["standoff"] + 1.6
    m = MAIN
    buck = box(m["x"] + 31.0, m["y"] + 6.0, z, 17.0, 22.0, 4.5)              # 7.4V -> 5V 3A buck
    chg = box(m["x"] + 30.0, m["y"] + 32.0, z, 18.0, 20.0, 3.0)              # 2S charger / BMS (IP2326)
    hdr = box(DOCK_X - 6.5, m["y"] + m["d"] - 5.0, z, 13.0, 2.5, 8.5)         # 5-pin header to dock
    jack = box(WALL, 41.0, FLOOR + 8.5, 12.0, 10.0, 11.0)                   # 3.5 mm jack (panel mount)
    return buck, chg, hdr, jack


def make_usbc_board():
    z = FLOOR + 4.2
    pcb = box(124.0, WALL + 0.5, z, 16.0, 14.0, 1.2)
    rec = box(127.5, WALL, z + 1.2, 9.0, 7.4, 3.2, 1.0)
    return pcb.union(rec)


def make_battery():
    bx, by, bw, bd, bh = BATT["x"], BATT["y"], BATT["w"], BATT["d"], BATT["h"]
    holder = box(bx, by, FLOOR, bw, bd, bh, 1.0)
    holder = holder.cut(box(bx + 1.2, by + 1.2, FLOOR + 1.5, bw - 2.4, bd - 2.4, bh))
    cells = None
    for i in range(2):
        cy = by + bd / 4 + i * bd / 2
        c = (cq.Workplane("YZ").workplane(offset=bx + 6.0).center(cy, FLOOR + 1.5 + 9.3)
             .circle(9.25).extrude(65.0))
        cells = c if cells is None else cells.union(c)
    return holder, cells


def make_oled():
    zt = H_BASE + H_LID - FLOOR
    cx, cy = OLED_C
    pcb = box(cx - 17.75, cy - 16.75 - 2.5, zt - 1.6 - 1.6 - 1.2, 35.5, 33.5, 1.2)
    glass = box(cx - 17.25, cy - 12.0, zt - 1.6 - 1.6, 34.5, 23.0, 1.6)
    active = box(cx - OLED_WIN[0] / 2 + 1.0, cy - OLED_WIN[1] / 2 + 1.5, zt - 1.6 - 0.05, OLED_WIN[0] - 2.0, OLED_WIN[1] - 3.0, 0.06)
    hdr = box(cx - 5.2, cy + 11.0, zt - 1.6 - 1.6 - 1.2 - 8.5, 10.4, 2.5, 8.5)
    return pcb.union(hdr), glass, active


def make_acrylic():
    ztop = H_BASE + H_LID
    cx, cy = OLED_C
    return box(cx - (OLED_WIN[0] + 7.6) / 2, cy - (OLED_WIN[1] + 7.6) / 2, ztop - 1.0, OLED_WIN[0] + 7.6, OLED_WIN[1] + 7.6, 1.0, 1.8)


def make_encoder():
    zt = H_BASE + H_LID - FLOOR
    x, y = ENC_C
    body = box(x - 6.2, y - 6.7, zt - 6.5 - 1.5, 12.4, 13.4, 6.5)
    bush = cq.Workplane("XY").workplane(offset=zt - 1.5).center(x, y).circle(3.5).extrude(1.5 + FLOOR + 3.0)
    shaft = cq.Workplane("XY").workplane(offset=zt + FLOOR + 3.0).center(x, y).circle(3.0).extrude(10.0)
    nut = (cq.Workplane("XY").workplane(offset=zt + FLOOR).center(x, y).polygon(6, 11.0).extrude(1.8)
           .cut(cq.Workplane("XY").workplane(offset=zt + FLOOR - 1).center(x, y).circle(3.5).extrude(4)))
    return body, bush.union(shaft), nut


def make_toggle():
    zt = H_BASE + H_LID - FLOOR
    x, y = ARM_C
    body = box(x - 6.5, y - 4.0, zt - 11.2, 13.0, 8.0, 11.0)
    bush = cq.Workplane("XY").workplane(offset=zt).center(x, y).circle(3.0).extrude(FLOOR + 5.0)
    lever = (cq.Workplane("XY").workplane(offset=zt + FLOOR + 5.0).center(x, y).circle(1.4).extrude(10.0)
             .faces(">Z").edges().fillet(1.0))
    return body, bush.union(lever)


def make_tact(c):
    zt = H_BASE + H_LID - FLOOR
    body = box(c[0] - 6.0, c[1] - 6.0, zt - 8.0, 12.0, 12.0, 4.0)
    stem = cq.Workplane("XY").workplane(offset=zt - 4.0).center(*c).rect(3.4, 3.4).extrude(5.2)
    return body.union(stem)


def make_leds():
    zt = H_BASE + H_LID - FLOOR
    out = None
    for c in LED_C:
        led = (cq.Workplane("XY").workplane(offset=zt - 3.0).center(*c).circle(1.5).extrude(4.6)
               .faces(">Z").edges().fillet(1.0))
        out = led if out is None else out.union(led)
    return out


def make_rocker():
    x = L
    body = box(x - 14.0, 24.0 - 7.3, 17.0 - 4.9, 14.0, 14.6, 9.8)
    face = box(x, 24.0 - 8.2, 17.0 - 5.6, 2.2, 16.4, 11.2)
    paddle = box(x + 2.2, 24.0 - 6.5, 17.0 - 4.0, 2.4, 13.0, 8.0)
    return body.union(face), paddle


def make_elrs_module():
    """Generic Micro-bay ELRS TX module (unbranded block)."""
    x0 = DOCK_X - MOD_W / 2
    y0 = W + CLR
    z0 = DOCK_FLOOR_Z + 0.2
    body = box(x0, y0, z0, MOD_W, MOD_D, MOD_H, 3.0).edges(">Z").fillet(2.0)
    # fan grille on the rear face
    for i in range(6):
        body = body.cut(cq.Workplane("XZ").workplane(offset=-(y0 + MOD_D) - 0.5)
                        .center(DOCK_X - 12.5 + i * 5.0, z0 + 40.0).rect(2.4, 26.0).extrude(-1.2))
    oled = box(DOCK_X - 10.0, y0 + MOD_D - 0.5, z0 + 12.0, 20.0, 0.6, 10.0)
    sma = (cq.Workplane("XY").workplane(offset=z0 + MOD_H).center(DOCK_X + 12.0, y0 + MOD_D / 2)
           .polygon(6, 8.0).extrude(4.0)
           .faces(">Z").workplane().circle(3.1).extrude(6.0))
    hinge = (cq.Workplane("XY").workplane(offset=z0 + MOD_H + 10.0).center(DOCK_X + 12.0, y0 + MOD_D / 2)
             .circle(5.0).extrude(12.0))
    ant = (cq.Workplane("XY").workplane(offset=z0 + MOD_H + 22.0).center(DOCK_X + 12.0, y0 + MOD_D / 2)
           .circle(4.6).extrude(85.0).faces(">Z").edges().fillet(4.0))
    pins = box(DOCK_X - 6.5, y0 + 3.0, z0 - 3.0, 13.0, 2.0, 3.0)
    return body, oled, sma, hinge.union(ant), pins


def make_screws():
    out = None
    for (x, y) in screw_points():
        head = cq.Workplane("XY").workplane(offset=0.2).center(x, y).circle(2.75).extrude(3.0)
        head = head.cut(cq.Workplane("XY").workplane(offset=0.0).center(x, y).polygon(6, 2.9).extrude(2.0))
        shank = cq.Workplane("XY").workplane(offset=3.2).center(x, y).circle(1.5).extrude(H_BASE + 2.0)
        s = head.union(shank)
        out = s if out is None else out.union(s)
    return out


def make_inserts():
    out = None
    for (x, y) in screw_points():
        ins = (cq.Workplane("XY").workplane(offset=H_BASE).center(x, y).circle(2.1).extrude(INSERT_DEPTH - 0.5)
               .cut(cq.Workplane("XY").workplane(offset=H_BASE - 1).center(x, y).circle(1.5).extrude(8)))
        out = ins if out is None else out.union(ins)
    return out


def make_feet():
    out = None
    for (x, y) in [(20, 20), (L - 20, 20), (20, W - 20), (L - 20, W - 20)]:
        f = (cq.Workplane("XY").workplane(offset=-2.0).center(x, y).circle(5.0).extrude(2.99)
             .faces("<Z").edges().fillet(1.0))
        out = f if out is None else out.union(f)
    return out


# --------------------------------------------------------------------------
# Assembly description
# --------------------------------------------------------------------------
@dataclass
class Part:
    name: str
    shape: cq.Workplane
    color: tuple
    explode: tuple = (0, 0, 0)       # translation at full explode
    printed: bool = False
    step: int = 0                    # assembly step number (callout)
    opacity: float = 1.0
    label: str = ""


C_BODY = (0.17, 0.19, 0.22)
C_LID = (0.76, 0.78, 0.81)
C_ACCENT = (0.93, 0.36, 0.10)
C_PCB_G = (0.05, 0.42, 0.22)
C_PCB_B = (0.12, 0.16, 0.45)
C_METAL = (0.75, 0.76, 0.78)
C_BLACK = (0.06, 0.06, 0.07)
C_CHIP = (0.10, 0.10, 0.11)
C_CELL = (0.10, 0.55, 0.62)


def build_parts():
    P = []
    P.append(Part("base", make_base(), C_BODY, (0, 0, 0), True, 1, label="1 Корпус + док ELRS"))
    P.append(Part("feet", make_feet(), C_BLACK, (0, 0, -22), False, 1))
    P.append(Part("screws_M3x35", make_screws(), C_METAL, (0, 0, -60), False, 9, label="9 Гвинти M3"))

    holder, cells = make_battery()
    P.append(Part("battery_holder", holder, C_BLACK, (0, 0, 28), False, 2, label="2 Акумулятор 2S 18650"))
    P.append(Part("cells_18650", cells, C_CELL, (0, 0, 28), False, 2))

    hub, hubchip = make_hub_board()
    P.append(Part("usb_hub_pcb", hub, C_PCB_G, (0, 0, 22), False, 3, label="3 USB-хаб 4 порти"))
    P.append(Part("usb_hub_chip", hubchip, C_CHIP, (0, 0, 22), False, 3))
    P.append(Part("usb_a_x4", make_usb_a(), C_METAL, (0, 0, 22), False, 3))
    P.append(Part("usbc_charge", make_usbc_board(), C_METAL, (0, 0, 22), False, 3))

    P.append(Part("carrier_pcb", make_main_board(), C_PCB_B, (0, 0, 40), False, 4, label="4 Плата-носій"))
    buck, chg, hdr, jack = make_carrier_parts()
    P.append(Part("buck_5v", buck, C_PCB_G, (0, 0, 40), False, 4))
    P.append(Part("charger_2s", chg, C_PCB_G, (0, 0, 40), False, 4))
    P.append(Part("dock_header", hdr, C_BLACK, (0, 0, 40), False, 4))
    P.append(Part("trainer_jack", jack, C_BLACK, (-25, 0, 0), False, 4))
    pico, hdrs, chip, rf = make_pico()
    P.append(Part("pico2w_pcb", pico, C_PCB_G, (0, 0, 58), False, 5, label="5 Pico 2 W (RP2350)"))
    P.append(Part("pico2w_headers", hdrs, C_BLACK, (0, 0, 58), False, 5))
    P.append(Part("pico2w_chip", chip, C_CHIP, (0, 0, 58), False, 5))
    P.append(Part("pico2w_rf", rf, C_METAL, (0, 0, 58), False, 5))
    rk, paddle = make_rocker()
    P.append(Part("power_rocker", rk, C_BLACK, (30, 0, 0), False, 4))
    P.append(Part("power_paddle", paddle, C_ACCENT, (30, 0, 0), False, 4))

    # panel-mounted components move with the lid but less
    oled_pcb, glass, active = make_oled()
    P.append(Part("oled_pcb", oled_pcb, C_PCB_B, (0, 0, 78), False, 6, label="6 OLED 1.3\""))
    P.append(Part("oled_glass", glass, C_BLACK, (0, 0, 78), False, 6))
    P.append(Part("oled_active", active, (0.20, 0.65, 0.95), (0, 0, 78), False, 6))
    enc_body, enc_shaft, enc_nut = make_encoder()
    P.append(Part("encoder", enc_body, C_METAL, (0, 0, 78), False, 6, label="6 Енкодер, кнопки, ARM"))
    P.append(Part("encoder_shaft", enc_shaft, C_METAL, (0, 0, 78), False, 6))
    tg_body, tg_lever = make_toggle()
    P.append(Part("arm_toggle", tg_body, C_BLACK, (0, 0, 78), False, 6))
    P.append(Part("arm_lever", tg_lever, C_METAL, (0, 0, 78), False, 6))
    for i, c in enumerate(BTN_C):
        P.append(Part(f"tact_{i}", make_tact(c), C_BLACK, (0, 0, 78), False, 6))
    P.append(Part("leds", make_leds(), (0.95, 0.85, 0.2), (0, 0, 78), False, 6))

    P.append(Part("lid", make_lid(), C_LID, (0, 0, 108), True, 7, label="7 Кришка-пульт"))
    P.append(Part("inserts_M3", make_inserts(), (0.80, 0.60, 0.25), (0, 0, 108), False, 7))
    P.append(Part("acrylic_window", make_acrylic(), (0.55, 0.75, 0.9), (0, 0, 128), False, 8, opacity=0.45))
    P.append(Part("enc_nut", enc_nut, C_METAL, (0, 0, 128), False, 8))
    P.append(Part("knob", make_knob(), C_ACCENT, (0, 0, 140), True, 8, label="8 Ручка, ковпачки, кришка ARM"))
    for i, c in enumerate(BTN_C):
        P.append(Part(f"button_cap_{i}", make_button_cap(c), C_ACCENT, (0, 0, 140), True, 8))
    P.append(Part("arm_guard", make_switch_guard(), (0.80, 0.08, 0.08), (0, 0, 140), True, 8))

    body, oled, sma, ant, pins = make_elrs_module()
    ex = (0, 55, 60)
    P.append(Part("elrs_tx_module", body, (0.30, 0.31, 0.34), ex, False, 10, label="10 ELRS TX-модуль"))
    P.append(Part("elrs_oled", oled, C_BLACK, ex, False, 10))
    P.append(Part("elrs_sma", sma, (0.85, 0.70, 0.30), ex, False, 10))
    P.append(Part("elrs_antenna", ant, C_BLACK, ex, False, 10))
    P.append(Part("elrs_pins", pins, (0.85, 0.70, 0.30), ex, False, 10))
    return P


def export_all(outdir):
    os.makedirs(os.path.join(outdir, "stl"), exist_ok=True)
    os.makedirs(os.path.join(outdir, "step"), exist_ok=True)
    os.makedirs(os.path.join(outdir, "mesh"), exist_ok=True)
    parts = build_parts()
    asm = cq.Assembly(name="YokeLink_v0_1")
    for p in parts:
        asm.add(p.shape, name=p.name, color=cq.Color(*p.color, p.opacity))
        cq.exporters.export(p.shape, os.path.join(outdir, "mesh", p.name + ".stl"),
                            tolerance=0.05, angularTolerance=0.15)
        if p.printed:
            cq.exporters.export(p.shape, os.path.join(outdir, "stl", p.name + ".stl"),
                                tolerance=0.02, angularTolerance=0.1)
            cq.exporters.export(p.shape, os.path.join(outdir, "step", p.name + ".step"))
    asm.export(os.path.join(outdir, "step", "YokeLink_assembly.step"))
    import json
    meta = [dict(name=p.name, color=p.color, explode=p.explode, printed=p.printed,
                 step=p.step, opacity=p.opacity, label=p.label) for p in parts]
    with open(os.path.join(outdir, "mesh", "parts.json"), "w") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    return parts


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "..", "out")
    ps = export_all(out)
    for p in ps:
        bb = p.shape.val().BoundingBox()
        print(f"{p.name:18s} {bb.xlen:7.1f} x {bb.ylen:7.1f} x {bb.zlen:7.1f}  vol={p.shape.val().Volume():9.0f}")

"""Pairwise interference check of the assembled model (bbox prefilter + boolean)."""
import itertools, sys
sys.path.insert(0, __import__("os").path.dirname(__file__))
from yokelink import build_parts
parts = build_parts()
ignore = {frozenset(p) for p in [("pico2w_pcb","pico2w_headers"),("carrier_pcb","pico2w_headers"),
          ("elrs_tx_module","elrs_oled"),("elrs_tx_module","elrs_sma"),("elrs_tx_module","elrs_pins"),
          ("elrs_sma","elrs_antenna"),("oled_pcb","oled_glass"),("oled_glass","oled_active"),
          ("encoder","encoder_shaft"),("encoder_shaft","enc_nut"),("arm_toggle","arm_lever"),
          ("power_rocker","power_paddle"),("battery_holder","cells_18650"),("usb_hub_pcb","usb_a_x4"),
          ("usb_hub_pcb","usb_hub_chip"),("pico2w_pcb","pico2w_chip"),("pico2w_pcb","pico2w_rf"),
          ("carrier_pcb","buck_5v"),("carrier_pcb","charger_2s"),("carrier_pcb","dock_header"),
          ("lid","inserts_M3"),("base","screws_M3x35"),("lid","screws_M3x35"),("inserts_M3","screws_M3x35"),
          ("base","feet"),("knob","encoder_shaft"),("lid","arm_guard")]}
bad = 0
for a, b in itertools.combinations(parts, 2):
    if frozenset((a.name, b.name)) in ignore: continue
    ba, bb = a.shape.val().BoundingBox(), b.shape.val().BoundingBox()
    if ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin:
        continue
    v = a.shape.intersect(b.shape).val().Volume()
    if v > 0.5:
        bad += 1
        print(f"CLASH {a.name:16s} x {b.name:16s} {v:8.1f} mm3")
print("clashes:", bad)

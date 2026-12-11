"""Render PNG views + exploded-assembly GIF from ../out/mesh (pyvista, offscreen)."""
import json
import os
import sys

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, "..", "out", "mesh")
OUT = os.path.join(HERE, "..", "renders")
os.makedirs(OUT, exist_ok=True)
pv.global_theme.font.family = "arial"

meta = json.load(open(os.path.join(MESH, "parts.json")))
meshes = {m["name"]: pv.read(os.path.join(MESH, m["name"] + ".stl")).compute_normals(
    split_vertices=True, feature_angle=35) for m in meta}

W_IMG = (2000, 1400)
CENTER = np.array([75.0, 62.0, 30.0])


def scene(explode=0.0, hide=(), xray=None, labels=False, size=W_IMG, bg=("white", "#dfe5ec")):
    p = pv.Plotter(off_screen=True, window_size=size, lighting="none")
    p.set_background(bg[1], top=bg[0])
    p.enable_anti_aliasing("ssaa")
    # three-point lighting
    p.add_light(pv.Light(position=(400, -500, 600), focal_point=tuple(CENTER), intensity=0.85))
    p.add_light(pv.Light(position=(-500, -200, 300), focal_point=tuple(CENTER), intensity=0.35))
    p.add_light(pv.Light(position=(100, 600, 500), focal_point=tuple(CENTER), intensity=0.45))
    p.add_light(pv.Light(light_type="headlight", intensity=0.25))
    callouts = {}
    for m in meta:
        if m["name"] in hide:
            continue
        mesh = meshes[m["name"]].copy()
        off = np.array(m["explode"]) * explode
        mesh.translate(off, inplace=True)
        op = m["opacity"]
        if xray and m["name"] in xray:
            op = xray[m["name"]]
        p.add_mesh(mesh, color=m["color"], opacity=op, smooth_shading=True,
                   specular=0.35, specular_power=25, ambient=0.18, diffuse=0.85)
        if labels and m["label"]:
            b = mesh.bounds
            anchor = np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, b[5] + 2])
            if m["name"].startswith("screws"):
                anchor = np.array([b[0] + 3, b[2] + 3, b[4]])
            if m["name"].startswith("elrs"):
                anchor = np.array([b[1], (b[2] + b[3]) / 2, b[4] + 30])
            callouts[m["label"].split(" ")[0]] = anchor
    if labels:
        pts = np.array(list(callouts.values()))
        p.add_point_labels(pts, list(callouts.keys()), font_size=34, point_size=14,
                           point_color="#e8591a", text_color="#1b1f24", shape_color="white",
                           shape_opacity=0.9, margin=6, always_visible=True, bold=True,
                           render_points_as_spheres=True)
    return p


FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_R = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def annotate(path, title=None, legend=None, subtitle="YokeLink v0.1 · USB HID → CRSF → ExpressLRS"):
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(path).convert("RGB")
    d = ImageDraw.Draw(im)
    w, h = im.size
    if title:
        d.text((48, 36), title, font=ImageFont.truetype(FONT_B, 46), fill="#1b1f24")
        d.text((50, 96), subtitle, font=ImageFont.truetype(FONT_R, 28), fill="#5b6570")
    if legend:
        f = ImageFont.truetype(FONT_R, 30)
        fb = ImageFont.truetype(FONT_B, 30)
        x0, y0 = 48, h - 60 - 46 * len(legend)
        d.rounded_rectangle((x0 - 20, y0 - 24, x0 + 720, h - 40), 18, fill=(255, 255, 255), outline="#c9d1da", width=2)
        for i, (num, txt) in enumerate(legend):
            y = y0 + i * 46
            d.ellipse((x0, y, x0 + 36, y + 36), fill="#e8591a")
            d.text((x0 + 18, y + 18), num, font=ImageFont.truetype(FONT_B, 22), fill="white", anchor="mm")
            d.text((x0 + 52, y + 2), txt, font=f, fill="#1b1f24")
    im.save(path, optimize=True)


def shoot(p, pos, name, focal=CENTER, up=(0, 0, 1), zoom=1.0, title=None, legend=None):
    p.camera_position = [tuple(pos), tuple(focal), up]
    p.camera.zoom(zoom)
    path = os.path.join(OUT, name)
    p.screenshot(path)
    p.close()
    annotate(path, title, legend)
    print("wrote", name)


LEGEND = [("1", "Корпус-лоток з доком ELRS, ніжки"), ("2", "Акумулятор 2S 18650 у тримачі"),
          ("3", "USB-хаб на 4 порти + USB-C зарядка"), ("4", "Плата-носій: DC-DC, BMS, роз'єми"),
          ("5", "Raspberry Pi Pico 2 W (RP2350)"), ("6", "OLED, енкодер, кнопки, тумблер ARM"),
          ("7", "Кришка-пульт з гайками M3"), ("8", "Ручка, ковпачки, запобіжна кришка ARM"),
          ("9", "4 гвинти M3 знизу"), ("10", "ELRS TX-модуль вставляється в док")]


which = sys.argv[1:] or ["all"]
iso = CENTER + np.array([260, -330, 260])

if "all" in which or "views" in which:
    shoot(scene(), iso, "01_assembled_front.png", zoom=1.05,
          title="YokeLink v0.1 — USB штурвал/джойстик → ELRS")
    shoot(scene(), CENTER + np.array([-300, 330, 230]), "02_assembled_rear.png", zoom=1.05,
          title="Задня частина: док для ELRS TX-модуля, трейнер-роз'єм")
    shoot(scene(), CENTER + np.array([0.01, -0.01, 520]), "03_top_panel.png",
          up=(0, 1, 0), zoom=1.25, title="Панель керування: OLED, енкодер, MODE/BIND, ARM під кришкою")
    xr = {"lid": 0.18, "acrylic_window": 0.1, "knob": 0.25, "arm_guard": 0.3,
          "button_cap_0": 0.3, "button_cap_1": 0.3}
    shoot(scene(xray=xr), iso, "04_xray_internals.png", zoom=1.05,
          title="Рентген: розташування електроніки всередині")
    p = scene(hide=["lid", "acrylic_window", "knob", "button_cap_0", "button_cap_1", "arm_guard",
                    "enc_nut", "inserts_M3", "oled_pcb", "oled_glass", "oled_active", "encoder",
                    "encoder_shaft", "arm_toggle", "arm_lever", "tact_0", "tact_1", "leds"])
    shoot(p, CENTER + np.array([120, -260, 330]), "05_open_tray.png", zoom=1.1,
          title="Відкритий корпус: хаб, Pico 2 W, акумулятор 2S, док")

if "all" in which or "explode" in which:
    shoot(scene(explode=1.0, labels=True, size=(2000, 1900)),
          CENTER + np.array([430, -560, 300]), "06_exploded_numbered.png",
          focal=CENTER + np.array([-40, 15, 40]), zoom=0.95,
          title="Рознесений вигляд: порядок складання 1 → 10", legend=LEGEND)
    shoot(scene(explode=1.0, size=(2000, 1900)),
          CENTER + np.array([-430, -520, 260]), "07_exploded_side.png",
          focal=CENTER + np.array([0, 15, 60]), zoom=0.95, title="Рознесений вигляд: вигляд збоку")

if "all" in which or "gif" in which:
    from PIL import Image
    frames = []
    n = 36
    ts = list(np.linspace(0, 1, n)) + [1.0] * 8 + list(np.linspace(1, 0, n)) + [0.0] * 8
    for i, t in enumerate(ts):
        e = 0.5 - 0.5 * np.cos(np.pi * t)
        ang = np.radians(-50 + 40 * (i / len(ts)))
        cam = CENTER + np.array([620 * np.cos(ang) * 0.85, 620 * np.sin(ang), 300])
        p = scene(explode=e, size=(900, 800))
        p.camera_position = [tuple(cam), tuple(CENTER + np.array([0, 15, 55 * e + 15])), (0, 0, 1)]
        img = p.screenshot(return_img=True)
        p.close()
        frames.append(Image.fromarray(img).convert("P", palette=Image.ADAPTIVE, colors=200))
    frames[0].save(os.path.join(OUT, "08_explode_animation.gif"), save_all=True,
                   append_images=frames[1:], duration=60, loop=0, optimize=True)
    print("wrote gif")

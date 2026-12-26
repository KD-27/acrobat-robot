"""The title at the start, and the real speed in the jet drive."""
import json
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import shots

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = "C:/Windows/Fonts/bahnschrift.ttf"
run = dict(np.load(os.path.join(HERE, "run.npz")))
with open(os.path.join(HERE, "course.json")) as f:
    d = json.load(f)
SPEED, TITLE, begin = {}, (0, 0), 0                 # picture number -> km/h
for shot in shots.film(run, d):
    if shot.name == "over the city":
        TITLE = begin + 22, begin + shot.n - 22
    if shot.name.startswith("jet drive") or shot.name == "the door":
        for n in range(shot.n):
            SPEED[begin + n] = 3.6 * float(np.interp(shot.time(n), run["t"], run["speed"]))
    begin += shot.n


def font(size, style):
    f = ImageFont.truetype(FONT, size)
    f.set_variation_by_name(style)
    return f


def spaced(draw, x, y, text, f, gap):
    """Letters with extra room between them, centred on x."""
    wide = [draw.textlength(c, font=f) for c in text]
    x -= (sum(wide) + gap * (len(text) - 1)) / 2
    for c, w in zip(text, wide):
        draw.text((x, y), c, font=f, fill=255, anchor="ls")
        x += w + gap


def write(img, n):
    h, w = img.shape[:2]
    show = min(1.0, max(0.0, min(n - TITLE[0], TITLE[1] - n) / 14))
    if n in SPEED:
        show = 1.0
    if show <= 0:
        return img
    layer = Image.new("L", (w, h))
    draw = ImageDraw.Draw(layer)
    if n in SPEED:
        draw.text((w * .895, h * .93), f"{SPEED[n]:.0f}", font=font(round(h * .115), "Bold"), fill=255, anchor="rs")
        draw.text((w * .903, h * .93), "km/h", font=font(round(h * .036), "SemiLight"), fill=255, anchor="ls")
    else:
        spaced(draw, w / 2, h * .108, "ACROBAT ROBOT", font(round(h * .098), "Bold"), h * .016)
        spaced(draw, w / 2, h * .153, "IT DRIVES.  IT FLIES.  IT CLIMBS.", font(round(h * .032), "SemiLight"), h * .010)
    a = np.asarray(layer, np.float32) / 255 * show
    dark = .45 * cv2.GaussianBlur(a, (0, 0), h * .012)[..., None]          # a soft shadow, so it reads on the bright sky
    out = img.astype(np.float32) * (1 - np.clip(dark, 0, 1))
    return (out * (1 - a[..., None]) + 250 * a[..., None] + .5).clip(0, 255).astype(np.uint8)

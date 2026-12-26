"""Short loops out of the finished film, for the front page: python media/blender/loops.py"""
import os

import cv2
from PIL import Image

MEDIA = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLIPS = dict(jet=(29.3, 35.6), flip=(17.9, 21.5), ladder=(50.75, 55.6), corkscrew=(58.85, 62.5))        # seconds of the film
film = cv2.VideoCapture(os.path.join(MEDIA, "film.mp4"))
for name, (a, b) in CLIPS.items():
    film.set(cv2.CAP_PROP_POS_FRAMES, round(a * 30))
    out = []
    for n in range(round((b - a) * 30)):
        picture = film.read()[1]
        if n % 2 == 0:
            small = cv2.GaussianBlur(cv2.resize(picture, (800, 450), interpolation=cv2.INTER_AREA), (0, 0), .4)
            out.append(Image.fromarray(cv2.cvtColor(small, cv2.COLOR_BGR2RGB)))
    to = os.path.join(MEDIA, f"film_{name}.webp")
    out[0].save(to, save_all=True, append_images=out[1:], duration=67, loop=0, quality=62, method=4)
    print(to, os.path.getsize(to) // 1024, "kB")

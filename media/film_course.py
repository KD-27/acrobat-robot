"""Films the robot on the obstacle course.

    python media/film_course.py                  media/course.mp4 and the short loops
    python media/film_course.py --sheet FILE     only a sheet of small pictures, to check the camera
"""
import argparse
import math
import os
import pickle
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
sys.path.insert(1, HERE)
import body  # noqa: E402  first: it picks the graphics chip

import cv2  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import pilot  # noqa: E402
import play  # noqa: E402
from film import FPS, KEEP, SIZE  # noqa: E402
import course as C  # noqa: E402  sim/course.py: that folder comes first

GLIDE = 7.0                             # s, the look along the course before the start
# for each part: distance of the camera, which way it looks, how far up or down, and how far ahead of the robot and above it it aims
VIEWS = [(3.6, 24, -17, .8, 0), (3.2, 66, -8, .4, 0), (3.7, 64, -9, .3, .1), (3.6, 58, -11, .4, 0), (4.4, 66, -11, .5, 0), (4.4, 28, -10, .8, .2), (4.0, 42, -9, .5, 0), (3.3, 50, -2, 0, .1),
         (4.6, 72, -4, 0, .1), (6.0, 32, -3, .8, .2), (6.2, 62, -4, .8, 0), (7.0, 76, -3, .4, .3), (7.0, 58, -7, .3, -.9), (4.6, 46, -12, .2, .1), (3.8, 40, -11, 0, .1)]
SLOW = {"Front flip!": .45, "Jump!": .6, "Leap!": .5, "Up and away!": .6, "Backflip off the ladder!": .45}
SLOW_TRICK = {"Corkscrew!": .6, "Dive!": .7, "Pull up!": .8, "Loop!": .7, "Double flip!": .45, "Backflip onto its wheels!": .45, "Backflip off the ladder!": .4}
FAST = {"Climbing": 2.5, "Going for the ladder": 1.6, "Reaching out": 2.0, "Got it!": 1.6, "Going up": 1.3, "Flying": 1.4, "Unfolding": 1.3}
LOOPS = {"wall": "Front flip!", "lava": "Leap!", "door": "Jet drive!", "rings": "Corkscrew!"}


def perform():
    """Runs the course in the simulator and keeps what is needed to draw it."""
    r = body.Robot()
    p = pilot.Pilot(r)
    c, kept, n = C.Course(p), [], 0
    eyes = SimpleNamespace(r=r, p=p, show=c, late=0.0)
    while not c.done:
        c.tick()
        p.tick()
        if n % KEEP == 0:
            now = play.Life.look(eyes)
            now.step, now.t = c.at, r.t
            kept.append(now)
        n += 1
    if c.failed:
        sys.exit(f"It stopped after {r.t:.0f} s: {c.failed}. So there is no film")
    return kept


def pace_of(now):
    if now.mode == "trick" and now.note in SLOW_TRICK:
        return SLOW_TRICK[now.note]
    return SLOW.get(now.note, FAST.get(now.note, 1.0))


class Camera(play.Eye):
    def __init__(self, robot):
        play.SIZE = SIZE
        super().__init__(robot)
        self.view = None

    def follow(self, now, dt, pace):
        self.pose(now, dt * pace)
        far, az, el, ahead, up = VIEWS[now.step]
        if now.note in ("Going up", "Dive!"):                       # from above, so that you see how high it is
            far, el = 5.0, -34
        if now.step == len(VIEWS) - 1:
            self.round = getattr(self, "round", 0) + dt * 9           # slowly round him at the finish
            az += self.round
        new, spot = np.array([far, az, el]), now.at + (ahead, 0, up)
        if self.view is None:
            self.view, self.at = new, spot
        k = dt * max(pace, .6)
        self.view = self.view + (1 - np.exp(-k * np.array([2.2, 1.7, 2.2]))) * (new - self.view)
        self.at = self.at + (1 - math.exp(-k * 9)) * (spot - self.at)
        self.cam.lookat[:] = self.at
        self.cam.distance, self.cam.azimuth, self.cam.elevation = self.view
        self.d.light_xpos[0] = now.at + (-.9, -.8, 3.0)

    def glide(self, now, s):
        """From the finish back to the start, along the whole course."""
        self.pose(now, 1 / FPS)
        f = pilot.ease(0, 1, s)
        near = pilot.ease(0, 1, (s - .75) / .25)
        far, az, el, ahead, up = VIEWS[0]
        self.cam.lookat[:] = (C.END + 1) * (1 - f) + (now.at[0] + ahead) * f, 0, 1.6 * (1 - near) + (now.at[2] + up) * near
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 11 + (far - 11) * near, 150 + (az - 150) * f, -15 + (el + 15) * near
        self.d.light_xpos[0] = self.cam.lookat + (-.9, -.8, 3.0)
        self.view, self.at = np.array([far, az, el]), now.at + (ahead, 0, up)

    def draw(self):
        self.art.update_scene(self.d, self.cam, self.look)
        return cv2.cvtColor(self.art.render(), cv2.COLOR_RGB2BGR)


def write(img, words, y, size, thick, right=False):
    x = SIZE[0] - 60 - cv2.getTextSize(words, cv2.FONT_HERSHEY_DUPLEX, size, thick)[0][0] if right else 60
    for colour, off in (((25, 25, 25), 3), ((255, 255, 255), 0)):
        cv2.putText(img, words, (x + off, y + off), cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def clock(t):
    return f"{int(t // 60)}:{t % 60:04.1f}"


def label(img, now, pace, finish):
    last = len(C.PARTS) - 1
    write(img, "Finish!" if now.step == last else f"{now.step + 1}. {C.PARTS[now.step]}", 110, 1.9, 3)
    write(img, f"{now.v:.1f} m/s   {now.at[2]:.1f} m high", 165, 1.0, 2)
    write(img, clock(min(now.t, finish)), 110, 1.9, 3, True)
    write(img, f"{min(now.step, last)} of {last} done", 165, 1.0, 2, True)
    if abs(pace - 1) > .08:
        write(img, "Slow motion" if pace < 1 else "Speeded up", SIZE[1] - 60, 1.1, 2)


def film(kept, to, sheet=None):
    eye, at, pace, dt = Camera(body.Robot()), 0.0, 1.0, KEEP * pilot.TICK
    finish = next(k.t for k in kept if k.step == len(C.PARTS) - 1)
    out = None if sheet else imageio.get_writer(to, fps=FPS, quality=None, macro_block_size=8, ffmpeg_params=["-crf", "23"])
    small, clips, n = [], {k: [] for k in LOOPS}, 0
    every, begin = 36, round(GLIDE * FPS)
    while at < len(kept):
        now = kept[int(at)]
        if n < begin:
            eye.glide(now, n / begin)
        else:
            pace += (pace_of(now) - pace) * .22                     # ease in and out of slow motion
            eye.follow(now, 1 / FPS, pace)
        if not sheet or n % every == 0:
            img = eye.draw()
            if n < begin:
                write(img, "One robot, one obstacle course", 110, 1.9, 3)
                write(img, "Every obstacle needs another ability", 165, 1.0, 2)
            else:
                label(img, now, pace, finish)
            if sheet:
                small.append(cv2.resize(img, (384, 216), interpolation=cv2.INTER_AREA))
            else:
                rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                out.append_data(rgb)
                for k, note in LOOPS.items():
                    if now.note == note and n % 2 == 0 and len(clips[k]) < 75:
                        clips[k].append(Image.fromarray(cv2.resize(rgb, (800, 450), interpolation=cv2.INTER_AREA)))
        if n >= begin:
            at += pace / FPS / dt
        n += 1
    if sheet:
        small += [np.zeros_like(small[0])] * (-len(small) % 6)
        rows = [np.hstack(small[i:i + 6]) for i in range(0, len(small), 6)]
        for i in range(0, len(rows), 9):
            cv2.imwrite(sheet.replace(".jpg", f"{i // 9 + 1}.jpg"), np.vstack(rows[i:i + 9]))
    else:
        out.close()
        for k, pics in clips.items():
            pics[0].save(os.path.join(HERE, k + ".webp"), save_all=True, append_images=pics[1:], duration=2000 // FPS, loop=0, quality=70)
    print(f"{n / FPS:.0f} seconds of film")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--sheet", help="draw only small pictures, into this .jpg")
    a.add_argument("--keep", help="keep the run in this file, and use it again next time")
    a = a.parse_args()
    C.use()
    if a.keep and os.path.exists(a.keep):
        kept = pickle.load(open(a.keep, "rb"))
    else:
        kept = perform()
        if a.keep:
            pickle.dump(kept, open(a.keep, "wb"))
    film(kept, os.path.join(HERE, "course.mp4"), a.sheet)

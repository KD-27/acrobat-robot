"""Films the whole show, and makes the short loops for the README.

    python media/film.py            media/show.mp4 and the loops
    python media/film.py --test     only the first moves, into media/test.mp4
"""
import argparse
import os
import pickle
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import body  # noqa: E402  first: it picks the graphics chip

import cv2  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import pilot  # noqa: E402
import play  # noqa: E402
import show  # noqa: E402

FPS, SIZE, KEEP = 30, (1920, 1080), 5             # pictures a second, size, and one moment kept every 5 control steps (10 ms)
PARTS = [("On its wheels", show.ON_WHEELS), ("As a drone", show.AS_A_DRONE), ("As a climber", show.AS_A_CLIMBER), ("All mixed together", show.MIXES)]
SLOW = {"Backflip!": .45, "Front flip!": .45, "Up and away!": .5, "Corkscrew!": .6, "Backflip off the ladder!": .4, "Flip over the gap!": .45, "Leap!": .5, "Backflip onto its wheels!": .45}
FAST = {k: 2.0 for k in ("Climbing", "Flying home", "To the platform", "Going for the ladder")}
LOOPS = {"takeoff": "Up and away!", "ladder": "Backflip off the ladder!", "gap": "Flip over the gap!", "jet": "Jet drive!"}


def perform(routine):
    """Plays the routine in the simulator and keeps what is needed to draw it."""
    r = body.Robot()
    p = pilot.Pilot(r)
    s, kept, n = show.Show(p, routine), [], 0
    eyes = SimpleNamespace(r=r, p=p, show=None, late=0.0)
    while not s.done:
        s.tick()
        p.tick()
        if n % KEEP == 0:
            now = play.Life.look(eyes)
            now.step = s.at
            kept.append(now)
        n += 1
    if s.failed:
        sys.exit(f"The show stopped after {r.t:.0f} s: {s.failed}. So there is no film")
    return kept


class Camera(play.Eye):
    """The game's camera, but closer, and with only a title and the speed on the picture."""

    def __init__(self, robot):
        play.SIZE = SIZE
        super().__init__(robot)
        self.near = .82

    def follow(self, now, dt, pace):
        self.pose(now, dt * pace)
        self.aim(now, dt * max(pace, .6))
        self.near += (dict(fly=.66, trick=.62).get(now.mode, .82) - self.near) * min(1, dt * 2)
        self.cam.distance *= self.near

    def film(self, now, dt, part, pace):
        self.follow(now, dt, pace)
        self.art.update_scene(self.d, self.cam, self.look)
        img = cv2.cvtColor(self.art.render(), cv2.COLOR_RGB2BGR)
        write(img, part, 90, 1.1, 2)
        write(img, now.note, 165, 2.0, 3)
        write(img, f"{now.v:.1f} m/s   {now.at[2]:.1f} m high", 215, 1.0, 2)
        if abs(pace - 1) > .08:
            write(img, "Slow motion" if pace < 1 else "Double speed", SIZE[1] - 60, 1.1, 2)
        return img


def write(img, words, y, size, thick):
    for colour, off in (((25, 25, 25), 3), ((255, 255, 255), 0)):
        cv2.putText(img, words, (60 + off, y + off), cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def part_of(step):
    for name, moves in PARTS:
        if step < len(moves):
            return name
        step -= len(moves)
    return PARTS[-1][0]


def draw(kept, to, loops, start=0):
    eye, at, pace, dt = Camera(body.Robot()), 0.0, 1.0, KEEP * pilot.TICK
    out = imageio.get_writer(to, fps=FPS, quality=None, macro_block_size=8, ffmpeg_params=["-crf", "24"])
    clips, n = {k: [] for k in LOOPS}, 0
    while at < len(kept):
        now = kept[int(at)]
        want = SLOW.get(now.note, FAST.get(now.note, 1.0))
        pace += (want - pace) * .22                                 # ease in and out of slow motion
        if n < start:                                               # only move the camera along
            eye.follow(now, 1 / FPS, pace)
            at, n = at + pace / FPS / dt, n + 1
            continue
        img = cv2.cvtColor(eye.film(now, 1 / FPS, part_of(now.step), pace), cv2.COLOR_BGR2RGB)
        out.append_data(img)
        for k, note in LOOPS.items():
            if loops and now.note == note and n % 2 == 0 and len(clips[k]) < 75:
                clips[k].append(Image.fromarray(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA)))
        at += pace / FPS / dt
        n += 1
    out.close()
    for k, pics in clips.items():
        if pics:
            pics[0].save(os.path.join(HERE, k + ".webp"), save_all=True, append_images=pics[1:], duration=2000 // FPS, loop=0, quality=70)
    print(f"{(n - start) / FPS:.0f} seconds filmed")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--test", action="store_true")
    a.add_argument("--start", type=float, default=0, help="draw only from this second on, into media/end.mp4")
    a.add_argument("--keep", help="keep the performance in this file, and use it again next time")
    a = a.parse_args()
    if a.keep and os.path.exists(a.keep):
        kept = pickle.load(open(a.keep, "rb"))
    else:
        kept = perform(show.ON_WHEELS[-2:] + show.AS_A_DRONE[:3] if a.test else None)
        if a.keep:
            pickle.dump(kept, open(a.keep, "wb"))
    draw(kept, os.path.join(HERE, "test.mp4" if a.test else "end.mp4" if a.start else "show.mp4"), not a.test and not a.start, round(a.start * FPS))

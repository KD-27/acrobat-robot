"""Drive, fly and climb yourself, or watch it do its routine.

    python sim/play.py           you steer
    python sim/play.py --show    it performs by itself. Press an arrow key to take over
    python sim/play.py --course  the obstacle course. Add --show to watch it run the course by itself
"""
import argparse
import copy
import ctypes
import math
import multiprocessing
import random
import time
from types import SimpleNamespace

import body  # first: it picks the graphics chip

import cv2
import mujoco
import numpy as np

import build_scene as S
import course
import pilot
from show import Show

NAME, SIZE = "Acrobat Robot", (1280, 720)
KEYS = {"SPACE": 32, "ESC": 27, **{k: ord(k) for k in "BCFGHJKLMNOPQRTVXYZ12"}}
MOVES = {"drive": {"SPACE": "takeoff", "J": "jump", "F": "flip", "B": "backflip", "L": "leap", "V": "flip leap", "T": "boost", "1": "spin", "2": "dance"},
         "fly": {"SPACE": "drive", "F": "flip", "B": "backflip", "Z": "roll left", "X": "roll right", "V": "double flip", "Y": "corkscrew", "L": "loop",
                 "N": "dive", "M": "flip to wheels", "G": "climb", "O": "platform", "H": "home"},
         "climb": {"SPACE": "let go", "B": "backflip", "1": "wave"}, "off": {"SPACE": "takeoff"}}
HELP = {"off": ("SPACE take off", ""),
        "drive": ("ARROWS drive and turn   |   SPACE jump up and fly   T jet drive   L leap", "J jump   F B flips   V flip leap   1 spin   2 dance"),
        "fly": ("ARROWS move   W S up, down   A D turn   |   SPACE land on wheels   M backflip onto wheels   G climb the ladder   O platform",
                "F B flips   Z X rolls   V double flip   Y corkscrew   L loop   N dive   H home"),
        "climb": ("UP DOWN climb   |   B backflip off   SPACE let go and fly   1 wave", "")}


class Keyboard:
    """Which keys are down now, and which were just pressed. Only counts while our window is in front."""

    def __init__(self):
        self.user = ctypes.windll.user32
        self.window, self.before = None, set()

    def read(self):
        self.window = self.window or self.user.FindWindowW(None, NAME)
        if not self.window or self.user.GetForegroundWindow() != self.window:
            self.before = set(KEYS)                         # a key held while switching windows does not count
            return np.zeros(4), set()
        down = lambda k: bool(self.user.GetAsyncKeyState(k) & 0x8000)
        now = {n for n, k in KEYS.items() if down(k)}
        new, self.before = now - self.before, now
        return np.array([down(38) - down(40), down(37) - down(39), down(87) - down(83), down(65) - down(68)], float), new


class Life:
    """Runs the robot at real speed in a program of its own, so slow drawing never turns into slow motion."""

    def __init__(self, window, stick, auto, on_course):
        if on_course:
            course.use()
        self.on_course = on_course
        self.r, self.window, self.keys = body.Robot(), window, stick
        self.late = 0.0
        self.restart(auto)

    def restart(self, auto):
        self.r.reset()
        self.p = pilot.Pilot(self.r)
        self.track = course.Course(self.p) if self.on_course else None
        self.show, self.push = (self.track or Show(self.p)) if auto else None, 0.0

    def look(self):
        """What the window needs for one picture."""
        r, p = self.r, self.p
        return SimpleNamespace(q=r.d.qpos.copy(), mode=p.mode, note=p.note, goal_h=p.goal_h, on_ladder=hasattr(p, "at_rung"), at=r.p.copy(), v=float(np.linalg.norm(r.vel)),
                               heading=r.heading, speed=r.speed, claws=tuple(r.claw_load), thrust=r.thrust.copy(), show=self.show is not None, late=self.late,
                               moving=(r.d.mocap_pos.copy(), r.d.mocap_quat.copy()))

    def live(self):
        self.window.send(self.look())
        self.window.recv()                                      # wait until the window is open
        due, n = time.perf_counter(), 0
        while True:
            stick = np.array(self.keys[:])
            if self.show and (stick.any() or self.show.done):
                self.show = None
                self.p.stick[:] = 0
            if self.show:
                self.show.tick()
            else:
                if self.track:
                    self.track.move()
                self.p.stick += np.clip(stick - self.p.stick, -4 * TICK, 4 * TICK)     # a key is all or nothing, so ease the stick over
            self.p.tick()
            self.push -= TICK
            if self.push <= 0:
                self.r.shove[:] = 0
            due, n = due + TICK, n + 1
            if n % 6 == 0:
                while self.window.poll():
                    k = self.window.recv()
                    if k == "Q":
                        return
                    self.press(k)
                self.window.send(self.look())
                wait = due - time.perf_counter()
                if wait > .001:
                    time.sleep(wait)
                elif wait < -.1:                                # the laptop cannot keep up: slow down rather than jump ahead
                    self.late, due = self.late - wait, time.perf_counter()

    def press(self, k):
        """What each key does."""
        p = self.p
        if k in ("R", "P"):
            self.restart(k == "P")
        elif self.show:
            return
        elif k in MOVES.get(p.mode, ()):
            p.ask("long boost" if k == "T" and self.on_course and p.mode == "drive" else MOVES[p.mode][k])
        elif k == "K":
            a = random.uniform(0, 2 * math.pi)
            self.r.shove[:] = 14 * math.cos(a), 14 * math.sin(a), 0     # 14 N for a tenth of a second
            self.push = .10
            p.say("Shoved!")


def live(*a):
    try:
        Life(*a).live()
    except (EOFError, BrokenPipeError, KeyboardInterrupt):      # the window was closed
        pass


class Eye:
    """The camera and the text."""

    def __init__(self, robot):
        self.m, self.blades, self.angle = copy.deepcopy(robot.m), robot.blades, np.zeros(4)
        self.flat = robot.flat        # its own copy, so that drawing never disturbs the physics
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)                       # also points the lights
        self.blur = self.m.material("blur").id
        self.m.vis.map.shadowclip = .2                          # shadows only near the robot: over a wider area the floor gets speckled
        self.art = mujoco.Renderer(self.m, SIZE[1], SIZE[0])
        self.art.scene.flags[mujoco.mjtRndFlag.mjRND_HAZE] = True
        self.look = mujoco.MjvOption()
        self.look.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        self.cam, self.at, self.side = mujoco.MjvCamera(), None, 0

    def pose(self, now, dt):
        """Puts the drawn robot where the real one is, and turns the propellers."""
        self.d.qpos[:] = now.q
        self.d.mocap_pos[:], self.d.mocap_quat[:] = now.moving
        if self.m.nmocap:
            course.colour(self.m, now.at[0], now.at[0] < 1)
        self.angle += np.array(S.SPIN) * np.sqrt(np.maximum(0, now.thrust)) * 23 * dt
        for a, g, q in zip(self.angle, self.blades, self.flat):
            mujoco.mju_mulQuat(self.m.geom_quat[g], np.array([math.cos(a / 2), 0, 0, math.sin(a / 2)]), q)
        self.m.mat_rgba[self.blur][3] = .28 * min(1, now.thrust.mean() / 5)
        mujoco.mj_kinematics(self.m, self.d)

    def aim(self, now, dt):
        way = math.degrees(now.heading if now.mode == "drive" else now.goal_h)
        far, az, el = {"drive": (2.3, way + 30, -12), "climb": (2.3, 52, -3), "trick": (3.6, way + 60, -5), "fly": (2.7, way + 14, -14), "off": (2.2, way + 35, -18)}.get(now.mode, (2.7, way + 50, -9))
        if now.on_ladder and now.mode == "busy" and now.note in ("Climbing", "Hello!", "Got it!"):
            far, az, el = 2.3, 52, -3
        far, az = far * (1, 1.7, .75)[self.side], az + (0, 0, 60)[self.side]
        spot, new = now.at + (0, 0, .04), np.array([far, az, el])
        if self.at is None:
            self.at, self.view = spot, new
        self.at = self.at + (1 - math.exp(-dt * 11)) * (spot - self.at)
        new[1] = self.view[1] + (new[1] - self.view[1] + 180) % 360 - 180
        self.view = self.view + (1 - np.exp(-dt * np.array([2.5, 1.8, 2.5]))) * (new - self.view)
        self.cam.lookat[:] = self.at
        self.cam.distance, self.cam.azimuth, self.cam.elevation = self.view
        self.d.light_xpos[0] = now.at + (-.9, -.8, 3.0)             # keeps the shadow sharp near the robot

    def picture(self, now, dt):
        self.pose(now, dt)
        self.aim(now, dt)
        self.art.update_scene(self.d, self.cam, self.look)
        img = cv2.cvtColor(self.art.render(), cv2.COLOR_RGB2BGR)
        text(img, now.note, 70, 1.4, 2)
        text(img, {"climb": f"{now.claws[0]:.0f} N and {now.claws[1]:.0f} N on the claws", "drive": f"{now.speed:+.1f} m/s"}.get(now.mode, f"{now.v:.1f} m/s   {now.at[2]:.1f} m high"), 108, .75, 1)
        one, two = HELP.get(now.mode, ("", ""))
        if now.show:
            text(img, "It is moving by itself. Press an arrow key to take over", SIZE[1] - 24, .5, 1)
        else:
            text(img, one, SIZE[1] - 76, .5, 1)
            text(img, two, SIZE[1] - 50, .5, 1)
            text(img, "K shove   C camera   R restart   P watch the show   Q quit", SIZE[1] - 24, .5, 1)
        return img


def text(img, words, y, size, thick):
    for colour, off in (((25, 25, 25), 2), ((255, 255, 255), 0)):
        cv2.putText(img, words, (36 + off, y + off), cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def run(auto=False, seconds=None, on_course=False, fps=30):
    if on_course:
        course.use()
    robot, far_end = multiprocessing.Pipe()
    stick, keys, eye = multiprocessing.Array("d", 4), Keyboard(), Eye(body.Robot())
    life = multiprocessing.Process(target=live, args=(far_end, stick, auto, on_course), daemon=True)
    life.start()
    far_end.close()
    now = robot.recv()
    cv2.namedWindow(NAME, cv2.WINDOW_AUTOSIZE)
    cv2.imshow(NAME, eye.picture(now, 1))
    cv2.waitKey(1)
    robot.send("begin")
    begun = last = due = time.perf_counter()
    drawn = 0
    while seconds is None or time.perf_counter() - begun < seconds:
        stick[:], new = keys.read()
        if new & {"Q", "ESC"}:
            break
        try:
            for k in new:
                if k == "C":
                    eye.side = (eye.side + 1) % 3
                else:
                    eye.at = None if k in ("R", "P") else eye.at
                    robot.send(k)
            while robot.poll():
                now = robot.recv()
        except (EOFError, OSError):
            print("The robot's program stopped. The message above says why")
            break
        t = time.perf_counter()
        img, last = eye.picture(now, min(.1, t - last)), t
        cv2.imshow(NAME, img)
        drawn += 1
        cv2.waitKey(1)
        if cv2.getWindowProperty(NAME, cv2.WND_PROP_VISIBLE) < 1:
            break
        due = max(due + 1 / fps, time.perf_counter() - 1 / fps)
        time.sleep(max(0, due - time.perf_counter()))
    took = time.perf_counter() - begun
    cv2.destroyAllWindows()
    if life.is_alive():
        robot.send("Q")
    life.join(2)
    print(f"{drawn / took:.0f} pictures a second. The robot ran at {100 * (1 - now.late / took):.0f}% of real speed")


TICK = pilot.TICK
if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--show", action="store_true")
    a.add_argument("--course", action="store_true")
    a.add_argument("--seconds", type=float)
    a = a.parse_args()
    run(a.show, a.seconds, a.course)

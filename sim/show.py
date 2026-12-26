"""The routine it performs by itself, with nobody steering.
Each line: a move, then how long to hold the stick (or until when), and where the stick is."""
import math

import build_scene as S
from pilot import BAD, TICK

REST = (0, 0, 0, 0)
AHEAD, BACK, LEFT, UP, DOWN = (1, 0, 0, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, -1, 0)
at_edge = lambda p: p.r.p[0] > S.BLOCKS["near"][1] - 1.0
turned = lambda p: p.r.heading > math.radians(80)

ON_WHEELS = [(None, .5, REST), (None, .7, AHEAD), (None, 1.2, BACK), (None, 1.0, REST), ("spin", .2, REST), ("dance", .2, REST), ("jump", .6, REST),
             ("backflip", .8, REST), ("flip", .8, REST)]
AS_A_DRONE = [("takeoff", .2, REST), ("home", .1, REST), ("flip", .1, REST), ("backflip", .1, REST), ("roll left", .1, REST), ("roll right", .1, REST),
              ("corkscrew", .1, REST), ("home", .1, REST), ("double flip", .1, REST), ("home", .1, REST), ("loop", .1, REST), ("home", .1, REST), ("dive", .1, REST)]
AS_A_CLIMBER = [("climb", .6, REST), ("wave", .3, REST), (None, 7, UP), (None, 2.5, DOWN), (None, 5, UP), ("backflip", .2, REST)]
MIXES = [("platform", .5, REST), (None, at_edge, AHEAD), ("flip leap", .8, REST), ("takeoff", .1, REST), ("platform", .5, REST), (None, at_edge, AHEAD), ("leap", .8, REST),
         ("takeoff", .1, REST), ("home", .1, REST), ("flip to wheels", .8, REST), (None, turned, LEFT), (None, .5, REST), ("boost", 2.0, REST),
         ("takeoff", .1, REST), ("corkscrew", .1, REST), ("flip to wheels", .8, REST), ("backflip", 1.0, REST)]
ROUTINE = ON_WHEELS + AS_A_DRONE + AS_A_CLIMBER + MIXES
READY = ("fly", "drive", "climb", "off")


class Show:
    def __init__(self, pilot, routine=None):
        self.p, self.routine = pilot, routine or ROUTINE
        self.at, self.held, self.started, self.done, self.failed = 0, 0.0, False, False, ""

    def tick(self):
        """Call before every pilot tick."""
        p = self.p
        if self.done:
            return
        if p.note in BAD or self.at >= len(self.routine):
            self.failed, self.done = p.note if p.note in BAD else "", True
            p.stick[:] = 0
            return
        what, hold, stick = self.routine[self.at]
        if not self.started:
            if p.mode not in READY:
                return
            p.stick[:] = 0
            if what and not p.ask(what):
                self.failed, self.done = f"'{what}' was refused", True
                return
            self.started, self.held, self.wait = True, 0.0, 5
            return
        self.wait -= 1
        self.held += TICK
        if self.wait > 0:
            return
        climbing = p.mode == "busy" and p.note == "Climbing"            # between two rungs the stick stays where it is
        if p.mode not in READY and not climbing:
            self.held = 0.0
            return
        p.stick[:] = stick
        if (hold(p) or self.held > 8) if callable(hold) else self.held > hold:
            p.stick[:] = 0
            if p.mode in READY:
                self.at, self.started = self.at + 1, False

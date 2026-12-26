"""The sound of the film: our own synth music in time with the cuts, and the robot, from its real propeller and wheel speeds.

    python media/blender/sound.py OUT.wav
"""
import json
import os
import sys

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, fftconvolve, sosfilt

import shots

HERE = os.path.dirname(os.path.abspath(__file__))
R, BEAT, START = 44100, .5, 5.0                     # samples a second, seconds a beat, when the beat comes in
rng = np.random.default_rng(1)
run = dict(np.load(os.path.join(HERE, "run.npz")))
with open(os.path.join(HERE, "course.json")) as f:
    film = shots.film(run, json.load(f))
when, at, begin = [], {}, 0                         # the simulator's time in every picture, and when each shot starts
for s in film:
    at[s.name] = begin / 30
    when += [s.time(n) for n in range(s.n)]
    begin += s.n
SIM, LONG = np.array(when), begin / 30
N = int(LONG * R)
T = np.arange(N) / R
JET, DOOR, FLY, OFF, PODIUM, DANCE = (at[k] for k in ("jet drive, launch", "the door", "take-off", "backflip off the ladder", "onto the podium", "dance"))


def low(x, f, order=2):
    return sosfilt(butter(order, f, fs=R, output="sos"), x, axis=0)


def high(x, f, order=2):
    return sosfilt(butter(order, f, "high", fs=R, output="sos"), x, axis=0)


def band(x, a, b):
    return sosfilt(butter(2, (a, b), "band", fs=R, output="sos"), x, axis=0)


def add(track, t, sound, level=1.0, pan=0.0):
    i = int(round(t * R))
    if i < 0 or i >= N:
        return
    sound = sound[:N - i]
    track[i:i + len(sound), 0] += sound * level * np.sqrt((1 - pan) / 2)
    track[i:i + len(sound), 1] += sound * level * np.sqrt((1 + pan) / 2)


def level(*points):
    """A volume that runs through (time, volume) points"""
    return np.interp(T, *zip(*points))[:, None]


def hz(note):
    return 440 * 2 ** ((note - 69) / 12)


def saw(f, long, phase=0.0):
    """A sawtooth out of sines, so nothing rings too high"""
    t = np.arange(int(long * R)) / R
    return sum(np.sin(2 * np.pi * f * k * t + phase * k) / k for k in range(1, int(min(24, 9000 / f)) + 1)) * .6


def fade(x, a, r):
    e = np.ones(len(x))
    a, r = max(1, int(a * R)), max(1, int(r * R))
    e[:a] = np.linspace(0, 1, a)
    e[-r:] *= np.linspace(1, 0, r) ** 1.5
    return x * e


def ping(long, rate):
    return np.exp(-np.arange(int(long * R)) / R * rate)


# ---- the instruments
t = np.arange(int(.32 * R)) / R
KICK = np.sin(2 * np.pi * (48 * t + 5.2 * (1 - np.exp(-t * 32)))) * np.exp(-t * 11)
t = np.arange(int(.26 * R)) / R
SNARE = band(rng.normal(size=len(t)), 900, 7000) * np.exp(-t * 19) * .8 + np.sin(2 * np.pi * 190 * t) * np.exp(-t * 28) * .5
HAT = high(rng.normal(size=int(.07 * R)), 7500) * ping(.07, 65)
CRASH = high(rng.normal(size=int(2.4 * R)), 3500) * ping(2.4, 2.4)
t = np.arange(int(2.2 * R)) / R
BOOM = np.sin(2 * np.pi * (34 * t + 3.2 * (1 - np.exp(-t * 9)))) * np.exp(-t * 2.4)
t = np.arange(int(.22 * R)) / R
THUD = np.sin(2 * np.pi * (62 * t + 1.1 * (1 - np.exp(-t * 40)))) * np.exp(-t * 20) + low(rng.normal(size=len(t)), 900) * np.exp(-t * 45) * .7
CHORDS = [(57, 60, 64, 71), (53, 57, 60, 67), (60, 64, 67, 71), (55, 59, 62, 69)]              # A minor, F, C, G, each with one extra note
BASS = [33, 29, 36, 31]


def rise(long):
    """Noise that climbs up to a hit"""
    x, n = rng.normal(size=int(long * R)), 24
    out, edge = np.zeros(len(x)), np.linspace(0, len(x), n + 1).astype(int)
    for i in range(n):
        f = 300 * 22 ** (i / n)
        a, b = max(0, edge[i] - 800), edge[i + 1]
        part = band(x[a:b], f, f * 1.8)
        w = np.ones(b - a)
        if i:
            w[:800] = np.linspace(0, 1, 800)
            out[a:a + 800] *= np.linspace(1, 0, 800)
        out[a:b] += part * w
    return out * np.linspace(0, 1, len(x)) ** 2.2


def bars():
    """Every bar of the music: start, seconds a beat, number, and how many quarter beats. Each part starts on its cut, so the beat always hits it"""
    yield from ((t0, BEAT, i, 16) for i, t0 in ((3, -1.0), (0, 1.0), (3, 3.0)))
    parts = [START, JET, FLY, OFF, DANCE, DANCE + 5.0]
    for a, b in zip(parts, parts[1:]):
        beats = round((b - a) / BEAT)
        beat = (b - a) / beats                       # within 2% of the usual tempo
        for i in range(0, beats, 4):
            yield a + i * beat, beat, i // 4, 4 * min(4, beats - i)


def music():
    pads, arp, bass, drums, hits = (np.zeros((N, 2)) for _ in range(5))
    duck = np.ones(N)                                # everything makes room for the kick
    for t0, beat, bar, steps in bars():
        c = CHORDS[bar % 4]
        for i, note in enumerate(c):
            for side in (-1, 1):
                add(pads, max(0, t0), fade(saw(hz(note) * (1 + side * .0035), steps * beat / 4 + .3, rng.uniform(0, 6)), .1, .3), .10, side * .8)
        full = t0 >= JET - .1
        for k in range(steps):
            tk = t0 + k * beat / 4
            quiet = DOOR - .1 <= tk < FLY - .1 or at["grabbing the ladder"] <= tk < OFF - .1            # the slow motion, and the calm climb
            if tk < 1.0:
                continue
            note = c[(0, 2, 1, 3, 2, 1, 3, 2)[k % 8]] + (24 if full and k % 8 in (3, 6) else 12)
            add(arp, tk, fade(saw(hz(note), .17, 0), .003, .13), .16, .55 * (-1) ** k)
            if tk < START - .1:
                continue
            if k % 2 == 0 and not (quiet and k % 8):
                f = hz(BASS[bar % 4] + (12 if k % 8 == 6 else 0))
                add(bass, tk, fade(saw(f, .23), .004, .06) + fade(np.sin(2 * np.pi * f * np.arange(int(.23 * R)) / R), .004, .06), .42)
            if k % 4 == 0 and not (quiet and k):
                add(drums, tk, KICK, .95)
                i = int(tk * R)
                m = min(N - i, int(.24 * R))
                duck[i:i + m] = np.minimum(duck[i:i + m], np.linspace(.35, 1, int(.24 * R))[:m])
            if k % 8 == 4 and not quiet:
                add(drums, tk, SNARE, .5)
            if k % 4 == 2 or full and not quiet and k % 2:
                add(drums, tk, HAT, .20 if k % 4 == 2 else .09, .3)
    for t0, size in ((START, 1), (JET, 1), (FLY, .7), (OFF, 1), (at["corkscrew, behind"], .6), (at["loop"], .6), (DANCE, .9), (DANCE + 5.0, 1.1)):
        add(hits, t0, BOOM, .7 * size)
        add(hits, t0, CRASH, .22 * size)
    for t0, long in ((START, 3.0), (JET, 1.8), (FLY, 1.6), (OFF, 2.0), (DANCE, 1.5)):
        add(hits, t0 - long, rise(long), .30)
    end = DANCE + 5.0
    for i, note in enumerate((45, 57, 60, 64, 69)):                         # the last chord rings out
        add(pads, end, fade(saw(hz(note), LONG - end, i), .005, LONG - end - .1), .16, (i - 2) * .3)
    # the pads open up towards the jet drive, and close in the slow motion
    soft, bright = low(pads, 700), low(pads, 3200)
    open_ = level((0, 0), (START, .5), (START + .1, .25), (JET, .9), (DOOR - .1, .9), (DOOR + .2, .05), (FLY, .6), (OFF - 2, .3), (OFF, 1), (LONG, 1))
    d = duck[:, None]
    body = (soft * (1 - open_) + bright * open_) * d * .9
    body += low(arp, 4200) * d * level((0, 0), (1, .1), (START, .6), (JET, .85), (DOOR, .8), (DOOR + .1, .3), (FLY, .7), (OFF, .9), (LONG, .9)) * .8
    n = int(1.8 * R)
    room = high(rng.normal(size=(n, 2)), 250) * np.exp(-np.arange(n) / R * 3.6)[:, None]
    room /= np.sqrt((room ** 2).sum(0))
    wet = np.stack([fftconvolve(body[:, i] + .4 * hits[:, i], room[:, i])[:N] for i in (0, 1)], 1)
    return body + .35 * wet + low(bass, 1100) * d * .55 + drums * .62 + hits


def robot():
    """Four propellers with two blades each, the wheels, the air rushing past, and every landing. Slow motion sounds slow too"""
    tick = run["t"]
    pic = np.arange(len(SIM)) / 30
    pace = np.gradient(SIM) * 30
    for s in range(1, len(SIM)):                     # a cut is a jump in time, not a high speed
        if SIM[s] - SIM[s - 1] > .3 or SIM[s] < SIM[s - 1]:
            pace[s - 1], pace[s] = pace[max(0, s - 2)], pace[min(len(SIM) - 1, s + 1)]
    out = np.zeros((N, 2))
    here = lambda y: np.interp(T, pic, np.interp(SIM, tick, y))
    slow = np.interp(T, pic, np.clip(pace, .05, 1.6))
    for i in range(4):
        push = np.maximum(0, here(run["thrust"][:, i]))
        spin = 230 * np.sqrt(push) * slow            # rad/s, the same as in record.py
        loud = np.clip(push / 16, 0, 1.4) ** .7
        turn = np.cumsum(2 * spin) / R               # two blades pass in every turn
        tone = sum(np.sin(k * turn + i) / k ** 1.1 for k in range(1, 7))
        air = low(high(rng.normal(size=N), 500), 3800) * (1 + .5 * np.sin(turn))
        pan = (-.5, .5, -.4, .4)[i]
        mono = (tone * .05 + air * .055) * loud
        out += np.stack([mono * np.sqrt((1 - pan) / 2), mono * np.sqrt((1 + pan) / 2)], 1)
    rush = np.clip(here(np.linalg.norm(run["vel"], axis=1)) / 7, 0, 1.3) ** 2
    out += band(rng.normal(size=(N, 2)), 250, 1600) * (rush * np.sqrt(np.clip(slow, 0, 1)))[:, None] * .16
    down = run["weight"] > 5                         # its wheels carry something
    floor = low(here(down.astype(float)), 20)
    v = here(run["speed"]) * slow
    whine = np.sin(np.cumsum(2 * np.pi * (60 + 95 * v)) / R)
    out += (whine * floor * np.clip(v / 3, 0, 1) * .035)[:, None]
    # landings: nothing on the wheels for a while, and then its weight
    for j in np.flatnonzero(down[1:] & ~down[:-1]) + 1:
        if down[max(0, j - 40):j].any():
            continue
        fall = max(0, -run["vel"][max(0, j - 12):j + 1, 2].min())
        for k in range(1, len(SIM)):
            if SIM[k - 1] < tick[j] <= SIM[k] < SIM[k - 1] + .2 and fall > .3:
                add(out, k / 30, THUD, min(1.0, fall / 3) * .8)
                print(f"landing at {k / 30:.2f} s, {fall:.1f} m/s")
    return low(out, 9000)


if __name__ == "__main__":
    a, b = music(), robot()
    rms = lambda x: np.sqrt((x ** 2).mean())
    mix = a / rms(a) * .16 + b / rms(b) * .062
    mix = high(mix, 28)
    mix *= level((0, 0), (.6, 1), (LONG - 1.0, 1), (LONG, 0))
    mix = np.tanh(mix * 1.15) / np.tanh(1.15)
    mix *= .78 / np.abs(mix).max()
    wavfile.write(sys.argv[1], R, (mix * 32767).astype(np.int16))
    print(f"{LONG:.2f} s of sound, robot against music {20 * np.log10(.062 / .16):.0f} dB")

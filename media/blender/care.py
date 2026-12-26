"""Looks after the laptop during a long render: before every picture it checks heat, memory, processor and power.

The processor's own temperature cannot be read on this laptop without administrator rights. The graphics chip shares its
cooler, so its temperature stands for both. Everything is written to care.csv.
"""
import ctypes
import os
import subprocess
import time

HOT, COOL = 76, 68                      # degrees: rest at the first, go on at the second
FREE = 2.5                              # GB of memory that must stay free for everything else
REST = 1.0                              # s, after every picture
FRESH = 150                             # pictures, then Blender starts again with clean memory
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "care.csv")
last = [0, 0]


class Memory(ctypes.Structure):
    _fields_ = [("size", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(k, ctypes.c_ulonglong) for k in ("total", "free", "b", "c", "d", "e", "f")]


class Power(ctypes.Structure):
    _fields_ = [(k, ctypes.c_ubyte) for k in ("plugged", "flag", "percent", "saver")] + [("left", ctypes.c_ulong), ("full", ctypes.c_ulong)]


def state():
    """Temperature (degrees), free memory (GB), processor load since the last look (%), plugged in"""
    try:
        t = int(subprocess.run(["nvidia-smi", "--query-gpu=temperature.gpu", "--format=csv,noheader"], capture_output=True, text=True, timeout=20, creationflags=0x08000000).stdout)
    except (ValueError, OSError, subprocess.SubprocessError):
        t = -1
    m = Memory(size=ctypes.sizeof(Memory))
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
    p = Power()
    ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(p))
    idle, kernel, user = (ctypes.c_ulonglong() for _ in range(3))
    ctypes.windll.kernel32.GetSystemTimes(*map(ctypes.byref, (idle, kernel, user)))
    now = idle.value, kernel.value + user.value
    load = 100 * (1 - (now[0] - last[0]) / max(1, now[1] - last[1]))
    last[:] = now
    return t, m.free / 2 ** 30, load, p.plugged == 1


def note(picture, s, what):
    with open(LOG, "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')},{picture},{s[0]},{s[1]:.1f},{s[2]:.0f},{'mains' if s[3] else 'battery'},{what}\n")


def ready(picture, drawn):
    """Waits until it is fine to draw the next picture. False: stop, and start again with clean memory."""
    if drawn:
        time.sleep(REST)
    s = state()
    if drawn >= FRESH or drawn and s[1] < FREE:
        note(picture, s, "fresh start")
        return False
    why = "too warm" if s[0] >= HOT else "no temperature" if s[0] < 0 else "on battery" if not s[3] else "little memory" if s[1] < FREE else ""
    note(picture, s, why)
    begun = time.time()
    while why:
        time.sleep(10)
        s = state()
        if 0 <= s[0] <= COOL and s[3] and s[1] >= FREE:
            note(picture, s, f"rested {time.time() - begun:.0f} s")
            why = ""
        elif time.time() - begun > 1800:
            note(picture, s, "still " + why)
            return False
    return True

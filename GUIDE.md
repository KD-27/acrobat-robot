# Guide

How to run the robot on your own computer. Tested on Windows 11 with Python 3.14. The keys need Windows.

## 1. Get ready

In PowerShell, inside this folder:

```powershell
pip install -r requirements.txt
```

## 2. Play

```powershell
python sim\play.py
```

Press **P** to watch the whole show, about three minutes. An arrow key takes over at any moment.

| Where it is | Key | What it does |
|---|---|---|
| Anywhere | K, C, R, Q | Shove it, change the camera, restart, quit |
| On its wheels | Arrows | Drive and turn |
| | W, S | Stand tall, duck |
| | Space | Jump up, fold into a box and fly |
| | J, F, B | Jump, front flip, backflip |
| | T | Jet drive: the propellers push it along |
| | L, V | Long leap, front flip leap |
| | 1, 2 | Spin, dance |
| Flying | Arrows, W and S, A and D | Move, up and down, turn |
| | Space | Land on its wheels |
| | F, B, V | Front flip, backflip, double flip |
| | Z, X, Y | Roll left, roll right, corkscrew |
| | L, N | Loop, dive |
| | M | Backflip straight onto its wheels |
| | G | Go and grab the ladder |
| | O, H | Land on the blue platform, fly home |
| On the ladder | Up, Down | Climb |
| | 1 | Wave |
| | B, Space | Backflip off, or just let go and fly |

### The obstacle course

```powershell
python sim\play.py --course --show
```

It runs the course by itself. Press an arrow key to take over, or leave out `--show` to try the whole course yourself. Here T is a long jet drive of about five seconds. The door starts to close with it, and the arm starts to turn with your double flip.

### Good mixes to try

- **Space, G, hold Up, B, M:** jump into flight, grab the ladder, climb, backflip off, and flip onto its wheels.
- **O, drive at the gap, V:** a front flip over the 3 m gap between the platforms.
- **T, then Space:** jet drive, then take off.

| | |
|---|---|
| ![Jumping off its wheels into flight](media/takeoff.webp) | ![Climbing the ladder](media/ladder.webp) |
| ![Front flip over the gap](media/gap.webp) | ![Jet drive](media/jet.webp) |

## 3. Test it

| Command | What it does |
|---|---|
| `python sim\checks.py` | Every test, 20 random tries each |
| `python sim\checks.py climb leap` | Only the tests you name |
| `python sim\checks.py climb --show 5` | One try, step by step |
| `python media\film_course.py` | Films the obstacle course again. Takes about 10 minutes |
| `python media\film.py` | Films the whole show again. Takes about 10 minutes |
| `python sim\motion.py` | How hard and fast every motor works during the show |

## 4. Make the Blender film again

Needs Blender 5.3. Rendering took about 6 hours on a small laptop graphics chip. It rests when the chip gets hot or memory runs low, and carries on where it was after a stop.

```powershell
python media\blender\record.py
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b -P media\blender\film.py -- C:\film --size 1920 1080 --samples 24 --gentle
```

With `--gentle`, Blender stops after every 150 pictures to start fresh. Run the second command again until `C:\film` holds all 2,766 pictures. Then join them and make the sound:

```powershell
python media\blender\join.py C:\film film.mp4
python media\blender\sound.py film.wav
```

The film has no sound until you add `film.wav` with a video program.

On a laptop with an extra NVIDIA chip, type `$env:SHIM_MCCOMPAT = '0x800000001'` first, so that Blender uses that chip.

## 5. Change something

Sizes and motor limits are in `design.py`. After a change, build the robot again in FreeCAD, because the simulator takes its shapes and weights from there. Then run the tests:

```powershell
freecadcmd cad\robot.py
python sim\checks.py
```

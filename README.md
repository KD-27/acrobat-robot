# Acrobat Robot

A robot shaped like a person without a head, with two wheeled legs, a drone on its back and two small claws. It drives, jumps and flips, folds into a box and flies acrobatics, and climbs a ladder. Then it mixes all three: it jumps off its wheels into flight, uses its propellers to speed up its driving, and backflips off the ladder.

> [!WARNING]
> **Simulation project.** Everything here is designed and tested in simulation. Nothing has been built.

![Jet drive under a closing door, at 23 km/h](media/film_jet.webp)

| | |
|---|---|
| ![Front flip over a wall](media/film_flip.webp) | ![Backflip off the ladder](media/film_ladder.webp) |

![Corkscrew through three rings](media/film_corkscrew.webp)

These pictures are from the film, drawn in Blender. Every movement of the robot comes from the simulation; the city, lights and effects are decoration.

**What the simulation shows**

- **Obstacle course:** 50 of 50 robots finished all 14 obstacles without touching one, in about 2 minutes. Each had its own weight, motor strength and wind
- **Whole routine:** 50 of 50 robots did every move in one go, for more than 3 minutes
- **Jet drive:** 23 km/h for about 5 seconds, more than twice as fast as its wheels can go
- **Climbing:** with its arms alone and the propellers off. The claws are never glued to the ladder
- **You can take over:** it obeyed 50 of 50 times, at any moment of the routine

![The robot in FreeCAD: standing from both sides, and folded into a box](cad/robot.png)

- [**Run it yourself**](GUIDE.md)
- [Specification](SPEC.md)
- [Roadmap and progress](ROADMAP.md)

| Version | What it does | Video |
|---|---|---|
| [v1.0](https://github.com/KD-27/acrobat-robot/releases/tag/v1.0) | Drives, flies and climbs, runs the obstacle course by itself, or lets you steer | The film with sound, 92 seconds, on the release page |

| Folder | Contents |
|---|---|
| [`cad/`](cad/README.md) | FreeCAD robot design |
| [`sim/`](sim/README.md) | MuJoCo simulation, robot control, tests and results |
| `media/` | Pictures and the video scripts. The Blender film is in `media/blender/` |

[`design.py`](design.py) holds every dimension and motor limit. The weights come from the FreeCAD model.

Code is under the [MIT licence](LICENSE). Hardware is under [CERN-OHL-P-2.0](cad/LICENSE).

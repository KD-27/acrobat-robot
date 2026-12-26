# Roadmap and progress

We work through the milestones in order, without fixed deadlines. This page records when each one really started and finished.

- **What each milestone needs:** [SPEC.md](SPEC.md#milestones)
- **Tasks:** [open issues](https://github.com/KD-27/acrobat-robot/issues), grouped by [milestone](https://github.com/KD-27/acrobat-robot/milestones)

| # | Milestone | Status | Started | Finished |
|---|---|---|---|---|
| 0 | Specs agreed | Done | 2026-12-25 | 2026-12-25 |
| 1 | Rough playable version | Done | 2026-12-25 | 2026-12-25 |
| 2 | On its wheels | Done | 2026-12-25 | 2026-12-25 |
| 3 | As a drone | Done | 2026-12-25 | 2026-12-25 |
| 4 | As a climber | Done | 2026-12-25 | 2026-12-25 |
| 5 | Mixes | Done | 2026-12-25 | 2026-12-25 |
| 6 | Full routine | Done | 2026-12-25 | 2026-12-25 |
| 7 | Robot in FreeCAD | Done | 2026-12-25 | 2026-12-25 |
| 8 | Version 1 release | Done | 2026-12-25 | 2026-12-25 |
| 9 | Blender film | Done | 2026-12-25 | 2026-12-26 |

## How we work

1. Pick the next open issue in the current milestone.
2. Do the work on its own branch and open a pull request that closes the issue.
3. Check it against the issue's "Done when" line before merging.
4. When a milestone's issues are all closed, fill in its dates here and add a line to the log.

## Log

- **2026-12-25:** The first idea, a small drone with two wheels and one claw, was built and turned down. It became this robot. Climbing took the most work. At first the propellers carried most of the weight, but they swept through its own arms, so now it climbs with its arms alone and the propellers off. A ladder with side rails for the wheels made that reliable.
- **2026-12-25:** The rough version can be played, with a show of just over three minutes. All 11 tests pass 20 out of 20 random tries. Next is trying it out by hand.
- **2026-12-25:** The rough version was good enough to continue. The FreeCAD body went into the simulator, and the motors became weaker, because their strength and weight now follow real ones. That broke the jet drive, leaving the ladder and some floor flips, and all three are fixed. The jet drive dropped from 9 to 7 m/s.
- **2026-12-25:** Every test passes on 50 random robots, and the whole show works 50 out of 50 times. The demo video is recorded. The Blender film is next.
- **2026-12-25:** Filmed the obstacle course, and approved the look of the first Blender pictures. The jet drive on the course became longer: about five seconds at 23 km/h. At first 12 of 50 robots drifted into the door frame, so now it steers itself, and the course passes 50 of 50 again.
- **2026-12-26:** The Blender film was rendered overnight: 2,766 pictures in just over 6 hours. The graphics chip stayed at 72 °C or lower. It has a title, the real speed on screen, music made for it, and robot sounds from the real propeller speeds. Every milestone is finished. Put the project on GitHub with [v1.0](https://github.com/KD-27/acrobat-robot/releases/tag/v1.0).

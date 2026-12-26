# Acrobat Robot: Specification v1.0

**Status:** approved 25 December 2026. Simulation project: nothing will be built.

## Goal

A robot shaped like a person without a head. It balances and drives on two wheeled legs, flies with the drone on its back, and climbs with two small claws. It does acrobatics in all three ways and mixes them: jumping off its wheels into flight, boosting its driving with the propellers, backflipping off a ladder. It performs a full routine by itself, and you can take over at any time. Designed in FreeCAD and tested in MuJoCo, for learning and as a demo.

## Robot

Figures marked * are estimates, updated from the FreeCAD model in milestone 7.

| Item | Specification |
|---|---|
| Weight | 6.48 kg in the FreeCAD model, limit 6.5 kg |
| Height | About 70 cm standing |
| Legs | Two, like Daredevil's but smaller: hip, knee and a driven wheel 14 cm across. Thigh and shin 18 cm each |
| Leg motors | Hip 12.5 Nm*, knee 20 Nm*, wheel 1.75 Nm* |
| Drone | Four 13 inch propellers with guards, on a frame that hinges at the shoulders from flat on the back to 110° open |
| Thrust | 33 N per propeller*, about 2.1 times the robot's weight in total. The propellers turn one way only |
| Arms | Two, each 30 cm long, with a shoulder motor of 12 Nm* and an elbow motor of 5.5 Nm*. They swing forwards and backwards only |
| Claws | One small claw per arm: two hooked fingers that close round a 28 mm bar. They really carry the weight and are never glued to the bar |

Weights and motor limits are realistic, but exact parts are not chosen.

## Shapes

| Shape | When |
|---|---|
| Standing | Arms tucked in, drone flat on its back |
| Box | Flying: legs and arms folded in, lying flat, with the propellers on top |
| Climbing | Drone folded and propellers off, arms up, wheels against the ladder's rails |

![The first sketch of the idea, with simple shapes](media/concept.png)

The first sketch, before the FreeCAD design.

## Abilities

| Ability | What it does |
|---|---|
| **On its wheels** | Balances, drives, turns, spins, dances, jumps, front flips and backflips |
| **As a drone** | Flips, rolls, double flips, corkscrews, loops and dives |
| **As a climber** | Grabs a ladder out of the air, hangs with its propellers off, waves, climbs up and down hand over hand |
| **Mixes** | |
| Jump and fly | Jumps off its wheels, folds into a box in the air and flies on |
| Flip to wheels | A backflip in the air that ends standing on its wheels |
| Jet drive | Bends forwards like a skater while the propellers push it along, more than twice as fast as its wheels can |
| Long leap | Leaps over a 3 m gap with a push from the propellers, with or without a front flip |
| Off the ladder | Lets go and flies away, or throws itself into a backflip |

## The ladder

The robot climbs with its arms only. Its wheels roll up the ladder's two side rails, which stops it from twisting when it hangs from one hand. So it needs a ladder like the one in the simulator: rungs 22 cm wide and 18 cm apart, between two flat rails 11 cm wide. It cannot climb a tree, a rope or an ordinary ladder yet.

## The obstacle course

A straight track of 130 m. Every obstacle needs another ability, and none comes twice. Touching an obstacle, or going round one, counts as failing.

| # | Obstacle | What it needs |
|---|---|---|
| 1 | Four poles | Steering and leaning on two wheels |
| 2 | Bar 79 cm high | Ducking: standing, the robot is 85 cm |
| 3 | Wall 50 cm high | Front flip |
| 4 | Step 25 cm high | Jump |
| 5 | 3 m of lava | Leap with the propellers |
| 6 | Closing door, 28 m away | A long jet drive at 23 km/h: rolling is too slow |
| 7 | Slot 130 by 62 cm in a wall | Taking off and folding into a box |
| 8, 9 | Ladder | Climbing up, waving, climbing down, and a backflip off it |
| 10 | Three rings up to 7.7 m high | Corkscrew |
| 11 | Bridge 1.95 m high | Dive from 8 m, and pulling out low |
| 12 | Bar 3.1 m high | A loop round it |
| 13 | Arm that sweeps past | Double flip over it |
| 14 | Podium | Backflip straight onto its wheels, then a spin and a dance |

## Control

- **By itself:** performs the full routine with nobody steering.
- **By you:** drive, fly and climb with the keyboard, with one key for each move.
- You can switch between the two at any moment.

## Software

| Layer | Choice |
|---|---|
| Design | FreeCAD |
| Physics and 3D view | MuJoCo |
| Control | Our own Python |
| Film | Blender, only after everything else is finished |

## Milestones

Each test uses 50 random starts, with small changes to weight, balance, motor strength and floor grip.

| # | Milestone | Done when |
|---|---|---|
| 0 | Specs agreed | This document approved |
| 1 | Rough playable version | With simple shapes, you can drive, fly and climb, and do every move above. Playing it by hand decides whether it continues |
| 2 | On its wheels | Stands for 60 seconds and survives a shove in 48 of 50 tries. Every jump and flip lands in 45 of 50 |
| 3 | As a drone | Every air move ends in a steady hover in 48 of 50 tries, in gusts of 3 m/s |
| 4 | As a climber | Grabs the ladder, climbs 8 rungs up and 4 down, and leaves in 45 of 50 tries |
| 5 | Mixes | Every mix works in 45 of 50 tries |
| 6 | Full routine | The whole routine finishes in 40 of 50 tries without a reset, and you can take over at any point |
| 7 | Robot in FreeCAD | All parts modelled and not cutting into each other in any of the three shapes. Weight under 6.5 kg. Milestones 2 to 6 pass again with the real shapes and weights |
| 8 | Version 1 release | Guide and demo video recorded in MuJoCo |
| 9 | Blender film | The finished routine drawn in Blender, after milestone 8 |

### Tests that must fail

If one of these succeeds, the simulation is wrong:

- With twice the weight, it cannot jump into flight.
- With weak claws, it falls off the ladder.

## Not in version 1

Carrying things, climbing trees, ropes or ordinary ladders, stairs, cameras to find the ladder, choosing exact parts, circuit boards, and building the real robot.

## Main risks

| Risk | Plan |
|---|---|
| The propellers sweep through its own arms or legs | Every test measures that distance and fails if they touch |
| The parts weigh more than expected | Update the weight after each FreeCAD part. There is only about 5% to spare |
| The shoulder motors are too weak for climbing | Checked in milestone 7: 12 Nm is enough, and a real motor of that size exists |
| The simulation flatters the grip | Never glue the claw to the bar, and check results with finer time steps |

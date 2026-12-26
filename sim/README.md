# Simulation

The robot in the MuJoCo physics simulator, with the shapes and weights from the [FreeCAD model](../cad/README.md). Nothing moves it except its own motors, its four propellers, gravity, contact and wind. The claws are never glued to the ladder: the fingers really carry the weight.

| | |
|---|---|
| ![Front flip over a wall](../media/wall.webp) | ![Leap over 3 m of lava](../media/lava.webp) |
| ![Jet drive under a closing door](../media/door.webp) | ![Corkscrew through three rings](../media/rings.webp) |

| File | What it does |
|---|---|
| `play.py` | The window, keys and camera |
| `show.py` | The routine it performs by itself |
| `course.py` | The obstacle course: where everything stands, how it runs it, and the referee |
| `pilot.py` | Every move: driving, jumping, flying, climbing and the mixes |
| `body.py` | The body: balance, motors, propellers, arms, claws, air and wind |
| `build_scene.py` | Writes the robot and playground from `design.py` and the FreeCAD model |
| `checks.py` | Tests every ability from random starts |
| `motion.py` | Measures how hard and fast every motor works during the routine |

## How it works

- **Balancing** is Daredevil's method: 500 times a second it works out how the wheels and hips have to push to stay upright.
- **Jumping into flight:** it jumps with its legs, the drone opens on its back and catches it, then everything folds into a box while it hovers.
- **Jet drive:** the propellers push forwards while the body bends down like a skater, so the push does not lift it off the floor. The push fades at 6.6 m/s: any faster, and the wheel motors could not help it balance.
- **Long jet drive:** on the obstacle course the propellers hold that speed for about five seconds, over 42 m. It also steers itself to the middle of the track. Without steering it drifted sideways, and 12 of 50 robots touched the door frame.
- **Climbing:** the arms carry all the weight with the propellers off. One hand lets go, the other arm pulls the body up, and the free hand takes the next rung. When a grab misses, it moves its body closer and tries again.
- **Staying straight on the ladder:** both wheels stand on rails and roll along. Turning one a little faster than the other steers the robot back to the middle.
- **Slanted legs:** when one leg pushes harder than the other, it also shoves its wheel along the floor. The wheel motors cancel that. Without it, the robot slowly turned and fell over at 8 m/s.
- **Leaving the ladder:** the drone swings open to 42°, where its push goes close to the robot's balance point. Both claws open fully, then both hands pull back at the same moment, so nothing twists it.
- **In the air** it corrects leaning first and facing the wrong way second, so a spin never makes it lean the wrong way. It slows down by itself before the floor and does not fly lower than 70 cm.
- **Corkscrew:** two rolls while flying forwards. Turning about a slanted line does not work, because the robot is heavier one way than the other and starts to twist.
- **Straight corkscrews:** the push comes a little later than asked, and that threw every corkscrew sideways, by up to 1.5 m. Now the push is asked for earlier, and it holds itself straight on the way up. It stays within about half a metre.
- **The obstacle course** uses the same stick and moves as you do. A referee stops the run when any part of the robot touches an obstacle or misses one.
- **Turning while stopping:** swinging the body forwards or back while it turns also throws it sideways. It leans against that, and balance gets the wheel motors first. Before this, mashing the keys knocked it over in 9 of 100 tries.
- **Flips brake early:** a flip only speeds up and slows down as quickly as the propellers can manage. A faster plan overshot by up to 15° and sometimes ended on its chest.
- **Motors fade with speed,** like real ones: full strength up to half their top speed, then less and less.
- **Its own parts are solid:** an arm that hits its own body or legs really stops there.
- **The window** draws in one program while the robot runs in another, so a slow computer shows fewer pictures instead of slow motion.

## Results

`python sim\checks.py --tries 50` on 2026-12-25, with the FreeCAD body. Every try has its own weights, motor strengths and wind. [GitHub](https://github.com/KD-27/acrobat-robot/actions) runs the same tests after every change to the simulation. Its computers round numbers slightly differently, so a result can differ by a try or two.

| Test | Passed | Usual result |
|---|---|---|
| Stand for 60 s, shoved every 10 s | 50 of 50 | Moves 7 cm, 11 cm at most |
| Drive with keys mashed | 50 of 50 | 3.0 m/s |
| Spin and dance | 50 of 50 | |
| Jump and flips from the floor | 50 of 50 | |
| Leap over the 3 m gap | 50 of 50 | Lands 2.7 m past it |
| Hover in wind | 50 of 50 | Stays within 2.2 cm, 3.5 cm at worst |
| Seven air tricks in a row | 49 of 50 | Never lower than 1.35 m, except in the lost try |
| Tricks straight out of fast flight | 49 of 50 | Starts them at 5.3 m/s |
| Wheels to flying and back, twice | 50 of 50 | |
| Climb 8 rungs up and 4 down, backflip off | 50 of 50 | |
| The same climb, with the physics calculated twice as finely | 50 of 50 | |
| Wheels, flight, ladder, off again and back onto its wheels | 48 of 50 | 46 of 50 on GitHub |
| Mixes: flip over the gap, jet drive, corkscrew, dive, backflip onto its wheels | 49 of 50 | Jet drive 7.0 m/s |
| The whole show, without a reset | 50 of 50 | 197 s |
| The whole obstacle course, without touching anything | 50 of 50 | 131 s |
| You take over at a random moment | 50 of 50 | |
| *Must fail:* twice the weight | 0 of 5 | Gets 14 cm off the floor |
| *Must fail:* claw motors 40 times weaker | 0 of 5 | Cannot hold on |

## Limits

- It knows its own position, speed and where the ladder and platforms are. It has no camera.
- Climbing needs a ladder with flat, 11 cm wide side rails for the wheels.
- The motors are scaled from real ones, but no exact parts are chosen. The propeller motors are still an estimate. See [the motor table](../cad/README.md#motors).
- The drone hinge works harder than a real motor of its size could for long.
- A test fails if a propeller comes within 8 mm of its own body, or if anything but the wheels touches the floor during an air trick.
- Air near the floor and near the ladder is not modelled.
- The wind has gusts of up to about 3 m/s in the flying tests, and is light in the others, about 0.5 m/s.

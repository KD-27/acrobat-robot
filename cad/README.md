# 3D design

![Standing from both sides, and folded into a box in flight](robot.png)

| File | What it does |
|---|---|
| `robot.FCStd` | The whole robot, standing. Open it in FreeCAD |
| `parts.py` | Draws all 107 pieces from the sizes in [`design.py`](../design.py) |
| `robot.py` | Builds the robot, weighs it and checks it. Writes `robot.FCStd` and `export/` |
| `moving.py` | Checks that nothing collides while it moves |
| `export/` | Shapes, weights and balance points, used by the simulator |

After changing a size, build it again and run the checks (FreeCAD 26.3, no window needed):

    freecadcmd cad/robot.py
    python sim/motion.py
    freecadcmd cad/moving.py

## Checks

| Check | Result |
|---|---|
| Weight | 6.48 kg, limit 6.5 kg |
| Standing, box, climbing, drone open | No two pieces cut into each other |
| 48 very different poses from the full routine | No two pieces cut into each other |

## What the real shapes changed

- **Drone 3 cm lower on the back.** With real weights, the balance point sat 35 mm below the middle of the propellers, so the lower two ran flat out and loops failed.
- **Slimmer body, 10.4 cm instead of 15 cm.** The arms used to swing through the body. Now they pass beside it.
- **Elbows held higher when folded,** so the thighs can swing past them.

## Motors

No exact parts are chosen. Strength, weight and speed are scaled from real geared motors of about the same size:

| Joint | Strongest push | Weight | Scaled from |
|---|---|---|---|
| Knee | 20 Nm | 447 g | [Unitree GO-M8010-6](https://www.unitree.com/go1/motor): 23.7 Nm, 530 g. Speed from the [CubeMars AK70-10](https://cubemars.com/goods-1031-AK70-10.html): 480 rpm at 48 V |
| Hip, shoulder | 12.5 and 12 Nm | 325 and 312 g | [Damiao J4310](https://openelab.io/products/damiao-brushless-servo-dm-j4310): 12.5 Nm, 325 g, 450 rpm at 48 V |
| Elbow, drone hinge | 5.5 and 20 Nm | 191 and 174 g | [Robstride 05](https://www.roboticscenter.ai/store/product/robstride-05/): 5.5 Nm, 191 g, 480 rpm. The hinge has an extra 4:1 gear |
| Wheel | 1.75 Nm | 146 g | [SteadyWin GIM4305-10](https://rcdrone.top/products/steadywin-gim4305-planetary-reducer-servo-motor): 3.5 Nm, 140 g, with half the gearing. **Its speed is an estimate** |

**Still estimates:** the propeller motors (33 N and 150 g each), the finger motors, the battery, and 300 g for electronics, wires and screws.

**Known weak point:** the drone hinge has to hold about 8 Nm most of the time. The real motor is only rated for about 6 Nm without a break, so a real robot would need a latch there.

The files in this folder are under the [CERN-OHL-P-2.0 licence](LICENSE).

"""Every size, weight and motor limit of the robot (metres, kilograms, newtons, newton metres).
Robot frame, standing: x forward, y left, z up, origin midway between the hips. Figures marked * are estimates."""

# Legs: Daredevil's, scaled down, with the knees pointing forwards to stay clear of the propellers
LINK = 0.18                         # thigh and shin are equally long
WHEEL_R, WHEEL_W = 0.07, 0.032
TRACK = 0.29                        # between the two wheels
LEG_MIN, LEG_MAX, LEG = 0.12, 0.350, 0.29      # hip to axle: folded, stretched, normal
HIP, KNEE, WHEEL = 12.5, 20.0, 1.75            # *

BODY = (0.10, 0.104, 0.30)          # depth, width, height
BODY_UP = 0.17                      # centre of the body above the hips

# Drone pack: hinged at the shoulders, flat on the back when closed
HINGE = (-0.085, 0.31)              # x and z
PACK_DOWN = 0.175                   # hinge to the middle of the four propellers
ROTOR = (0.297, 0.178)              # each propeller from that middle: sideways, up or down
PROP_R = 0.165                      # 13 inch propellers
THRUST_MAX = 33.0                   # * newtons each
PACK_TORQUE = 20.0                  # * the geared hinge motor
PACK_MAX = 110.0                    # degrees it can open
THRUST_IDLE = 0.25                  # * slowest the propellers turn while armed
TORQUE_PER_THRUST = 0.016           # * m
MOTOR_LAG = 0.045                   # * s, slower than the small drone's: these propellers are heavier

# Arms: shoulder, elbow and a claw with two fingers
SHOULDER = (0.012, 0.101, 0.275)
UPPER, FORE = 0.15, 0.15
INWARD = 0.03                       # the forearms sit this much closer to the middle, just beside the body, so the arms swing freely
HAND = FORE - 0.02 + 0.014 + 0.026    # elbow to the middle of the closed claw
FINGER = 0.026                      # inside of the closed claw
SHOULDER_T, ELBOW_T = 12.0, 5.5    # *
FINGER_T = 2.5                      # * geared, so the load cannot push it open easily
RUNG_R = 0.014                      # the bars it can hold

# * rad/s each joint reaches with no load. A motor keeps its full torque up to half of that, then fades to nothing
TOP_SPEED = dict(hip=47, knee=50, roll=125, shoulder=47, elbow=50, front=25, rear=25, pack=12)

# * kilograms, for the FreeCAD model
BATTERY = 0.47                      # 12 cells: a few minutes in the air
LIFT_MOTOR = 0.150                  # each, with a 28 g propeller
FINGER_SERVO = 0.060                # each

# Folded into a box: joint angles in degrees
BOX = dict(hip=-182.0, knee=158.0, shoulder=60.0, elbow=145.0, claw=0.0, pack=0.0)      # elbows high enough for the thighs to swing past
REST = dict(shoulder=60.0, elbow=145.0)        # arms while driving


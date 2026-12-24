"""Single source of truth for the robot's dimensions (metres, kilograms).

Both the FreeCAD script (cad/build_cad.py) and the MuJoCo scene builder
(sim/build_scene.py) read this file, so CAD and simulation cannot drift apart.
Robot frame: x forward (towards the other robot), y left, z up.
"""

# --- swerve base -----------------------------------------------------------
WHEEL_R = 0.050          # wheel radius
WHEEL_W = 0.030          # wheel width
MODULE_XY = 0.175        # steering axes sit at (+-MODULE_XY, +-MODULE_XY)
CHASSIS_HALF = 0.245     # half side of the square chassis
CHASSIS_H = 0.060        # chassis thickness
CHASSIS_Z = 0.120        # height of the chassis centre above the floor

# --- 6-DOF arm (all links point straight up at q = 0) ----------------------
ARM_X = 0.080            # arm sits forward of the chassis centre
J1_Z = CHASSIS_H / 2     # J1 yaw,   above chassis centre
J2_Z = 0.180             # J2 pitch, above J1
L_UPPER = 0.350          # J2 -> J3 (elbow pitch)
L_J4 = 0.100             # J3 -> J4 (forearm roll)
L_J5 = 0.220             # J4 -> J5 (wrist pitch)
L_J6 = 0.055             # J5 -> J6 (bat roll)
L_BAT = 0.150            # J6 -> centre of the blade

# --- bat and ball (regulation-size ball) -----------------------------------
BLADE_R = 0.075
BLADE_T = 0.015          # total thickness, wood plus both rubbers
BALL_R = 0.020
BALL_M = 0.0027

MASS = dict(chassis=14.0, fork=0.8, wheel=0.4,
            link1=2.0, link2=1.8, link3=0.9, link4=0.7, link5=0.35,
            flange=0.13, bat=0.17)

# --- actuator limits (hobby/cobot class) -----------------------------------
ARM_TORQUE = [60, 80, 50, 15, 15, 8]          # N m
ARM_RANGE = [(-170, 170), (-110, 110), (-150, 150),
             (-175, 175), (-120, 120), (-175, 175)]  # degrees
DRIVE_TORQUE = 6.0       # N m per wheel
STEER_TORQUE = 8.0       # N m per module

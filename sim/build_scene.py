"""Writes the MuJoCo scenes in sim/model/.

scene.xml: two swerve robots facing each other, and a ball.
swap.xml:  four robots in two lanes, and a ball for each lane.
chaos.xml: four robots in a circle, and up to four balls.
squash.xml: two robots and a wall.

Everything about the robot's size comes from design.py, so no hand editing.
Run:  python sim/build_scene.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import design as D  # noqa: E402

MODEL = os.path.join(HERE, "model")
HOME_X = 1.70                       # each robot starts this far from the middle
LANE_Y = 0.70                       # with two pairs, each lane is this far to the side
RING = 1.75                         # with four robots in a circle, its radius

# the squash court: a wall across x = WALL_X, and lines on the floor (m)
WALL_X, BACK_X, SIDE_Y = 2.5, -2.3, 2.3
SHORT_X = 1.7                       # the first bounce must be further from the wall than this line
TIN, TOP = 0.35, 2.60               # the ball must hit the wall between these heights


def ring(k):
    """Place k (0 to 3) on the circle, facing the middle: x, y, facing in degrees."""
    a = 45 + 90 * k
    return RING * math.cos(math.radians(a)), RING * math.sin(math.radians(a)), a - 180


# scene: robots (name, x, y, facing in degrees, colour) and balls (name, y, colour)
SCENES = {
    "scene": ([("A", -HOME_X, 0, 0, "orange"), ("B", HOME_X, 0, 180, "blue")],
              [("ball", 0, "1 0.62 0.05 1")]),
    "swap": ([("A1", -HOME_X, LANE_Y, 0, "orange"), ("A2", -HOME_X, -LANE_Y, 0, "green"),
              ("B1", HOME_X, LANE_Y, 180, "blue"), ("B2", HOME_X, -LANE_Y, 180, "blue")],
             [("ball1", LANE_Y, "1 0.62 0.05 1"), ("ball2", -LANE_Y, "1 1 1 1")]),
    "squash": ([("A", -0.9, 1.0, 0, "orange"), ("B", -0.9, -1.0, 0, "blue")],
               [("ball", 0, "1 0.95 0.2 1")]),
    "chaos": ([(n, *ring(k), c) for k, (n, c) in enumerate(
                  (("R1", "orange"), ("R2", "green"), ("R3", "blue"), ("R4", "purple")))],
              [("ball1", 0, "1 0.62 0.05 1"), ("ball2", 0.3, "1 1 1 1"),
               ("ball3", 0.6, "1 0.35 0.65 1"), ("ball4", 0.9, "0.35 0.95 0.95 1")]),
}
MODULES = (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1))
TIMESTEP = 0.0005

# Ball contact: a spring-damper that lasts CONTACT_T seconds and returns the
# ball with the chosen bounciness. MuJoCo takes stiffness and damping per unit
# of mass when solref is negative.
CONTACT_T = 0.005
BOUNCE_BAT = 0.80
BOUNCE_FLOOR = 0.88
BOUNCE_WALL = 0.88
GRIP = 0.4                          # friction between the ball and everything it touches


def bounce(e):
    zeta = -math.log(e) / math.hypot(math.pi, math.log(e))
    w = math.pi / (CONTACT_T * math.sqrt(1 - zeta ** 2))
    return f"{-w * w:.6g} {-2 * zeta * w:.6g}"


def visual(mesh, material):
    return f'<geom class="visual" mesh="{mesh}" material="{material}"/>'


def module(r, name, sx, sy):
    m, dz = D.MODULE_XY, D.WHEEL_R - D.CHASSIS_Z
    return f"""
      <body name="{r}_fork_{name}" pos="{sx * m} {sy * m} {dz:.4f}">
        <joint name="{r}_steer_{name}" axis="0 0 1" damping="0.05" armature="0.005"/>
        <geom class="visual" mesh="fork" material="metal" mass="{D.MASS['fork']}"/>
        <body name="{r}_wheel_{name}">
          <joint name="{r}_drive_{name}" axis="0 1 0" damping="0.01" armature="0.002"/>
          <geom class="visual" mesh="wheel" material="tyre" mass="{D.MASS['wheel']}"/>
          <geom name="{r}_tyre_{name}" class="tyre" size="{D.WHEEL_R} {D.WHEEL_W / 2}" zaxis="0 1 0"/>
        </body>
      </body>"""


def joint(r, i, axis):
    lo, hi = D.ARM_RANGE[i]
    return (f'<joint name="{r}_j{i + 1}" class="arm" axis="{axis}" range="{lo} {hi}" '
            f'actuatorfrcrange="{-D.ARM_TORQUE[i]} {D.ARM_TORQUE[i]}"/>')


def robot(r, x, y, yaw_deg, accent):
    t = D.BLADE_T / 2
    M = D.MASS
    modules = "".join(module(r, *m) for m in MODULES)
    half = D.CHASSIS_HALF
    return f"""
    <body name="{r}_base" pos="{x} {y} {D.CHASSIS_Z}" euler="0 0 {yaw_deg}">
      <freejoint name="{r}_free"/>
      <geom class="visual" mesh="chassis" material="chassis" mass="{M['chassis']}"/>
      <geom name="{r}_body1" class="shell" type="box" size="{half} {half} {D.CHASSIS_H / 2}"/>
      <site name="{r}_base" size="0.005"/>{modules}
      <body name="{r}_link1" pos="{D.ARM_X} 0 {D.J1_Z}">
        {joint(r, 0, "0 0 1")}
        <geom class="visual" mesh="link1" material="{accent}" mass="{M['link1']}"/>
        <body name="{r}_link2" pos="0 0 {D.J2_Z}">
          {joint(r, 1, "0 1 0")}
          <geom class="visual" mesh="link2" material="white" mass="{M['link2']}"/>
          <geom name="{r}_body2" class="shell" type="capsule" size="0.03" fromto="0 0 0.04 0 0 {D.L_UPPER - .04}"/>
          <body name="{r}_link3" pos="0 0 {D.L_UPPER}">
            {joint(r, 2, "0 1 0")}
            <geom class="visual" mesh="link3" material="{accent}" mass="{M['link3']}"/>
            <body name="{r}_link4" pos="0 0 {D.L_J4}">
              {joint(r, 3, "0 0 1")}
              <geom class="visual" mesh="link4" material="white" mass="{M['link4']}"/>
              <geom name="{r}_body3" class="shell" type="capsule" size="0.026" fromto="0 0 0 0 0 {D.L_J5 - .03}"/>
              <body name="{r}_link5" pos="0 0 {D.L_J5}">
                {joint(r, 4, "0 1 0")}
                <geom class="visual" mesh="link5" material="{accent}" mass="{M['link5']}"/>
                <body name="{r}_bat" pos="0 0 {D.L_J6}">
                  {joint(r, 5, "0 0 1")}
                  <geom class="visual" mesh="flange" material="chassis" mass="{M['flange']}"/>
                  <geom class="visual" mesh="bat_wood" material="wood" mass="{M['bat']}"/>
                  <geom class="visual" mesh="rubber_red" material="red"/>
                  <geom class="visual" mesh="rubber_black" material="black"/>
                  <geom name="{r}_blade" class="blade" size="{D.BLADE_R} {t}" pos="0 0 {D.L_BAT}" zaxis="1 0 0"/>
                  <site name="{r}_blade" pos="0 0 {D.L_BAT}" size="0.004"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""


def actuators(r):
    out = []
    for name, _, _ in MODULES:
        out.append(f'<motor name="{r}_steer_{name}" joint="{r}_steer_{name}" '
                   f'ctrlrange="{-D.STEER_TORQUE} {D.STEER_TORQUE}"/>')
        out.append(f'<motor name="{r}_drive_{name}" joint="{r}_drive_{name}" '
                   f'ctrlrange="{-D.DRIVE_TORQUE} {D.DRIVE_TORQUE}"/>')
    for i, tq in enumerate(D.ARM_TORQUE):
        out.append(f'<motor name="{r}_j{i + 1}" joint="{r}_j{i + 1}" ctrlrange="{-tq} {tq}"/>')
    return "\n    ".join(out)


def scene(which):
    robots, balls = SCENES[which]
    meshes = ("chassis fork wheel link1 link2 link3 link4 link5 flange "
              "bat_wood rubber_red rubber_black").split()
    assets = "\n    ".join(f'<mesh name="{m}" file="{m}.stl" scale="0.001 0.001 0.001"/>'
                           for m in meshes)
    inertia = 2 / 3 * D.BALL_M * D.BALL_R ** 2          # hollow ball
    soft = f'solimp="1 1 0.001" condim="3" friction="{GRIP} {GRIP} 0.001 0.0001 0.0001"'
    if which == "squash":       # rallies depend on what the bounce does to spin, so the ball must really grip
        soft += ' solreffriction="-1 -350"'
    pairs = "\n    ".join(
        [f'<pair geom1="{b[0]}" geom2="{r[0]}_blade" solref="{bounce(BOUNCE_BAT)}" {soft}/>'
         for b in balls for r in robots]
        + [f'<pair geom1="{b[0]}" geom2="floor" solref="{bounce(BOUNCE_FLOOR)}" {soft}/>' for b in balls])
    if which == "chaos":        # here balls go astray, so they also bounce off robots and each other
        names = [b[0] for b in balls]
        solid = [(b, f"{r[0]}_body{i}") for b in names for r in robots for i in (1, 2, 3)]
        solid += [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
        pairs += "".join(f'\n    <pair geom1="{a}" geom2="{b}" solref="{bounce(0.5)}" {soft}/>' for a, b in solid)
        marks = "".join(f'''
    <geom type="cylinder" size="0.36 0.002" pos="{ring(k)[0]:.4f} {ring(k)[1]:.4f} 0.002" contype="0" conaffinity="0" rgba="0.95 0.95 0.95 0.25"/>''' for k in range(4))
    elif which == "squash":
        names = [balls[0][0]]
        pairs += f'\n    <pair geom1="ball" geom2="wall" solref="{bounce(BOUNCE_WALL)}" {soft}/>'
        pairs += "".join(f'\n    <pair geom1="ball" geom2="{r[0]}_body{i}" solref="{bounce(0.5)}" {soft}/>'
                         for r in robots for i in (1, 2, 3))
        w, mid = SIDE_Y + 0.3, (WALL_X + BACK_X) / 2
        line = 'contype="0" conaffinity="0" rgba="0.95 0.95 0.95 0.9"'
        red = 'contype="0" conaffinity="0" rgba="0.85 0.15 0.12 1"'
        marks = f"""
    <geom name="wall" type="box" size="0.05 {w} 1.5" pos="{WALL_X + 0.05} 0 1.5" rgba="0.80 0.84 0.88 1" conaffinity="3"/>
    <geom type="box" size="0.002 {w} 0.015" pos="{WALL_X} 0 {TIN}" {red}/>
    <geom type="box" size="0.002 {w} 0.015" pos="{WALL_X} 0 {TOP}" {red}/>
    <geom type="box" size="{(WALL_X - BACK_X) / 2} 0.02 0.0005" pos="{mid} {SIDE_Y} 0.0005" {line}/>
    <geom type="box" size="{(WALL_X - BACK_X) / 2} 0.02 0.0005" pos="{mid} {-SIDE_Y} 0.0005" {line}/>
    <geom type="box" size="0.02 {SIDE_Y} 0.0005" pos="{BACK_X} 0 0.0005" {line}/>
    <geom type="box" size="0.02 {SIDE_Y} 0.0005" pos="{SHORT_X} 0 0.0005" {line}/>"""
    else:
        marks = """
    <geom name="midline" type="box" size="0.012 2 0.0005" pos="0 0 0.0005" contype="0" conaffinity="0" rgba="0.95 0.95 0.95 0.8"/>"""
    actuator_list = "\n    ".join(actuators(r[0]) for r in robots)
    ball_bodies = "".join(f"""
    <body name="{name}" pos="{-HOME_X + 0.6} {y} 1.7">
      <freejoint name="{name}"/>
      <inertial pos="0 0 0" mass="{D.BALL_M}" diaginertia="{inertia:.4g} {inertia:.4g} {inertia:.4g}"/>
      <geom name="{name}" type="sphere" size="{D.BALL_R}" rgba="{rgba}" contype="0" conaffinity="0"/>
    </body>""" for name, y, rgba in balls)
    return f"""<!-- Written by sim/build_scene.py from design.py. Do not edit by hand. -->
<mujoco model="table-tennis-bots">
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <option timestep="{TIMESTEP}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <statistic center="0 0 0.7" extent="2.2"/>

  <visual>
    <global offwidth="1920" offheight="1080" fovy="42"/>
    <quality shadowsize="2048"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.35 0.35 0.35" specular="0.1 0.1 0.1"/>
  </visual>

  <default>
    <default class="visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/>
    </default>
    <default class="shell">
      <geom contype="1" conaffinity="1" group="3" mass="0" rgba="0.4 0.6 1 0.3"/>
    </default>
    <default class="tyre">
      <geom type="cylinder" contype="2" conaffinity="0" group="3" mass="0" friction="1.0 0.005 0.0001"/>
    </default>
    <default class="blade">
      <geom type="cylinder" contype="1" conaffinity="1" group="3" mass="0" rgba="0.8 0.1 0.1 0.3"/>
    </default>
    <default class="arm">
      <joint damping="0.3" armature="0.03"/>
    </default>
  </default>

  <asset>
    {assets}
    <material name="chassis" rgba="0.17 0.19 0.23 1"/>
    <material name="metal" rgba="0.70 0.72 0.76 1" specular="0.6" shininess="0.6"/>
    <material name="tyre" rgba="0.07 0.07 0.08 1"/>
    <material name="white" rgba="0.90 0.91 0.93 1"/>
    <material name="orange" rgba="0.95 0.50 0.08 1"/>
    <material name="purple" rgba="0.58 0.28 0.85 1"/>
    <material name="green" rgba="0.15 0.68 0.32 1"/>
    <material name="blue" rgba="0.10 0.45 0.90 1"/>
    <material name="wood" rgba="0.78 0.60 0.36 1"/>
    <material name="red" rgba="0.80 0.07 0.07 1"/>
    <material name="black" rgba="0.04 0.04 0.04 1"/>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.55 0.65 0.78" rgb2="0.12 0.15 0.22" width="256" height="1536"/>
    <texture name="floor" type="2d" builtin="checker" rgb1="0.23 0.30 0.36" rgb2="0.26 0.34 0.40" width="512" height="512"/>
    <material name="floor" texture="floor" texrepeat="1 1" texuniform="true" reflectance="0.08"/>
  </asset>

  <worldbody>
    <light pos="0 -2 5" dir="0 0.35 -1" directional="true" diffuse="0.6 0.6 0.6"/>
    <geom name="floor" type="plane" size="8 8 0.1" material="floor" conaffinity="3" friction="1.0 0.005 0.0001"/>{marks}
    <camera name="wide" pos="0 -4.6 1.75" xyaxes="1 0 0 0 0.20 1"/>
    <camera name="corner" pos="-3.6 -2.7 2.1" xyaxes="0.6 -0.8 0 0.25 0.1875 0.95"/>
{"".join(robot(*r) for r in robots)}
{ball_bodies}
  </worldbody>

  <contact>
    {pairs}
  </contact>

  <actuator>
    {actuator_list}
  </actuator>
</mujoco>
"""


def main(which="scene"):
    """Write a scene if it changed, so programs running side by side don't clash."""
    os.makedirs(MODEL, exist_ok=True)
    path, text = os.path.join(MODEL, which + ".xml"), scene(which)
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            if f.read() == text:
                return path
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return path


if __name__ == "__main__":
    for name in SCENES:
        print("wrote", main(name))

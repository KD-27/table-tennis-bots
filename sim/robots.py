"""The simulated world and the low-level control of each robot.

Each robot gets two orders: how fast its base should move, and where its bat
should be, how fast, and which way it should face. This file turns them into
wheel, steering and arm torques, within the limits set in design.py.
"""
import math
import os
import sys

# one thread per program: the matrices are tiny, and tests run side by side
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
# on Windows laptops with two graphics chips, draw with the NVIDIA one
os.environ.setdefault("SHIM_MCCOMPAT", "0x800000001")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import design as D  # noqa: E402
import ball as flight  # noqa: E402
import build_scene  # noqa: E402

CONTROL_DT = 0.002
Q_READY = np.radians([0, 5, 95, 0, 55, 0])
MODULES = [(n, np.array([sx, sy]) * D.MODULE_XY) for n, sx, sy in build_scene.MODULES]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def cross(a, b):
    """Same as np.cross for two 3-vectors, and many times faster."""
    ax, ay, az = a
    bx, by, bz = b
    return np.array([ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx])


EYE5, EYE6 = np.eye(5), np.eye(6)


class Robot:
    K_POS, K_DIR, K_REST, K_VEL = 30.0, 30.0, 4.0, 160.0

    def __init__(self, world, name):
        self.w, self.name = world, name
        m = world.m
        dof = lambda j: m.joint(f"{name}_{j}").dofadr[0]
        qad = lambda j: m.joint(f"{name}_{j}").qposadr[0]
        act = lambda a: m.actuator(f"{name}_{a}").id
        self.body, self.blade = m.body(f"{name}_base").id, m.site(f"{name}_blade").id
        self.free_q = m.joint(f"{name}_free").qposadr[0]
        self.free_v = m.joint(f"{name}_free").dofadr[0]
        arm = [f"j{i + 1}" for i in range(6)]
        self.aq, self.av, self.aa = (np.array([f(j) for j in arm]) for f in (qad, dof, act))
        self.sq, self.sv, self.sa, self.dv, self.da = (
            np.array([f(f"{k}_{n}") for n, _ in MODULES])
            for f, k in ((qad, "steer"), (dof, "steer"), (act, "steer"), (dof, "drive"), (act, "drive")))
        self.lo, self.hi = np.radians(D.ARM_RANGE).T
        self.tau_max = np.array(D.ARM_TORQUE, float)
        self.mass = m.body_subtreemass[self.body]
        self.jp, self.jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        self.order_v = np.zeros(3)          # base: world vx, vy, turn rate
        self.last_v = np.zeros(3)
        self.saturated = 0
        self.dt, self.hold = CONTROL_DT, False      # hold: keep the last orders to the wheels
        self.reach = None                   # m from shoulder to blade; None: no limit

    # --- what the robot knows about itself -------------------------------
    @property
    def pose(self):
        q = self.w.d.qpos[self.free_q:self.free_q + 7]
        yaw = math.atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2))
        return np.array([q[0], q[1], yaw])

    @property
    def tilt(self):
        """How far the base leans, in degrees."""
        return math.degrees(math.acos(max(-1.0, min(1.0, self.w.d.xmat[self.body][8]))))

    @property
    def velocity(self):
        v = self.w.d.qvel[self.free_v:self.free_v + 6]
        return np.array([v[0], v[1], v[5]])

    def bat(self):
        """Blade centre, its velocity, and the direction its black side faces.

        The black side is used because the red one would keep joint 6 near its limit.
        """
        d = self.w.d
        mujoco.mj_jacSite(self.w.m, d, self.jp, self.jr, self.blade)
        return (d.site_xpos[self.blade].copy(), self.jp @ d.qvel,
                -d.site_xmat[self.blade].reshape(3, 3)[:, 0])

    def stand_up(self, x, y, yaw):
        """Put a fallen robot back on its wheels. No robot could do this by itself."""
        d = self.w.d
        d.qpos[self.free_q:self.free_q + 7] = [x, y, D.CHASSIS_Z, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        d.qvel[self.free_v:self.free_v + 20] = 0        # base, wheels and arm
        d.qpos[self.aq] = Q_READY
        self.w.refresh()

    # --- base --------------------------------------------------------------
    def drive(self, vx, vy, turn):
        """Order a base velocity in the world frame."""
        self.order_v = np.array([vx, vy, turn], float)

    def _swerve(self):
        d, yaw = self.w.d, self.pose[2]
        c, s = math.cos(yaw), math.sin(yaw)
        to_body = np.array([[c, s], [-s, c]])
        v = to_body @ self.order_v[:2]
        a = to_body @ np.clip((self.order_v[:2] - self.last_v[:2]) / self.dt, -8, 8)
        self.last_v = self.order_v.copy()
        turn = self.order_v[2]
        for i, (_, r) in enumerate(MODULES):
            u = v + turn * np.array([-r[1], r[0]])
            speed, now = math.hypot(*u), d.qpos[self.sq[i]]
            rate = d.qvel[self.sv[i]]
            if speed > 0.01:
                err = wrap(math.atan2(u[1], u[0]) - now)
                if abs(err) > math.pi / 2:          # shorter to reverse the wheel
                    err, speed = wrap(err + math.pi), -speed
                self.w.d.ctrl[self.sa[i]] = 40 * err - 1.1 * rate
                want = speed * math.cos(err) / D.WHEEL_R
            else:
                self.w.d.ctrl[self.sa[i]] = -1.1 * rate
                want = 0.0
            along = a @ np.array([math.cos(now), math.sin(now)])
            push = self.mass / 4 * along * D.WHEEL_R
            self.w.d.ctrl[self.da[i]] = push + 0.8 * (want - d.qvel[self.dv[i]])

    # --- arm ---------------------------------------------------------------
    def swing(self, pos, vel, facing, turning=np.zeros(3)):
        """Order the bat's place, velocity, facing direction and its rate of change."""
        d = self.w.d
        p, _, n = self.bat()
        if self.reach:                              # never ask for a straight arm
            x, y, yaw = self.pose
            shoulder = np.array([x + D.ARM_X * math.cos(yaw), y + D.ARM_X * math.sin(yaw),
                                 D.CHASSIS_Z + D.J1_Z + D.J2_Z])
            arm = pos - shoulder
            far = math.sqrt(arm @ arm)
            if far > self.reach:
                out = arm / far
                pos = shoulder + out * self.reach
                vel = vel - max(0.0, vel @ out) * out
        # two directions across the bat; turning about its own normal is free
        t1 = cross(n, [0, 1, 0] if abs(n[1]) < 0.8 else [1, 0, 0])
        t1 /= math.sqrt(t1 @ t1)
        across = np.array([t1, cross(n, t1)])
        J = np.vstack([self.jp, across @ self.jr])
        spin = self.K_DIR * cross(n, facing) + cross(facing, turning)
        want = np.concatenate([vel + self.K_POS * (pos - p), across @ spin])
        base = slice(self.free_v, self.free_v + 6)
        want -= J[:, base] @ d.qvel[base]           # cancel the base's own motion
        Ja, q = J[:, self.av], d.qpos[self.aq]
        inv = Ja.T @ np.linalg.inv(Ja @ Ja.T + 1e-4 * EYE5)
        rest = self.K_REST * (Q_READY - q)
        qd = inv @ want + (EYE6 - inv @ Ja) @ rest
        # ease off near a joint's limit
        qd = np.clip(qd, 10 * (self.lo + 0.05 - q), 10 * (self.hi - 0.05 - q))
        self._turn_joints(np.clip(qd, -12, 12))

    def untwist(self):
        """Turn every joint straight back towards the ready pose. True when nearly there."""
        off = Q_READY - self.w.d.qpos[self.aq]
        self._turn_joints(np.clip(6 * off, -5, 5))
        return np.abs(off).max() < 0.2

    def _turn_joints(self, qd):
        """Arm motor torques for these joint speeds."""
        d = self.w.d
        first = self.av[0]                          # the arm's joints are consecutive
        M = self.w.M[first:first + 6, first:first + 6]
        tau = M @ (self.K_VEL * (qd - d.qvel[self.av])) + d.qfrc_bias[self.av]
        self.saturated += round(self.dt / CONTROL_DT) * bool((np.abs(tau) > self.tau_max).any())
        d.ctrl[self.aa] = np.clip(tau, -self.tau_max, self.tau_max)


class World:
    def __init__(self, which="scene"):
        self.m = mujoco.MjModel.from_xml_path(build_scene.main(which))
        self.d = mujoco.MjData(self.m)
        self.M = np.zeros((self.m.nv, self.m.nv))
        self.sub = round(CONTROL_DT / self.m.opt.timestep)
        robots, balls = build_scene.SCENES[which]
        self.floor = self.m.geom("floor").id
        names = [b[0] for b in balls]
        self.ball_body = [self.m.body(n).id for n in names]
        self.ball_geom = [self.m.geom(n).id for n in names]
        self.ball_q = [self.m.joint(n).qposadr[0] for n in names]
        self.ball_v = [self.m.joint(n).dofadr[0] for n in names]
        self.robots = [Robot(self, r[0]) for r in robots]
        self.wind = np.zeros(3)             # m/s, moves the balls but not the robots
        self.reset()

    def reset(self):
        """Everything back to its starting place."""
        mujoco.mj_resetData(self.m, self.d)
        for r in self.robots:
            self.d.qpos[r.aq] = Q_READY
            r.last_v = np.zeros(3)
        self.refresh()

    def refresh(self):
        mujoco.mj_forward(self.m, self.d)
        mujoco.mj_fullM(self.m, self.d, self.M)

    def ball_state(self, i=0):
        """Exact position and velocity of a ball."""
        q, v = self.ball_q[i], self.ball_v[i]
        return self.d.qpos[q:q + 3].copy(), self.d.qvel[v:v + 3].copy()

    @property
    def ball(self):
        return self.ball_state(0)

    def put_ball(self, pos, vel=(0, 0, 0), i=0):
        q, v = self.ball_q[i], self.ball_v[i]
        self.d.qpos[q:q + 7] = [*pos, 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = [*vel, 0, 0, 0]
        self.refresh()

    def ball_touches(self, i=0):
        """Names of what a ball is touching now."""
        ball, con = self.ball_geom[i], self.d.contact
        return {self.m.geom(b if a == ball else a).name
                for (a, b), gap in zip(con.geom.tolist(), con.dist.tolist())
                if gap < 0 and ball in (a, b)}

    def crashes(self):
        """Pairs of robot parts that touch each other now (tyres on the floor don't count)."""
        con, skip = self.d.contact, {self.floor, *self.ball_geom}
        return {tuple(sorted(self.m.body(self.m.geom_bodyid[g]).name for g in pair))
                for pair, gap in zip(con.geom.tolist(), con.dist.tolist())
                if gap < 0 and not skip & set(pair)}

    def step(self):
        """Advance one control step (2 ms). Give the robots their orders first."""
        for r in self.robots:
            if not r.hold:
                r._swerve()
        speeds = [(b, self.d.qvel[v:v + 3]) for b, v in zip(self.ball_body, self.ball_v)]
        for _ in range(self.sub):
            for body, v in speeds:
                u = v - self.wind
                self.d.xfrc_applied[body, :3] = -D.BALL_M * flight.DRAG * math.sqrt(u @ u) * u
            mujoco.mj_step(self.m, self.d)
        mujoco.mj_fullM(self.m, self.d, self.M)

"""Two robots passing a ball to each other through the air.

    python sim/rally.py              watch it live
    python sim/rally.py --test       measure 10 random starts, no window

How one pass works:
1. The tracker estimates the ball's flight from noisy position readings.
2. The receiver predicts where the ball will fall through HIT_HEIGHT, and works
   out the bat angle and speed that send it to the other robot.
3. The base drives there while the arm brings the bat to that point, at that
   speed, at that moment.
4. After each hit the robot compares the ball's real path with the plan and
   corrects its next one.
"""
import argparse
import json
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import robots as R              # first: it makes design.py importable
import ball as flight
import build_scene
import design as D

DT = R.CONTROL_DT
HIT_HEIGHT = 0.72           # m, where the ball is met
FLIGHT = 0.95               # s, time in the air for each pass
REACH = 0.55                # m, from the base's centre to the bat when hitting
READY = np.array([0.52, 0.0, 0.66])
SEE_EVERY, NOISE = 0.004, 0.002     # the ball is seen 250 times a second, within 2 mm (1 sigma)
ROAM = np.array([0.12, 0.30])       # passes are aimed up to this far off centre (x, y)


class Tracker:
    """Kalman filter for the ball: position readings in, position and velocity out."""

    def __init__(self, pos, rng, unsteady=1e-6):
        self.rng, self.unsteady = rng, unsteady         # unsteady: how much to expect wind and knocks
        self.x = np.r_[pos, 0, 0, 0].astype(float)
        self.P = np.diag([1e-5] * 3 + [0.3] * 3)

    def restart(self, vel, spread=0.4):
        """The ball was just hit: its place is known, its new velocity is a guess."""
        self.x[3:] = vel
        self.P[3:, :] = self.P[:, 3:] = 0
        self.P[3:, 3:] = np.eye(3) * spread ** 2
        self.P[:3, :3] += np.eye(3) * 2e-5

    def see(self, true_pos, dt):
        p, v = flight.fly(self.x[:3], self.x[3:], dt, dt)
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        F[3:, 3:] *= 1 - flight.DRAG * np.linalg.norm(v) * dt
        self.P = F @ self.P @ F.T + np.diag([1e-9] * 3 + [self.unsteady] * 3)
        z = true_pos + self.rng.normal(0, NOISE, 3)
        K = self.P[:, :3] @ np.linalg.inv(self.P[:3, :3] + np.eye(3) * NOISE ** 2)
        x = np.r_[p, v]
        self.x = x + K @ (z - p)
        self.P = (np.eye(6) - np.hstack([K, np.zeros((6, 3))])) @ self.P


class Glide:
    """Smooth path (least jerk) that can change its mind about where to end."""

    def __init__(self, p):
        self.p, self.v, self.a = np.array(p, float), np.zeros(3), np.zeros(3)

    def toward(self, p, v, t, dt=DT):
        if t < 0.012:                               # arrived: keep the final speed
            self.v, self.a = np.array(v, float), np.zeros(3)
        else:
            j = 60 * (p - self.p) / t ** 3 - (36 * self.v + 24 * v) / t ** 2 - 9 * self.a / t
            self.a = self.a + j * dt
            self.v = self.v + self.a * dt
        self.p = self.p + self.v * dt


class Player:
    HEIGHT = HIT_HEIGHT     # m, where this player meets the ball
    WIND_UP = 9.0           # s before a hit when the arm may start its swing (9: at once)

    TOP, PUSH = 2.0, 5.0    # m/s and m/s2, how fast its base drives
    dt = DT                 # s between two calls of act()

    def __init__(self, robot, home_x, home_y=0.0):
        self.r, self.home = robot, np.array([home_x, home_y])
        self.side = -np.sign(home_x)                # +1 plays towards +x
        self.yaw0 = 0.0 if self.side > 0 else math.pi
        p, _, n = robot.bat()
        self.place, self.face = Glide(p), Glide(n)
        self.bias = np.zeros(3)                     # learned error of its hits
        self.e = build_scene.BOUNCE_BAT
        self.goal = np.array([*self.home, self.yaw0])
        self.v_cmd = np.zeros(3)
        self.plan = None

    def spot(self):
        """Middle of the zone where this robot likes to hit."""
        return np.array([self.home[0] + self.side * REACH, self.home[1], self.HEIGHT])

    def think(self, now, x, target, flight_time):
        """Plan the hit from the estimated ball state.

        flight_time(t) says how long the ball should fly after a hit at time t.
        """
        m = flight.meet(x[:3], x[3:], self.HEIGHT)
        if m is None:
            return
        t, p, v_in = m
        v_out = flight.aim(p, target, flight_time(now + t))
        self.strike(now + t, p, v_in, v_out)
        self.plan["target"] = target
        to = target[:2] - p[:2]
        yaw = math.atan2(to[1], to[0])
        self.goal = np.array([*(p[:2] - REACH * np.array([math.cos(yaw), math.sin(yaw)])), yaw])

    def strike(self, at, p, v_in, v_out):
        """Plan the bat's place, speed and angle that turn v_in into v_out at p."""
        cmd = v_out - self.bias
        n = cmd - v_in
        n /= np.linalg.norm(n)
        along = (cmd @ n + self.e * (v_in @ n)) / (1 + self.e)
        slide = v_in - (v_in @ n) * n               # moving with the ball avoids spin
        slide *= min(1, 0.6 / (np.linalg.norm(slide) + 1e-9))
        self.plan = dict(at=at, ball=p, bat=p - n * (D.BALL_R + D.BLADE_T / 2),
                         vel=along * n + slide, face=n, out=v_out)

    def rest(self):
        self.plan = None
        self.goal = np.array([*self.home, self.yaw0])

    def act(self, now):
        self.go()
        self.play(now)

    def go(self):
        """Head for the goal, slowing down in time to stop there."""
        e = self.goal - self.r.pose
        e[2] = R.wrap(e[2])
        d = np.linalg.norm(e[:2])
        want = np.zeros(3)
        if d > 1e-6:
            want[:2] = e[:2] / d * min(self.TOP, 7 * d, math.sqrt(2 * 0.7 * self.PUSH * d))
        want[2] = np.clip(6 * e[2], -2.5, 2.5)
        dv = want - self.v_cmd
        step = np.linalg.norm(dv[:2])
        dv[:2] *= min(1, self.PUSH * self.dt / (step + 1e-12))
        dv[2] = np.clip(dv[2], -12 * self.dt, 12 * self.dt)
        self.v_cmd = self.v_cmd + dv
        self.r.drive(*(self.v_cmd if d > 0.004 or np.abs(self.v_cmd).max() > 0.02 or abs(e[2]) > .02 else np.zeros(3)))

    def play(self, now):
        """Swing at the ball, or hold the bat ready."""
        left = self.plan["at"] - now if self.plan else 99
        if left < self.WIND_UP:
            self.place.toward(self.plan["bat"], self.plan["vel"], left)
            self.face.toward(self.plan["face"], np.zeros(3), left)
        else:
            x, y, yaw = self.r.pose
            c, s = math.cos(yaw), math.sin(yaw)
            ready = np.array([x + c * READY[0], y + s * READY[0], READY[2]])
            self.place.toward(ready, np.array([*self.r.velocity[:2], 0]), 0.35)
            self.face.toward(np.array([0.5 * c, 0.5 * s, 0.866]), np.zeros(3), 0.35)
        n = self.face.p / np.linalg.norm(self.face.p)
        self.r.swing(self.place.p, self.place.v, n, self.face.v - (self.face.v @ n) * n)


class Volley:
    """One ball going back and forth between two players."""
    PLAN_EVERY = 6          # control steps between plans

    def __init__(self, world, players, rng, roam=ROAM, ball=0, beat=None):
        self.w, self.players, self.rng = world, players, rng
        self.roam, self.i, self.beat = np.asarray(roam), ball, beat
        start = players[0].spot() + [*rng.uniform(-0.12, 0.12, 2), 1.1]
        world.put_ball(start, [*rng.uniform(-0.1, 0.1, 2), 0], ball)
        self.first = flight.meet(start, np.zeros(3), players[0].HEIGHT)[0]     # time of the first hit
        self.track = Tracker(start, rng)
        self.active, self.t, self.touching = 0, 0.0, False
        self.hits, self.log, self.over = 0, [], None
        self.target, self.check = self.pick(), None

    @property
    def passes(self):
        """A pass counts once the other robot has hit the ball."""
        return max(0, self.hits - 1)

    def my_turn(self):
        """May this ball's receiver plan for it now? (It may have another ball to play first.)"""
        return True

    def next_player(self):
        return 1 - self.active

    def pick(self):
        off = self.rng.uniform(-1, 1, 2) * self.roam
        return self.players[1 - self.active].spot() + [*off, 0]

    def flight_time(self, t):
        """Fixed, or whatever lands the ball on the next beat."""
        if not self.beat:
            return FLIGHT
        n = round((t - self.first) / self.beat) + 1
        return self.first + n * self.beat - t

    def before(self, k):
        """Look at the ball and plan. Call before the world moves."""
        self.t, me = k * DT, self.players[self.active]
        if k % round(SEE_EVERY / DT) == 0 and not self.touching:
            self.track.see(self.w.ball_state(self.i)[0], SEE_EVERY)
            if self.check and self.t - self.check["t"] > 0.2:
                self.learn()
            if self.my_turn() and k % self.PLAN_EVERY == 0 and not (me.plan and me.plan["at"] - self.t < 0.05):
                me.think(self.t, self.track.x, self.target, self.flight_time)

    def after(self, k):
        """Notice hits. Call after the world moved. Returns True just after a hit."""
        self.t, me = k * DT, self.players[self.active]
        touch = self.w.ball_touches(self.i)
        name = me.r.name + "_blade"
        hit = False
        if name in touch and not self.touching:
            self.touching = True
            self.offset = np.linalg.norm(R.cross(self.w.ball_state(self.i)[0] - me.r.bat()[0], me.r.bat()[2]))
        elif self.touching and not touch:
            self.touching = False
            self.after_hit(me)
            hit = True
        if "floor" in touch:
            self.over = "ball reached the floor"
        elif touch - {name, "floor"} and not hit:
            self.over = "ball touched the wrong bat"
        return hit

    def after_hit(self, me):
        self.hits += 1
        plan = me.plan
        # the bat feels the hit, so the tracker knows when to expect a new direction
        self.track.x[:3] = self.w.ball_state(self.i)[0] + self.rng.normal(0, NOISE, 3)
        self.track.restart(plan["out"])
        self.check = dict(t=self.t, player=me, pos=self.track.x[:3].copy(), plan=plan)
        me.rest()
        self.log.append(dict(t=self.t, robot=me.r.name, off_centre=float(self.offset),
                             timing=float(self.t - plan["at"])))
        self.active = self.next_player()
        self.target = self.pick()

    def learn(self):
        """Compare the flight with the plan, and note where the ball will arrive."""
        c, self.check = self.check, None
        _, v = flight.fly(c["pos"], c["plan"]["out"], self.t - c["t"])
        c["player"].bias += 0.35 * (self.track.x[3:] - v)
        m = flight.meet(*self.w.ball_state(self.i), self.players[0].HEIGHT)
        if m:
            self.log[-1]["miss"] = float(np.linalg.norm(m[1][:2] - c["plan"]["target"][:2]))


class Rally:
    """Two robots and one ball."""
    SCENE = "scene"

    def __init__(self, seed=0, roam=ROAM, world=None):
        self.w = world or R.World(self.SCENE)
        self.w.reset()
        self.k, self.crashes, self.tilt = 0, set(), 0.0
        self.set_up(np.random.default_rng(seed), roam)

    def set_up(self, rng, roam):
        x = build_scene.HOME_X
        self.players = [Player(r, side * x) for r, side in zip(self.w.robots, (-1, 1))]
        self.volleys = [Volley(self.w, self.players, rng, roam)]

    @property
    def t(self):
        return self.k * DT

    @property
    def passes(self):
        return sum(v.passes for v in self.volleys)

    @property
    def log(self):
        return [h for v in self.volleys for h in v.log]

    @property
    def over(self):
        return next((v.over for v in self.volleys if v.over), None)

    def step(self):
        for v in self.volleys:
            v.before(self.k)
        for p in self.players:
            p.act(self.t)
        self.w.step()
        self.k += 1
        self.crashes |= self.w.crashes()
        self.tilt = max(self.tilt, *(r.tilt for r in self.w.robots))
        for v in self.volleys:
            v.after(self.k)


def play(args):
    seed, seconds = args
    g = Rally(seed)
    speed = 0.0
    while g.t < seconds and not g.over:
        g.step()
        speed = max(speed, *(np.linalg.norm(r.velocity[:2]) for r in g.w.robots))
    miss = [h["miss"] for h in g.log if "miss" in h]
    return dict(seed=seed, passes=g.passes, seconds=round(g.t, 1), ended=g.over or "still going",
                aim_error_mm=round(1000 * float(np.mean(miss)), 1) if miss else None,
                worst_off_centre_mm=round(1000 * max((h["off_centre"] for h in g.log), default=0), 1),
                top_base_speed=round(float(speed), 2),
                parts_that_collided=sorted(g.crashes), most_tilt_deg=round(g.tilt, 1),
                torque_limited_ms=round(1000 * DT * sum(r.saturated for r in g.w.robots)))


def test(starts, seconds):
    build_scene.main()
    with ProcessPoolExecutor(min(5, starts)) as pool:
        rows = list(pool.map(play, [(s, seconds) for s in range(starts)]))
    for r in rows:
        print(r)
    good = sum(r["passes"] >= 20 for r in rows)
    print(f"{good} of {starts} starts reached 20 passes")
    os.makedirs(os.path.join(R.HERE, "results"), exist_ok=True)
    with open(os.path.join(R.HERE, "results", "rally.json"), "w", newline="\n") as f:
        json.dump(rows, f, indent=2)
    return good == starts


def watch(seed, game=Rally, distance=4.6):
    import mujoco.viewer
    g = game(seed)
    with mujoco.viewer.launch_passive(g.w.m, g.w.d, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, 0.75], distance, 72, -14
        begin, shown = time.time(), 0
        while v.is_running():
            g.step()
            if g.k % 8 == 0:
                v.sync()
                time.sleep(max(0, g.t - (time.time() - begin)))
            if g.passes > shown:
                shown = g.passes
                print(f"\rpasses: {shown}", end="", flush=True)
            if g.over:
                print(f"\n{g.over} after {g.passes} passes; starting again")
                time.sleep(1)
                g = game(int(time.time()), world=g.w)
                begin, shown = time.time(), 0


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--test", action="store_true")
    a.add_argument("--starts", type=int, default=10)
    a.add_argument("--seconds", type=float, default=22)
    a.add_argument("--seed", type=int, default=0)
    a = a.parse_args()
    if a.test:
        raise SystemExit(0 if test(a.starts, a.seconds) else 1)
    watch(a.seed)

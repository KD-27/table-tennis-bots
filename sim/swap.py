"""Four robots, two balls: the two left robots swap places while the balls fly.

    python sim/swap.py               watch it live
    python sim/swap.py --test        measure 10 random starts, no window
    python sim/swap.py --fastest     make the swap quicker until it fails

Both balls are hit on the same beat, so the left robots are free at the same
moment. Right after their hits they tuck in their bats and cross over, one
passing in front of the other, and each carries on with the other one's ball.
"""
import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import rally
import robots as R
import build_scene
from rally import DT, Player, Rally, Volley

BEAT = 1.20                     # s between hits, for both balls
SWAP_TIME = 1.40                # s for the bases to change places
ROAM = (0.08, 0.15)             # passes wander less than in the two-robot game
FRONT, BACK = 0.35, -0.45       # m, how far each robot steps out of line to pass
TUCK = np.array([0.32, 0.0, 0.74])      # bat held close to the robot while it crosses
TUCK_FACE = np.array([0.35, 0.0, 0.94])


def ease(s):
    """Least-jerk path from 0 to 1, and its slope."""
    return s ** 3 * (10 - 15 * s + 6 * s * s), 30 * s * s * (1 - s) ** 2


def bulge(s):
    """0 at both ends, 1 half way, and its slope."""
    u = s * (1 - s)
    return 64 * u ** 3, 192 * u * u * (1 - 2 * s)


class Swapper(Player):
    """A player that can also change lanes."""
    BRAKE = 0.22            # s to bring the bat back in after a hit
    WIND_UP = 0.5           # passes are higher here; a longer swing would dip the bat too far

    def __init__(self, robot, home_x, home_y):
        super().__init__(robot, home_x, home_y)
        self.move, self.slip = None, 0.0        # slip: furthest the base got from its path

    def change_lane(self, now, y, seconds, aside):
        self.home = np.array([self.home[0], y])
        self.rest()
        pose = self.r.pose
        self.move = dict(start=now, seconds=seconds, aside=aside, pose=pose)
        # from here the bat's path is kept relative to the base, which is what moves
        out, v, spin = self._turn(pose[2]), self.r.velocity, self.r.velocity[2]
        arm = self.place.p - [pose[0], pose[1], 0]
        self.place.p = out.T @ arm
        self.place.v = out.T @ (self.place.v - [v[0], v[1], 0] - R.cross([0, 0, spin], arm))
        self.face.v = out.T @ (self.face.v - R.cross([0, 0, spin], self.face.p))
        self.face.p = out.T @ self.face.p
        self.place.a, self.face.a = out.T @ self.place.a, out.T @ self.face.a

    @staticmethod
    def _turn(yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

    def act(self, now):
        if not self.move:
            return super().act(now)
        m = self.move
        s = min(1.0, (now - m["start"]) / m["seconds"])
        (e, de), (b, db) = ease(s), bulge(s)
        way = np.array([*self.home, self.yaw0]) - m["pose"]
        way[2] = R.wrap(way[2])
        ref = m["pose"] + way * e + [m["aside"] * b, 0, 0]
        vel = (way * de + [m["aside"] * db, 0, 0]) / m["seconds"]
        err = ref - self.r.pose
        err[2] = R.wrap(err[2])
        self.slip = max(self.slip, float(np.hypot(*err[:2])))
        self.v_cmd = vel + 6 * err
        self.r.drive(*self.v_cmd)
        # stop the follow-through quickly, or the arm ends up straight and may bend the wrong way
        left = self.BRAKE
        self.place.toward(TUCK, np.zeros(3), left)
        self.face.toward(TUCK_FACE, np.zeros(3), left)
        # bat order in the world: carried along by the base
        pose, v = self.r.pose, self.r.velocity
        out, spin = self._turn(pose[2]), np.array([0, 0, v[2]])
        arm = out @ self.place.p
        p = arm + [pose[0], pose[1], 0]
        vp = out @ self.place.v + [v[0], v[1], 0] + R.cross(spin, arm)
        n = out @ self.face.p
        size = np.linalg.norm(n)
        dn = (out @ self.face.v + R.cross(spin, n)) / size
        n = n / size
        self.r.swing(p, vp, n, dn - (dn @ n) * n)
        if s >= 1:
            self.move = None
            self.place.p, self.place.v, self.place.a = p, vp, np.zeros(3)
            self.face.p, self.face.v, self.face.a = n, dn, np.zeros(3)


class SwapVolley(Volley):
    PLAN_EVERY = 12         # half as often: with four robots there is more to compute


class SwapRally(Rally):
    SCENE = "swap"

    def set_up(self, rng, roam):
        x, y = build_scene.HOME_X, build_scene.LANE_Y
        a1, a2, b1, b2 = self.w.robots
        self.left = [Swapper(a1, -x, y), Swapper(a2, -x, -y)]       # who plays in each lane now
        self.right = [Swapper(b1, x, y), Swapper(b2, x, -y)]
        self.players = self.left + self.right
        roam = ROAM if roam is rally.ROAM else roam
        self.volleys = [SwapVolley(self.w, [self.left[i], self.right[i]], rng, roam, i, BEAT) for i in (0, 1)]
        self.swaps, self.done, self.closest = 0, 0, 9.0
        self.swap_time = SWAP_TIME

    def step(self):
        super().step()
        # both left robots have hit, and neither ball has been hit back yet
        ready = [v.hits // 2 + 1 for v in self.volleys if v.active == 1]
        if len(ready) == 2 and min(ready) > self.done and not any(p.move for p in self.left):
            self.done = min(ready)
            self.swap()
        a, b = (p.r.pose[:2] for p in self.left)
        self.closest = min(self.closest, float(np.linalg.norm(a - b)))

    def swap(self):
        y = build_scene.LANE_Y
        self.left.reverse()
        # whoever leaves the far lane passes in front
        self.left[1].change_lane(self.t, -y, self.swap_time, FRONT)
        self.left[0].change_lane(self.t, y, self.swap_time, BACK)
        for lane, volley in enumerate(self.volleys):
            volley.players = [self.left[lane], self.right[lane]]
        self.swaps += 1


def play(job):
    seed, seconds, swap_time = job
    g = SwapRally(seed)
    g.swap_time = swap_time
    top = 0.0
    while g.t < seconds and not g.over and not g.crashes:
        g.step()
        top = max(top, *(float(np.linalg.norm(p.r.velocity[:2])) for p in g.left))
    return dict(seed=seed, swap_time=swap_time, passes=[v.passes for v in g.volleys], swaps=g.swaps,
                ended=g.over or ("robots touched" if g.crashes else "still going"), seconds=round(g.t, 1),
                parts_that_collided=sorted(g.crashes), closest_bases_m=round(g.closest, 2),
                furthest_off_path_mm=round(1000 * max(p.slip for p in g.left)),
                top_base_speed=round(top, 2),
                worst_off_centre_mm=round(1000 * max((h["off_centre"] for h in g.log), default=0), 1),
                hits_together_ms=round(1000 * max((abs(a["t"] - b["t"]) for a, b in zip(*(v.log for v in g.volleys))), default=0)),
                torque_limited_ms=round(1000 * DT * sum(r.saturated for r in g.w.robots)))


def many(jobs, name):
    build_scene.main("swap")
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(play, jobs))
    for r in rows:
        print(r)
    os.makedirs(os.path.join(R.HERE, "results"), exist_ok=True)
    with open(os.path.join(R.HERE, "results", name), "w", newline="\n") as f:
        json.dump(rows, f, indent=2)
    return rows


def test(starts, seconds):
    rows = many([(s, seconds, SWAP_TIME) for s in range(starts)], "swap.json")
    good = sum(r["ended"] == "still going" and r["swaps"] >= 8 for r in rows)
    print(f"{good} of {starts} starts made at least 8 swaps with no drop and no contact")
    return good == starts


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--test", action="store_true")
    a.add_argument("--fastest", action="store_true")
    a.add_argument("--starts", type=int, default=10)
    a.add_argument("--seconds", type=float, default=21)
    a.add_argument("--seed", type=int, default=0)
    a = a.parse_args()
    if a.test:
        raise SystemExit(0 if test(a.starts, a.seconds) else 1)
    if a.fastest:
        many([(s, 8, t) for t in (1.4, 1.2, 1.1, 1.0, 0.9) for s in range(3)], "swap_fastest.json")
    else:
        rally.watch(a.seed, SwapRally, 5.6)

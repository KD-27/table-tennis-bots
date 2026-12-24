"""Squash: two robots, one wall, first to 5 points.

    python sim/squash.py              watch a match
    python sim/squash.py --test       10 matches with random starts
    python sim/squash.py --strategy   a robot that picks its shots, against one that hits at random

Before each hit a robot imagines a few hundred shots. For each it works out
where the ball would go, and how much time the opponent would have to reach
it. It plays the one that leaves the least time.
"""
import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import rally
import robots as R
import ball as flight
import build_scene as B
import court
import design as D
from rally import DT, NOISE, SEE_EVERY, Tracker
from swap import READY, READY_FACE, Swapper
from chaos import ChaosPlayer

POINTS = 5
LOW, HIGH, BEST = 0.34, 0.60, 0.45      # m, heights at which a robot can hit the ball, and the best one
REACH = 0.45                    # m, from the base's centre to the bat when hitting
BAT_SPEED = 2.8                 # m/s, above this the arm is not exact (less for steep swings)
SPEED, PUSH = 2.3, 5.5          # m/s and m/s2, what a base can do
REACT = 0.30                    # s a robot needs besides driving: to see the shot and to settle
FRONT, BACK, SIDE = 1.35, -1.9, 2.4     # m, how far a base may go
COMMIT = 0.50                   # s before a hit when the place, time and shot are final
PLAN_EVERY = 12                 # control steps between plans
NAMES = {"A": "Orange", "B": "Blue"}
AWAY = np.array([50.0, 0, 1])


def drive_time(distance):
    """s a base needs to cover a distance and stop."""
    d = np.maximum(distance, 0)
    ramp = SPEED ** 2 / PUSH
    return np.where(d < ramp, 2 * np.sqrt(d / PUSH), d / SPEED + SPEED / PUSH)


def aim_many(start, targets, times):
    """Launch velocities that reach each target after each time."""
    T = times[:, None]
    v = (targets - start) / T + np.array([0, 0, flight.G / 2]) * T
    for _ in range(3):
        p, u = np.tile(start, (len(v), 1)), v
        for _ in range(24):
            p, u = court.step(p, u, T / 24)
        v = v + (targets - p) / T * 1.15
    return v


# the shots a robot thinks about: where on the wall (y, z), and how fast (m/s, on average)
SHOTS = np.array([(y, z, s) for y in np.linspace(-2.1, 2.1, 9)
                  for z in (0.6, 0.8, 1.05, 1.35, 1.7, 2.1, 2.4) for s in (3.0, 3.7, 4.4, 5.1, 5.8)])


def grip_way(n):
    """From the bat towards the hand, for bats facing n: up, and back."""
    level = np.hypot(n[..., 0], n[..., 1]) + 1e-9
    return np.stack([-n[..., 0] * n[..., 2] / level, -n[..., 1] * n[..., 2] / level, level], -1)


SWINGS = np.array([0.24, 0.28, 0.32, 0.36, 0.40, 0.45])     # s a swing may take


def wind_up(height, vel, face):
    """How long each swing should take, and how far the arm would overshoot its limits (m).

    A long swing dips low and folds the arm too far; a short one is abrupt.
    Bat velocities and facings are given in the robot's own frame.
    """
    s = np.linspace(0, 1, 12)[:, None, None, None]          # moments x swings x shots x 3
    T = SWINGS[:, None, None]
    end = np.column_stack([np.full(len(vel), REACH), np.zeros(len(vel)), np.full(len(vel), height)])
    e = s ** 3 * (10 - 15 * s + 6 * s * s)
    bat = READY + (end - READY) * e + vel * T * s ** 3 * (-4 + 7 * s - 3 * s * s)
    n = READY_FACE + (face - READY_FACE) * e
    n = n / np.linalg.norm(n, axis=-1, keepdims=True)
    wrist = bat + (D.L_J6 + D.L_BAT) * grip_way(n) - [D.ARM_X, 0, D.CHASSIS_Z + D.J1_Z + D.J2_Z]
    far = np.linalg.norm(wrist, axis=-1)
    over = np.maximum(0, 0.25 - far) + np.maximum(0, far - 0.64) + np.maximum(0, 0.14 - bat[..., 2])
    over = over.max(axis=0)                                 # swings x shots
    best = np.argmin(over - 0.02 * SWINGS[:, None], axis=0)
    return SWINGS[best], over[best, np.arange(len(vel))]


def turned(v, yaw):
    """World vectors in the frame of a robot facing yaw."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([c * v[..., 0] + s * v[..., 1], c * v[..., 1] - s * v[..., 0], v[..., 2]], -1)


def playable(p, v_in, v, yaw):
    """Can the arm play these shots? Bat speed, and the ball must stay clear of the wrist."""
    e = B.BOUNCE_BAT
    n = v - v_in
    n = n / np.linalg.norm(n, axis=1, keepdims=True)
    along = ((v * n).sum(1) + e * (n @ v_in)) / (1 + e)
    grip = grip_way(n)
    ok = (along > 0) & (along < BAT_SPEED) & (n[:, 0] > 0.15)
    ok &= wind_up(p[2], turned(along[:, None] * n, yaw), turned(n, yaw))[1] < 0.01
    for before in np.linspace(0, 0.2, 11):              # s before the hit
        gap = 0.03 * n - before * v_in - (0.17 * grip - before * along[:, None] * n)
        ok &= np.linalg.norm(gap, axis=1) > 0.09
    return ok


def aim_yaw(p, target):
    """Which way a robot faces for a shot: towards the target, but not too far round."""
    return np.clip(np.arctan2(target[..., 1] - p[1], target[..., 0] - p[0]), -0.7, 0.7)


def imagine(ball, v_in, me, opponent, opponent_v):
    """Every shot from here: its launch, whether it is safe, and the time it leaves the opponent."""
    targets = np.column_stack([np.full(len(SHOTS), court.WALL_AT), SHOTS[:, :2]])
    times = np.linalg.norm(targets - ball, axis=1) / SHOTS[:, 2]
    v = aim_many(ball, targets, times)
    t, P, V, S, W, F = court.predict(np.tile(ball, (len(v), 1)), v, np.zeros_like(v), h=0.02)
    n = np.arange(len(v))
    first = np.argmax(F >= 1, axis=0)
    land = P[first, n]
    fault = (W[first, n] != 1) | (F[-1] < 1) | ~playable(ball, v_in, v, aim_yaw(ball, targets))
    fault |= (np.abs(land[:, 1]) > B.SIDE_Y - 0.1) | (land[:, 0] < B.BACK_X + 0.1) | (land[:, 0] > B.SHORT_X - 0.15)
    safe = ~fault
    safe &= (np.abs(land[:, 1]) < B.SIDE_Y - 0.3) & (land[:, 0] > B.BACK_X + 0.3) & (land[:, 0] < B.SHORT_X - 0.35)
    # not through the opponent, who is about 0.9 m tall
    d = np.hypot(P[..., 0] - opponent[0], P[..., 1] - opponent[1])
    safe &= ~((d < 0.5) & (P[..., 2] < 1.1) & (W == 0)).any(axis=0)
    # and not back onto oneself
    d = np.hypot(P[..., 0] - me[0], P[..., 1] - me[1])
    safe &= ~((d < 0.5) & (P[..., 2] < 1.1) & (W == 1) & (F < 2)).any(axis=0)
    safe &= SHOTS[:, 1] > B.TIN + 0.12 + 0.2 * times        # slow shots are less exact
    # when and where the opponent could hit it
    can = (W == 1) & (F < 2) & (P[..., 2] > LOW) & (P[..., 2] < HIGH) & (P[..., 0] < FRONT + REACH)
    q = opponent[:2] + 0.2 * opponent_v[:2]
    far = np.hypot(P[..., 0] - REACH - q[0], P[..., 1] - q[1]) - 0.1
    spare = np.where(can, t[:, None] - drive_time(far) - REACT, -9.0).max(axis=0)
    return dict(v=v, fault=fault, times=times, targets=targets, safe=safe, spare=spare, land=land)


class SquashPlayer(ChaosPlayer):
    space = 0.80
    TOP, PUSH = SPEED, PUSH

    def __init__(self, robot, x, y, brain):
        Swapper.__init__(self, robot, x, y)
        self.yaw0, self.brain = 0.0, brain
        self.goal = np.array([x, y, 0.0])
        self.others, self.twisted, self.when, self.shot = [], False, None, None

    def rest(self):
        super().rest()
        self.when = self.shot = None

    def strike(self, at, p, v_in, v_out, spin):
        """Like Player.strike, but the ball grips the bat and may already be spinning."""
        cmd, kick, r = v_out - self.bias, np.zeros(3), D.BALL_R
        for _ in range(6):
            n = cmd - kick - v_in
            n /= np.linalg.norm(n)
            along = (cmd @ n + self.e * (v_in @ n)) / (1 + self.e)
            across = v_in - (v_in @ n) * n
            slide = across * min(1, 0.6 / (np.linalg.norm(across) + 1e-9))
            slip = across - slide + R.cross(spin, -r * n)
            s = np.linalg.norm(slip) + 1e-9
            kick = -slip / s * min(0.4 * s, B.GRIP * (1 + self.e) * (along - v_in @ n))
        self.plan = dict(at=at, ball=p, bat=p - n * (r + D.BLADE_T / 2), vel=along * n + slide,
                         face=n, out=v_out, spin=spin + 1.5 / r ** 2 * R.cross(-r * n, kick))


class Squash:
    SCENE = "squash"

    def __init__(self, seed=0, brains=("smart", "smart"), world=None):
        self.w = world or R.World(self.SCENE)
        self.w.reset()
        self.rng = np.random.default_rng(seed)
        self.k, self.crashes, self.tilt = 0, set(), 0.0
        self.players = [SquashPlayer(r, *B.SCENES["squash"][0][i][1:3], brains[i])
                        for i, r in enumerate(self.w.robots)]
        for i, p in enumerate(self.players):
            p.others = [self.players[1 - i]]
        self.points, self.winner, self.falls = [0, 0], None, 0
        self.rallies, self.log, self.news = [], [], []
        self.server = int(self.rng.integers(2))
        self.state, self.since, self.live = "ready", 0.0, False
        self.active, self.hits, self.touching, self.check = self.server, 0, False, None
        self.away()

    @property
    def t(self):
        return self.k * DT

    def say(self, text):
        self.news = [(self.t, text)] + self.news[:3]

    def name(self, i):
        return NAMES[self.players[i].r.name]

    def away(self):
        self.live = False
        self.w.d.qpos[self.w.ball_q[0]:self.w.ball_q[0] + 3] = AWAY
        self.w.d.qvel[self.w.ball_v[0]:self.w.ball_v[0] + 6] = 0

    # --- between points ---------------------------------------------------------
    def get_ready(self):
        """Drive to the starting places. When both are there, the ball is tossed to the server."""
        s, o = self.players[self.server], self.players[1 - self.server]
        side = 1.0 if s.r.pose[1] >= o.r.pose[1] else -1.0          # no crossing over
        s.home, o.home = np.array([-0.2, 0.75 * side]), np.array([-0.5, -0.75 * side])
        calm = True
        for p in (s, o):
            p.goal = np.array([*p.home, 0.0])
            calm &= np.hypot(*(p.r.pose[:2] - p.home)) < 0.08 and np.hypot(*p.r.velocity[:2]) < 0.1
            calm &= p.r.tilt < 3 and not p.twisted
        if (calm and self.t > self.since + 0.8) or self.t > self.since + 6:
            to = np.array([s.home[0] + REACH + 0.12, s.home[1], 0.9]) + [*self.rng.uniform(-0.1, 0.1, 2), 0]
            start = to + [0.9, 0, 0.1]              # somebody in front throws it gently
            v = flight.aim(start, to, 0.6)
            self.w.put_ball(start, v)
            self.track, self.spin = Tracker(start, self.rng, 1e-5), np.zeros(3)
            self.track.restart(v, 0.2)
            self.active, self.hits, self.walls, self.floors = self.server, 0, 1, 0     # as if off the wall
            self.live, self.touching, self.check, self.state = True, False, None, "rally"
            self.last, self.real_walls, self.real_floors = set(), 0, 0

    def stand_up(self, i):
        old, other = self.players[i], self.players[1 - i]
        y = -0.9 if other.r.pose[1] > 0 else 0.9
        old.r.stand_up(-0.6, y, 0.0)
        self.players[i] = new = SquashPlayer(old.r, -0.6, y, old.brain)
        new.others, other.others, new.last_act = [other], [new], self.t - DT
        self.state = "after"

    def point(self, winner, why):
        self.points[winner] += 1
        self.rallies.append(dict(winner=self.players[winner].r.name, hits=self.hits, why=why))
        self.say(f"{why}   Point {self.name(winner)}!")
        self.server, self.state, self.since = winner, "after", self.t
        if self.points[winner] >= POINTS:
            self.winner = winner
            self.say(f"{self.name(winner)} wins {self.points[winner]} - {self.points[1 - winner]}!")
        for p in self.players:
            p.rest()
            p.goal = p.r.pose

    def let(self, why):
        self.rallies.append(dict(winner=None, hits=self.hits, why=why))
        self.say(why + "   Play it again")
        self.state, self.since = "after", self.t
        for p in self.players:
            p.rest()
            p.goal = p.r.pose

    # --- planning -----------------------------------------------------------------
    def see(self):
        """Update the estimate of the ball, bounces included."""
        x = self.track.x
        self.track.see(self.w.ball_state(0)[0], SEE_EVERY)
        x = self.track.x
        for axis, sign, at, normal, e in ((0, 1, court.WALL_AT, court.WALL, B.BOUNCE_WALL),
                                          (2, -1, D.BALL_R, court.FLOOR, B.BOUNCE_FLOOR)):
            if sign * (x[axis] - at) > -0.001 and sign * x[3 + axis] > 0.2:
                v, w = flight.bounce(x[None, 3:], self.spin[None], normal, e, B.GRIP)
                self.track.restart(v[0], 0.25)
                self.track.P[:3, :3] += np.eye(3) * 4e-4
                self.spin = w[0]
                if axis == 0:
                    self.walls += 1
                else:
                    self.floors += 1

    def plan(self, me, other):
        """Choose where to meet the ball, then which shot to play."""
        x, now = self.track.x, self.t
        t, P, V, S, W, F = (a[:, 0] if a.ndim > 1 else a for a in
                            court.predict(x[:3], x[3:], self.spin, self.walls, self.floors))
        can = (W >= 1) & (F < (2 if self.hits else 1)) & (P[:, 2] > LOW) & (P[:, 2] < HIGH) & (P[:, 0] < FRONT + REACH) & (t > 0.03)
        first = np.argmax(F >= 1)
        out = F[first] and self.floors == 0 and self.hits and (
            abs(P[first, 1]) > B.SIDE_Y + 0.2 or P[first, 0] < B.BACK_X - 0.2 or P[first, 0] > B.SHORT_X + 0.15)
        if out and (me.when is None or me.when - now > COMMIT):
            me.rest()                           # it is going out: leave it
            me.goal = me.r.pose
            return
        if not can.any():
            return
        here = me.r.pose[:2] + 0.12 * me.r.velocity[:2]
        far = np.hypot(P[:, 0] - REACH - here[0], P[:, 1] - here[1]) - 0.05
        spare = t - drive_time(far)
        cost = t + 0.8 * np.abs(P[:, 2] - BEST) + 0.15 * np.maximum(0, V[:, 2] - 1) + 4 * np.maximum(0, np.where(far > 0.1, 0.45, 0) - spare)
        if me.when is not None:                 # don't keep changing one's mind
            cost += 1.5 * np.abs(now + t - me.when)
            if me.when - now < COMMIT:          # the swing is about to start
                cost = np.abs(now + t - me.when)
        i = int(np.argmin(np.where(can, cost, 99)))
        left = t[i]
        if me.when is not None and abs(now + left - me.when) < 0.012 and me.when - now > 0.02:
            left = me.when - now                # between two steps of the prediction
        else:
            me.when = now + left
        p, v = court.step(P[i][None], V[i][None], left - t[i])
        p, v = p[0], v[0]
        if me.shot is None or (left < COMMIT and not me.shot["final"]):
            me.shot = self.choose(me, other, p, v, S[i], left)
        shot = me.shot
        out = flight.aim(p, shot["target"], shot["time"])
        me.strike(now + left, p, v, out, S[i])
        hopeless = far[i] > 0.15 and spare[i] < -0.15 and left < COMMIT
        yaw = float(aim_yaw(p, shot["target"]))
        if me.riding:                           # the swing has not started yet
            me.WIND_UP = float(wind_up(p[2], turned(me.plan["vel"], yaw)[None], turned(me.plan["face"], yaw)[None])[0][0])
        goal = p[:2] - REACH * np.array([math.cos(yaw), math.sin(yaw)])
        me.goal = np.array([np.clip(goal[0], BACK, FRONT), np.clip(goal[1], -SIDE, SIDE), yaw])
        if hopeless and me.riding:              # run for it, but no wild lunge
            me.plan = None

    def choose(self, me, other, p, v_in, spin, left):
        look = other.r.pose[:2] + other.r.velocity[:2] * min(left, 0.3)
        s = imagine(p, v_in, me.goal[:2], look, other.r.velocity * 0.5)
        score = s["spare"] + self.rng.normal(0, 0.05, len(SHOTS))
        if self.hits == 0:                      # a serve has to be easy to return
            score = np.abs(s["spare"] - 0.55)
        elif me.brain == "random":
            score = self.rng.random(len(SHOTS))
        # when nothing is safe: whatever lands closest to the middle of the court
        off = np.hypot(s["land"][:, 0], s["land"][:, 1]) + 5 * (s["fault"])
        score = np.where(s["safe"], score, 99 + off)
        # is there still time to turn, and to drive to where this shot is played from?
        yaw = aim_yaw(p, s["targets"])
        turn = np.abs(yaw - me.r.pose[2]) - 2.0 * max(0, left - 0.3)
        spot = p[:2] - REACH * np.column_stack([np.cos(yaw), np.sin(yaw)])
        here = me.r.pose[:2] + 0.12 * me.r.velocity[:2]
        late = drive_time(np.hypot(*(spot - here).T) - 0.03) + 0.05 - left
        hurry = 8 * np.maximum(0, turn) + 8 * np.maximum(0, late)
        score, off = score + hurry, off + hurry
        for i in np.argsort(score)[:10]:         # look closer at the best ones, with the spin the bat gives
            me.strike(0, p, v_in, s["v"][i], spin)
            good = bool(s["safe"][i]) and self.lands(p, s["v"][i], me.plan["spin"])
            if good:
                break
        else:
            i = int(np.argmin(off))             # nothing good: play it safe
        return dict(target=s["targets"][i], time=s["times"][i], spare=float(s["spare"][i]),
                    final=left < COMMIT, out=s["v"][i], safe=good, good=good, land=s["land"][i])

    def lands(self, p, v, spin):
        """Would this shot be good, with a little room to spare?"""
        t, P, V, S, W, F = court.predict(p, v, spin, h=0.02)
        wall, land = np.argmax(W[:, 0] >= 1), np.argmax(F[:, 0] >= 1)
        if not (0 < wall < land):
            return False
        return (B.TIN + 0.2 < P[wall, 0, 2] < B.TOP - 0.15 and abs(P[land, 0, 1]) < B.SIDE_Y - 0.25
                and B.BACK_X + 0.25 < P[land, 0, 0] < B.SHORT_X - 0.3)

    def keep_clear(self, me, other):
        """Where to wait: near the middle, but out of the way of the one who plays."""
        gx, gy = np.meshgrid(np.arange(-1.6, 1.0, 0.2), np.arange(-1.8, 1.81, 0.2))
        spots = np.column_stack([gx.ravel(), gy.ravel()])
        a, b = other.r.pose[:2], other.goal[:2]
        here = me.r.pose[:2]
        cost = np.hypot(spots[:, 0] + 0.3, spots[:, 1]) + 0.25 * np.hypot(*(spots - here).T)
        for s in np.linspace(0, 1, 9):          # both move at once
            gap = np.hypot(*(here + (spots - here) * s - a - (b - a) * s).T)
            cost += 5 * np.maximum(0, 1.0 - gap)
        reach = b + [0.45, 0]                   # room to swing
        cost += 6 * np.maximum(0, 1.15 - np.hypot(*(spots - b).T)) + 6 * np.maximum(0, 1.0 - np.hypot(*(spots - reach).T))
        if other.shot is not None:              # and out of the line to the wall
            to = other.shot["target"][:2] - reach
            along = np.clip(((spots - reach) @ to) / (to @ to), 0, 1)
            cost += 3 * np.maximum(0, 0.7 - np.hypot(*(spots - reach - along[:, None] * to).T))
        cost += 0.3 * np.hypot(*(spots - me.goal[:2]).T)
        me.goal = np.array([*spots[int(np.argmin(cost))], 0.0])

    # --- one step -------------------------------------------------------------------
    def step(self):
        k, now = self.k, self.t
        if self.state == "after":
            if self.live and now > self.since + 0.9:
                self.away()
            if self.winner is None and now > self.since + 1.0:
                self.state, self.since = "ready", now
        if self.state == "fallen" and now > self.since + 1.5:
            self.stand_up(self.fallen)
        if self.state == "ready":
            self.get_ready()
        if self.state == "rally":
            me, other = self.players[self.active], self.players[1 - self.active]
            if k % round(SEE_EVERY / DT) == 0 and not self.touching:
                self.see()
                if self.check and now > self.check["t"] + 0.14:
                    self.learn()
            if k % PLAN_EVERY == 0 and not self.touching and not (me.plan and me.plan["at"] - now < 0.05):
                self.plan(me, other)
            if k % 25 == 5:
                self.keep_clear(other, me)
        for p in self.players:
            p.act(now)
        self.w.step()
        self.k += 1
        if not self.live and self.state != "rally":
            self.away()
        self.crashes |= self.w.crashes()
        self.tilt = max(self.tilt, *(r.tilt for r in self.w.robots))
        for i, p in enumerate(self.players):
            if p.r.tilt > 40 and self.state in ("rally", "after"):
                self.falls += 1
                if self.state == "rally":
                    self.point(1 - i, f"{self.name(i)} fell over!")
                self.fallen, self.state, self.since = i, "fallen", self.t
        if self.state == "rally":
            bases = {p.r.name + "_base" for p in self.players}
            if any(set(pair) == bases for pair in self.w.crashes()):
                self.let("They bumped into each other.")
            else:
                self.rules()

    def rules(self):
        i = self.active
        me, now = self.players[i], self.t
        touch = self.w.ball_touches(0)
        new, self.last = touch - self.last, touch
        mine = me.r.name + "_blade"
        if mine in touch and not self.touching:
            self.touching = True
        elif self.touching and mine not in touch:
            self.touching = False
            self.after_hit(me)
            return
        p, _ = self.w.ball_state(0)
        for what in new - {mine}:
            if what == "wall":
                if not B.TIN < p[2] < B.TOP:
                    return self.point(i, "Too low!" if p[2] < 1 else "Too high!")
                self.real_walls += 1
            elif what == "floor":
                if self.hits and not self.real_walls:
                    return self.point(i, "It never reached the wall!")
                self.real_floors += 1
                if self.real_floors == 1 and self.hits and (abs(p[1]) > B.SIDE_Y or p[0] < B.BACK_X):
                    return self.point(i, "Out!")
                if self.real_floors == 1 and self.hits and p[0] > B.SHORT_X:
                    return self.point(i, "Too short!")
                if self.real_floors == 2:
                    return self.point(1 - i, f"{self.name(i)} can't reach it!")
            else:                               # it hit a robot
                hit = 0 if what.startswith(self.players[0].r.name + "_") else 1
                if hit != i and self.hits and not self.real_walls:
                    return self.let("It hit the opponent.")
                return self.point(1 - hit, f"It hit {self.name(hit)}!")
        if p[2] < -0.5 or np.abs(p[:2]).max() > 7:
            self.point(i if self.real_floors == 0 else 1 - i, "Out!" if self.real_floors == 0 else f"{self.name(i)} can't reach it!")

    def after_hit(self, me):
        self.hits += 1
        plan, shot = me.plan or {}, me.shot or {}
        p, v = self.w.ball_state(0)
        self.track.x[:3] = p + self.rng.normal(0, NOISE, 3)
        self.track.restart(plan.get("out", v), 0.4)
        self.spin = plan.get("spin", np.zeros(3))
        self.check = dict(t=self.t, player=me, pos=self.track.x[:3].copy(), out=plan.get("out", v))
        self.log.append(dict(t=round(self.t, 3), robot=me.r.name, spare=shot.get("spare"), at=p.round(2).tolist(),
                             error=float(np.linalg.norm(v - plan.get("out", v))), speed=float(np.linalg.norm(v)),
                             late=self.t - plan.get("at", self.t), safe=shot.get("safe")))
        me.rest()
        self.active = 1 - self.active
        self.walls = self.floors = self.real_walls = self.real_floors = 0

    def learn(self):
        """Compare the flight with the plan, but ignore what cannot be the robot's own mistake."""
        c, self.check = self.check, None
        if self.walls:
            return
        _, v = flight.fly(c["pos"], c["out"], self.t - c["t"])
        off = self.track.x[3:] - v
        if np.linalg.norm(off) < 1.0:
            c["player"].bias += 0.35 * off

    real_walls = real_floors = 0


def play(job):
    seed, brains, longest = job
    g = Squash(seed, brains)
    while g.winner is None and g.t < longest:
        g.step()
    spare = [h["spare"] for h in g.log if h["spare"] is not None]
    return dict(seed=seed, brains=brains, points=g.points, winner=None if g.winner is None else "AB"[g.winner],
                seconds=round(g.t, 1), rallies=g.rallies, hits=len(g.log), falls=g.falls, parts_that_collided=sorted(g.crashes),
                most_tilt_deg=round(g.tilt, 1), aim_error=round(float(np.median([h["error"] for h in g.log] or [0])), 2))


def many(jobs, name):
    B.main("squash")
    with ProcessPoolExecutor(3) as pool:
        rows = []
        for r in pool.map(play, jobs):
            rows.append(r)
            print({k: v for k, v in r.items() if k != "rallies"}, "hits per rally:", [x["hits"] for x in r["rallies"]], flush=True)
    with open(os.path.join(R.HERE, "results", name), "w", newline="\n") as f:
        json.dump(rows, f, indent=2)
    return rows


def test(starts, longest):
    """Does every match end with a winner on 5 points?"""
    rows = many([(s, ("smart", "smart"), longest) for s in range(starts)], "squash.json")
    done = sum(r["winner"] is not None for r in rows)
    hits = [x["hits"] for r in rows for x in r["rallies"]]
    print(f"{done} of {starts} matches had a winner; {len(hits)} rallies, {np.mean(hits):.1f} hits each, "
          f"longest {max(hits)}; {sum(r['falls'] for r in rows)} falls")
    return done == starts and np.mean(hits) >= 2


def strategy(starts, longest):
    """A robot that picks its shots against one that hits anywhere. They change ends every match."""
    rows = many([(s, ("smart", "random") if s % 2 else ("random", "smart"), longest) for s in range(starts)],
                "squash_strategy.json")
    won = sum(r["winner"] is not None and r["brains"]["AB".index(r["winner"])] == "smart" for r in rows)
    points = [sum(r["points"][r["brains"].index(b)] for r in rows) for b in ("smart", "random")]
    print(f"the smart robot won {won} of {starts} matches, and {points[0]} points to {points[1]}")
    return won > starts / 2


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--test", action="store_true")
    a.add_argument("--strategy", action="store_true")
    a.add_argument("--seed", type=int)
    a.add_argument("--starts", type=int, default=10)
    a.add_argument("--longest", type=float, default=180, help="s, give up on a match after this")
    a = a.parse_args()
    if a.test or a.strategy:
        raise SystemExit(0 if (test if a.test else strategy)(a.starts, a.longest) else 1)
    import time
    import window
    from squash import Squash as Game       # the same class that window.py sees
    g, _, _ = window.run(int(time.time()) if a.seed is None else a.seed, Game, window.Court, "Squash: first to 5 points")
    print("score:", g.points)

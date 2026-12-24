"""Chaos mode: four robots in a circle, random passes, random tricks, and a villain.

    python sim/chaos.py              play it: you are the villain (keys are on screen)
    python sim/chaos.py --test       10 random starts without a villain
    python sim/chaos.py --villain    measure how well the robots survive each attack

Every hit goes to a random robot. The referee books each ball's arrival two
hits ahead, so a robot always has time between balls, and fits tricks into the
gaps. Nothing is scripted: another seed gives another game.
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
import build_scene
import design as D
from rally import DT, REACH, Tracker, Volley
from swap import Swapper

GAP = 1.15                      # s, least time between two balls for one robot
QUICK, SLOW, LOB = 0.95, 1.25, 1.45     # s in the air: normal passes, and a lob
SPIN_TIME, SETTLE = 1.8, 0.60   # s for a full spin; s a robot needs ready before a ball
SWAP_NEXT, SWAP_ACROSS = 1.95, 2.35     # s to swap with a neighbour, or straight across
CLOSE = 0.85                    # m between two bases before they push away from each other
P_LOB, P_SELF = 0.15, 0.12      # chance of each trick at a hit
SURPRISE = 0.5                  # m/s; a hit this far off was not the robot's own mistake
PARK = np.array([50.0, 0, 1])   # where unused balls wait
NAMES = ("orange", "green", "blue", "purple")
WIND, SHOVE, SMACK = 3.0, 450.0, 2.2    # m/s, N for 0.2 s, m/s


class ChaosPlayer(Swapper):
    WIND_UP = 0.45
    CATCH = 4.0             # m/s per unit of lean: how hard to drive under a lean

    def __init__(self, robot, k):
        x, y, a = build_scene.ring(k)
        super().__init__(robot, x, y)
        self.yaw0 = R.wrap(math.radians(a))
        self.others, self.twisted = [], False

    def think(self, now, x, target, flight_time):
        super().think(now, x, target, flight_time)
        if self.plan:
            # face partly towards the target: a big turn would cost too much time
            p = self.plan["ball"]
            to = target[:2] - p[:2]
            yaw = self.yaw0
            if np.hypot(*to) > 0.4:
                yaw += float(np.clip(R.wrap(math.atan2(to[1], to[0]) - yaw), -0.45, 0.45))
            self.goal = np.array([*(p[:2] - REACH * np.array([math.cos(yaw), math.sin(yaw)])), R.wrap(yaw)])

    def play(self, now):
        """After a wild lunge the arm can end up twisted: untwist it before anything else."""
        if self.riding:
            q = np.abs(np.degrees(self.r.w.d.qpos[self.r.aq]))
            self.twisted = self.twisted or q[0] > 110 or q[3] > 75 or q[5] > 100
            if self.twisted:
                self.twisted = not self.r.untwist()
                if not self.twisted:            # carry on from where the bat is now
                    p, _, n = self.r.bat()
                    out, at, _, _ = self._frame()
                    self.place, self.face = rally.Glide(out.T @ (p - at)), rally.Glide(out.T @ n)
                return
        super().play(now)

    def act(self, now):
        super().act(now)
        if self.r.hold:
            return
        # keep clear of the others: push away from any base that is too close
        me = self.r.pose[:2]
        for o in self.others:
            gap = me - o.r.pose[:2]
            d = float(np.hypot(*gap))
            limit = 0.72 if self.move or o.move else CLOSE
            if d < limit:
                self.r.order_v[:2] += gap / d * 4 * (limit - d)
        # about to tip over: drive the way it leans, to get the wheels back underneath
        lean = self.r.w.d.xmat[self.r.body][[2, 5]]
        size = float(np.hypot(*lean))
        if size > 0.05:
            self.r.order_v[:2] += self.CATCH * lean * (1 - 0.05 / size)


class ChaosBall(Volley):
    """A ball that goes to a random robot after every hit."""
    PLAN_EVERY = 12

    def __init__(self, game, i, rng):
        self.game, self.w, self.players, self.rng = game, game.w, game.players, rng
        self.roam, self.i, self.beat = np.array([0.08, 0.08]), i, None
        self.live, self.hits, self.log, self.over, self.touching = False, 0, [], None, False
        self.back_at, self.saving = 0.0, False

    def throw_in(self, now, to, seconds):
        """Someone outside the circle throws the ball to a robot."""
        a = self.rng.uniform(0, 2 * math.pi)
        start = np.array([3.0 * math.cos(a), 3.0 * math.sin(a), 1.3])
        v = flight.aim(start, self.game.spot(to), seconds)
        self.w.put_ball(start, v, self.i)
        self.track = Tracker(start, self.rng, 3e-5)
        self.track.restart(v, 0.2)
        self.t, self.active, self.eta = now, to, now + seconds
        self.live, self.over, self.check, self.touching, self.saving = True, None, None, False, False
        self.game.book_next(self)
        self.target = self.pick()

    def pick(self):
        off = self.rng.uniform(-1, 1, 2) * self.roam
        return self.game.spot(self.next) + [*off, 0]

    def next_player(self):
        """Called at each hit: the booked robot becomes the receiver, and the hit after is booked."""
        self.active, self.eta = self.next, self.eta_next
        self.game.book_next(self)
        return self.active

    def learn(self):
        """Learn from own mistakes, but not from a ball that somebody smacked."""
        p = self.check["player"]
        before = p.bias.copy()
        super().learn()
        if np.linalg.norm(p.bias - before) > 0.35 * SURPRISE:
            p.bias = before

    def flight_time(self, t):
        return float(np.clip(self.eta_next - t, 0.8, 1.7))

    def my_turn(self):
        return self.game.first_ball(self.active) is self


class Chaos:
    SCENE = "chaos"

    def __init__(self, seed=0, balls=2, world=None, tricks=True):
        self.w = world or R.World(self.SCENE)
        self.w.reset()
        self.w.wind[:] = 0
        self.w.d.xfrc_applied[:] = 0
        self.rng = np.random.default_rng(seed)
        self.k, self.crashes, self.tilt, self.tricks = 0, set(), 0.0, tricks
        self.fallen = {}                    # robot number: when it is stood up again
        self.players = [ChaosPlayer(r, k) for k, r in enumerate(self.w.robots)]    # by place on the circle
        for p in self.players:
            p.others = [o for o in self.players if o is not p]
        self.busy = [0.0] * 4               # no ball may arrive at a place before this time
        self.wish, self.next_trick = None, 2.5
        self.shoves, self.wind_until = [], 0.0
        self.balls = [ChaosBall(self, i, self.rng) for i in range(len(self.w.ball_geom))]
        self.score = dict(passes=0, streak=0, best=0, drops=0, falls=0, spins=0, lobs=0, selfies=0, swaps=0, saves=0)
        self.wanted, self.news = balls, []
        for i, b in enumerate(self.balls):
            b.back_at = 0.1 + 0.6 * i if i < balls else math.inf
            self.park(b)
        self.w.refresh()

    # --- who gets which ball, and when --------------------------------------
    @property
    def t(self):
        return self.k * DT

    def spot(self, place):
        x, y, a = build_scene.ring(place)
        a = math.radians(a)
        return np.array([x + REACH * math.cos(a), y + REACH * math.sin(a), Swapper.HEIGHT])

    def arrivals(self, place, but=None):
        out = []
        for b in self.balls:
            if b.live and b is not but:
                if b.active == place:
                    out.append(b.eta)
                if getattr(b, "next", None) == place:
                    out.append(b.eta_next)
        return out

    def first_ball(self, place):
        mine = [b for b in self.balls if b.live and b.active == place]
        return min(mine, key=lambda b: b.eta) if mine else None

    def room(self, place, t, but):
        """Smallest time between a ball arriving at t and any other one there."""
        if t < self.busy[place]:
            return -1.0
        return min((abs(t - a) for a in self.arrivals(place, but)), default=9.0)

    def book_next(self, ball):
        """Choose who gets this ball after its present receiver, and how long it flies."""
        r, j, t1 = self.rng, ball.active, ball.eta
        ball.next = None
        kind, places, times = "pass", [k for k in range(4) if k != j], (QUICK, SLOW)
        roll = r.random() if self.tricks else 1.0
        if roll < P_LOB:
            kind, times = "lob", (LOB, LOB + 0.05)
        elif roll < P_LOB + P_SELF:
            kind, places, times = "self", [j], (GAP, SLOW + 0.05)
        avoid = set(self.wish or ())
        best = None
        for again in range(3):
            options = [(k, r.uniform(*times)) for k in places for _ in range(4)]
            r.shuffle(options)
            for k, T in options:
                k = int(k)
                gap = self.room(k, t1 + T, ball)
                if k in avoid:              # someone there is waiting to do a trick
                    gap = min(gap, 0.5) - 1
                if best is None or gap > best[0]:
                    best = (gap, k, float(T), kind)
                if gap >= GAP:
                    break
            if best[0] >= GAP:
                break
            kind, places, times = "pass", [k for k in range(4) if k != j], (QUICK, LOB)
        _, ball.next, T, ball.kind = best
        ball.eta_next = t1 + T

    # --- tricks ---------------------------------------------------------------
    def free_until(self, place):
        return min(self.arrivals(place), default=99.0)

    def try_trick(self):
        if not self.tricks or self.t < self.next_trick or any(p.move for p in self.players):
            return
        now, r = self.t, self.rng
        live = sum(b.live for b in self.balls)
        if self.wish is None:
            # wish for a trick, and send no more balls there until it can happen
            n = 2 if live <= 2 and r.random() < 0.6 else 1
            self.wish, self.wish_until = tuple(int(k) for k in r.choice(4, n, replace=False)), now + 5
        if len(self.wish) == 2:
            i, j = self.wish
            need = SWAP_ACROSS if abs(i - j) == 2 else SWAP_NEXT
        else:
            need = SPIN_TIME
        if all(self.free_until(k) > now + need + SETTLE and self.calm(k) for k in self.wish):
            if len(self.wish) == 2:
                self.swap(i, j, need)
            else:
                self.spin(self.wish[0])
            self.wish, self.next_trick = None, now + need + r.uniform(0.2, 1.0)
        elif now > self.wish_until or (len(self.wish) == 2 and live > 2):
            self.wish = None

    def spin(self, place):
        p = self.players[place]
        p.travel(self.t, p.home, p.yaw0, SPIN_TIME, (0, 0), int(self.rng.choice([-1, 1])))
        self.busy[place] = self.t + SPIN_TIME + SETTLE
        self.score["spins"] += 1
        self.say(f"{self.colour(p)} spins!")

    def calm(self, place):
        """Is the robot at home and nearly still?"""
        p = self.players[place]
        return np.hypot(*(p.r.pose[:2] - p.home)) < 0.25 and np.hypot(*p.r.velocity[:2]) < 0.5

    def swap(self, i, j, seconds):
        a, b = self.players[i], self.players[j]
        ha, hb, ya, yb = a.home.copy(), b.home.copy(), a.yaw0, b.yaw0
        way = (hb - ha) / np.linalg.norm(hb - ha)
        side = np.array([-way[1], way[0]])
        if abs(i - j) == 2:                 # straight across: keep to one side each
            pa, pb = side * 0.43, -side * 0.43
        else:                               # neighbours: one passes inside, one outside
            inward = -(ha + hb) / np.linalg.norm(ha + hb)
            pa, pb = inward * 0.44, -inward * 0.36
        a.travel(self.t, hb, yb, seconds, pa)
        b.travel(self.t, ha, ya, seconds, pb)
        self.players[i], self.players[j] = b, a
        self.busy[i] = self.busy[j] = self.t + seconds + SETTLE
        self.score["swaps"] += 1
        self.say(f"{self.colour(a)} and {self.colour(b).lower()} swap!")

    def colour(self, p):
        return NAMES[self.w.robots.index(p.r)].capitalize()

    def say(self, text):
        self.news = [(self.t, text)] + self.news[:3]

    # --- the villain ------------------------------------------------------------
    def shove(self, robot=None):
        robot = int(self.rng.integers(4)) if robot is None else robot
        a = self.rng.uniform(0, 2 * math.pi)
        self.shoves.append((self.t + 0.2, robot, SHOVE * np.array([math.cos(a), math.sin(a)])))
        self.say(f"You shove {NAMES[robot]}!")

    def gust(self, seconds=2.0):
        a = self.rng.uniform(0, 2 * math.pi)
        self.w.wind[:] = [WIND * math.cos(a), WIND * math.sin(a), 0]
        self.wind_until = self.t + seconds
        self.say("Wind!")

    def smack(self):
        live = [b for b in self.balls if b.live and not b.touching]
        if live:
            b = live[int(self.rng.integers(len(live)))]
            a = self.rng.uniform(0, 2 * math.pi)
            v = self.w.ball_v[b.i]
            self.w.d.qvel[v:v + 2] += SMACK * np.array([math.cos(a), math.sin(a)])
            self.say("You smack a ball!")

    def extra_ball(self):
        idle = [b for b in self.balls if not b.live and b.back_at == math.inf]
        if self.wanted < len(self.balls):
            self.wanted += 1
            if idle and len(self.balls) - len(idle) < self.wanted:
                idle[0].back_at = self.t
            self.say(f"{self.wanted} balls!")

    def fewer_balls(self):
        self.wanted = max(1, self.wanted - 1)
        self.say(f"{self.wanted} ball" + "s" * (self.wanted > 1))

    # --- balls lost and found -----------------------------------------------------
    def park(self, b):
        b.live, b.next = False, None
        self.w.d.qpos[self.w.ball_q[b.i]:self.w.ball_q[b.i] + 3] = PARK + [b.i, 0, 0]
        self.w.d.qvel[self.w.ball_v[b.i]:self.w.ball_v[b.i] + 6] = 0

    def drop(self, b):
        self.score["drops"] += 1
        self.score["streak"] = 0
        self.say("Dropped!")
        b.live, b.next, b.lost_at = False, None, self.t
        if sum(x.live or x.back_at < math.inf for x in self.balls if x is not b) >= self.wanted:
            b.back_at = math.inf
        else:
            b.back_at = self.t + 1.0
        for p in self.players:                  # nobody waits for it any more
            if p.plan and not p.move and p.plan.get("ball_id") == b.i:
                p.rest()

    def referee(self):
        for b in self.balls:
            if b.live:
                continue
            if self.t >= b.back_at:
                T = 1.3
                gaps = [self.room(k, self.t + T, b) for k in range(4)]
                k = int(np.argmax(np.array(gaps) + self.rng.uniform(0, 0.1, 4)))
                if gaps[k] >= GAP or self.t > b.back_at + 2:
                    b.back_at = math.inf
                    b.throw_in(self.t, k, T)
            elif self.t > getattr(b, "lost_at", -9) + 0.9:
                self.park(b)

    def save(self, b):
        """If a ball was knocked far off, give it to whoever is nearest to it now."""
        m = flight.meet(b.track.x[:3], b.track.x[3:], Swapper.HEIGHT)
        if not m or m[0] < 0.35:
            return
        far = [np.hypot(*(m[1][:2] - self.spot(k)[:2])) for k in range(4)]
        b.eta = self.t + m[0]
        k = int(np.argmin(far))
        if k != b.active and far[k] + 0.35 < far[b.active] and self.room(k, b.eta, b) > 0.9 and not self.players[k].move:
            old = self.players[b.active]
            if self.first_ball(b.active) is b and not old.move:
                old.rest()
            b.active = k
            self.book_next(b)
            b.target = b.pick()
            b.saving = True
            self.say(f"{self.colour(self.players[k])} goes for the save!")

    def pick_up(self):
        """Notice robots that fell over, and stand them up again a little later."""
        for i, r in enumerate(self.w.robots):
            lean = r.tilt
            self.tilt = max(self.tilt, lean)
            if i not in self.fallen and lean > 40:
                self.fallen[i] = self.t + 1.5
                self.score["falls"] += 1
                self.say(f"{NAMES[i].capitalize()} fell over!")
            elif i in self.fallen and self.t > self.fallen[i]:
                place = next(k for k, p in enumerate(self.players) if p.r is r)
                x, y, a = build_scene.ring(place)
                a, d = math.radians(a), self.w.d
                d.qpos[r.free_q:r.free_q + 7] = [x, y, D.CHASSIS_Z, math.cos(a / 2), 0, 0, math.sin(a / 2)]
                d.qvel[r.free_v:r.free_v + 20] = 0      # base, wheels and arm
                d.qpos[r.aq] = R.Q_READY
                self.w.refresh()
                old = self.players[place]
                new = ChaosPlayer(r, place)
                new.others = old.others
                new.last_act = self.t - DT
                for p in self.players:
                    p.others = [new if o is old else o for o in p.others]
                self.players[place] = new
                self.busy[place] = max(self.busy[place], self.t + 0.8)
                del self.fallen[i]

    # --- one step -------------------------------------------------------------------
    def step(self):
        now = self.t
        self.referee()
        for b in self.balls:
            if b.live:
                b.before(self.k)
                p = self.players[b.active]
                if p.plan and b.my_turn():
                    p.plan["ball_id"] = b.i
                if self.k % 50 == 0 and not b.touching:
                    self.save(b)
        if self.k % 25 == 0:
            self.try_trick()
        for p in self.players:
            p.act(now)
        d = self.w.d
        for r in self.w.robots:
            d.xfrc_applied[r.body, :2] = 0
        self.shoves = [s for s in self.shoves if s[0] > now]
        for _, i, force in self.shoves:
            d.xfrc_applied[self.w.robots[i].body, :2] += force
        if now > self.wind_until:
            self.w.wind[:] = 0
        for b in self.balls:
            if not b.live and b.back_at == math.inf and self.t > getattr(b, "lost_at", -9) + 0.9:
                self.park(b)
        self.w.step()
        self.k += 1
        self.crashes |= self.w.crashes()
        self.pick_up()
        for b in self.balls:
            if b.live and self.after(b):
                self.score["passes"] += 1
                self.score["streak"] += 1
                self.score["best"] = max(self.score["best"], self.score["streak"])

    def after(self, b):
        kind = b.kind
        hit = b.after(self.k)
        if hit and b.saving:
            self.score["saves"] += 1
        if hit or b.over:
            b.saving = False
        if b.over == "ball touched the wrong bat":      # a deflection: it may still be saved
            b.over = None
            b.track.P[3:, 3:] += np.eye(3)
        if b.over or self.w.ball_state(b.i)[0][2] < 0.03:
            self.drop(b)
            return False
        if hit and kind in ("lob", "self"):
            self.score["lobs" if kind == "lob" else "selfies"] += 1
            who = self.colour(next(p for p in self.players if p.r.name == b.log[-1]["robot"]))
            self.say(f"{who} lobs it!" if kind == "lob" else f"{who} keeps it!")
        return hit


ATTACKS = ("shove", "gust", "smack", "extra_ball")


def play(job):
    seed, seconds, balls, attack = job
    g = Chaos(seed, balls)
    everything = attack == "everything"
    every, last, stop = (1.0, 3.0, 12.5) if everything else (4.0, 3.0, math.inf)
    before = None                       # drops until 3 s after the last attack
    while g.t < seconds:
        if everything and before is None and g.t >= stop + 3:
            before = g.score["drops"]
        if attack and last <= g.t < stop:
            getattr(g, str(g.rng.choice(ATTACKS)) if everything else attack)()
            last += every
        g.step()
    off = [h["off_centre"] for b in g.balls for h in b.log]
    return dict(seed=seed, balls=balls, attack=attack, **g.score,
                drops_after_attacks=None if before is None else g.score["drops"] - before,
                parts_that_collided=sorted(g.crashes), most_tilt_deg=round(g.tilt, 1),
                worst_off_centre_mm=round(1000 * max(off, default=0), 1),
                torque_limited_ms=round(1000 * DT * sum(r.saturated for r in g.w.robots)))


def many(jobs, name):
    build_scene.main("chaos")
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(play, jobs))
    with open(os.path.join(R.HERE, "results", name), "w", newline="\n") as f:
        json.dump(rows, f, indent=2)
    return rows


def test(starts, seconds):
    rows = many([(s, seconds, 2, None) for s in range(starts)], "chaos.json")
    for r in rows:
        print(r)
    good = sum(r["drops"] == 0 and not r["parts_that_collided"] for r in rows)
    total = {k: sum(r[k] for r in rows) for k in ("passes", "spins", "lobs", "selfies", "swaps", "drops")}
    print(total)
    print(f"{good} of {starts} starts had no drop and no contact")
    return good == starts and min(total[k] for k in ("spins", "lobs", "selfies", "swaps")) > 0


def villain(seconds):
    """Each attack every 4 s, three games each. Then a random one every second, and do they recover?"""
    attacks = ATTACKS + ("everything",)
    rows = many([(s, 20 if a == "everything" else seconds, 2, a) for a in attacks for s in range(3)],
                "chaos_villain.json")
    for a in attacks:
        r = [x for x in rows if x["attack"] == a]
        print(f"{a:11s}", {k: [x[k] for x in r] for k in ("passes", "best", "drops", "falls", "saves", "most_tilt_deg", "drops_after_attacks")},
              "touched:", [x["parts_that_collided"] for x in r if x["parts_that_collided"]])


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--test", action="store_true")
    a.add_argument("--villain", action="store_true")
    a.add_argument("--starts", type=int, default=10)
    a.add_argument("--seconds", type=float, default=20)
    a.add_argument("--seed", type=int)
    a = a.parse_args()
    if a.test:
        raise SystemExit(0 if test(a.starts, a.seconds) else 1)
    if a.villain:
        villain(min(a.seconds, 12))
    else:
        import time
        import window
        g, _, _ = window.run(int(time.time()) if a.seed is None else a.seed)
        print("score:", g.score)

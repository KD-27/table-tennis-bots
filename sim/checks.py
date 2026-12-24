"""Checks the simulated ball, swerve base and arm against calculations.

Run:  python sim/checks.py        (takes a few seconds; the checks run side by side)
Writes sim/results/checks.json
"""
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import robots as R
import ball as flight
import build_scene
import court
import design as D


def steps(seconds):
    return range(round(seconds / R.CONTROL_DT))


def hold(w, homes):
    for r, h in zip(w.robots, homes):
        r.drive(0, 0, 0)
        r.swing(h[0], np.zeros(3), h[1])


def homes(w):
    return [(b[0], b[2]) for b in (r.bat() for r in w.robots)]


def check_model():
    w = R.World()
    M = D.MASS
    want = sum(M.values()) + 3 * (M["fork"] + M["wheel"])
    got = float(w.robots[0].mass)
    h = homes(w)
    for _ in steps(1.0):
        hold(w, h)
        w.step()
    sag = max(np.linalg.norm(r.bat()[0] - a[0]) for r, a in zip(w.robots, h))
    drift = max(np.linalg.norm(r.pose[:2] - [x, 0]) for r, x in zip(w.robots, (-1.7, 1.7)))
    return {"robot_kg": round(got, 2), "bat_moves_mm": round(1000 * sag, 2),
            "base_moves_mm": round(1000 * drift, 2),
            "ok": abs(got - want) < 1e-6 and sag < 0.003 and drift < 0.003}


def check_flight():
    """Free flight against the predictor, then bounces off the floor."""
    w = R.World()
    h = homes(w)
    p, v = np.array([0, 0, 0.8]), np.array([2.2, 0.4, 4.6])
    w.put_ball(p, v)
    for _ in steps(0.9):
        hold(w, h)
        w.step()
    err = np.linalg.norm(w.ball[0] - flight.fly(p, v, 0.9)[0])
    target = np.array([1.1, 0.3, 0.7])
    miss = np.linalg.norm(flight.fly([-1.1, 0, 0.7], flight.aim([-1.1, 0, 0.7], target, 0.95), 0.95)[0] - target)
    w.put_ball([0, 0, 0.6])
    vin = vout = None
    for _ in steps(0.8):
        hold(w, h)
        before = w.ball[1][2]
        w.step()
        touching = "floor" in w.ball_touches()
        if touching and vin is None:
            vin = -before
        if vin and not touching and w.ball[1][2] > 0:
            vout = w.ball[1][2]
            break
    e = vout / vin
    return {"prediction_error_mm": round(1000 * err, 2), "aim_error_mm": round(1000 * miss, 3),
            "floor_bounce": round(e, 3), "floor_bounce_set": build_scene.BOUNCE_FLOOR,
            "ok": err < 0.003 and miss < 0.001 and abs(e - build_scene.BOUNCE_FLOOR) < 0.03}


def check_bat_bounce():
    """Drop the ball on a bat held level by the arm."""
    w = R.World()
    r = w.robots[0]
    p0, _, n0 = r.bat()
    centre = r.pose[:2] + [0.55, 0]
    level = np.array([centre[0], centre[1], 0.72])
    other = homes(w)[1]
    vin = vout = None
    drop = round(1.2 / R.CONTROL_DT)
    for k in steps(2.5):
        s = min(1, k * R.CONTROL_DT / 0.8)
        s = s * s * (3 - 2 * s)
        n = (1 - s) * n0 + s * np.array([0, 0, 1])
        for x in w.robots:
            x.drive(0, 0, 0)
        r.swing(p0 + s * (level - p0), np.zeros(3), n / np.linalg.norm(n))
        w.robots[1].swing(other[0], np.zeros(3), other[1])
        if k == drop:
            w.put_ball(level + [0, 0, 0.9])
        before = w.ball[1][2]
        w.step()
        touching = "A_blade" in w.ball_touches()
        if k > drop and touching and vin is None:
            vin = -before
        if vin and not touching:
            vout = w.ball[1][2]
            break
    e = vout / vin if vin and vout else float("nan")
    return {"bat_bounce": round(e, 3), "bat_bounce_set": build_scene.BOUNCE_BAT, "ok": abs(e - build_scene.BOUNCE_BAT) < 0.05}


def check_wall_bounce():
    """Throw balls at the squash wall: do they land where the calculation says?"""
    w = R.World("squash")
    off = []
    for side, up, speed in ((0, 3.0, 5.0), (1.5, 3.5, 4.5), (-2.0, 2.5, 6.0), (1.0, 4.5, 5.0)):
        w.reset()
        p, v = np.array([0.3, 0, 0.5]), np.array([speed, side, up])
        w.put_ball(p, v)
        _, P, _, _, W, F = court.predict(p, v, np.zeros(3))
        first = int(np.argmax(F[:, 0] >= 1))
        wall = False
        for _ in steps(2.5):
            w.step()
            touched = w.ball_touches()
            wall = wall or "wall" in touched
            if "floor" in touched:
                break
        off.append(float(np.linalg.norm(w.ball_state(0)[0][:2] - P[first, 0, :2])) if wall and W[first, 0] == 1 else 9.0)
    return {"landing_error_worst_mm": round(1000 * max(off), 1), "ok": max(off) < 0.06}


def check_swerve():
    """Drive a circle at 0.8 m/s while turning on the spot at 90 degrees a second."""
    w = R.World()
    r = w.robots[0]
    h = homes(w)[1]
    b, _, n = r.bat()
    rel = b - [*r.pose[:2], 0]
    radius, speed = 0.5, 0.8
    vel_err, start = [], None
    for k in steps(5.0):
        t = k * R.CONTROL_DT
        ramp = min(1, t / 0.6)
        a = speed / radius * t
        want = np.array([speed * math.cos(a), speed * math.sin(a), math.pi / 2]) * ramp
        r.drive(*want)
        c, s = math.cos(r.pose[2]), math.sin(r.pose[2])
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        r.swing(rot @ rel + [*r.pose[:2], 0], np.array([*r.velocity[:2], 0]), rot @ n)
        w.robots[1].drive(0, 0, 0)
        w.robots[1].swing(h[0], np.zeros(3), h[1])
        w.step()
        if t > 1:
            vel_err.append(np.abs(r.velocity - want))
    e = np.array(vel_err)
    tilt = math.degrees(math.acos(min(1, w.d.xmat[r.body][8])))
    return {"speed_error_mm_s": round(1000 * float(np.hypot(e[:, 0], e[:, 1]).mean()), 1),
            "turn_error_deg_s": round(math.degrees(float(e[:, 2].mean())), 2), "tilt_deg": round(tilt, 2),
            "ok": bool(np.hypot(e[:, 0], e[:, 1]).mean() < 0.08 and e[:, 2].mean() < 0.15)}


def check_arm():
    """Follow a figure of eight with the bat while the base drives sideways."""
    w = R.World()
    r = w.robots[0]
    h = homes(w)[1]
    p0, _, n0 = r.bat()
    centre = np.array([r.pose[0] + 0.55, 0, 0.75])
    errs, ang = [], []
    for k in steps(5.0):
        t = k * R.CONTROL_DT
        s = min(1, t); s = s * s * (3 - 2 * s)
        ph = 2 * math.pi * 0.7 * t
        path = centre + [0, 0.15 * math.sin(ph), 0.06 * math.sin(2 * ph)]
        vel = np.array([0, 0.15 * math.cos(ph), 0.12 * math.cos(2 * ph)]) * 2 * math.pi * 0.7
        n = (1 - s) * n0 + s * np.array([0.5, 0.2 * math.sin(ph), 0.85])
        n /= np.linalg.norm(n)
        r.drive(0, 0.2 * math.sin(math.pi * t), 0)
        r.swing(p0 + s * (path - p0), s * vel, n)
        w.robots[1].drive(0, 0, 0)
        w.robots[1].swing(h[0], np.zeros(3), h[1])
        w.step()
        if t > 1.2:
            b = r.bat()
            errs.append(np.linalg.norm(b[0] - path))
            ang.append(math.degrees(math.acos(min(1, b[2] @ n))))
    return {"path_error_mean_mm": round(1000 * float(np.mean(errs)), 2), "path_error_worst_mm": round(1000 * max(errs), 2),
            "facing_error_worst_deg": round(max(ang), 2), "torque_limited_steps": r.saturated,
            "ok": max(errs) < 0.015 and max(ang) < 3}


CHECKS = [check_model, check_flight, check_bat_bounce, check_wall_bounce, check_swerve, check_arm]


def run(i):
    return CHECKS[i].__name__[6:], CHECKS[i]()


if __name__ == "__main__":
    build_scene.main()
    with ProcessPoolExecutor(5) as pool:
        results = dict(pool.map(run, range(len(CHECKS))))
    for name, r in results.items():
        r["ok"] = bool(r["ok"])
        print("PASS" if r["ok"] else "FAIL", name, {k: v for k, v in r.items() if k != "ok"})
    os.makedirs(os.path.join(R.HERE, "results"), exist_ok=True)
    with open(os.path.join(R.HERE, "results", "checks.json"), "w", newline="\n") as f:
        json.dump(results, f, indent=2)
    raise SystemExit(0 if all(r["ok"] for r in results.values()) else 1)

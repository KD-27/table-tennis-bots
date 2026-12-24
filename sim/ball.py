"""Ball flight with air drag: prediction and aiming.

Used by the robots to plan. MuJoCo does the real flight, so the checks can
compare the two.
"""
import math

import numpy as np

import design as D

G = 9.81
AIR = 1.2                       # kg/m3
CD = 0.45                       # drag coefficient of a smooth sphere at this speed
DRAG = 0.5 * AIR * CD * math.pi * D.BALL_R ** 2 / D.BALL_M      # 1/m


def _step(x, y, z, u, v, w, h):
    """One midpoint step; plain floats because this runs thousands of times."""
    k = DRAG * math.sqrt(u * u + v * v + w * w)
    um, vm, wm = u - 0.5 * h * k * u, v - 0.5 * h * k * v, w - 0.5 * h * (k * w + G)
    k = DRAG * math.sqrt(um * um + vm * vm + wm * wm)
    return (x + h * um, y + h * vm, z + h * wm,
            u - h * k * um, v - h * k * vm, w - h * (k * wm + G))



def bounce(v, spin, normal, e, grip):
    """Velocity and spin after bouncing off a surface. Works on many balls at once.

    Friction acts on the point that touches: it either slides, or grips and
    makes the hollow ball roll, which takes 0.4 of the sliding speed.
    """
    into = (v @ normal)[..., None]                  # negative: towards the surface
    arm = -D.BALL_R * normal
    slide = v - into * normal + np.cross(spin, arm)
    speed = np.sqrt((slide * slide).sum(-1, keepdims=True)) + 1e-12
    kick = -slide / speed * np.minimum(0.4 * speed, grip * (1 + e) * -into)
    return v - (1 + e) * into * normal + kick, spin + 1.5 / D.BALL_R ** 2 * np.cross(arm, kick)


def fly(pos, vel, t, h=0.01):
    """State after t seconds."""
    s = (*map(float, pos), *map(float, vel))
    n = max(1, math.ceil(t / h - 1e-9))
    for _ in range(n):
        s = _step(*s, t / n)
    return np.array(s[:3]), np.array(s[3:])


def meet(pos, vel, height, h=0.01, longest=3.0):
    """When and where the falling ball next passes a height: (t, pos, vel) or None."""
    s, t = (*map(float, pos), *map(float, vel)), 0.0
    while t < longest:
        n = _step(*s, h)
        if n[5] < 0 and s[2] >= height > n[2]:
            part = h * (s[2] - height) / (s[2] - n[2])
            e = _step(*s, part)
            return t + part, np.array(e[:3]), np.array(e[3:])
        s, t = n, t + h
    return None


def aim(start, target, t):
    """Launch velocity that reaches the target after t seconds (Newton shooting)."""
    start, target = np.asarray(start, float), np.asarray(target, float)
    v = (target - start) / t + np.array([0, 0, G * t / 2])
    for _ in range(6):
        miss = target - fly(start, v, t)[0]
        v = v + miss / t * 1.15
        if np.abs(miss).max() < 1e-4:
            break
    return v

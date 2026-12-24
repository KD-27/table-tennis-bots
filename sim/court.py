"""The squash court: where the ball will go, with its bounces and spin."""
import numpy as np

import ball as flight
import build_scene as B
import design as D

H = 0.01                                            # s, step of a prediction
WALL, FLOOR = np.array([-1.0, 0, 0]), np.array([0, 0, 1.0])
WALL_AT = B.WALL_X - D.BALL_R                       # ball's centre when it touches the wall


def step(p, v, h):
    """Midpoint step for many balls at once."""
    g = np.array([0, 0, -flight.G])
    k = flight.DRAG * np.sqrt((v * v).sum(-1, keepdims=True))
    m = v + 0.5 * h * (g - k * v)
    k = flight.DRAG * np.sqrt((m * m).sum(-1, keepdims=True))
    return p + h * m, v + h * (g - k * m)


def predict(p, v, spin, walls=0, floors=0, longest=3.0, h=H):
    """Follow balls (n x 3) through their bounces.

    Returns times, places, speeds, and how often each ball has hit the wall
    and the floor by then. walls and floors: how often it already has.
    """
    p, v, spin = (np.array(a, float, ndmin=2) for a in (p, v, spin))
    n = len(p)
    walls, floors = np.full(n, walls), np.full(n, floors)
    out = [(p, v, spin, walls, floors)]
    for _ in range(int(longest / h)):
        p, v = step(p, v, h)
        for axis, sign, at, normal, e in ((0, 1, WALL_AT, WALL, B.BOUNCE_WALL), (2, -1, D.BALL_R, FLOOR, B.BOUNCE_FLOOR)):
            hit = (sign * (p[:, axis] - at) > 0) & (sign * v[:, axis] > 0)
            if hit.any():
                back = (p[hit, axis] - at) / v[hit, axis]       # s since it touched
                v, spin, p = v.copy(), spin.copy(), p.copy()
                before = v[hit]
                v[hit], spin[hit] = flight.bounce(before, spin[hit], normal, e, B.GRIP)
                p[hit] += back[:, None] * (v[hit] - before)
                p[hit, axis] -= B.CONTACT_T * v[hit, axis]      # the bounce itself takes a moment
                if axis == 0:
                    walls = walls + hit
                else:
                    floors = floors + hit
        out.append((p, v, spin, walls, floors))
        if (floors >= 2).all():
            break
    P, V, S, W, F = (np.array(a) for a in zip(*out))
    return np.arange(len(P)) * h, P, V, S, W, F

"""Records a game as a video, and a short loop for the README.

    python media/film.py            two robots:  media/rally.mp4 and rally.webp
    python media/film.py swap       four robots: media/swap.mp4 and swap.webp
    python media/film.py chaos      chaos mode:  media/chaos.mp4 and chaos.webp
    python media/film.py squash     a full match: media/squash.mp4 and squash.webp
"""
import os
import sys

import cv2
import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import robots as R  # noqa: E402
import rally  # noqa: E402
import swap  # noqa: E402
import chaos  # noqa: E402
import squash  # noqa: E402
import window  # noqa: E402

EVERY, W, H = 16, 1280, 720               # one frame per 16 control steps
FPS = 1 / (EVERY * rally.DT)               # 31.25, so the film runs at real speed
# game, start, loop from-to (s), shots: until (s), looking at, distance, azimuth from-to, elevation
FILMS = {
    "rally": (rally.Rally, 4, (3, 7),
              [(8, (0, 0, 0.80), 4.3, 78, 98, -11),
               (14, (-1.2, 0, 0.62), 2.3, 140, 118, -14),
               (20, (0, 0, 0.75), 4.6, 28, 48, -24),
               (26, (0, 0, 0.80), 4.3, 98, 82, -11)]),
    "swap": (swap.SwapRally, 0, (2.6, 7.4),
             [(7.6, (0, 0, 0.85), 5.6, 50, 66, -22),
              (14.8, (-1.55, 0, 0.55), 3.5, 158, 128, -24),
              (19.6, (-0.1, 0, 0.5), 5.6, 90, 90, -62),
              (26.8, (0, 0, 0.85), 5.6, 120, 96, -20)]),
}

# chaos mode: seed, loop, shots, and what the villain does when
CHAOS_SEED, CHAOS_LOOP = 1, (12, 17)
CHAOS_SHOTS = [(10, (0, 0, 0.8), 5.2, 40, 75, -26),
               (22, (0, 0, 0.75), 5.2, 75, 118, -30),
               (32, (0, 0, 0.65), 5.7, 118, 150, -40),
               (40, (0, 0, 0.8), 5.2, 150, 185, -24)]
VILLAIN = [(10.5, "shove", 1), (13.0, "gust"), (16.5, "smack"), (19.0, "shove", 3), (21.0, "extra_ball"),
           (24.0, "smack"), (25.5, "shove", 0), (27.0, "gust"), (28.0, "smack"), (29.0, "shove", 2),
           (30.0, "smack"), (31.5, "fewer_balls")]

SQUASH_SEED, SQUASH_LOOP = 9, (2, 8)       # which match, and which part becomes the loop


def chaos_step(g, todo):
    """One step of the filmed game, with the villain's keys pressed on time."""
    if todo and g.t >= todo[0][0]:
        _, what, *who = todo.pop(0)
        getattr(g, what)(*who)
    g.step()


def film_chaos():
    g, todo = chaos.Chaos(CHAOS_SEED), list(VILLAIN)
    screen, loop, begin = window.Screen(g, W, H), [], 0
    out = imageio.get_writer(os.path.join(HERE, "chaos.mp4"), fps=FPS, quality=8, macro_block_size=8)
    for end, look, dist, a0, a1, elev in CHAOS_SHOTS:
        while g.t < end:
            for _ in range(EVERY):
                chaos_step(g, todo)
            screen.view(look, dist, a0 + (a1 - a0) * (g.t - begin) / (end - begin), elev)
            img = screen.draw(g, EVERY * rally.DT, keys=False)
            out.append_data(img)
            if CHAOS_LOOP[0] <= g.t < CHAOS_LOOP[1] and round(g.t * FPS) % 2 == 0:
                loop.append(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA))
        begin = end
    out.close()
    save_loop(loop, "chaos")
    print("score:", g.score)


def film_squash():
    """A whole match, until just after the winning point. The camera sways slowly."""
    g = squash.Squash(SQUASH_SEED)
    screen, loop, end = window.Court(g, W, H), [], np.inf
    out = imageio.get_writer(os.path.join(HERE, "squash.mp4"), fps=FPS, quality=8, macro_block_size=8)
    while g.t < end:
        for _ in range(EVERY):
            g.step()
        if g.winner is not None and end == np.inf:
            end = g.t + 3.5
        screen.view(screen.LOOK, screen.FAR, 32 * np.cos(2 * np.pi * g.t / 50), -24)
        img = screen.draw(g, EVERY * rally.DT, keys=False)
        out.append_data(img)
        if SQUASH_LOOP[0] <= g.t < SQUASH_LOOP[1] and round(g.t * FPS) % 2 == 0:
            loop.append(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA))
    out.close()
    save_loop(loop, "squash")
    print("points:", g.points, "falls:", g.falls, "seconds:", round(g.t, 1))


def add_trail(scene, trail):
    for i, p in enumerate(trail):
        if scene.ngeom >= scene.maxgeom:
            return
        f = (i + 1) / len(trail)
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.full(3, 0.004 + 0.007 * f), p, np.eye(3).ravel(),
                            np.array([1, 0.75, 0.25, 0.15 + 0.5 * f], np.float32))
        scene.ngeom += 1


def save_loop(loop, name):
    frames = [Image.fromarray(f) for f in loop]
    frames[0].save(os.path.join(HERE, name + ".webp"), save_all=True, append_images=frames[1:],
                   duration=round(2000 / FPS), loop=0, quality=70, method=4)


def main(name):
    if name == "chaos":
        return film_chaos()
    if name == "squash":
        return film_squash()
    game, seed, (l0, l1), shots = FILMS[name]
    g = game(seed=seed)
    cam, opt = mujoco.MjvCamera(), mujoco.MjvOption()
    opt.sitegroup[:] = 0
    trails, loop, begin = [[] for _ in g.volleys], [], 0
    out = imageio.get_writer(os.path.join(HERE, name + ".mp4"), fps=FPS, quality=8, macro_block_size=8)
    with mujoco.Renderer(g.w.m, H, W) as r:
        for end, look, dist, a0, a1, elev in shots:
            while g.t < end and not g.over:
                for _ in range(EVERY):
                    g.step()
                s = (g.t - begin) / (end - begin)
                cam.lookat[:], cam.distance, cam.elevation = look, dist, elev
                cam.azimuth = a0 + (a1 - a0) * s
                r.update_scene(g.w.d, cam, opt)
                for i, t in enumerate(trails):
                    t.append(g.w.ball_state(i)[0])
                    del t[:-20]
                    add_trail(r.scene, t)
                img = r.render().copy()
                text = f"Passes {g.passes}" + (f"   Swaps {g.swaps}" if name == "swap" else "")
                cv2.putText(img, text, (36, 62), cv2.FONT_HERSHEY_DUPLEX, 1.2, (255, 255, 255), 2, cv2.LINE_AA)
                out.append_data(img)
                if l0 <= g.t < l1 and round(g.t * FPS) % 2 == 0:
                    loop.append(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA))
            begin = end
    out.close()
    save_loop(loop, name)
    print("passes filmed:", g.passes, "ended:", g.over, "contacts:", sorted(g.crashes))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "rally")

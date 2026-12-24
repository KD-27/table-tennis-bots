"""Records the demo: media/rally.mp4, and a short loop for the README.

Run:  python media/film.py
"""
import os
import sys

import cv2
import imageio.v2 as imageio
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import robots as R  # noqa: E402
import rally  # noqa: E402

EVERY, W, H = 16, 1280, 720               # one frame per 16 control steps
FPS = 1 / (EVERY * rally.DT)               # 31.25, so the film runs at real speed
# until (s), looking at, distance, azimuth from-to, elevation
SHOTS = [(8, (0, 0, 0.80), 4.3, 78, 98, -11),
         (14, (-1.2, 0, 0.62), 2.3, 140, 118, -14),
         (20, (0, 0, 0.75), 4.6, 28, 48, -24),
         (26, (0, 0, 0.80), 4.3, 98, 82, -11)]


def add_trail(scene, trail):
    for i, p in enumerate(trail):
        if scene.ngeom >= scene.maxgeom:
            return
        f = (i + 1) / len(trail)
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.full(3, 0.004 + 0.007 * f), p, np.eye(3).ravel(),
                            np.array([1, 0.75, 0.25, 0.15 + 0.5 * f], np.float32))
        scene.ngeom += 1


def main():
    g = rally.Rally(seed=4)
    cam, opt = mujoco.MjvCamera(), mujoco.MjvOption()
    opt.sitegroup[:] = 0
    trail, loop, begin = [], [], 0
    out = imageio.get_writer(os.path.join(HERE, "rally.mp4"), fps=FPS, quality=8, macro_block_size=8)
    with mujoco.Renderer(g.w.m, H, W) as r:
        for end, look, dist, a0, a1, elev in SHOTS:
            while g.t < end and not g.over:
                for _ in range(EVERY):
                    g.step()
                trail = (trail + [g.w.ball[0]])[-20:]
                s = (g.t - begin) / (end - begin)
                cam.lookat[:], cam.distance, cam.elevation = look, dist, elev
                cam.azimuth = a0 + (a1 - a0) * s
                r.update_scene(g.w.d, cam, opt)
                add_trail(r.scene, trail)
                img = r.render().copy()
                cv2.putText(img, f"Passes {g.passes}", (36, 62), cv2.FONT_HERSHEY_DUPLEX, 1.2, (255, 255, 255), 2, cv2.LINE_AA)
                out.append_data(img)
                if 3 <= g.t < 7 and round(g.t * FPS) % 2 == 0:
                    loop.append(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA))
            begin = end
    out.close()
    from PIL import Image
    frames = [Image.fromarray(f) for f in loop]
    frames[0].save(os.path.join(HERE, "rally.webp"), save_all=True, append_images=frames[1:],
                   duration=round(2000 / FPS), loop=0, quality=70, method=4)
    print("passes filmed:", g.passes, "ended:", g.over)


if __name__ == "__main__":
    main()

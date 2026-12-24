"""Renders the pictures of the robots.   python media/stills.py"""
import os
import sys

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import robots as R  # noqa: E402


def shot(w, name, look, dist, azimuth, elevation, size=(1600, 1000)):
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = look, dist, azimuth, elevation
    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 0
    with mujoco.Renderer(w.m, size[1], size[0]) as r:
        r.update_scene(w.d, cam, opt)
        img = r.render()
    cv2.imwrite(os.path.join(HERE, name), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))


if __name__ == "__main__":
    w = R.World()
    # turn the front wheels a little, to show that each one steers
    a = w.robots[0]
    w.d.qpos[a.sq] = np.radians([35, -20, -35, 20])
    b, _, n = a.bat()
    w.put_ball(b + 0.16 * n + [0, 0, 0.12])
    shot(w, "robot.png", [-1.55, 0, 0.42], 1.75, 128, -18)
    w.d.qpos[a.sq] = 0
    w.put_ball([0, 0, 1.75])
    shot(w, "pair.png", [0, 0, 0.72], 4.4, 72, -13)

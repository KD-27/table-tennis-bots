"""Makes the rally harder until it fails, to find the robots' limits.

Run:  python sim/stress.py       (about a minute)
Writes sim/results/stress.json
"""
import json
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import robots as R
import build_scene
import rally

# name: (ball position noise in m, how far passes roam in m, sideways shove in N for 0.2 s, seconds)
CASES = {
    "normal, one long rally": (0.002, (0.12, 0.30), 0, 60),
    "ball seen within 10 mm": (0.010, (0.12, 0.30), 0, 12),
    "ball seen within 30 mm": (0.030, (0.12, 0.30), 0, 12),
    "passes up to 0.5 m off centre": (0.002, (0.20, 0.50), 0, 12),
    "passes up to 0.8 m off centre": (0.002, (0.30, 0.80), 0, 12),
    "shoved with 60 N every 3 s": (0.002, (0.12, 0.30), 60, 12),
    "shoved with 150 N every 3 s": (0.002, (0.12, 0.30), 150, 12),
}
SEEDS = 3


def run(job):
    name, seed = job
    noise, roam, shove, seconds = CASES[name]
    rally.NOISE = noise
    g = rally.Rally(100 + seed, roam)
    while g.t < seconds and not g.over:
        for i, r in enumerate(g.w.robots):
            on = shove and (g.t + 1.5 * i) % 3 > 2.8
            g.w.d.xfrc_applied[r.body, 1] = shove if on else 0
        g.step()
    return name, g.passes, g.over is None


if __name__ == "__main__":
    build_scene.main()
    jobs = [(n, s) for n in CASES for s in range(1 if CASES[n][3] > 30 else SEEDS)]
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(run, jobs))
    out = {}
    for name in CASES:
        mine = [r for r in rows if r[0] == name]
        out[name] = {"passes": [r[1] for r in mine], "never_dropped": sum(r[2] for r in mine), "runs": len(mine)}
        print(f"{name:32s} passes {out[name]['passes']}  no drop in {out[name]['never_dropped']} of {len(mine)}")
    with open(os.path.join(R.HERE, "results", "stress.json"), "w", newline="\n") as f:
        json.dump(out, f, indent=2)

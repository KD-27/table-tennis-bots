# Table Tennis Bots

Two robots that pass a table tennis ball to each other through the air. Each has a four-wheel swerve base, a 6-joint arm and a bat.

> [!WARNING]
> **Simulation project.** Everything here is designed and tested in simulation. Nothing has been built.

![Two robots passing a ball to each other](media/rally.webp)

**What the simulation shows**

- Every one of 10 random starts reached 20 passes without a drop
- The longest rally tried, one minute, had 62 passes and was still going
- The bases drive and turn to reach each ball while the arms swing

- [**Run it yourself**](GUIDE.md)
- [Specification](SPEC.md)
- [Roadmap and progress](ROADMAP.md)

| Folder | Contents |
|---|---|
| `cad/` | FreeCAD robot design |
| `sim/` | MuJoCo simulation, robot control and tests |
| `media/` | Pictures and the video script |

[`design.py`](design.py) holds every dimension, and both the CAD and the simulation read it.

Code is under the [MIT licence](LICENSE). Hardware is under [CERN-OHL-P-2.0](cad/LICENSE).

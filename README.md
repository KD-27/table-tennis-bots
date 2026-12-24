# Table Tennis Bots

Robots that pass table tennis balls to each other through the air, and swap places while the balls are flying. Each has a four-wheel swerve base, a 6-joint arm and a bat.

> [!WARNING]
> **Simulation project.** Everything here is designed and tested in simulation. Nothing has been built.

![Four robots and two balls: the two left robots swap places after every hit](media/swap.webp)

**What the simulation shows**

- **Two robots, one ball:** every one of 10 random starts reached 20 passes without a drop
- **Four robots, two balls:** the left robots swapped places 90 times in 10 random starts, without a drop or a collision
- The longest rally tried, one minute, had 62 passes and was still going
- The bases drive and turn to reach each ball while the arms swing

![Two robots passing one ball](media/rally.webp)

- [**Run it yourself**](GUIDE.md)
- [Specification](SPEC.md)
- [Roadmap and progress](ROADMAP.md)

| Version | What it does | Video |
|---|---|---|
| [v2.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v2.0) | Four robots, two balls, and the left robots swap places in mid-rally | 27 seconds, on the release page |
| [v1.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v1.0) | Two robots passing one ball | 26 seconds, on the release page |

| Folder | Contents |
|---|---|
| `cad/` | FreeCAD robot design |
| `sim/` | MuJoCo simulation, robot control and tests |
| `media/` | Pictures and the video script |

[`design.py`](design.py) holds every dimension, and both the CAD and the simulation read it.

Code is under the [MIT licence](LICENSE). Hardware is under [CERN-OHL-P-2.0](cad/LICENSE).

# Guide

How to run the robots on your own computer. Tested on Windows 11 with Python 3.14.

## 1. Get ready

You need [Git](https://git-scm.com) and [Python](https://www.python.org/downloads/). In PowerShell:

```powershell
git clone https://github.com/KD-27/table-tennis-bots
cd table-tennis-bots
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

## 2. Watch the robots play

```powershell
.venv\Scripts\python sim\rally.py
```

A window opens and the robots start passing. Drag with the mouse to look around. Add `--seed 5` for a different start.

For four robots that swap places while two balls are in the air:

```powershell
.venv\Scripts\python sim\swap.py
```

## 3. Play chaos mode

```powershell
.venv\Scripts\python sim\chaos.py
```

Four robots pass at random and do tricks. You try to stop them:

| Key | What it does |
|---|---|
| 1 to 4 | Shove that robot. The coloured numbers in the corner show which is which |
| W | Wind for 2 seconds |
| S | Smack a ball sideways |
| B | One more ball, up to four |
| N | One ball fewer, once one drops |
| R | Restart |
| Q | Quit |

Drag to look around and scroll to zoom. On a slow computer the game runs slower, but it does not skip.

## 4. Watch a squash match

```powershell
.venv\Scripts\python sim\squash.py
```

Two robots take turns hitting the ball against a wall, first to 5 points. The dot next to a name shows who serves. Press R for a new match and Q to quit.

## 5. Measure how well they play

```powershell
.venv\Scripts\python sim\rally.py --test
```

Ten random starts, about a minute. `sim\swap.py --test` does the same for four robots and takes about two minutes. `sim\chaos.py --test` tests chaos mode without a villain, and `sim\chaos.py --villain` measures each attack. `sim\squash.py --test` plays 10 full matches, and `sim\squash.py --strategy` checks that choosing shots beats hitting at random; each takes a few minutes. The [simulation page](sim/README.md) explains the numbers.

## 6. Check the physics

```powershell
.venv\Scripts\python sim\checks.py
```

## 7. Change something

| To change | Edit | Then run |
|---|---|---|
| Arm lengths, wheel size, weights, motor strength | `design.py` | `cad\build_cad.py` in FreeCAD ([how](cad/README.md)), then `sim\checks.py` |
| How high or how fast they pass | `HIT_HEIGHT` and `FLIGHT` in `sim\rally.py` | `sim\rally.py --test` |
| How far passes wander | `ROAM` in `sim\rally.py` | `sim\rally.py --test` |
| How fast the robots swap | `SWAP_TIME` in `sim\swap.py` | `sim\swap.py --test` |
| How strong the villain is | `WIND`, `SHOVE` and `SMACK` in `sim\chaos.py` | `sim\chaos.py --villain` |
| How often they do tricks | `P_LOB` and `P_SELF` in `sim\chaos.py` | `sim\chaos.py --test` |
| How long a squash match is | `POINTS` in `sim\squash.py` | `sim\squash.py --test` |
| The squash court | `WALL_X`, `SIDE_Y`, `SHORT_X`, `TIN` and `TOP` in `sim\build_scene.py` | `sim\squash.py --test` |
| How bouncy the bat is | `BOUNCE_BAT` in `sim\build_scene.py` | `sim\checks.py` |

To remake the videos, run `media\film.py`, `media\film.py swap`, `media\film.py chaos` and `media\film.py squash`.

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

## 3. Measure how well they play

```powershell
.venv\Scripts\python sim\rally.py --test
```

Ten random starts, about a minute. `sim\swap.py --test` does the same for four robots and takes a few minutes. The [simulation page](sim/README.md) explains the numbers.

## 4. Check the physics

```powershell
.venv\Scripts\python sim\checks.py
```

## 5. Change something

| To change | Edit | Then run |
|---|---|---|
| Arm lengths, wheel size, weights, motor strength | `design.py` | `cad\build_cad.py` in FreeCAD ([how](cad/README.md)), then `sim\checks.py` |
| How high or how fast they pass | `HIT_HEIGHT` and `FLIGHT` in `sim\rally.py` | `sim\rally.py --test` |
| How far passes wander | `ROAM` in `sim\rally.py` | `sim\rally.py --test` |
| How fast the robots swap | `SWAP_TIME` in `sim\swap.py` | `sim\swap.py --test` |
| How bouncy the bat is | `BOUNCE_BAT` in `sim\build_scene.py` | `sim\checks.py` |

To remake the videos, run `media\film.py` and `media\film.py swap`.

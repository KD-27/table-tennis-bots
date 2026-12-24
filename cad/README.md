# Robot design

`build_cad.py` draws every part in FreeCAD from the sizes in [`design.py`](../design.py).

![The robot](../media/robot.png)

| File | Contents |
|---|---|
| `robot.FCStd` | The assembled robot, for FreeCAD |
| `robot.step` | The same, for any CAD program |
| `../sim/model/meshes/` | One mesh per part, for MuJoCo |

| Part | Design |
|---|---|
| Base | 490 mm square, with a battery at the back to balance the arm |
| Wheels | 4 modules, each steering and driving a 100 mm wheel on its own |
| Arm | 350 mm upper arm and 320 mm forearm; 6 joints: turn, shoulder, elbow, forearm roll, wrist, bat roll |
| Bat | 150 mm blade, red and black rubber, clamped to the last joint |

## Checks

All 12 parts are single, valid, watertight solids. Nothing overlaps in the 9 places checked where parts meet.

## Limits

- The parts are solid shapes without motors, bearings, screws or wiring inside, so they cannot be built from these files yet.
- Weights are estimates set in `design.py`, not worked out from the shapes.
- Strength has not been checked.

## Run it

Needs [FreeCAD](https://www.freecad.org) 26.3. It takes a few seconds.

```powershell
& "$env:LOCALAPPDATA\Programs\FreeCAD 26.3\bin\freecadcmd.exe" cad\build_cad.py
```

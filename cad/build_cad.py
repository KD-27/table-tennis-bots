"""Builds every robot part in FreeCAD from design.py.

Run:  freecadcmd cad/build_cad.py
Output: cad/robot.FCStd, cad/robot.step and one STL per part in sim/model/meshes/.
Each part is modelled in the frame of the joint that moves it (millimetres).
"""
import os
import sys

import FreeCAD as App
import Mesh
import MeshPart
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import design as D  # noqa: E402

V = App.Vector
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)
mm = 1000.0


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, h, base=V(0, 0, 0), axis=Z):
    return Part.makeCylinder(r, h, base, axis)


def cyl_mid(r, h, centre, axis):
    return cyl(r, h, centre - axis * (h / 2.0), axis)


def fuse(*shapes):
    return shapes[0].fuse(list(shapes[1:])).removeSplitter()


def chassis():
    h, t, m = D.CHASSIS_HALF * mm, D.CHASSIS_H * mm, D.MODULE_XY * mm
    s = box(-h, h, -h, h, -t / 2, t / 2)
    s = s.makeChamfer(30, [e for e in s.Edges if abs(e.tangentAt(e.FirstParameter).z) > 0.9])
    cuts = [cyl(58, t + 2, V(sx * m, sy * m, -t / 2 - 1)) for sx in (-1, 1) for sy in (-1, 1)]
    # weight-saving slots along each side
    cuts += [box(-85, 85, sy * 205 - 12, sy * 205 + 12, -t, t) for sy in (-1, 1)]
    cuts += [box(sx * 205 - 12, sx * 205 + 12, -85, 85, -t, t) for sx in (-1, 1)]
    s = s.cut(cuts)
    battery = box(-160, -40, -75, 75, t / 2 - 2, t / 2 + 55)
    battery = battery.makeFillet(8, [e for e in battery.Edges
                                     if abs(e.tangentAt(e.FirstParameter).z) > 0.9])
    deck = cyl(75, 6, V(D.ARM_X * mm, 0, t / 2 - 6))
    return fuse(s, battery, deck)


def fork():
    """Steering module: turntable, two legs, steering motor. Origin on the axle."""
    half = D.WHEEL_W * mm / 2 + 4
    legs = []
    for s in (-1, 1):
        y0, y1 = sorted((s * half, s * (half + 7)))
        legs += [box(-14, 14, y0, y1, 0, 58), cyl(14, 7, V(0, y0, 0), Y)]
    bridge = cyl(50, 14, V(0, 0, 56))
    motor = cyl(24, 48, V(0, 0, 70))
    cap = cyl(12, 6, V(0, 0, 118))
    return fuse(bridge, motor, cap, *legs)


def wheel():
    r, w = D.WHEEL_R * mm, D.WHEEL_W * mm
    s = cyl_mid(r, w, V(0, 0, 0), Y)
    s = s.makeChamfer(2, [e for e in s.Edges if e.Closed])
    dish = [cyl_mid(r - 12, 8, V(0, k * w / 2, 0), Y).cut(cyl_mid(13, 8, V(0, k * w / 2, 0), Y))
            for k in (-1, 1)]
    holes = []
    for i in range(6):
        c = App.Rotation(Y, 60 * i).multVec(V(25, 0, 0))
        holes.append(cyl_mid(6, w + 2, c, Y))
    treads = []
    for i in range(20):
        c = App.Rotation(Y, 18 * i).multVec(V(r, 0, 0))
        treads.append(cyl_mid(1.6, w + 2, c, Y))
    return s.cut(dish + holes + treads)


def link1():
    z = D.J2_Z * mm
    turret = cyl(60, 50).fuse(Part.makeCone(60, 45, 25, V(0, 0, 50)))
    yoke = []
    for s in (-1, 1):
        y0, y1 = sorted((s * 36, s * 50))
        yoke += [box(-32, 32, y0, y1, 60, z), cyl(32, 14, V(0, y0, z), Y)]
    bridge = box(-32, 32, -50, 50, 60, 82)
    return fuse(turret, bridge, *yoke)


def beam(r0, r1, z0, z1):
    return Part.makeCone(r0, r1, z1 - z0, V(0, 0, z0))


def link2():
    L = D.L_UPPER * mm
    s = fuse(cyl_mid(34, 70, V(0, 0, 0), Y), beam(27, 22, 15, L - 10),
             cyl_mid(29, 50, V(0, 0, L), Y))
    return s.cut(cyl_mid(9, 80, V(0, 0, L), Y))


def link3():
    z = D.L_J4 * mm
    cheeks = []
    for s in (-1, 1):
        y0, y1 = sorted((s * 26, s * 36))
        cheeks += [cyl(27, 10, V(0, y0, 0), Y), box(-22, 22, y0, y1, 0, 60)]
    return fuse(box(-22, 22, -36, 36, 42, 60), cyl(26, z - 60, V(0, 0, 60)), *cheeks)


def link4():
    z = D.L_J5 * mm
    cheeks = []
    for s in (-1, 1):
        y0, y1 = sorted((s * 19, s * 26))
        cheeks += [cyl(18, 7, V(0, y0, z), Y), box(-15, 15, y0, y1, z - 36, z)]
    return fuse(beam(24, 18, 0, z - 40), box(-15, 15, -26, 26, z - 46, z - 32), *cheeks)


def link5():
    z = D.L_J6 * mm
    return fuse(cyl_mid(18, 36, V(0, 0, 0), Y), cyl(15, z, V(0, 0, 0)))


def flange():
    s = fuse(cyl(17, 8), box(-13, 13, -18, 18, 6, 34))
    return s.cut(box(-9, 9, -14.5, 14.5, 10, 36))


def blade_outline(r, x0, x1):
    c = D.L_BAT * mm
    disc = cyl(r, x1 - x0, V(x0, 0, c), X)
    neck = Part.makePolygon([V(x0, -13, 72), V(x0, 13, 72), V(x0, 45, c - 52),
                             V(x0, -45, c - 52), V(x0, -13, 72)])
    return disc.fuse(Part.Face(neck).extrude(V(x1 - x0, 0, 0))).removeSplitter()


def bat_wood():
    t = D.BLADE_T * mm / 2
    handle = box(-9, 9, -14, 14, 11, 92)
    handle = handle.makeFillet(5, [e for e in handle.Edges
                                   if abs(e.tangentAt(e.FirstParameter).z) > 0.9])
    return handle.fuse(blade_outline(D.BLADE_R * mm, -(t - 4), t - 4)).removeSplitter()


def rubber(side):
    t = D.BLADE_T * mm / 2
    x0, x1 = sorted((side * (t - 4), side * t))
    disc = cyl(D.BLADE_R * mm - 1, x1 - x0, V(x0, 0, D.L_BAT * mm), X)
    return disc.cut(box(-20, 20, -80, 80, 0, D.L_BAT * mm - 58))


PARTS = {
    "chassis": (chassis, (0.18, 0.20, 0.24)),
    "fork": (fork, (0.75, 0.77, 0.80)),
    "wheel": (wheel, (0.08, 0.08, 0.09)),
    "link1": (link1, (0.95, 0.55, 0.10)),
    "link2": (link2, (0.92, 0.93, 0.95)),
    "link3": (link3, (0.95, 0.55, 0.10)),
    "link4": (link4, (0.92, 0.93, 0.95)),
    "link5": (link5, (0.95, 0.55, 0.10)),
    "flange": (flange, (0.25, 0.27, 0.30)),
    "bat_wood": (bat_wood, (0.80, 0.62, 0.38)),
    "rubber_red": (lambda: rubber(1), (0.80, 0.08, 0.08)),
    "rubber_black": (lambda: rubber(-1), (0.05, 0.05, 0.05)),
}


def placements():
    """Where each part sits in the assembled robot at q = 0 (millimetres)."""
    m, cz, ax = D.MODULE_XY * mm, D.CHASSIS_Z * mm, D.ARM_X * mm
    out = [("chassis", "chassis", V(0, 0, cz))]
    for name, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
        p = V(sx * m, sy * m, D.WHEEL_R * mm)
        out += [("fork_" + name, "fork", p), ("wheel_" + name, "wheel", p)]
    z = cz + D.J1_Z * mm
    for part, step in (("link1", D.J2_Z), ("link2", D.L_UPPER), ("link3", D.L_J4),
                       ("link4", D.L_J5), ("link5", D.L_J6)):
        out.append((part, part, V(ax, 0, z)))
        z += step * mm
    for part in ("flange", "bat_wood", "rubber_red", "rubber_black"):
        out.append((part, part, V(ax, 0, z)))
    return out


def main():
    mesh_dir = os.path.join(os.path.dirname(HERE), "sim", "model", "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    shapes, bad = {}, []
    for name, (make, _) in PARTS.items():
        s = make()
        shapes[name] = s
        mesh = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.25, AngularDeflection=0.35)
        mesh.write(os.path.join(mesh_dir, name + ".stl"))
        ok = s.isValid() and len(s.Solids) == 1 and mesh.isSolid()
        if not ok:
            bad.append(name)
        print("%-13s solids=%d valid=%s watertight=%s facets=%d volume=%.1f cm3" % (
            name, len(s.Solids), s.isValid(), mesh.isSolid(), mesh.CountFacets, s.Volume / 1000))

    doc = App.newDocument("robot")
    objs = []
    for label, part, pos in placements():
        o = doc.addObject("Part::Feature", label)
        o.Shape = shapes[part]
        o.Placement = App.Placement(pos, App.Rotation())
        objs.append(o)
    doc.recompute()
    doc.saveAs(os.path.join(HERE, "robot.FCStd"))
    Part.export(objs, os.path.join(HERE, "robot.step"))

    # neighbouring parts must not cut into each other in the assembled pose
    world = {o.Label: o.Shape for o in objs}
    pairs = [("chassis", "fork_FL"), ("chassis", "wheel_FL"), ("fork_FL", "wheel_FL"),
             ("link1", "link2"), ("link2", "link3"), ("link4", "link5"),
             ("flange", "bat_wood"), ("chassis", "link1"), ("link3", "link4")]
    for a, b in pairs:
        v = world[a].common(world[b]).Volume
        print("overlap %-9s %-9s %.2f mm3%s" % (a, b, v, "  <-- CHECK" if v > 1 else ""))
    print("CAD_RESULT", "FAILED " + ",".join(bad) if bad else "OK")


main()

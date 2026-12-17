"""Single-tray demo holder (C8 mechanism, one pocket) + 96-tip tray modelled on Downloads/tray.webp.

Writes spec.json (primitive operations read by nx_build_journal.py), checks interference with
CadQuery and renders preview.png.  Usage: python single_spec.py
"""
import itertools
import json
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "script"))
import tray_holder_C8 as C8  # noqa: E402

# 1250 uL tip rack insert, caliper photos 2026-12-15 (Downloads/swagg), every value rounded UP to 5 mm
# (caliper: flange ~122 x ~89, body height ~15, tab ~25 wide, tab top ~25 above the bed)
SKIRT_L, SKIRT_W = 120.0, 85.0               # lower wall: rests on the plate, touches the pegs
FLANGE_L, FLANGE_W, FLANGE_T = 125.0, 90.0, 2.5
H = 15.0                                     # top of the flange: the jaws hook here
TAB_TOP, TAB_W, NOTCH_W = 25.0, 25.0, 30.0   # grip tabs and the gaps in the middle of the long sides

# refit the C8 mechanism to this tray (the 8-tray holder script itself is not changed).
# "length" for the jaws = from the pegged skirt face to the far flange edge.
C8.NOM_W, C8.NOM_L, C8.RANGE = SKIRT_W, (SKIRT_L + FLANGE_L) / 2, 2.0
C8.DATUM_X, C8.DATUM_Y = -C8.NOM_W / 2, -SKIRT_L / 2       # tray centred on the holder origin
C8.Y_P = C8.DATUM_Y + C8.NOM_L + 16.0
C8.SIZES_W = (C8.NOM_W - C8.RANGE, C8.NOM_W, C8.NOM_W + C8.RANGE)
C8.SIZES_L = (C8.NOM_L - C8.RANGE, C8.NOM_L, C8.NOM_L + C8.RANGE)
C8.MAX_EDGE = C8.DATUM_Y + C8.SIZES_L[-1]
C8.face0 = lambda pos: (C8.Y_P - (C8.DATUM_Y + C8.NOM_L) - 4.0, H - C8.Z_P)       # 45 deg face at flange height
C8.POSES = {(length, H): C8.solve(length, H, 0) for length in C8.SIZES_L}
C8.TH_MIN = min(p[0] for p in C8.POSES.values())
C8.TH_MAX = max(p[0] for p in C8.POSES.values())
C8.TH_OPEN = C8.open_angle()
C8.REL_LO, C8.REL_HI = C8.TH_MIN - C8.M, C8.TH_MAX + C8.M
C8.SHAFT_OPEN = C8.TH_OPEN - C8.REL_HI
W, L = C8.NOM_W, C8.NOM_L
TRAY_Y = C8.DATUM_Y + SKIRT_L / 2            # tray centre in the holder
Y_P, Z_P, T = C8.Y_P, C8.Z_P, C8.PLATE_T
TH = C8.POSES[(C8.NOM_L, H)][0]             # closed jaw angle for this tray
POS = 0
HALF_X, Y0, Y1 = 66.0, -82.0, Y_P + 10.0    # plate
BX = 55.0                                   # shaft support blocks
LEG_H = 47.0
PADDLE_X = HALF_X + 2


def poly(pts, vec, length, op="new"):
    return {"op": op, "kind": "poly", "pts": [list(p) for p in pts], "vec": list(vec), "len": length}


def circ(c, vec, d, length, op="new"):
    return {"op": op, "kind": "circle", "c": list(c), "vec": list(vec), "d": d, "len": length}


def revolve(pts, c=(0, 0, 0)):
    """Closed profile in the XZ plane through c, turned about the vertical axis at c."""
    return {"op": "new", "kind": "revolve", "pts": [list(p) for p in pts], "c": list(c)}


def block(x0, x1, y0, y1, z0, z1, op="new"):
    return poly([(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)], (0, 0, 1), z1 - z0, op)


def ring(x0, x1, do, di):
    return [circ((x0, Y_P, Z_P), (1, 0, 0), do, x1 - x0),
            circ((x0, Y_P, Z_P), (1, 0, 0), di, x1 - x0, "sub")]


def uv(x, u, v, th):
    """Jaw coordinates (u inboard from the shaft axis, v up), turned by th."""
    u, v = C8.rot(u, v, th)
    return (x, Y_P - u, Z_P + v)


# ------------------------------------------------------------------ holder
def plate():
    ops = [block(-HALF_X, HALF_X, Y0, Y1, -T, 0),
           block(C8.DATUM_X, C8.DATUM_X + C8.SIZES_W[-1] + 0.5,
                 C8.DATUM_Y + C8.LEDGE, C8.DATUM_Y + C8.SIZES_L[0] - C8.LEDGE, -T, 0, "sub")]
    for _, x, _ in C8.JAW_X:          # stem slots over the whole swing
        us = [C8.rot(u, v, th)[0] for th in (C8.TH_OPEN, C8.TH_MAX)
              for u in (0, C8.STEM_T) for v in (-Z_P - T, -Z_P)]
        half = C8.JAW_W / 2 + 0.7
        ops.append(block(x - half, x + half, Y_P - max(us) - 0.7, Y_P - min(us) + 0.7, -T, 0, "sub"))
    return ops


def legs():
    return [block(*sorted((s * (HALF_X - 10), s * HALF_X)), Y0, Y_P - 15, -T - LEG_H, -T) for s in (-1, 1)]


def datum_pins():
    return [revolve([(x, y, 0), (x + 2.5, y, 0), (x + 2.5, y, 7), (x + 1.5, y, 8), (x, y, 8)], (x, y, 0))
            for x, y in ((-25, C8.DATUM_Y - 2.5), (25, C8.DATUM_Y - 2.5), (C8.DATUM_X - 2.5, 0))]


def cross_pin(x, op="new"):
    return circ((x, Y_P, Z_P), (0, 0, -1), C8.PIN_D, C8.HUB_OD / 2, op)


def shaft():
    x0 = -BX - 5
    return ([circ((x0, Y_P, Z_P), (1, 0, 0), C8.SHAFT_D, PADDLE_X + 10 - x0)]
            + [cross_pin(x, "sub") for _, x, _ in C8.JAW_X])


def support_blocks():
    ops = []
    for x in (-BX, BX):
        ops += [block(x - 4, x + 4, Y_P - 8, Y_P + 8, Z_P - 7, -T),
                circ((x - 4, Y_P, Z_P), (1, 0, 0), C8.BUSH_OD, 8, "sub")]
    return ops


def bushes():
    ops = []
    for x in (-BX, BX):
        ops += ring(x - 4, x + 4, C8.BUSH_OD, C8.SHAFT_D)
    for _, x, _ in C8.JAW_X:
        for a, b in ((-4.0, -1.8), (1.8, 4.0)):
            ops += ring(x + a, x + b, C8.BUSH_OD, C8.SHAFT_D)
    return ops


def springs():
    return ring(-35, -27, C8.SPRING_OD, C8.BUSH_OD) + ring(27, 35, C8.SPRING_OD, C8.BUSH_OD)


def paddle():
    x = PADDLE_X
    return [poly([(x, Y_P, Z_P - 4), (x, Y_P - 70, Z_P - 4), (x, Y_P - 70, Z_P + 4), (x, Y_P, Z_P + 4)],
                 (1, 0, 0), 8),
            circ((x, Y_P, Z_P), (1, 0, 0), C8.HUB_OD, 8, "unite"),
            circ((x, Y_P, Z_P), (1, 0, 0), C8.SHAFT_D, 8, "sub")]


def drive_slot(x):
    """Open sector in the hub for the cross pin, drawn at jaw angle 0 then turned with the jaw."""
    half = math.asin((C8.PIN_D / 2 + 0.2) / (C8.SHAFT_D / 2 + 0.2))
    a0, a1 = C8.REL_LO - half, C8.REL_HI + half
    w = C8.PIN_D + 0.6
    x0 = x - w / 2
    pts = [uv(x0, 0, 0, TH)]
    for i in range(9):
        a = a0 + (a1 - a0) * i / 8
        pts.append(uv(x0, 12 * math.sin(a), -12 * math.cos(a), TH))
    return poly(pts, (1, 0, 0), w, "sub")


def jaw_stems():
    ops = []
    top = C8.face0(POS)[1] + 11
    for _, x, _ in C8.JAW_X:
        x0 = x - C8.JAW_W / 2
        ops += [circ((x0, Y_P, Z_P), (1, 0, 0), C8.HUB_OD, C8.JAW_W),
                poly([uv(x0, u, v, TH) for u, v in ((0, 0), (C8.STEM_T, 0), (C8.STEM_T, top), (0, top))],
                     (1, 0, 0), C8.JAW_W, "unite"),
                circ((x0, Y_P, Z_P), (1, 0, 0), C8.BUSH_OD, C8.JAW_W, "sub"),
                drive_slot(x)]
    return ops


def jaw_noses():
    ops = []
    u0, v0 = C8.face0(POS)
    for _, x, skew in C8.JAW_X:
        x0 = x - C8.JAW_W / 2
        ops.append(poly([uv(x0, u, v, TH) for u, v in C8.nose_profile(POS)], (1, 0, 0), C8.JAW_W))
        if skew:          # face turned in plan so jaw B also pushes toward -X
            k = math.tan(math.radians(skew))

            def ue(v):
                return u0 + (v - v0) - (C8.JAW_W + 0.1) * k

            xs = x0 - 0.1
            pts = [uv(xs, ue(v0 - 6), v0 - 6, TH), uv(xs, ue(v0 + 14), v0 + 14, TH),
                   uv(xs, ue(v0 + 14) + 40, v0 + 14, TH), uv(xs, ue(v0 - 6) + 40, v0 - 6, TH)]
            du, dv = C8.rot(k, 0.0, TH)
            n = math.sqrt(1 + k * k)
            ops.append(poly(pts, (1 / n, -du / n, dv / n), (C8.JAW_W + 0.2) * n, "sub"))
    return ops


# ------------------------------------------------------------------ tray
def tray_frame():
    """Simplified model of the rack in the photos; same frame as the holder, centre at TRAY_Y."""
    def box(hx, hy, z0, z1, op="new"):
        return block(-hx, hx, TRAY_Y - hy, TRAY_Y + hy, z0, z1, op)

    x, y, t = SKIRT_W / 2, SKIRT_L / 2, 1.5
    fx, fy = FLANGE_W / 2, FLANGE_L / 2
    ops = [box(x, y, 0, H),
           box(fx, fy, H - FLANGE_T, H, "unite"),
           box(x - t, y - t, 0, H, "sub"),
           box(x - 1, y - 1, H - FLANGE_T, H - 0.5, "unite")]                      # deck
    for s in (-1, 1):                                                           # notch and grip tab
        ops.append(block(*sorted((s * (x - t), s * (fx + 1))), TRAY_Y - NOTCH_W / 2, TRAY_Y + NOTCH_W / 2,
                         0, H, "sub"))
        ops.append(block(*sorted((s * (x - 2.0), s * x)), TRAY_Y - TAB_W / 2, TRAY_Y + TAB_W / 2,
                         0, TAB_TOP, "unite"))
    for c, r in itertools.product(range(8), range(12)):
        ops.append(circ(((c - 3.5) * 9, TRAY_Y + (r - 5.5) * 9, H - FLANGE_T), (0, 0, 1), 7.6, FLANGE_T, "sub"))
    return ops


def tip():
    return [revolve([(r, 0, z) for r, z in (
        (0.35, -34), (0.7, -34), (3.0, -3), (3.0, 6), (3.75, 6), (3.75, H),
        (2.75, H), (2.75, 6), (2.3, 6), (2.3, -3))])]


TIP_XY = [((c - 3.5) * 9.0, TRAY_Y + (r - 5.5) * 9.0, 0.0) for c in range(8) for r in range(12)]

# name, ops, NX colour, sub-assembly
PARTS = [
    ("base_plate", plate(), 130, "HOLDER"), ("legs", legs(), 130, "HOLDER"),
    ("datum_pins", datum_pins(), 87, "HOLDER"), ("shaft", shaft(), 87, "HOLDER"),
    ("support_blocks", support_blocks(), 130, "HOLDER"), ("bushes", bushes(), 42, "HOLDER"),
    ("springs", springs(), 159, "HOLDER"), ("paddle", paddle(), 186, "HOLDER"),
    ("cross_pins", [cross_pin(x) for _, x, _ in C8.JAW_X], 87, "HOLDER"),
    ("jaw_stems", jaw_stems(), 87, "HOLDER"), ("jaw_noses", jaw_noses(), 42, "HOLDER"),
    ("tray_frame", tray_frame(), 1, "TRAY"), ("tip", tip(), 216, "TRAY"),
]


# ------------------------------------------------------------------ CadQuery check + preview
def V(p):
    return cq.Vector(*p)


def solid(op):
    if op["kind"] == "revolve":
        wire = cq.Wire.makePolygon([V(p) for p in op["pts"]], close=True)
        c = V(op["c"])
        return cq.Solid.revolve(
            cq.Face.makeFromWires(wire), 360, c, c + cq.Vector(0, 0, 1))
    vec = V(op["vec"]).normalized()
    if op["kind"] == "circle":
        wire = cq.Wire.makeCircle(op["d"] / 2, V(op["c"]), vec)
    else:
        wire = cq.Wire.makePolygon([V(p) for p in op["pts"]], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), vec * op["len"])


def bodies(ops):
    out = []
    for op in ops:
        s = solid(op)
        if op["op"] == "new":
            out.append(s)
        elif op["op"] == "unite":
            out[-1] = out[-1].fuse(s).clean()
        else:
            out[-1] = out[-1].cut(s)
    return out


def render(built):
    import vtk
    colors = {130: (0.62, 0.65, 0.68), 87: (0.45, 0.47, 0.5), 42: (0.85, 0.72, 0.45), 159: (0.35, 0.45, 0.55),
              186: (0.85, 0.3, 0.2), 1: (0.75, 0.85, 0.95), 216: (0.08, 0.08, 0.09)}
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetSize(1600, 1100)
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    rw.AddRenderer(ren)
    for name, _, color, _ in PARTS:
        for s in built[name]:
            for p in (TIP_XY if name == "tip" else [(0, 0, 0)]):
                m = vtk.vtkPolyDataMapper()
                m.SetInputData(s.translate(V(p)).toVtkPolyData(0.05, 0.2))
                m.ScalarVisibilityOff()
                a = vtk.vtkActor()
                a.SetMapper(m)
                a.GetProperty().SetColor(*colors[color])
                if name == "tray_frame":
                    a.GetProperty().SetOpacity(0.45)
                ren.AddActor(a)
    cam = ren.GetActiveCamera()
    cam.SetFocalPoint(0, 0, -15)
    cam.SetPosition(330, -300, 270)
    cam.SetViewUp(0, 0, 1)
    ren.ResetCamera()
    cam.Zoom(1.3)
    rw.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    png = vtk.vtkPNGWriter()
    png.SetFileName(os.path.join(HERE, "preview.png"))
    png.SetInputConnection(w2i.GetOutputPort())
    png.Write()


def main():
    with open(os.path.join(HERE, "spec.json"), "w") as f:
        json.dump({"parts": [{"name": n, "ops": o, "color": c, "group": g} for n, o, c, g in PARTS],
                   "tip_xy": TIP_XY}, f)
    built = {n: bodies(o) for n, o, _, _ in PARTS}
    with open(os.path.join(HERE, "volumes.json"), "w") as f:
        json.dump({n: sum(s.Volume() for s in v) for n, v in built.items()}, f)
    items = []
    for name, shapes in built.items():
        for i, s in enumerate(shapes):
            assert s.isValid() and len(s.Solids()) == 1, f"{name}[{i}]: {len(s.Solids())} solids"
            if name == "tip":
                items += [(f"tip{k}", s.translate(V(p))) for k, p in enumerate(TIP_XY)]
            else:
                items.append((f"{name}[{i}]", s))
    boxes = [s.BoundingBox() for _, s in items]
    bad = []
    for i, j in itertools.combinations(range(len(items)), 2):
        a, b = boxes[i], boxes[j]
        if (a.xmax < b.xmin or b.xmax < a.xmin or a.ymax < b.ymin or b.ymax < a.ymin
                or a.zmax < b.zmin or b.zmax < a.zmin):
            continue
        v = items[i][1].intersect(items[j][1]).Volume()
        if v > 0.1:
            bad.append((items[i][0], items[j][0], round(v, 2)))
    print("bodies", len(items), "| jaw angle", round(math.degrees(TH), 2), "| interferences", len(bad), bad[:15])
    frame = built["tray_frame"][0]
    print("nose to tray distance", [round(n.distance(frame), 3) for n in built["jaw_noses"]])
    render(built)


if __name__ == "__main__":
    main()

"""3D-print version of the single-tray holder: STL folder, exploded view, part sheet, NX spec.

Same geometry as single_spec.py, changed so it can be printed and assembled by hand: no thin bushes
or ring springs, running clearances, pockets that locate the legs and shaft blocks, one-piece jaws,
paddle pinned to the shaft, one rubber band as the closing spring.  Usage: python print_parts.py
"""
import itertools
import json
import math
import os

import cadquery as cq
import vtk
from PIL import Image, ImageDraw, ImageFont

import single_spec as S
from single_spec import C8, Y_P, Z_P, T, TH, POS, BX, HALF_X, Y0, Y1, PADDLE_X, W, L, H
from single_spec import V, bodies, block, circ, poly, revolve, uv

HERE = S.HERE
OUT = os.path.join(HERE, "PRINT_PARTS")
BORE_RUN, BORE_PRESS, PIN, PKT, PKT_GAP = 8.4, 7.9, 3.0, 1.5, 0.15
LEG_Y1 = Y_P - 15
TH_SHAFT = TH - C8.REL_LO - math.radians(0.2)      # band pulls the shaft until the pins push the jaws
PEG_U = 62.0                                        # rubber-band peg, distance from the shaft axis


def axis_x(x0, x1, d, op="new"):
    return circ((x0, Y_P, Z_P), (1, 0, 0), d, x1 - x0, op)


def radial_hole(x, th, op="sub", d=PIN, length=C8.HUB_OD / 2):
    """Pin / pin hole from the shaft axis, pointing down at shaft angle 0."""
    du, dv = C8.rot(0.0, -1.0, th)
    return circ((x, Y_P, Z_P), (0, -du, dv), d, length, op)


def turned(pts_uv, x, th):
    return [uv(x, u, v, th) for u, v in pts_uv]


# ------------------------------------------------------------------ parts
def base_plate():
    ops = [block(-HALF_X, HALF_X, Y0, Y1, -T, 0),
           block(C8.DATUM_X, C8.DATUM_X + C8.SIZES_W[-1] + 0.5,
                 C8.DATUM_Y + C8.LEDGE, C8.DATUM_Y + C8.SIZES_L[0] - C8.LEDGE, -T, 0, "sub")]
    u0, _ = C8.face0(POS)
    for _, x, _ in C8.JAW_X:        # stem swing, long enough for the nose to pass from below
        us = [C8.rot(u, v, th)[0] for th in (C8.TH_OPEN, C8.TH_MAX)
              for u in (0, C8.STEM_T) for v in (-Z_P - T, -Z_P)]
        half = C8.JAW_W / 2 + 0.7
        ops.append(block(x - half, x + half, Y_P - max(max(us), u0 + C8.FACE_TIP) - 1.0,
                         Y_P - min(us) + 0.7, -T, 0, "sub"))
    for s in (-1, 1):
        ops.append(block(*sorted((s * (HALF_X - 10 - PKT_GAP), s * (HALF_X + 1))),
                         Y0 - 1, LEG_Y1 + PKT_GAP, -T, -T + PKT, "sub"))
        ops.append(block(*sorted((s * (BX - 4 - PKT_GAP), s * (BX + 4 + PKT_GAP))),
                         Y_P - 8 - PKT_GAP, Y_P + 8 + PKT_GAP, -T, -T + PKT, "sub"))
    for x, y in ((-25, C8.DATUM_Y - 2.5), (25, C8.DATUM_Y - 2.5), (C8.DATUM_X - 2.5, 0)):
        pin = revolve([(x, y, -0.5), (x + 2.5, y, -0.5), (x + 2.5, y, 7), (x + 1.5, y, 8), (x, y, 8)], (x, y, 0))
        pin["op"] = "unite"
        ops.append(pin)
    return ops


def leg(side):
    ops = [block(*sorted((side * (HALF_X - 10), side * HALF_X)), Y0, LEG_Y1, -T - S.LEG_H, -T + PKT - 0.1)]
    if side > 0:                                     # rubber-band peg
        y, z = Y_P - PEG_U, -T - S.LEG_H + 5
        ops += [circ((HALF_X, y, z), (1, 0, 0), 5, 14, "unite"),
                circ((HALF_X + 14, y, z), (1, 0, 0), 8, 2, "unite")]
    return ops


def shaft_block(x):
    return [block(x - 4, x + 4, Y_P - 8, Y_P + 8, Z_P - 7, -T + PKT - 0.1),
            axis_x(x - 4, x + 4, BORE_RUN, "sub")]


def jaw(x, skew):
    x0, x1 = x - C8.JAW_W / 2, x + C8.JAW_W / 2
    u0, v0 = C8.face0(POS)
    top = v0 + 11
    ops = [axis_x(x0, x1, C8.HUB_OD),
           poly(turned([(0, 0), (C8.STEM_T, 0), (C8.STEM_T, top), (0, top)], x0, TH), (1, 0, 0), C8.JAW_W, "unite"),
           poly(turned(C8.nose_profile(POS), x0, TH), (1, 0, 0), C8.JAW_W, "unite")]
    if skew:
        k = math.tan(math.radians(skew))

        def ue(v):
            return u0 + (v - v0) - (C8.JAW_W + 0.1) * k

        pts = turned([(ue(v0 - 6), v0 - 6), (ue(v0 + 14), v0 + 14),
                      (ue(v0 + 14) + 40, v0 + 14), (ue(v0 - 6) + 40, v0 - 6)], x0 - 0.1, TH)
        du, dv = C8.rot(k, 0.0, TH)
        n = math.sqrt(1 + k * k)
        ops.append(poly(pts, (1 / n, -du / n, dv / n), (C8.JAW_W + 0.2) * n, "sub"))
    return ops + [axis_x(x0, x1, BORE_RUN, "sub"), S.drive_slot(x)]


SHAFT_X0, SHAFT_X1 = -BX - 10, PADDLE_X + 8
PIN_X = [x for _, x, _ in C8.JAW_X] + [PADDLE_X + 4]


def shaft():
    flat_v = C8.SHAFT_D / 2 - 0.6
    pts = turned([(-5, flat_v), (5, flat_v), (5, 6), (-5, 6)], SHAFT_X0, TH_SHAFT)
    return ([axis_x(SHAFT_X0, SHAFT_X1, C8.SHAFT_D),
             poly(pts, (1, 0, 0), SHAFT_X1 - SHAFT_X0, "sub")]
            + [radial_hole(x, TH_SHAFT) for x in PIN_X])


def paddle():
    x = PADDLE_X
    lever = turned([(0, -4), (70, -4), (70, 4), (0, 4)], x, TH_SHAFT)
    peg = uv(x + 8, PEG_U, 0, TH_SHAFT)
    cap = uv(x + 13, PEG_U, 0, TH_SHAFT)
    return [poly(lever, (1, 0, 0), 8), axis_x(x, x + 8, C8.HUB_OD, "unite"),
            circ(peg, (1, 0, 0), 5, 5, "unite"), circ(cap, (1, 0, 0), 8, 2, "unite"),
            axis_x(x, x + 8, C8.SHAFT_D, "sub"), radial_hole(x + 4, TH_SHAFT, length=9)]


def ring(x0, x1):
    return [axis_x(x0, x1, C8.HUB_OD), axis_x(x0, x1, BORE_PRESS, "sub")]


def tip():
    return [revolve([(r, 0, z) for r, z in
                     ((0, -34), (0.8, -34), (3.0, -3), (3.0, 6), (3.75, 6), (3.75, H), (0, H))])]


ORIGIN = [(0.0, 0.0, 0.0)]
FLAT = [((0, 1, 0), -90)]      # X extrusion becomes the print height
# key: (number, title, ops, NX colour, instances, group, explode offset, print rotation [(axis, deg)])
PARTS = {
    "base_plate":  (1, "Base plate with datum pins", base_plate(), 130, ORIGIN, "HOLDER", (0, 0, 0), []),
    "leg_left":    (2, "Left leg", leg(-1), 87, ORIGIN, "HOLDER", (-85, 0, -45), [((0, 1, 0), 90)]),
    "leg_right":   (3, "Right leg with band peg", leg(1), 87, ORIGIN, "HOLDER", (85, 0, -45), FLAT),
    "shaft_block": (4, "Shaft support block", shaft_block(-BX), 130, [(0, 0, 0), (2 * BX, 0, 0)], "HOLDER",
                    [(-20, 120, -55), (20, 120, -55)], FLAT),
    "jaw_a":       (5, "Jaw A (straight)", jaw(*C8.JAW_X[0][1:]), 42, ORIGIN, "HOLDER", (-8, 120, -55), FLAT),
    "jaw_b":       (6, "Jaw B (angled face)", jaw(*C8.JAW_X[1][1:]), 6, ORIGIN, "HOLDER", (8, 120, -55), FLAT),
    "shaft":       (7, "Shaft", shaft(), 159, ORIGIN, "HOLDER", (0, 120, -125), []),
    "pin":         (8, "Pin", [radial_hole(PIN_X[0], TH_SHAFT, "new", PIN - 0.05)], 216,
                    [(x - PIN_X[0], 0, 0) for x in PIN_X], "HOLDER", [(-8, 120, -105), (8, 120, -105), (40, 120, -105)], []),
    "collar":      (9, "Left collar", ring(-BX - 9.5, -BX - 4.25), 181, ORIGIN, "HOLDER", (-50, 120, -55), FLAT),
    "spacer":      (10, "Right spacer", ring(BX + 4.25, PADDLE_X - 0.25), 181, ORIGIN, "HOLDER",
                    (35, 120, -55), FLAT),
    "paddle":      (11, "Release paddle", paddle(), 186, ORIGIN, "HOLDER", (62, 120, -55), FLAT),
    "tray_frame":  (12, "Tray frame (optional)", S.tray_frame(), 1, ORIGIN, "TRAY", (0, 0, 80), []),
    "tip":         (13, "Tip x96 (optional)", tip(), 216, S.TIP_XY, "TRAY", (0, 0, 165), [((1, 0, 0), 180)]),
}
RGB = {130: (0.66, 0.69, 0.72), 87: (0.45, 0.48, 0.53), 42: (0.88, 0.72, 0.38), 6: (0.95, 0.55, 0.15),
       159: (0.3, 0.45, 0.65), 216: (0.12, 0.12, 0.13), 181: (0.35, 0.65, 0.4), 186: (0.82, 0.25, 0.18),
       1: (0.7, 0.83, 0.95)}


# ------------------------------------------------------------------ checks
def add(a, b):
    return tuple(i + j for i, j in zip(a, b))


def overlap(a, b):
    p, q = a.BoundingBox(), b.BoundingBox()
    if (p.xmax < q.xmin or q.xmax < p.xmin or p.ymax < q.ymin or q.ymax < p.ymin
            or p.zmax < q.zmin or q.zmax < p.zmin):
        return 0.0
    return a.intersect(b).Volume()


def about_shaft(s, th):
    return s.rotate(V((0, Y_P, Z_P)), V((1, Y_P, Z_P)), math.degrees(th))


def check(built):
    items = [(f"{k}#{i}", built[k].translate(V(p))) for k, v in PARTS.items() for i, p in enumerate(v[4])]
    press = {"shaft", "pin", "collar", "spacer", "paddle"}       # press fits overlap on purpose

    def clashes(named):
        out = []
        for (a, sa), (b, sb) in itertools.combinations(named, 2):
            v = overlap(sa, sb)
            if v > 0.5 and not (a.split("#")[0] in press and b.split("#")[0] in press):
                out.append((a, b, round(v, 1)))
        return out

    print("closed: clashes", clashes(items))
    opened = []
    for name, s in items:
        key = name.split("#")[0]
        if key.startswith("jaw"):
            s = about_shaft(s, C8.TH_OPEN - TH)
        elif key in ("shaft", "pin", "paddle"):
            s = about_shaft(s, C8.SHAFT_OPEN - TH_SHAFT)
        if key not in ("tray_frame", "tip"):
            opened.append((name, s))
    print("open: clashes", clashes(opened))
    drop = cq.Solid.makeBox(W, L + C8.OPEN_CLR - 0.05, 60, V((C8.DATUM_X, C8.DATUM_Y, 0.01)))
    print("open: tray drop path blocked by", [n for n, s in opened if overlap(s, drop) > 0.5])
    plate = built["base_plate"]
    for k in ("jaw_a", "jaw_b"):
        upright = about_shaft(built[k], -TH)
        worst = max(overlap(upright.translate(V((0, 0, -dz))), plate) for dz in range(0, 56, 2))
        print(f"{k}: insertion from below, max overlap with plate {worst:.1f} mm3")
    deg = math.degrees
    print(f"shaft angle closed {deg(TH_SHAFT):.1f}, open {deg(C8.SHAFT_OPEN):.1f} deg")


# ------------------------------------------------------------------ files
def for_printing(key, shape):
    """Turn a part into its print orientation and rest it on the bed."""
    if key == "pin":
        shape = cq.Solid.makeCylinder((PIN - 0.05) / 2, C8.HUB_OD / 2, V((0, 0, 0)), V((0, 0, 1)))
    elif key == "shaft":
        shape = about_shaft(shape, -TH_SHAFT).rotate(V((0, 0, 0)), V((1, 0, 0)), 180)    # flat down
    elif key == "paddle":
        shape = about_shaft(shape, -TH_SHAFT)
    elif key in ("jaw_a", "jaw_b"):
        shape = about_shaft(shape, -TH)
    for axis, deg in PARTS[key][7]:
        shape = shape.rotate(V((0, 0, 0)), V(axis), deg)
    bb = shape.BoundingBox()
    return shape.translate(V((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)))


def actor(shape, color, opacity=1.0):
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(shape.toVtkPolyData(0.05, 0.2))
    m.ScalarVisibilityOff()
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetOpacity(opacity)
    return a


def snapshot(actors, size, direction, path, labels=(), zoom=1.3):
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetSize(*size)
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    rw.AddRenderer(ren)
    for a in actors:
        ren.AddActor(a)
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetFocalPoint(0, 0, 0)
    cam.SetPosition(*[500 * d for d in direction])
    cam.SetViewUp(0, 0, 1)
    ren.ResetCamera()
    cam.Zoom(zoom)
    rw.Render()
    spots = []
    for text, point in labels:
        ren.SetWorldPoint(*point, 1.0)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        spots.append((text, x, size[1] - y))
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    png = vtk.vtkPNGWriter()
    png.SetFileName(path)
    png.SetInputConnection(w2i.GetOutputPort())
    png.Write()
    return spots


def font(n):
    return ImageFont.truetype("arial.ttf", n)


def offsets(key):
    off, n = PARTS[key][6], len(PARTS[key][4])
    return off if isinstance(off, list) else [off] * n


def exploded(built):
    actors, labels = [], []
    for key, v in PARTS.items():
        num, _, _, color, inst, _, _, _ = v
        for p, off in zip(inst, offsets(key)):
            actors.append(actor(built[key].translate(V(add(p, off))), RGB[color], 0.55 if key == "tray_frame" else 1.0))
        c = built[key].translate(V(add(inst[0], offsets(key)[0]))).BoundingBox()
        labels.append((str(num), (c.center.x, c.center.y, c.center.z)))
    path = os.path.join(OUT, "EXPLODED_VIEW.png")
    spots = snapshot(actors, (1900, 1900), (0.55, 0.8, 0.42), path, labels, 1.15)
    img = Image.open(path).convert("RGB")
    canvas = Image.new("RGB", (img.width + 620, img.height), "white")
    canvas.paste(img, (0, 0))
    d = ImageDraw.Draw(canvas)
    for text, x, y in spots:
        lx, ly = x - 55, y - 55
        d.line((x, y, lx, ly), fill="black", width=3)
        d.ellipse((x - 5, y - 5, x + 5, y + 5), fill="black")
        x, y = lx, ly
        d.ellipse((x - 26, y - 26, x + 26, y + 26), fill="white", outline="black", width=3)
        d.text((x, y), text, fill="black", font=font(30), anchor="mm")
    for i, (key, v) in enumerate(PARTS.items()):
        qty = "" if key == "tip" else f"  x{globals().get('QTY', {}).get(key, len(v[4]))}"
        d.text((img.width + 20, 120 + i * 62), f"{v[0]}.  {v[1]}{qty}", fill="black", font=font(32))
    canvas.save(path)


def part_sheet(shapes):
    cw, ch = 600, 480
    sheet = Image.new("RGB", (cw * 4, ch * math.ceil(len(PARTS) / 4)), "white")
    d = ImageDraw.Draw(sheet)
    tmp = os.path.join(OUT, "_tmp.png")
    for i, key in enumerate(PARTS):
        s = shapes[key]
        bb = s.BoundingBox()
        c = bb.center
        snapshot([actor(s.translate(V((-c.x, -c.y, -c.z))), RGB[PARTS[key][3]])], (cw, ch - 90),
                 (0.7, -0.8, 0.75), tmp, zoom=1.2)
        x, y = i % 4 * cw, i // 4 * ch
        sheet.paste(Image.open(tmp), (x, y + 85))
        d.rectangle((x, y, x + cw - 1, y + ch - 1), outline=(170, 170, 170))
        d.text((x + 16, y + 12), f"{PARTS[key][0]}. {PARTS[key][1]}", fill="black", font=font(28))
        d.text((x + 16, y + 48), f"{bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm (as printed)",
               fill=(90, 90, 90), font=font(22))
    os.remove(tmp)
    sheet.save(os.path.join(OUT, "PART_SHEET.png"))


def main():
    os.makedirs(os.path.join(OUT, "STL"), exist_ok=True)
    built = {}
    for key, v in PARTS.items():
        b = bodies(v[2])
        assert len(b) == 1 and b[0].isValid() and len(b[0].Solids()) == 1, f"{key}: {[len(x.Solids()) for x in b]}"
        built[key] = b[0].Solids()[0]
    check(built)
    printable = {}
    for key, v in PARTS.items():
        printable[key] = for_printing(key, built[key])
        qty = len(v[4])
        cq.exporters.export(printable[key], os.path.join(OUT, "STL", f"{v[0]:02d}_{key}_x{qty}.stl"),
                            tolerance=0.02, angularTolerance=0.15)
        bb = printable[key].BoundingBox()
        print(f"{v[0]:2d} {key:12s} x{qty:<3d} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f}")
    exploded(built)
    part_sheet(printable)
    with open(os.path.join(HERE, "spec_print.json"), "w") as f:
        json.dump({k: {"ops": v[2], "color": v[3], "inst": v[4], "group": v[5], "explode": offsets(k),
                       "volume": built[k].Volume()} for k, v in PARTS.items()}, f)


if __name__ == "__main__":
    main()

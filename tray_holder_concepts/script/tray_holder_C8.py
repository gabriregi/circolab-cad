#!/usr/bin/env python
"""
Circolab - C8 tray holder, 8 SBS racks (4 x 2): fixed datum pins + two sprung wedge jaws per
rack on one shaft per row ("sax key").  Jaws idle on the shaft; a cross pin drags them only to open.

Frame (mm): X along the line, +Y = outboard side of the row (jaws, shaft, runner), Z up,
Z = 0 tray seat = plate top.  Pocket geometry is written for the back row with the nominal
tray centred on (0, 0), datums on -Y and -X; the front row is its mirror (datums face the
centre strip, shafts run along the two long edges).
Jaw coordinates: u = inboard from the shaft axis, v = up from it; theta > 0 closes.

Not detailed: spring legs and anchors, jaw screws, open detent, closed stop for empty pocket.
Rollers / rail lips are NOT known: the keep-out below is an assumption.

Usage:  python tray_holder_C8.py [--check-only]
"""
import argparse
import itertools
import math
import os
import sys

import cadquery as cq

from tray_holder_concepts import COLORS, HERE, box, comp, cyl
from tray_holder_C7 import tray_shape

OUT = os.path.join(HERE, "C8")

# ============================================================== TO BE MEASURED
NOM_W, NOM_L, RANGE = 85.48, 127.76, 4.0
HEIGHTS = (16, 20, 24, 28, 32, 36, 40)     # rack height without tips
TIP_PITCH, TIP_OD = 9.0, 7.5
TIP_UP, TIP_DROP = 15.0, 60.0              # tips above the rack deck / below the seat

# ============================================================== design
PLATE_T, LEDGE, GAP_X = 8.0, 3.0, 25.0
Y_P = NOM_L / 2 + 16.0                     # shaft axis
Z_P = -16.0
SHAFT_D, BUSH_OD, HUB_OD, SPRING_OD = 8.0, 10.0, 14.0, 13.0
PIN_D = 3.0
JAW_X = (("A", -22.0, 0.0), ("B", 22.0, 25.0))   # name, x, plan skew deg
JAW_W, STEM_T = 8.0, 6.0
FACE_HEEL, FACE_TIP = -1.5, 8.3            # 45 deg face, parameter s
STEP_H = 8.0
RUN_Y0, RUN_W, RUN_H = Y_P + 10.0, 10.0, 16.0
OPEN_CLR = 1.0
DATUM_X, DATUM_Y = -NOM_W / 2, -NOM_L / 2
SIZES_W = (NOM_W - RANGE, NOM_W, NOM_W + RANGE)
SIZES_L = (NOM_L - RANGE, NOM_L, NOM_L + RANGE)
MAX_EDGE = DATUM_Y + SIZES_L[-1]
PX = SIZES_W[-1] + GAP_X                   # pocket pitch along X
ROW_C = NOM_L / 2 + 8.0                    # pocket centre of a row, 16 mm between datum faces
PLATE_X = 3 * PX + SIZES_W[-1] + 40.0
HALF_Y = ROW_C + RUN_Y0 + RUN_W
CENTRES_X = tuple((i - 1.5) * PX for i in range(4))
ROWS = (1, -1)                             # back, front
BLOCK_X = tuple(k * PX for k in (-2, -1, 0, 1, 2))


def position(h):
    return 0 if h <= 24 else 1 if h <= 32 else 2


def face0(pos):
    """(u0, v0): start (s = 0) of the 45 deg face."""
    h_mid = 20 + STEP_H * pos
    return (Y_P - NOM_L / 2) - 4.0, h_mid - Z_P - 4.0


def rot(u, v, th):
    return u * math.cos(th) + v * math.sin(th), -u * math.sin(th) + v * math.cos(th)


def solve(length, h, pos):
    """Closed jaw angle (rad) and face parameter s where the rack top edge lands."""
    u0, v0 = face0(pos)
    ue, ve = Y_P - (DATUM_Y + length), h - Z_P

    def f(th):
        uj, vj = rot(ue, ve, -th)
        return (uj - vj) - (u0 - v0)

    lo, hi = math.radians(-45), math.radians(45)
    assert f(lo) * f(hi) < 0, "edge not reachable"
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if f(lo) * f(mid) <= 0 else (mid, hi)
    return lo, rot(ue, ve, -lo)[0] - u0


def nose_profile(pos):
    u0, v0 = face0(pos)
    return [(STEM_T, v0 - 4), (8.0, v0 - 4), (u0 + FACE_HEEL, v0 + FACE_HEEL),
            (u0 + FACE_TIP, v0 + FACE_TIP), (u0 + FACE_TIP, v0 + 11), (STEM_T, v0 + 11)]


def open_angle():
    """Largest angle at which every nose position clears the biggest rack footprint."""
    th = 0.0
    limit = Y_P - (MAX_EDGE + OPEN_CLR)
    while max(rot(u, v, th)[0] for pos in range(3) for u, v in nose_profile(pos)) > limit:
        th -= math.radians(0.25)
    return th


# -------------------------------------------------------------- kinematic range
POSES = {(L, h): solve(L, h, position(h)) for L in SIZES_L for h in HEIGHTS}
TH_MIN = min(p[0] for p in POSES.values())
TH_MAX = max(p[0] for p in POSES.values())
TH_OPEN = open_angle()
M = math.radians(2.0)
REL_LO, REL_HI = TH_MIN - M, TH_MAX + M       # lost motion (jaw angle - shaft angle)
SHAFT_OPEN = TH_OPEN - REL_HI


# -------------------------------------------------------------- solids
def prism(pts_uv, x0, x1):
    """Extrude a (u, v) polygon along X, in world coordinates at theta = 0."""
    pts = [(Y_P - u, Z_P + v) for u, v in pts_uv]
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0)).val()


def turn(shape, th):
    # theta > 0 tips the top of the jaw toward -Y
    return shape.rotate(cq.Vector(0, Y_P, Z_P), cq.Vector(1, Y_P, Z_P), math.degrees(th))


def cyl_x(d, x0, x1, y=Y_P, z=Z_P):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z)).val()


def nose(x, skew, pos):
    """PEEK wedge; for jaw B the face is turned in plan so that it also pushes toward -X."""
    k = math.tan(math.radians(skew))
    s = prism(nose_profile(pos), x - JAW_W / 2, x + JAW_W / 2)
    if skew:
        # remove everything inboard of the plane u = u0 + (v - v0) + (xl - JAW_W/2) * k
        u0, v0 = face0(pos)

        def pt(xl, v, du=0.0):
            return cq.Vector(x + xl, Y_P - (u0 + (v - v0) + (xl - JAW_W / 2) * k) - du, Z_P + v)

        wires = []
        for v in (v0 - 6, v0 + 14):
            a, b = pt(-JAW_W / 2 - 0.1, v), pt(JAW_W / 2 + 0.1, v)
            c, d = cq.Vector(b.x, b.y - 40, b.z), cq.Vector(a.x, a.y - 40, a.z)
            wires.append(cq.Wire.makePolygon([a, b, c, d], close=True))
        s = s.cut(cq.Solid.makeLoft(wires, True))
    return s


def drive_slot(x):
    """Open sector in the hub for the cross pin (pin points down at shaft angle 0)."""
    half = math.asin((PIN_D / 2 + 0.2) / (SHAFT_D / 2 + 0.2))
    a0, a1 = REL_LO - half, REL_HI + half
    n = 16
    pts = [(Y_P, Z_P)]
    for i in range(n + 1):
        a = a0 + (a1 - a0) * i / n
        pts.append((Y_P - 12 * math.sin(a), Z_P - 12 * math.cos(a)))
    w = PIN_D + 0.6
    return cq.Workplane("YZ").polyline(pts).close().extrude(w).translate((x - w / 2, 0, 0)).val()


def hub_and_stem(x):
    x0, x1 = x - JAW_W / 2, x + JAW_W / 2
    top = face0(2)[1] + 11
    stem = prism([(0, 0), (STEM_T, 0), (STEM_T, top), (0, top)], x0, x1)
    j = cyl_x(HUB_OD, x0, x1).fuse(stem).cut(cyl_x(BUSH_OD, x0, x1))
    return j.cut(drive_slot(x))


def cross_pin(x, th_shaft):
    p = cq.Solid.makeCylinder(PIN_D / 2, HUB_OD / 2, cq.Vector(x, Y_P, Z_P), cq.Vector(0, 0, -1))
    return turn(p, th_shaft)


def jaw(x, skew, pos, th):
    return turn(hub_and_stem(x), th), turn(nose(x, skew, pos), th)


def rack(w, length, h):
    return box(w, length, h, DATUM_X + w / 2, DATUM_Y + length / 2, 0)


def tips(w, length, h):
    """Outer rings of the 8 x 12 tip array: (above the deck, below the seat)."""
    cx, cy = DATUM_X + w / 2, DATUM_Y + length / 2
    xy = [(cx + (c - 3.5) * TIP_PITCH, cy + (r - 5.5) * TIP_PITCH) for c in range(8) for r in range(12)]
    edge = [p for p in xy if abs(p[1] - cy) > 40 or abs(p[0] - cx) > 25]
    up = comp([cyl(TIP_OD, TIP_UP, x, y, h) for x, y in edge])
    down = comp([cyl(TIP_OD, TIP_DROP, x, y, -TIP_DROP) for x, y in edge])
    return up, down


def place(shape, cx, row):
    """Pocket-local shape -> world: back row as drawn, front row mirrored."""
    s = shape if row > 0 else shape.mirror("XZ")
    return s.translate(cq.Vector(cx, row * ROW_C, 0))


def every_pocket(shape):
    return [place(shape, cx, row) for row in ROWS for cx in CENTRES_X]


def plate():
    p = box(PLATE_X, 2 * HALF_Y, PLATE_T, 0, 0, -PLATE_T)
    wx0, wx1 = DATUM_X, DATUM_X + SIZES_W[-1] + 0.5
    wy0, wy1 = DATUM_Y + LEDGE, DATUM_Y + SIZES_L[0] - LEDGE
    cuts = [box(wx1 - wx0, wy1 - wy0, PLATE_T, (wx0 + wx1) / 2, (wy0 + wy1) / 2, -PLATE_T)]
    for _, x, _ in JAW_X:     # slots for the stems over the whole swing
        us = [rot(u, v, th)[0] for th in (TH_OPEN, TH_MAX) for u in (0, STEM_T)
              for v in (-Z_P - PLATE_T, -Z_P)]
        y0, y1 = Y_P - max(us) - 0.7, Y_P - min(us) + 0.7
        cuts.append(box(JAW_W + 1.4, y1 - y0, PLATE_T, x, (y0 + y1) / 2, -PLATE_T))
    return p.cut(*[s for c in cuts for s in every_pocket(c)])


def pins():
    def pin(x, y):
        return cq.Workplane("XY").circle(2.5).extrude(8).faces(">Z").edges().chamfer(1.0).translate((x, y, 0)).val()
    return comp([s for q in (pin(-25, DATUM_Y - 2.5), pin(25, DATUM_Y - 2.5), pin(DATUM_X - 2.5, 0))
                 for s in every_pocket(q)])


def row_hardware(th_shaft):
    """One shaft with everything on it (jaws excluded), pocket-local Y, world X."""
    def bush(x0, x1):
        return cyl_x(BUSH_OD, x0, x1).cut(cyl_x(SHAFT_D, x0, x1))

    jaw_x = [cx + x for cx in CENTRES_X for _, x, _ in JAW_X]
    shaft = cyl_x(SHAFT_D, -PLATE_X / 2 + 4, PLATE_X / 2 + 12)
    shaft = shaft.cut(*[cross_pin(x, th_shaft) for x in jaw_x])
    bushes = [bush(x - 4, x + 4) for x in BLOCK_X]
    # jaw bushes are two short rings, one each side of the cross pin
    bushes += [bush(x + a, x + b) for x in jaw_x for a, b in ((-4.0, -1.8), (1.8, 4.0))]
    blocks = []
    for x in BLOCK_X:
        b = box(8, 16, -PLATE_T - 0.5 - (Z_P - 7), x, Y_P, Z_P - 7).cut(cyl_x(BUSH_OD, x - 4, x + 4))
        blocks.append(b.fuse(box(8, 4, 0.5, x, Y_P, -PLATE_T - 0.5)))
    springs = [cyl_x(SPRING_OD, cx + x0, cx + x0 + 8).cut(cyl_x(BUSH_OD, cx + x0, cx + x0 + 8))
               for cx in CENTRES_X for x0 in (-35.0, 27.0)]
    px = PLATE_X / 2 + 2
    lever = prism([(0, -4), (70, -4), (70, 4), (0, 4)], px, px + 8).fuse(cyl_x(HUB_OD, px, px + 8))
    paddle = turn(lever.cut(cyl_x(SHAFT_D, px, px + 8)), th_shaft)
    return {"shafts": [shaft], "bushes": bushes, "support_blocks": blocks, "springs": springs,
            "paddles": [paddle], "cross_pins": [cross_pin(x, th_shaft) for x in jaw_x]}


def runners():
    return comp([box(PLATE_X, RUN_W, RUN_H, 0, s * (HALF_Y - RUN_W / 2), -PLATE_T - RUN_H) for s in ROWS])


def index_bushings():
    return comp([cyl(14, 10, s * (PLATE_X / 2 - 8), -s * (HALF_Y - 45), -PLATE_T - 10) for s in ROWS])


def keepout():
    """ASSUMED roller / rail-lip volume: under the runners and everything outboard of the plate."""
    out = []
    for s in ROWS:
        out.append(box(PLATE_X, 30, 30, 0, s * (HALF_Y - RUN_W - 2 + 15), -PLATE_T - RUN_H - 30))
        out.append(box(PLATE_X, 30, 40, 0, s * (HALF_Y + 15), -PLATE_T - RUN_H))
    return comp(out)


def handles():
    """Raised grip at both ends; at +X the two paddles are squeezed up toward it."""
    y = ROW_C + 94.0
    out = []
    for s in (-1, 1):
        x = s * (PLATE_X / 2 + 20)
        out += [box(24, 8, 6, s * (PLATE_X / 2 + 12), r * y, -PLATE_T) for r in ROWS]
        out += [box(8, 8, 62, x, r * y, -2) for r in ROWS]
        out.append(box(8, 2 * y + 8, 10, x, 0, 50))
    return comp(out)


def holder_parts(size, opened):
    """size = (W, L, H). Returns [(name, shape, material)]."""
    w, length, h = size
    th = TH_OPEN if opened else POSES[(length, h)][0]
    row = row_hardware(SHAFT_OPEN if opened else 0.0)
    parts = [("base_plate", plate(), "316L"), ("datum_pins_x24", pins(), "316L"),
             ("side_runners_x2", runners(), "316L"), ("index_bushings_x2", index_bushings(), "PEEK"),
             ("end_handles_x2", handles(), "316L")]
    for name, mat, qty in (("shafts", "316L", 2), ("support_blocks", "316L", 10), ("bushes", "PEEK", 42),
                           ("springs", "Hastelloy", 16), ("paddles", "316L", 2), ("cross_pins", "316L", 16)):
        parts.append((f"{name}_x{qty}", comp([place(s, 0, r) for r in ROWS for s in row[name]]), mat))
    stems, noses = [], []
    for _, x, skew in JAW_X:
        stem, ns = jaw(x, skew, position(h), th)
        stems += every_pocket(stem)
        noses += every_pocket(ns)
    parts += [("jaw_stems_x16", comp(stems), "316L"), ("jaw_noses_x16", comp(noses), "PEEK")]
    return parts


# name -> (prefix, (W, L, H), opened)
STATES = {"C8_CLOSED_NOM": ("C8NO", (NOM_W, NOM_L, 28), False),
          "C8_CLOSED_MIN": ("C8MI", (SIZES_W[0], SIZES_L[0], 16), False),
          "C8_CLOSED_MAX": ("C8MA", (SIZES_W[-1], SIZES_L[-1], 40), False),
          "C8_OPEN_LOADING": ("C8OP", (SIZES_W[-1], SIZES_L[-1], 40), True)}


# -------------------------------------------------------------- checks
def vol(a, b):
    return a.intersect(b).Volume()


class Report:
    ok = True

    def line(self, good, text, bad=()):
        self.ok &= bool(good)
        print(f"{'OK  ' if good else 'FAIL'} {text}" + "".join("\n       " + b for b in list(bad)[:12]), flush=True)


def check_pocket(r):
    """All rack lengths x heights on one pocket."""
    half_grid = 5.5 * TIP_PITCH + TIP_OD / 2
    s_lo = min(p[1] for p in POSES.values())
    s_hi = max(p[1] for p in POSES.values())
    r.line(FACE_HEEL <= s_lo and s_hi <= FACE_TIP,
           f"(1) edge lands on the 45 deg face: s {s_lo:.2f}..{s_hi:.2f} inside {FACE_HEEL}..{FACE_TIP}")
    gaps = {}
    for (length, h), (th, _) in POSES.items():
        tip_y = Y_P - max(rot(u, v, th)[0] for u, v in nose_profile(position(h)))
        gaps[(length, h)] = tip_y - (DATUM_Y + length / 2 + half_grid)
    where = min(gaps, key=gaps.get)
    r.line(gaps[where] > 0, f"(1) nose to outer tips: min {gaps[where]:.2f} mm (L {where[0]:.2f}, H {where[1]})")
    bad, loose = [], []
    for (name, x, skew), (length, h) in itertools.product(JAW_X, POSES):
        stem, ns = jaw(x, skew, position(h), POSES[(length, h)][0])
        up, down = tips(NOM_W, length, h)
        for w in SIZES_W:
            if ns.distance(rack(w, length, h)) > 0.05:
                loose.append(f"{name} W{w:.2f} L{length:.2f} H{h}")
        for (what, other), s in itertools.product((("rack", rack(NOM_W, length, h)), ("tips up", up), ("tips below", down)), (stem, ns)):
            if vol(s, other) > 0.05:
                bad.append(f"{name} x {what} L{length:.2f} H{h}")
    r.line(not bad, f"(1) closed jaws, {len(POSES) * 2} poses, solid interference", bad)
    r.line(not loose, "(1) both noses touch the rack edge in every pose", loose)
    sy = max(abs(DATUM_Y + v / 2) for v in SIZES_L)
    sx = max(abs(DATUM_X + v / 2) for v in SIZES_W)
    r.line(max(sx, sy) <= 2.0 + 1e-9, f"(3) range +-{RANGE} mm, centre shift on fixed datums: X +-{sx:.2f}, Y +-{sy:.2f} mm")
    gap = (DATUM_Y + SIZES_L[0] - LEDGE) - (DATUM_Y + SIZES_L[-1] / 2 + half_grid)
    r.line(gap > 0, f"(3) outer tips inside the window: {gap:.2f} mm")


def check_holder(r, name, size, opened, parts):
    """Full assembly: every part against every other, the 8 racks, the tips and the rails."""
    w, length, h = size
    bad = []
    boxes = [p.BoundingBox() for _, p, _ in parts]

    def touch(a, b):
        return not (a.xmax < b.xmin or b.xmax < a.xmin or a.ymax < b.ymin or b.ymax < a.ymin
                    or a.zmax < b.zmin or b.zmax < a.zmin)

    for i, j in itertools.combinations(range(len(parts)), 2):
        if touch(boxes[i], boxes[j]):
            v = vol(parts[i][1], parts[j][1])
            if v > 0.1:
                bad.append(f"{parts[i][0]} x {parts[j][0]}: {v:.2f} mm3")
    racks = comp(every_pocket(rack(w, length, h)))
    up, down = tips(w, length, h)
    up, down = comp(every_pocket(up)), comp(every_pocket(down))
    keep = keepout()
    for pname, shape, _ in parts:
        others = [("tips below", down), ("rail keep-out", keep)]
        if not opened:
            others += [("racks", racks), ("tips up", up)]
        else:
            others.append(("drop path", comp(every_pocket(box(
                SIZES_W[-1], SIZES_L[-1] + OPEN_CLR - 0.05, 120, DATUM_X + SIZES_W[-1] / 2,
                DATUM_Y + (SIZES_L[-1] + OPEN_CLR - 0.05) / 2, 0)))))
        for what, other in others:
            if what == "rail keep-out" and pname == "side_runners_x2":
                continue
            # the datum pins touch the racks on purpose (zero volume)
            v = vol(shape, other)
            if v > 0.1:
                bad.append(f"{pname} x {what}: {v:.2f} mm3")
    r.line(not bad, f"{name}: full holder interference (parts, racks, tips, rails)", bad)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    args = ap.parse_args()
    r = Report()
    print(f"plate {PLATE_X:.1f} x {2 * HALF_Y:.1f} x {PLATE_T:.0f} mm, pitch {PX:.2f}", flush=True)
    check_pocket(r)
    for name, (px, size, opened) in STATES.items():
        parts = holder_parts(size, opened)
        check_holder(r, name, size, opened, parts)
        if args.check_only:
            continue
        os.makedirs(OUT, exist_ok=True)
        asm = cq.Assembly(name=name)
        holder, trays = cq.Assembly(name=f"{px}_HOLDER"), cq.Assembly(name=f"{px}_TRAYS_x8")
        for pname, shape, mat in parts:
            holder.add(cq.Workplane(obj=shape), name=f"{px}_{pname}", color=cq.Color(*COLORS[mat]))
        w, length, h = size
        t = tray_shape(w, length, h).translate(cq.Vector(DATUM_X + w / 2, DATUM_Y + length / 2, 0))
        for k, s in enumerate(every_pocket(t), 1):
            trays.add(cq.Workplane(obj=s), name=f"{px}_tray_{k}", color=cq.Color(*COLORS["tray"]))
        asm.add(holder)
        asm.add(trays)
        path = os.path.join(OUT, name + ".step")
        asm.save(path, exportType="STEP", mode="default")
        print("written", path, flush=True)
    print(f"     shaft travel {math.degrees(-SHAFT_OPEN):.1f} deg; paddle tip lift {70 * math.sin(-SHAFT_OPEN):.0f} mm")
    print("ALL OK" if r.ok else "SOME CHECKS FAILED")
    sys.exit(0 if r.ok else 1)


if __name__ == "__main__":
    main()

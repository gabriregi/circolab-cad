#!/usr/bin/env python
"""
Circolab - C6 adjustable tray holder: C5 (symmetric self-centering spring fingers) with fixes.

Changes from C5 (tray_holder_adjustable.py):
  1. Twist: the two short-side contact points are now both on the pocket centre line, so they
     no longer form a couple that rotates the tray.
  2. Insertion: every contact bump has a lead-in ramp above the blade (6 mm retreat over 8 mm,
     ~37 deg from vertical), so a tray pushed from above spreads the fingers.
  3. Mounting: each finger anchor now reaches the plate (blade still 2 mm above it) and is held
     by 2 x M2 screws from underneath (counterbored, so heads stay inside the plate).
Knock-on changes: pocket gap 12 -> 16 mm (room for the ramps of neighbouring pockets), index
bushings moved 15 mm inwards in Y (clear of the screw heads).

Range (footprint, X = short side, Y = long side):
    MIN  81.48 x 123.76   (SBS -4 mm)      NOM  85.48 x 127.76 (SBS)     MAX  89.48 x 131.76 (+4 mm)
Fingers: PEEK, 2.5 mm thick, 40 mm free length, 10 mm tall blade, bump R2.5.

Frame/scale as tray_holder_concepts.py (mm, Z up, X along the line, plate top at Z = 0).
Writes STEP files into the C6 subfolder.

Usage:  python tray_holder_C6.py [--check-only]
"""
import argparse
import math
import os
import sys

import cadquery as cq

from tray_holder_concepts import COLORS, HERE, box, comp, cyl

OUT = os.path.join(HERE, "vecchi", "C6")

# ----------------------------------------------------------------------------- tray range
SBS_W, SBS_L = 85.48, 127.76
RANGE = 4.0                                      # +- mm on each footprint dimension
TRAYS = {"MIN": (SBS_W - RANGE, SBS_L - RANGE, 16.0),
         "NOM": (SBS_W, SBS_L, 16.0),
         "MAX": (SBS_W + RANGE, SBS_L + RANGE, 40.0)}   # (W along X, L along Y, height)
MAX_W, MAX_L = TRAYS["MAX"][:2]
MIN_W, MIN_L = TRAYS["MIN"][:2]

# ----------------------------------------------------------------------------- finger
F_T, F_L, F_H, F_Z0 = 2.5, 40.0, 10.0, 2.0      # blade thickness, length, height, bottom Z
BUMP_R, BUMP_U = 2.5, 37.0                       # bump radius, its distance from the root pivot
PIVOT_CLR = 1.5                                  # pivot line sits 1.5 mm outside the MAX tray wall
ANCHOR = (10.0, 4.0)                             # root anchor block: length along wall, depth outward
PRELOAD = 1.0                                    # at rest, bump stands 1 mm inside the MIN tray wall
LEAD_X, LEAD_H, LEAD_TIP_R = 6.0, 8.0, 0.75      # ramp: retreat, height, radius at its top

# ----------------------------------------------------------------------------- screws (M2, from below)
SCREW_U = (-7.5, -2.5)                           # positions along the anchor (local X)
TAP_D, TAP_DEPTH = 1.6, 6.0                      # tapping hole in the PEEK anchor
CLEAR_D, CB_D, CB_DEPTH = 2.4, 4.4, 2.5          # clearance hole + counterbore in the plate

# ----------------------------------------------------------------------------- grid
GAP_MAX = 16.0                                   # between two MAX trays
MARGIN = 16.0
PLATE_T, LEDGE = 8.0, 4.0
PX, PY = MAX_W + GAP_MAX, MAX_L + GAP_MAX
PLATE_X = 4 * MAX_W + 3 * GAP_MAX + 2 * MARGIN
PLATE_Y = 2 * MAX_L + 1 * GAP_MAX + 2 * MARGIN
BUSH_Y_INSET = 45.0
HOVER = 45.0


def centers():
    return [((i - 1.5) * PX, (j - 0.5) * PY) for j in range(2) for i in range(4)]


def tray_shape(w, l, h):
    deck_t, wall = 2.0, 1.5
    skirt = (cq.Workplane("XY").rect(w, l).extrude(h - deck_t)
             .cut(cq.Workplane("XY").rect(w - 2 * wall, l - 2 * wall).extrude(h - deck_t)))
    holes = [((c - 3.5) * 9.0, (r - 5.5) * 9.0) for c in range(8) for r in range(12)]
    deck = (cq.Workplane("XY").rect(w, l).extrude(deck_t).faces(">Z").workplane()
            .pushPoints(holes).hole(5.5).translate((0, 0, h - deck_t)))
    return skirt.union(deck).val()


# ----------------------------------------------------------------------------- finger geometry
def phi_for(d_wall):
    """Rotation that puts the innermost bump point exactly d_wall inward of the pivot line."""
    return math.degrees(math.asin((d_wall - BUMP_R) / BUMP_U))


def finger_layout(cx, cy, tray):
    """[(origin, u_dir, n_dir, d_wall, d_rest)] for the 6 fingers of one pocket."""
    hx_p, hy_p = MAX_W / 2 + PIVOT_CLR, MAX_L / 2 + PIVOT_CLR       # pivot lines
    rest_x, rest_y = MIN_W / 2 - PRELOAD, MIN_L / 2 - PRELOAD        # wall position at rest
    wx, wy = (tray[0] / 2, tray[1] / 2) if tray else (rest_x, rest_y)
    out = []
    for sx in (-1, 1):                     # long sides: 2 fingers, roots at the ends
        for sy in (-1, 1):
            out.append(((cx + sx * hx_p, cy + sy * 55.0), (0, -sy), (-sx, 0), hx_p - wx, hx_p - rest_x))
    for sy in (-1, 1):                     # short sides: 1 finger each, contact on the centre line
        out.append(((cx - sy * BUMP_U, cy + sy * hy_p), (sy, 0), (0, -sy), hy_p - wy, hy_p - rest_y))
    return out


def finger_local(phi_deg):
    """Finger in local coords: pivot at origin, blade along +X local, tray side = +Y local.
    Blade (+bump +ramp) rotated by phi about the pivot (positive = towards the tray); anchor fixed."""
    anchor = box(ANCHOR[0], ANCHOR[1], F_Z0 + F_H, -ANCHOR[0] / 2, -ANCHOR[1] / 2, 0.0)
    for u in SCREW_U:
        anchor = anchor.cut(cyl(TAP_D, TAP_DEPTH, u, -ANCHOR[1] / 2, 0.0))
    blade = box(F_L + 1, F_T, F_H, (F_L + 1) / 2 - 1, -F_T / 2, F_Z0)
    bump = cyl(2 * BUMP_R, F_H, BUMP_U, 0, F_Z0)
    tip_y = BUMP_R - LEAD_X - LEAD_TIP_R           # innermost top point = BUMP_R - LEAD_X
    ramp = (cq.Workplane("XY").workplane(offset=F_Z0 + F_H).center(BUMP_U, 0).circle(BUMP_R)
            .workplane(offset=LEAD_H).center(0, tip_y).circle(LEAD_TIP_R).loft(ruled=True)).val()
    moving = blade.fuse(bump).fuse(ramp).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), phi_deg)
    return anchor.fuse(moving)


def place(shape, origin, u_dir, n_dir):
    """Map local +X -> u_dir and local +Y -> n_dir (unit (x, y) tuples), then move to origin."""
    cross = u_dir[0] * n_dir[1] - u_dir[1] * n_dir[0]
    s = shape if cross > 0 else shape.mirror("XZ")
    ang = math.degrees(math.atan2(u_dir[1], u_dir[0]))
    return s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ang).translate(cq.Vector(origin[0], origin[1], 0))


def pocket_fingers(cx, cy, tray):
    """Finger solids of one pocket; tray = (w, l, h) or None (empty pocket -> fingers at rest)."""
    return [place(finger_local(phi_for(d)), o, u, n) for o, u, n, d, _ in finger_layout(cx, cy, tray)]


def screw_points():
    """World (x, y) of all screws (independent of the tray size: anchors do not move)."""
    pts = []
    for cx, cy in centers():
        for o, u, n, _, _ in finger_layout(cx, cy, None):
            pts += [(o[0] + s * u[0] - n[0] * ANCHOR[1] / 2,
                     o[1] + s * u[1] - n[1] * ANCHOR[1] / 2) for s in SCREW_U]
    return pts


# ----------------------------------------------------------------------------- base
def base_parts(px):
    plate = (cq.Workplane("XY").rect(PLATE_X, PLATE_Y).extrude(PLATE_T).translate((0, 0, -PLATE_T))
             .faces(">Z").workplane().pushPoints(centers())
             .rect(MIN_W - 2 * LEDGE, MIN_L - 2 * LEDGE).cutThruAll()).val()
    holes = []
    for x, y in screw_points():
        holes += [cyl(CLEAR_D, PLATE_T, x, y, -PLATE_T), cyl(CB_D, CB_DEPTH, x, y, -PLATE_T)]
    plate = plate.cut(*holes)
    runners = comp([box(PLATE_X, 10, 12, 0, s * (PLATE_Y / 2 - 5), -PLATE_T - 12) for s in (-1, 1)])
    bush = comp([cyl(14, 10, s * (PLATE_X / 2 - 8), -s * (PLATE_Y / 2 - BUSH_Y_INSET), -PLATE_T - 10)
                 for s in (-1, 1)])
    handles = []
    for s in (-1, 1):
        handles += [box(24, 8, 8, s * (PLATE_X / 2 + 12), y, -PLATE_T) for y in (-45, 45)]
        handles.append(box(8, 98, 8, s * (PLATE_X / 2 + 20), 0, -PLATE_T))
    return [(f"{px}_base_plate", plate, "316L"),
            (f"{px}_side_runners_x2", runners, "316L"),
            (f"{px}_index_bushings_x2", bush, "PEEK"),
            (f"{px}_end_handles_x2", comp(handles), "316L")]


def holder(px, finger_trays):
    fingers = []
    for k, (cx, cy) in enumerate(centers()):
        fingers += pocket_fingers(cx, cy, finger_trays[k])
    return base_parts(px) + [(f"{px}_spring_fingers_x48", comp(fingers), "PEEK")]


# ----------------------------------------------------------------------------- variants
NAMES = ["C6_self_centering_fingers", "C6_DEMO_LOADING", "C6_DEMO_MIN", "C6_DEMO_MAX"]


def variant(name):
    """-> (part prefix, per-pocket tray for the fingers (None = empty), tray placements)."""
    if name == "C6_self_centering_fingers":
        t = TRAYS["NOM"]
        return "C6", [t] * 8, [(t, c, 0.0) for c in centers()]
    if name == "C6_DEMO_LOADING":
        t = TRAYS["NOM"]
        return "C6LO", [None] + [t] * 7, [(t, c, HOVER if k == 0 else 0.0) for k, c in enumerate(centers())]
    size = name.rsplit("_", 1)[1]          # MIN / MAX
    t = TRAYS[size]
    return f"C6{size[:2]}", [t] * 8, [(t, c, 0.0) for c in centers()]


def build(name):
    px, finger_trays, placements = variant(name)
    asm = cq.Assembly(name=name)
    h = cq.Assembly(name=f"{px}_HOLDER")
    for pname, shape, mat in holder(px, finger_trays):
        h.add(shape, name=pname, color=cq.Color(*COLORS[mat]))
    tr = cq.Assembly(name=f"{px}_TRAYS_x8")
    shapes = {}
    for k, (t, (cx, cy), z) in enumerate(placements):
        if t not in shapes:
            shapes[t] = tray_shape(*t)
        tr.add(shapes[t], name=f"{px}_tray_{k + 1}", loc=cq.Location((cx, cy, z)),
               color=cq.Color(*COLORS["tray"]))
    asm.add(h)
    asm.add(tr)
    return asm, h, tr, finger_trays


# ----------------------------------------------------------------------------- checks
def twist_deg(tray):
    """Equilibrium rotation of a seated tray (equal finger stiffness, friction ignored)."""
    torque = stiff = 0.0
    for o, u, n, d, d_rest in finger_layout(0.0, 0.0, tray):
        phi = math.radians(phi_for(d))
        x = o[0] + u[0] * BUMP_U * math.cos(phi) + n[0] * (BUMP_U * math.sin(phi) + BUMP_R)
        y = o[1] + u[1] * BUMP_U * math.cos(phi) + n[1] * (BUMP_U * math.sin(phi) + BUMP_R)
        arm = x * n[1] - y * n[0]
        torque += (d_rest - d) * arm
        stiff += arm * arm
    return math.degrees(torque / stiff)


def check_design():
    """Checks that do not depend on the seated state: twist, insertion, mounting, screw access."""
    ok = True
    for size, tray in TRAYS.items():
        w, l, _ = tray
        tw = twist_deg(tray)
        # insertion: fingers at rest against the tray footprint pushed down from above
        prism = box(w, l, 60.0)
        zmax = []
        for f in pocket_fingers(0.0, 0.0, None):
            hit = f.intersect(prism)
            zmax.append(hit.BoundingBox().zmax if hit.Volume() > 1e-6 else None)
        on_ramp = all(z is not None and F_Z0 + F_H + 0.1 < z < F_Z0 + F_H + LEAD_H - 0.1 for z in zmax)
        good = abs(tw) < 0.1 and on_ramp
        ok &= good
        print(f"  {size}: twist {tw:+.3f} deg | first contact on ramp: {on_ramp} | {'OK' if good else 'FAIL'}")
    parts = {n.split("_", 1)[1]: s for n, s, _ in base_parts("X")}
    heads = comp([cyl(CB_D, 20.0, x, y, -PLATE_T - 20.0 + CB_DEPTH) for x, y in screw_points()])
    for key in ("side_runners_x2", "index_bushings_x2"):
        v = heads.intersect(parts[key]).Volume()
        if v > 1e-3:
            print(f"  screw access blocked by {key}: {v:.2f} mm3"); ok = False
    loose = sum(1 for f in pocket_fingers(0.0, 0.0, None) if abs(f.BoundingBox().zmin) > 1e-3)
    ok &= loose == 0
    print(f"  fingers not seated on plate: {loose} | screws: {len(screw_points())} x M2")
    return ok


def check(name, h, tr, finger_trays):
    """No penetration anywhere; every finger of a loaded pocket touches its tray."""
    ok = True
    placed = [c.obj.moved(c.loc) for c in tr.children]
    tray_c = cq.Compound.makeCompound(placed)
    hp = h.children
    for c in hp:
        v = c.obj.intersect(tray_c).Volume()
        if v > 1e-3:
            print(f"  INTERFERENCE tray x {c.name}: {v:.4f} mm3"); ok = False
    for i in range(len(hp)):
        for j in range(i + 1, len(hp)):
            v = hp[i].obj.intersect(hp[j].obj).Volume()
            if v > 1e-3:
                print(f"  INTERFERENCE {hp[i].name} x {hp[j].name}: {v:.4f} mm3"); ok = False
    fing = [f for k, (cx, cy) in enumerate(centers()) for f in pocket_fingers(cx, cy, finger_trays[k])]
    min_ff = min(fing[i].distance(fing[j]) for i in range(len(fing)) for j in range(i + 1, len(fing)))
    if min_ff < 0.2:
        print(f"  fingers too close: {min_ff:.3f} mm"); ok = False
    worst = 0.0
    for k, (cx, cy) in enumerate(centers()):
        if finger_trays[k] is None:
            continue
        for f in pocket_fingers(cx, cy, finger_trays[k]):
            worst = max(worst, f.distance(placed[k]))
    if worst > 0.01:
        ok = False
    print(f"{name}: {'OK' if ok else 'FAIL'} | max finger-tray gap {worst:.3f} mm | "
          f"min finger-finger gap {min_ff:.2f} mm")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args()
    print(f"plate {PLATE_X:.1f} x {PLATE_Y:.1f} mm, pocket pitch {PX:.2f} x {PY:.2f}")
    ok = check_design()
    if not a.check_only:
        os.makedirs(OUT, exist_ok=True)
    for name in NAMES:
        asm, h, tr, ft = build(name)
        ok &= check(name, h, tr, ft)
        if not a.check_only:
            out = os.path.join(OUT, name + ".step")
            asm.save(out, exportType="STEP", mode="default")
            print("  wrote", out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

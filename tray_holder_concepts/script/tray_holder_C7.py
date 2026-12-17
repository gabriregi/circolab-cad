#!/usr/bin/env python
"""
Circolab - C7 tray holder: self-centring rigid pivot arms, one-gesture hold-down frame.

Upper nozzles must sit on the tip centres -> the tray is CENTRED (opposed identical arms with
identical torsion springs), not pushed against fixed datums.  Lower wash is a spray.

  * 6 rigid arms per pocket (2 per long side, 1 per short side), torsion spring closes each one.
  * A release slider under the plate (stroke along -Y) opens all 48 arms through pins in
    cam slots.
  * A hold-down frame hinged at the back (4 narrow bars over the short-end rims, 16 sprung pads).
    Opening it drives the slider (over-centre at > 90 deg, so it stays open); closing it lets the
    arm springs close.  The operator never presses on a tray.

Frame (mm, Z up): X along the line, -Y = operator, plate top at Z = 0.
Schematic items (not detailed): torsion springs and their anchors, pad springs, frame latch,
open stop, frame height positions (here the bar height simply follows the tray height).

ALL ASSUMED DIMENSIONS ARE IN THE FIRST BLOCK - edit and re-run when real trays are measured.
Usage:  python tray_holder_C7.py [--check-only]
"""
import argparse
import math
import os
import sys

import cadquery as cq

from tray_holder_concepts import COLORS, HERE, box, comp, cyl

OUT = os.path.join(HERE, "vecchi", "C7")

# ============================================================== TO BE MEASURED
NOM_W, NOM_L = 85.48, 127.76      # footprint: short (X) x long (Y)
RANGE = 4.0                       # +- on each footprint dimension
H_NOM, H_MIN, H_MAX = 16.0, 16.0, 40.0    # tray height (without tips)
TIP_PITCH, TIP_OD = 9.0, 7.5      # 8 (X) x 12 (Y) tips
TIP_DROP = 60.0                   # how far the tips hang below the tray seat
LEDGE = 4.0                       # support ledge under the tray rim

# ============================================================== arms
PIVOT_CLR = 6.0                   # pivot line outside the MAX tray wall
BUMP_U, BUMP_Y, BUMP_R = 37.0, 6.0, 2.5   # nose position / radius
ARM_W, ARM_T, ARM_Z0 = 6.0, 5.0, 1.0
BOSS_D, PIVOT_D = 9.0, 4.0
TAIL, PIN_D = 10.0, 3.0
PRELOAD, OPEN_CLR = 1.0, 1.5
LONG_ROOT_Y = 55.0

# ============================================================== plate / slider / frame
PLATE_T, GAP_X, GAP_Y, MARGIN = 6.0, 28.0, 28.0, 34.0
CAS_GAP, CAS_T = 2.0, 3.0
STROKE, OVER = 8.0, 1.5           # slider stroke, extra over-centre travel
PAD_Y, PAD_D, PAD_PROUD, BAR_W, BAR_T = 58.0, 6.0, 10.0, 8.0, 5.0
OPEN_ANGLE = 110.0
CAM_E, CAM_R = STROKE + OVER, 3.0

MAX_W, MAX_L = NOM_W + RANGE, NOM_L + RANGE
MIN_W, MIN_L = NOM_W - RANGE, NOM_L - RANGE
TRAYS = {"MIN": (MIN_W, MIN_L, H_MIN), "NOM": (NOM_W, NOM_L, H_NOM), "MAX": (MAX_W, MAX_L, H_MAX)}
PX, PY = MAX_W + GAP_X, MAX_L + GAP_Y
PLATE_X = 3 * PX + MAX_W + 2 * MARGIN
PLATE_Y = PY + MAX_L + 2 * MARGIN
CAS_Z0 = -PLATE_T - CAS_GAP - CAS_T
CAS_X = PLATE_X - 40.0
CAS_Y0, CAS_Y1 = -(PLATE_Y / 2 - 20.5), PLATE_Y / 2 - 10.5
HINGE_Y = PLATE_Y / 2 + 18.0
LUG_X = (-120.0, 120.0)
D_OPEN = PIVOT_CLR - OPEN_CLR


def centers():
    return [((i - 1.5) * PX, (j - 0.5) * PY) for j in range(2) for i in range(4)]


# -------------------------------------------------------------- arm kinematics
def phi_for(d):
    """Arm angle (deg) putting the nose d mm inward of the pivot line."""
    a, delta = math.hypot(BUMP_U, BUMP_Y), math.atan2(BUMP_Y, BUMP_U)
    return math.degrees(math.asin((d - BUMP_R) / a) - delta)


def layout(cx, cy):
    """[(kind, origin, u, n)] - kind 'S' long side (straight lever), 'L' short side (bell crank)."""
    hx, hy = MAX_W / 2 + PIVOT_CLR, MAX_L / 2 + PIVOT_CLR
    out = [("S", (cx + sx * hx, cy + sy * LONG_ROOT_Y), (0, -sy), (-sx, 0))
           for sx in (-1, 1) for sy in (-1, 1)]
    out += [("L", (cx - sy * BUMP_U, cy + sy * hy), (sy, 0), (0, -sy)) for sy in (-1, 1)]
    return out


def wall_d(kind, tray):
    """Nose distance from the pivot line when it touches the tray wall."""
    if kind == "S":
        return MAX_W / 2 + PIVOT_CLR - tray[0] / 2
    return MAX_L / 2 + PIVOT_CLR - tray[1] / 2


def d_rest(kind):
    return wall_d(kind, TRAYS["MIN"]) + PRELOAD


def arm_phi(kind, tray, shift):
    """Arm angle for a given slider position (0 = released, STROKE = fully open)."""
    target = phi_for(wall_d(kind, tray))
    f = min(shift / STROKE, 1.0)
    limit = phi_for(d_rest(kind)) * (1 - f) + phi_for(D_OPEN) * f
    return min(target, limit)


def tail_local(kind, phi):
    a = math.radians((180.0 if kind == "S" else 270.0) + phi)
    return TAIL * math.cos(a), TAIL * math.sin(a)


def to_world(o, u, n, lx, ly):
    return o[0] + u[0] * lx + n[0] * ly, o[1] + u[1] * lx + n[1] * ly


def pin_xy(kind, o, u, n, phi):
    return to_world(o, u, n, *tail_local(kind, phi))


def place(shape, o, u, n):
    s = shape if u[0] * n[1] - u[1] * n[0] > 0 else shape.mirror("XZ")
    ang = math.degrees(math.atan2(u[1], u[0]))
    return s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ang).translate(cq.Vector(o[0], o[1], 0))


def arm_local(kind, phi):
    z, t = ARM_Z0, ARM_T
    body = box(BUMP_U, ARM_W, t, BUMP_U / 2, 0, z)
    tx, ty = tail_local(kind, 0.0)
    tail = box(TAIL, ARM_W, t, TAIL / 2, 0, z).rotate(
        cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), math.degrees(math.atan2(ty, tx)))
    body = body.fuse(cyl(BOSS_D, t, 0, 0, z), tail, cyl(ARM_W, t, tx, ty, z),
                     cyl(ARM_W, t, BUMP_U, 0, z), box(2 * BUMP_R, BUMP_Y, t, BUMP_U, BUMP_Y / 2, z),
                     cyl(2 * BUMP_R, t, BUMP_U, BUMP_Y, z))
    body = body.cut(cyl(PIVOT_D + 0.2, t, 0, 0, z))
    body = body.fuse(cyl(PIN_D, z + t - CAS_Z0, tx, ty, CAS_Z0))      # pressed drive pin
    return body.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), phi)


# -------------------------------------------------------------- slots
def _hull(pts):
    pts = sorted(set((round(x, 5), round(y, 5)) for x, y in pts))

    def half(seq):
        out = []
        for p in seq:
            while len(out) > 1 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                    - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]

    return half(pts) + half(pts[::-1])


def slot(points, r, z0, h):
    """Cutters for a slot = convex outline of circles of radius r on the given points."""
    pts = _hull(points)
    s = [cyl(2 * r, h, x, y, z0) for x, y in pts]
    for i, (x0, y0) in enumerate(pts):
        x1, y1 = pts[(i + 1) % len(pts)]
        d = math.hypot(x1 - x0, y1 - y0)
        if d > 1e-4:
            s.append(box(d, 2 * r, h, d / 2, 0, z0).rotate(
                cq.Vector(0, 0, 0), cq.Vector(0, 0, 1),
                math.degrees(math.atan2(y1 - y0, x1 - x0))).translate(cq.Vector(x0, y0, 0)))
    if len(pts) > 2:
        s.append(cq.Workplane("XY").polyline(pts).close().extrude(h).translate((0, 0, z0)).val())
    return s


def _cyl_x(d, length, cx, cy, cz):
    return cq.Workplane("YZ").circle(d / 2).extrude(length).translate((cx - length / 2, cy, cz)).val()


# -------------------------------------------------------------- fixed base
GUIDE_XY = [(sx * PX, sy * (PY / 2 + 70.0)) for sx in (-1, 1) for sy in (-1, 1)]


def base_parts(px):
    plate = box(PLATE_X, PLATE_Y, PLATE_T, 0, 0, -PLATE_T)
    cuts = [box(MIN_W - 2 * LEDGE, MIN_L - 2 * LEDGE, PLATE_T, cx, cy, -PLATE_T) for cx, cy in centers()]
    screws = []
    for cx, cy in centers():
        for kind, o, u, n in layout(cx, cy):
            cuts.append(cyl(PIVOT_D, PLATE_T, o[0], o[1], -PLATE_T))
            angles = (phi_for(D_OPEN), 0.0, phi_for(d_rest(kind)))
            cuts += slot([pin_xy(kind, o, u, n, p) for p in angles], PIN_D / 2 + 0.25, -PLATE_T, PLATE_T)
            screws.append(cyl(PIVOT_D, PLATE_T + ARM_Z0 + ARM_T + 3, o[0], o[1], -PLATE_T).fuse(
                cyl(7.0, 2.0, o[0], o[1], ARM_Z0 + ARM_T + 3)))
    cuts += [cyl(5.0, PLATE_T, x, y, -PLATE_T) for x, y in GUIDE_XY]
    plate = plate.cut(*cuts)

    runners = []
    for s in (-1, 1):
        r = box(PLATE_X, 10, 16, 0, s * (PLATE_Y / 2 - 5), -PLATE_T - 16)
        if s > 0:
            r = r.cut(*[box(17, 10, CAS_T + 1, x, PLATE_Y / 2 - 5, CAS_Z0 - 0.5) for x in LUG_X])
        runners.append(r)
    bush = [cyl(14, 10, s * (PLATE_X / 2 - 8), -s * (PLATE_Y / 2 - 45), -PLATE_T - 10) for s in (-1, 1)]
    handles = []
    for s in (-1, 1):
        handles += [box(24, 8, 6, s * (PLATE_X / 2 + 12), y, -PLATE_T) for y in (-45, 45)]
        handles.append(box(8, 98, 6, s * (PLATE_X / 2 + 20), 0, -PLATE_T))
    guides = []
    for x, y in GUIDE_XY:
        spacer = cyl(9.0, CAS_GAP, x, y, -PLATE_T - CAS_GAP)
        guides.append(cyl(5.0, PLATE_T - CAS_Z0, x, y, CAS_Z0).fuse(
            cyl(9.0, 1.5, x, y, CAS_Z0 - 1.5), spacer))
    lugs = []
    for s in (-1, 1):
        x = s * (PLATE_X / 2 - 3.2)
        lug = box(6, HINGE_Y - PLATE_Y / 2 + 6, 8, x, (HINGE_Y + 6 + PLATE_Y / 2) / 2, -PLATE_T)
        lugs.append(lug.cut(_cyl_x(6.2, 10, x, HINGE_Y, 0)))
    return [(f"{px}_base_plate", plate, "316L"),
            (f"{px}_side_runners_x2", comp(runners), "316L"),
            (f"{px}_index_bushings_x2", comp(bush), "PEEK"),
            (f"{px}_end_handles_x2", comp(handles), "316L"),
            (f"{px}_pivot_screws_x48", comp(screws), "316L"),
            (f"{px}_slider_guides_x4", comp(guides), "PEEK"),
            (f"{px}_hinge_lugs_x2", comp(lugs), "316L")]


# -------------------------------------------------------------- release slider
def slider_released():
    s = box(CAS_X, CAS_Y1 - CAS_Y0, CAS_T, 0, (CAS_Y0 + CAS_Y1) / 2, CAS_Z0)
    wy = MIN_L - 2 * LEDGE
    cuts = [box(MIN_W - 2 * LEDGE, wy + CAM_E, CAS_T, cx, cy + CAM_E / 2, CAS_Z0) for cx, cy in centers()]
    for cx, cy in centers():
        for kind, o, u, n in layout(cx, cy):
            rest = pin_xy(kind, o, u, n, phi_for(d_rest(kind)))
            mid = pin_xy(kind, o, u, n, 0.0)
            opn = pin_xy(kind, o, u, n, phi_for(D_OPEN))
            cuts += slot([rest, mid, (opn[0], opn[1] + STROKE), (opn[0], opn[1] + CAM_E), opn],
                         PIN_D / 2 + 0.25, CAS_Z0, CAS_T)
    for x, y in GUIDE_XY:
        cuts += slot([(x, y), (x, y + CAM_E)], 2.6, CAS_Z0, CAS_T)
    s = s.cut(*cuts)
    face = HINGE_Y - CAM_R
    for x in LUG_X:                                    # tongue + upturned lug driven by the frame cam
        s = s.fuse(box(16, face - CAS_Y1, CAS_T, x, (face + CAS_Y1) / 2, CAS_Z0),
                   box(16, 3, 3 - CAS_Z0, x, face - 1.5, CAS_Z0))
    return s


# -------------------------------------------------------------- hold-down frame
def frame_closed(tray_h):
    zb = tray_h + PAD_PROUD                            # underside of the bars
    pads_xy = [(cx, cy + s * PAD_Y) for cx, cy in centers() for s in (-1, 1)]
    ys = sorted({y for _, y in pads_xy})
    xs = PLATE_X / 2 + 0.5                             # side plates just outside the base plate
    bars = [box(2 * xs, BAR_W, BAR_T, 0, y, zb).cut(
        *[cyl(4.2, BAR_T, x, yy, zb) for x, yy in pads_xy if yy == y]) for y in ys]
    sides = []
    for s in (-1, 1):
        side = box(3, HINGE_Y - ys[0] + 10, BAR_T, s * (xs + 1.5), (HINGE_Y + ys[0]) / 2, zb)
        sides.append(side.fuse(box(3, 10, zb + BAR_T + 5, s * (xs + 1.5), HINGE_Y, -5)))
    shaft = _cyl_x(6.0, 2 * xs + 4, 0, HINGE_Y, 0)
    for x in LUG_X:                                    # eccentric cam pin carried by two cheeks
        shaft = shaft.fuse(_cyl_x(2 * CAM_R, 22, x, HINGE_Y, -CAM_E),
                           *[box(3, 2 * CAM_R, CAM_E, x + k * 9.5, HINGE_Y, -CAM_E) for k in (-1, 1)])
    frame = sides[0].fuse(sides[1], shaft, *bars)
    pads = [cyl(PAD_D, 4.0, x, y, tray_h).fuse(cyl(4.0, zb + BAR_T - tray_h - 4.0, x, y, tray_h + 4.0),
                                              cyl(7.0, 2.0, x, y, zb + BAR_T)) for x, y in pads_xy]
    return frame, comp(pads)


def swing(shape, angle):
    return shape.rotate(cq.Vector(0, HINGE_Y, 0), cq.Vector(1, HINGE_Y, 0), -angle)


def slider_shift(angle):
    return CAM_E * math.sin(math.radians(angle))


# -------------------------------------------------------------- trays / states
def tray_shape(w, l, h):
    deck_t, wall = 2.0, 1.5
    skirt = (cq.Workplane("XY").rect(w, l).extrude(h - deck_t)
             .cut(cq.Workplane("XY").rect(w - 2 * wall, l - 2 * wall).extrude(h - deck_t)))
    holes = [((c - 3.5) * TIP_PITCH, (r - 5.5) * TIP_PITCH) for c in range(8) for r in range(12)]
    deck = (cq.Workplane("XY").rect(w, l).extrude(deck_t).faces(">Z").workplane()
            .pushPoints(holes).hole(5.5).translate((0, 0, h - deck_t)))
    return skirt.union(deck).val()


# name -> (prefix, tray size, frame angle)
STATES = {"C7_CLOSED_NOM": ("C7NO", "NOM", 0.0),
          "C7_CLOSED_MIN": ("C7MI", "MIN", 0.0),
          "C7_CLOSED_MAX": ("C7MA", "MAX", 0.0),
          "C7_OPEN_LOADING": ("C7OP", "MAX", OPEN_ANGLE)}

_CACHE = {}


def cached(key, fn):
    if key not in _CACHE:
        _CACHE[key] = fn()
    return _CACHE[key]


def holder_parts(px, tray, angle):
    shift = slider_shift(angle)
    base = cached("base", lambda: base_parts("X"))
    parts = [(px + n[1:], s, m) for n, s, m in base]
    arms = [place(arm_local(k, arm_phi(k, tray, shift)), o, u, n)
            for cx, cy in centers() for k, o, u, n in layout(cx, cy)]
    springs = [cyl(8, 3, o[0], o[1], ARM_Z0 + ARM_T).cut(cyl(4.5, 3, o[0], o[1], ARM_Z0 + ARM_T))
               for cx, cy in centers() for _, o, _, _ in layout(cx, cy)]
    frame, pads = cached(("frame", tray[2]), lambda: frame_closed(tray[2]))
    sl = cached("slider", slider_released).translate(cq.Vector(0, -shift, 0))
    parts += [(f"{px}_arms_x48", comp(arms), "PEEK"),
              (f"{px}_torsion_springs_x48", comp(springs), "Hastelloy"),
              (f"{px}_release_slider", sl, "316L"),
              (f"{px}_holddown_frame", swing(frame, angle), "316L"),
              (f"{px}_sprung_pads_x16", swing(pads, angle), "PEEK")]
    return parts, arms


def trays_for(tray):
    t = tray_shape(*tray)
    return t, [t.translate(cq.Vector(cx, cy, 0)) for cx, cy in centers()]


# -------------------------------------------------------------- checks
def overlap(a, b):
    return a.intersect(b).Volume()


def check(name, parts, trays, arms):
    angle = STATES[name][2]
    ok = True
    tray_c = comp(trays)
    for pname, shape, _ in parts:
        v = overlap(shape, tray_c)
        if v > 1e-2:
            print(f"  INTERFERENCE tray x {pname}: {v:.3f} mm3"); ok = False
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            v = overlap(parts[i][1], parts[j][1])
            if v > 1e-2:
                print(f"  INTERFERENCE {parts[i][0]} x {parts[j][0]}: {v:.3f} mm3"); ok = False
    w, d = TIP_PITCH * 7 + TIP_OD, TIP_PITCH * 11 + TIP_OD
    tips = comp([box(w, d, TIP_DROP, cx, cy, -TIP_DROP) for cx, cy in centers()])
    for pname, shape, _ in parts:
        v = overlap(shape, tips)
        if v > 1e-2:
            print(f"  TIP ZONE blocked by {pname}: {v:.3f} mm3"); ok = False
    gaps = [a.distance(trays[k // 6]) for k, a in enumerate(arms)]
    if angle == 0.0:
        ok &= max(gaps) < 0.02
        info = f"max arm-tray gap {max(gaps):.3f} mm"
    else:
        ok &= min(gaps) > 0.8
        info = f"loading clearance {min(gaps):.2f} mm per side"
    print(f"{name}: {'OK' if ok else 'FAIL'} | {info} | slider {slider_shift(angle):.2f} mm", flush=True)
    return ok


def check_motion():
    """Intermediate frame angles: slider part-stroke with trays seated, frame swinging past them."""
    ok = True
    for size, tray in TRAYS.items():
        trays = comp(trays_for(tray)[1])
        for angle in (3.0, 10.0, 30.0, 57.0, 90.0):
            parts, _ = holder_parts("M", tray, angle)
            p = {n: s for n, s, _ in parts}
            pairs = [("M_arms_x48", "M_release_slider"), ("M_arms_x48", "M_base_plate"),
                     ("M_holddown_frame", "M_release_slider"), ("M_holddown_frame", "M_base_plate"),
                     ("M_holddown_frame", "M_side_runners_x2"), ("M_holddown_frame", "M_hinge_lugs_x2"),
                     ("M_release_slider", "M_base_plate"), ("M_release_slider", "M_side_runners_x2"),
                     ("M_release_slider", "M_slider_guides_x4")]
            hits = [(a, b, overlap(p[a], p[b])) for a, b in pairs]
            hits += [(a, "trays", overlap(p[a], trays)) for a in ("M_holddown_frame", "M_sprung_pads_x16")]
            for a, b, v in hits:
                if v > 1e-2:
                    print(f"  MOTION {size} at {angle:.0f} deg: {a} x {b} {v:.2f} mm3"); ok = False
    print(f"motion check: {'OK' if ok else 'FAIL'}")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args()
    print(f"plate {PLATE_X:.1f} x {PLATE_Y:.1f} mm, pitch {PX:.2f} x {PY:.2f}", flush=True)
    ok = True
    if not a.check_only:
        os.makedirs(OUT, exist_ok=True)
    for name, (px, size, angle) in STATES.items():
        parts, arms = holder_parts(px, TRAYS[size], angle)
        t, trays = trays_for(TRAYS[size])
        ok &= check(name, parts, trays, arms)
        if not a.check_only:
            asm = cq.Assembly(name=name)
            h, tr = cq.Assembly(name=f"{px}_HOLDER"), cq.Assembly(name=f"{px}_TRAYS_x8")
            for pname, shape, mat in parts:
                h.add(shape, name=pname, color=cq.Color(*COLORS[mat]))
            for k, (cx, cy) in enumerate(centers(), 1):
                tr.add(t, name=f"{px}_tray_{k}", loc=cq.Location((cx, cy, 0)), color=cq.Color(*COLORS["tray"]))
            asm.add(h)
            asm.add(tr)
            asm.save(os.path.join(OUT, name + ".step"), exportType="STEP", mode="default")
    ok &= check_motion()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

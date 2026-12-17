#!/usr/bin/env python
"""
Circolab tray holder concepts - working demo assemblies (holder + 8 trays) in two states:

  Cn_DEMO_LOADING : tray 1 hovers 30 mm above its pocket with its clamp OPEN
                    (C1/C4: plungers/fingers of pocket 1 at free length, trays 2-8 clamped;
                     C2: pocket-1 hooks swung 90 deg out, trays 2-8 clamped;
                     C3: lever open -> both bars retracted 2 mm, all trays loose)
  Cn_DEMO_CLAMPED : all 8 trays clamped - pushed against their datums, clamps in contact.

Geometry/frames as in tray_holder_concepts.py (mm, Z up, X along line, plate top at Z = 0).
C3 here uses the corrected gang drive: two vertical eccentric shafts at the -X ends of the
slider bars (eccentricity 1 mm -> 2 mm bar stroke), parallel cranks + tie rod, one lever.

Usage:  python tray_holder_demo.py [--check-only]
"""
import argparse
import math
import os
import sys

import cadquery as cq

import tray_holder_concepts as T
from tray_holder_concepts import (CLR, GAP, MARGIN, PLATE_X, T_H, TL, box, centers,
                                  comp, cyl, cyl_x, cyl_y, pin, pocket_edges)

HOVER = 30.0
FINGER_PRELOAD = 0.5


def rot(shape, axis_pt, axis_dir, deg):
    p = cq.Vector(*axis_pt)
    return shape.rotate(p, p + cq.Vector(*axis_dir), deg)


def solve_tilt(d_out, h, travel):
    """Tilt angle (rad) about the blade's outer base edge that moves the bump centre
    (d_out inboard of the edge, h high) by +travel outward:  -d cos a + h sin a = -d + travel."""
    lo, hi = 0.0, 0.3
    for _ in range(60):
        a = (lo + hi) / 2
        if -d_out * math.cos(a) + h * math.sin(a) < -d_out + travel:
            lo = a
        else:
            hi = a
    return (lo + hi) / 2


# ----------------------------------------------------------------------------- tray placement
def tray_pos(concept, k, state):
    """k = 0..7 -> (x, y, z) of tray k."""
    cx, cy = centers()[k]
    if state == "LOADING" and k == 0:
        return cx, cy, HOVER
    if concept == "C3":
        if state == "LOADING":
            return cx, cy, 0.0
        return cx, cy - math.copysign(CLR, cy), 0.0          # pushed onto the centre rail
    return cx - CLR, cy - CLR, 0.0                           # pushed onto the -X / -Y datums


def clamped(concept, k, state):
    if concept == "C3":
        return state == "CLAMPED"
    return not (state == "LOADING" and k == 0)


# ----------------------------------------------------------------------------- C1
def c1(px, state):
    parts = T.base_parts(px)
    pins, housings, noses = [], [], []
    for k, (cx, cy) in enumerate(centers()):
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        pins += [pin(x0 - 3, cy - 40), pin(x0 - 3, cy + 40), pin(cx - 20, y0 - 3)]
        L = 2.0 if clamped("C1", k, state) else 2.5           # free length: 0.5 mm into the pocket
        for y in (cy - 25, cy + 25):
            housings.append(box(10, 10, 10, x1 + 6, y, 0))
            noses.append(cyl_x(4, L, x1 + 1 - L / 2, y, 5))
        housings.append(box(10, 10, 10, cx + 20, y1 + 6, 0))
        noses.append(cyl_y(4, L, cx + 20, y1 + 1 - L / 2, 5))
    return parts + [(f"{px}_datum_pins_x24", comp(pins), "316L"),
                    (f"{px}_plunger_housings_x24", comp(housings), "PEEK"),
                    (f"{px}_plunger_noses_x24", comp(noses), "316L")]


# ----------------------------------------------------------------------------- C2
def c2(px, state):
    parts = T.base_parts(px)
    pins, posts, arms, knobs = [], [], [], []
    for k, (cx, cy) in enumerate(centers()):
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        pins += [pin(x0 - 3, cy - 40), pin(x0 - 3, cy + 40), pin(cx - 20, y0 - 3)]
        on = clamped("C2", k, state)
        for x, s in ((x0, -1), (x1, 1)):
            for y in (cy - 20, cy + 20):
                pxx = x + s * 5
                posts.append(cyl(7, T_H, pxx, y, 0))
                if on:                                          # arm over the deck edge
                    arms.append(box(13, 7, 3, pxx - s * 3, y, T_H))      # presses on the deck
                else:                                           # swung 90 deg, pointing away along Y
                    sy = 1 if y > cy else -1
                    arms.append(box(7, 13, 3, pxx, y + sy * 3, T_H))
                knobs.append(cyl(9, 5, pxx, y, T_H + 3))
    return parts + [(f"{px}_datum_pins_x24", comp(pins), "316L"),
                    (f"{px}_hook_posts_x32", comp(posts), "316L"),
                    (f"{px}_hook_arms_x32", comp(arms), "PEEK"),
                    (f"{px}_hook_knobs_x32", comp(knobs), "PEEK")]


# ----------------------------------------------------------------------------- C3
def c3(px, state):
    parts = T.base_parts(px)
    on = state == "CLAMPED"
    x_in = -(PLATE_X / 2 - MARGIN)                 # -X end of the slider bars
    xe = x_in - 10                                 # eccentric shaft axis X
    rail = box(PLATE_X - 2 * MARGIN, GAP - 2 * CLR, 6, 0, 0, 0)
    pins, bars, pads, guides, shafts = [], [], [], [], []
    for cx, cy in centers():
        x0, x1, _, _ = pocket_edges(cx, cy)
        pins += [pin(x0 - 3, cy, d=5), pin(x1 + 3, cy, d=5)]
    theta = -90.0 if on else 90.0                  # crank angle from +X (deg)
    t = math.radians(theta)
    pin_pts = []
    for cy in sorted({cy for _, cy in centers()}):
        s = 1 if cy > 0 else -1
        yb_c = cy + s * (TL / 2 + CLR + 6)         # bar centre when clamped
        yb = yb_c if on else yb_c + s * 2.0
        bar = box(PLATE_X - 2 * MARGIN, 8, 8, 0, yb, 0)
        yt = yb + s * 4.0                          # tab/eccentric centre, offset outward clear of the trays
        tab = (cq.Workplane("XY").box(24, 20, 8, centered=(True, True, False)).translate((xe, yt, 0))
               .cut(cq.Workplane("XY").box(16.4, 16, 8, centered=(True, True, False)).translate((xe, yt, 0)))
               .val())
        bars.append(bar.fuse(tab))
        for cx, ccy in centers():
            if ccy == cy:
                for dx in (-22, 22):
                    pads.append(box(10, 3, 6, cx + dx, yb - s * 5.5, 1))
        for gx in (-1, 1):
            guides.append(box(12, 4, 10, gx * (PLATE_X / 2 - MARGIN - 30), yb_c + s * 8, 0))
        ya = yb_c + s * 5.0                         # shaft axis; disc centre = tab centre (e = 1 mm)
        body = cyl(8, 18, xe, ya, 0).fuse(cyl(16, 6, xe, yt, 1))
        crank = (cq.Workplane("XY").box(28, 8, 4, centered=(True, True, False))
                 .translate((10, 0, 14)).rotate((0, 0, 0), (0, 0, 1), theta).translate((xe, ya, 0)).val())
        cpx, cpy = xe + 20 * math.cos(t), ya + 20 * math.sin(t)
        body = body.fuse(crank).fuse(cyl(6, 10, cpx, cpy, 18))
        if s < 0:                                   # front crank continues into the lever (under the tie rod)
            lv = (cq.Workplane("XY").box(64, 8, 4, centered=(True, True, False))
                  .translate((32, 0, 14)).rotate((0, 0, 0), (0, 0, 1), theta)
                  .translate((xe, ya, 0)).val())
            body = body.fuse(lv).fuse(cyl(12, 8, xe + 58 * math.cos(t), ya + 58 * math.sin(t), 18))
        shafts.append(body)
        pin_pts.append((cpx, cpy))
    (ax, ay), (bx, by) = sorted(pin_pts, key=lambda p: p[1])
    tie = box(8, by - ay + 8, 4, ax, (ay + by) / 2, 28)
    return parts + [(f"{px}_center_datum_rail", rail, "316L"),
                    (f"{px}_x_locating_pins_x16", comp(pins), "316L"),
                    (f"{px}_slider_bars_x2", comp(bars), "316L"),
                    (f"{px}_push_pads_x16", comp(pads), "PEEK"),
                    (f"{px}_bar_guides_x4", comp(guides), "PEEK"),
                    (f"{px}_eccentric_shaft_front_lever", shafts[0], "316L"),
                    (f"{px}_eccentric_shaft_back", shafts[1], "316L"),
                    (f"{px}_tie_rod", tie, "316L")]


# ----------------------------------------------------------------------------- C4
def c4(px, state):
    parts = T.base_parts(px)
    a = math.degrees(solve_tilt(3.0, 10.0, FINGER_PRELOAD))
    bosses, fingers = [], []
    for k, (cx, cy) in enumerate(centers()):
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        bosses += [box(4, 12, 10, x0 - 2, cy - 40), box(4, 12, 10, x0 - 2, cy + 40),
                   box(12, 4, 10, cx - 20, y0 - 2)]
        on = clamped("C4", k, state)
        for y in (cy - 25, cy + 25):              # blade on +X side, bump 0.5 mm into the pocket at rest
            f = box(2, 10, 14, x1 + 2.5, y, 0).fuse(cyl_y(4, 10, x1 + 0.5, y, 10))
            fingers.append(rot(f, (x1 + 3.5, 0, 0), (0, 1, 0), a) if on else f)
        f = box(10, 2, 14, cx + 20, y1 + 2.5, 0).fuse(cyl_x(4, 10, cx + 20, y1 + 0.5, 10))
        fingers.append(rot(f, (0, y1 + 3.5, 0), (1, 0, 0), -a) if on else f)
    return parts + [(f"{px}_datum_bosses_x24", comp(bosses), "PEEK"),
                    (f"{px}_flex_fingers_x24", comp(fingers), "PEEK")]


BUILDERS = {"C1": c1, "C2": c2, "C3": c3, "C4": c4}
STATES = ("LOADING", "CLAMPED")


def build(concept, state):
    name = f"{concept}_DEMO_{state}"
    px = f"{concept}{state[0]}"                    # C1L_ / C1C_ -> unique NX part names
    asm = cq.Assembly(name=name)
    holder = cq.Assembly(name=f"{px}_HOLDER")
    for pname, shape, mat in BUILDERS[concept](px, state):
        holder.add(shape, name=pname, color=cq.Color(*T.COLORS[mat]))
    trays = cq.Assembly(name=f"{px}_TRAYS_x8")
    t = T.tray_shape()
    for k in range(8):
        trays.add(t, name=f"{px}_tray_{k + 1}", loc=cq.Location(tray_pos(concept, k, state)),
                  color=cq.Color(*T.COLORS["tray"]))
    asm.add(holder)
    asm.add(trays)
    return name, asm, holder, trays


def check(concept, state, name, holder, trays):
    """No penetration (tray x holder, holder x holder); clamped trays must touch datum + clamp."""
    ok = True
    placed = [c.obj.moved(c.loc) for c in trays.children]
    tray_c = cq.Compound.makeCompound(placed)
    hp = holder.children
    for c in hp:
        v = c.obj.intersect(tray_c).Volume()
        if v > 1e-3:
            print(f"  INTERFERENCE tray x {c.name}: {v:.4f} mm3"); ok = False
    for i in range(len(hp)):
        for j in range(i + 1, len(hp)):
            v = hp[i].obj.intersect(hp[j].obj).Volume()
            if v > 1e-3:
                print(f"  INTERFERENCE {hp[i].name} x {hp[j].name}: {v:.4f} mm3"); ok = False
    roles = {"C1": ("datum_pins", "plunger_noses"), "C2": ("datum_pins", "hook_arms"),
             "C3": ("center_datum_rail", "push_pads"), "C4": ("datum_bosses", "flex_fingers")}[concept]
    by = {c.name.split("_", 1)[1]: c.obj for c in hp}
    rep = []
    for k, tr in enumerate(placed):
        d = [tr.distance(next(v for n, v in by.items() if n.startswith(r))) for r in roles]
        want = clamped(concept, k, state)
        touch = all(x < 0.01 for x in d)
        if want and not touch:
            ok = False
        rep.append(f"t{k + 1}:{'/'.join(f'{x:.2f}' for x in d)}")
    print(f"{name}: {'OK' if ok else 'FAIL'}  gap datum/clamp [mm] " + " ".join(rep))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args()
    ok = True
    for concept in BUILDERS:
        for state in STATES:
            name, asm, holder, trays = build(concept, state)
            ok &= check(concept, state, name, holder, trays)
            if not a.check_only:
                out = os.path.join(T.HERE, "vecchi", name[:2], name + ".step")
                asm.save(out, exportType="STEP", mode="default")
                print("  wrote", out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

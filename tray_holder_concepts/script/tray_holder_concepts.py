#!/usr/bin/env python
"""
Circolab - tray holder design concepts (8 x SBS 96-tip trays per box, 4 x 2 grid, layout "B").

Frame (mm, Z up):  X = along the line, Y = depth (-Y = operator/front), Z = up.
Holder plate top face at Z = 0.  Trays rotated 90 deg: tray long side (127.76) along Y,
short side (85.48) along X -> 4 trays along X, 2 along Y.

Concepts (one STEP assembly each, part names prefixed Cn_ so NX never renames them):
  C1  Datum pins + spring plungers   (3-2-1: 3 fixed pins, 2+1 ball/spring plungers)
  C2  Datum pins + swing hook clamps (hooks over the tray deck edge stop lift-off)
  C3  Gang cam-bar clamp             (front/back slider bars, one lever opens all 8)
  C4  Compliant flexure fingers      (PEEK plate, fingers machined in, no moving parts)

Every concept shares the same base: open-grid plate (one drain window per pocket, 4 mm
ledge under the tray skirt), two side runners for the roller rails, two station index
bushings, two end handles.  The 8 trays are simplified SBS dummies (skirt shell + deck
with 96 holes) for context only.

Usage:  python tray_holder_concepts.py [--check-only]
Writes C1_..C4_*.step next to this file.
"""
import argparse
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ----------------------------------------------------------------------------- tray (SBS / ANSI)
TL, TW = 127.76, 85.48          # tray footprint: long (Y) x short (X)
T_SKIRT_H, T_WALL = 14.0, 1.5   # skirt height, wall thickness
T_DECK = 2.0                    # deck thickness on top of skirt
T_H = T_SKIRT_H + T_DECK
PITCH = 9.0                     # SBS well pitch, 12 x 8
HOLE_D = 5.5

# ----------------------------------------------------------------------------- holder grid
NX_, NY_ = 4, 2
CLR = 0.5                       # pocket clearance per side
GAP = 16.0                      # tray-to-tray gap (room for pins / plungers)
MARGIN = 16.0                   # outer margin tray -> plate edge
PLATE_T = 8.0
LEDGE = 4.0                     # skirt support ledge width
PX = TW + GAP                   # pocket pitch X
PY = TL + GAP                   # pocket pitch Y
PLATE_X = NX_ * TW + (NX_ - 1) * GAP + 2 * MARGIN
PLATE_Y = NY_ * TL + (NY_ - 1) * GAP + 2 * MARGIN


def centers():
    return [((i - (NX_ - 1) / 2) * PX, (j - (NY_ - 1) / 2) * PY) for j in range(NY_) for i in range(NX_)]


def box(dx, dy, dz, cx=0.0, cy=0.0, z0=0.0):
    return cq.Workplane("XY").box(dx, dy, dz, centered=(True, True, False)).translate((cx, cy, z0)).val()


def cyl(d, h, cx=0.0, cy=0.0, z0=0.0):
    return cq.Workplane("XY").circle(d / 2).extrude(h).translate((cx, cy, z0)).val()


def cyl_x(d, L, cx, cy, cz):
    """Cylinder along X, centred on (cx, cy, cz)."""
    return cq.Workplane("YZ").circle(d / 2).extrude(L).translate((cx - L / 2, cy, cz)).val()


def cyl_y(d, L, cx, cy, cz):
    """Cylinder along Y, centred on (cx, cy, cz)."""
    return cq.Workplane("XZ").circle(d / 2).extrude(L).translate((cx, cy + L / 2, cz)).val()


def comp(shapes):
    return cq.Compound.makeCompound(shapes)


def pin(cx, cy, d=6.0, h=12.0):
    """Datum pin with lead-in chamfer on top."""
    p = cq.Workplane("XY").circle(d / 2).extrude(h).faces(">Z").edges().chamfer(1.2)
    return p.translate((cx, cy, 0)).val()


# ----------------------------------------------------------------------------- tray dummy
def tray_shape():
    skirt = (cq.Workplane("XY").rect(TW, TL).extrude(T_SKIRT_H)
             .cut(cq.Workplane("XY").rect(TW - 2 * T_WALL, TL - 2 * T_WALL).extrude(T_SKIRT_H)))
    holes = [((c - 3.5) * PITCH, (r - 5.5) * PITCH) for c in range(8) for r in range(12)]
    deck = (cq.Workplane("XY").rect(TW, TL).extrude(T_DECK)
            .faces(">Z").workplane().pushPoints(holes).hole(HOLE_D)
            .translate((0, 0, T_SKIRT_H)))
    return skirt.union(deck).val()


# ----------------------------------------------------------------------------- shared base
def base_parts(px):
    plate = (cq.Workplane("XY").rect(PLATE_X, PLATE_Y).extrude(PLATE_T).translate((0, 0, -PLATE_T))
             .faces(">Z").workplane().pushPoints(centers())
             .rect(TW - 2 * LEDGE, TL - 2 * LEDGE).cutThruAll())
    runners = comp([box(PLATE_X, 10, 12, 0, s * (PLATE_Y / 2 - 5), -PLATE_T - 12) for s in (-1, 1)])
    bush = comp([cyl(14, 10, s * (PLATE_X / 2 - 8), -s * (PLATE_Y / 2 - 30), -PLATE_T - 10) for s in (-1, 1)])
    handles = []
    for s in (-1, 1):
        handles += [box(24, 8, 8, s * (PLATE_X / 2 + 12), y, -PLATE_T) for y in (-45, 45)]
        handles.append(box(8, 98, 8, s * (PLATE_X / 2 + 20), 0, -PLATE_T))
    return [(f"{px}_base_plate", plate.val(), "316L"),
            (f"{px}_side_runners_x2", runners, "316L"),
            (f"{px}_index_bushings_x2", bush, "PEEK"),
            (f"{px}_end_handles_x2", comp(handles), "316L")]


def pocket_edges(cx, cy):
    """Tray wall planes of one pocket (tray centred, clearance included)."""
    hx, hy = TW / 2 + CLR, TL / 2 + CLR
    return cx - hx, cx + hx, cy - hy, cy + hy


# ----------------------------------------------------------------------------- C1
def concept1():
    px = "C1"
    parts = base_parts(px)
    pins, housings, noses = [], [], []
    for cx, cy in centers():
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        # 3-2-1: two datum pins on -X long side, one on -Y short side
        pins += [pin(x0 - 3, cy - 40), pin(x0 - 3, cy + 40), pin(cx - 20, y0 - 3)]
        # two plungers on +X long side, one on +Y short side (spring-loaded ball nose)
        for y in (cy - 25, cy + 25):
            housings.append(box(10, 10, 10, x1 + 6, y, 0))
            noses.append(cyl_x(4, 1.5, x1 + 0.25, y, 5))       # nose spans housing -> tray wall
        housings.append(box(10, 10, 10, cx + 20, y1 + 6, 0))
        noses.append(cyl_y(4, 1.5, cx + 20, y1 + 0.25, 5))
    return parts + [(f"{px}_datum_pins_x24", comp(pins), "316L"),
                    (f"{px}_plunger_housings_x24", comp(housings), "PEEK"),
                    (f"{px}_plunger_noses_x24", comp(noses), "316L")]


# ----------------------------------------------------------------------------- C2
def concept2():
    px = "C2"
    parts = base_parts(px)
    pins, posts, arms, knobs = [], [], [], []
    for cx, cy in centers():
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        pins += [pin(x0 - 3, cy - 40), pin(x0 - 3, cy + 40), pin(cx - 20, y0 - 3)]
        # 4 swing hook clamps beside the long sides; arm swings over the deck edge (~3.5 mm overlap)
        for x, s in ((x0, -1), (x1, 1)):
            for y in (cy - 20, cy + 20):
                pxx = x + s * 5
                posts.append(cyl(7, T_H + 0.3, pxx, y, 0))
                arms.append(box(13, 7, 3, pxx - s * 3, y, T_H + 0.3))
                knobs.append(cyl(9, 5, pxx, y, T_H + 3.3))
    return parts + [(f"{px}_datum_pins_x24", comp(pins), "316L"),
                    (f"{px}_hook_posts_x32", comp(posts), "316L"),
                    (f"{px}_hook_arms_x32", comp(arms), "PEEK"),
                    (f"{px}_hook_knobs_x32", comp(knobs), "PEEK")]


# ----------------------------------------------------------------------------- C3
def bar_y(cy):
    s = 1 if cy > 0 else -1
    return s, cy + s * (TL / 2 + CLR + 6)        # slider bar centre line, outside the row


def concept3():
    px = "C3"
    parts = base_parts(px)
    ys = sorted({cy for _, cy in centers()})
    rail = box(PLATE_X - 2 * MARGIN, GAP - 2 * CLR - 0.2, 6, 0, 0, 0)   # fixed centre datum rail
    pins = []
    for cx, cy in centers():
        x0, x1, _, _ = pocket_edges(cx, cy)
        pins += [pin(x0 - 3, cy, d=5), pin(x1 + 3, cy, d=5)]              # X location pins
    bars, pads, guides, springs = [], [], [], []
    for cy in ys:
        s, yb = bar_y(cy)
        bars.append(box(PLATE_X - 2 * MARGIN, 8, 8, 0, yb, 0))
        x_in, x_cam = -(PLATE_X / 2 - MARGIN), -(PLATE_X / 2 + 6) + 9.2   # tab runs out to the cam
        bars.append(box(x_in - x_cam, 8, 8, (x_in + x_cam) / 2, yb, 0))
        for cx, ccy in centers():
            if ccy == cy:
                for dx in (-22, 22):
                    pads.append(box(10, 1.5, 6, cx + dx, yb - s * 4.75, 1))   # touches tray wall
        for gx in (-1, 1):
            gxx = gx * (PLATE_X / 2 - MARGIN - 8)
            guides.append(box(12, 4, 10, gxx, yb + s * 6, 0))
            springs.append(cyl_y(5, 4, gxx + gx * 10, yb + s * 6, 5))
    xs = -(PLATE_X / 2 + 6)
    cam_shaft = cyl_y(10, PLATE_Y + 10, xs, 0, 6)
    cams = comp([cq.Workplane("XZ").ellipse(9, 6).extrude(8).translate((xs, bar_y(cy)[1] + 4, 6)).val()
                 for cy in ys])
    cam_shaft = cam_shaft.fuse(cams)
    lever = comp([box(8, 8, 40, xs, -PLATE_Y / 2 - 9, 11), cyl(14, 10, xs, -PLATE_Y / 2 - 9, 51)])
    return parts + [(f"{px}_center_datum_rail", rail, "316L"),
                    (f"{px}_x_locating_pins_x16", comp(pins), "316L"),
                    (f"{px}_slider_bars_x2", comp(bars), "316L"),
                    (f"{px}_push_pads_x16", comp(pads), "PEEK"),
                    (f"{px}_bar_guides_x4", comp(guides), "PEEK"),
                    (f"{px}_return_springs_x4", comp(springs), "Hastelloy"),
                    (f"{px}_cam_shaft_with_cams_x2", cam_shaft, "316L"),
                    (f"{px}_lever", lever, "PEEK")]


# ----------------------------------------------------------------------------- C4
def concept4():
    px = "C4"
    parts = base_parts(px)
    bosses, fingers = [], []
    for cx, cy in centers():
        x0, x1, y0, y1 = pocket_edges(cx, cy)
        bosses += [box(4, 12, 10, x0 - 2, cy - 40), box(4, 12, 10, x0 - 2, cy + 40),
                   box(12, 4, 10, cx - 20, y0 - 2)]
        # cantilever fingers (2 mm blade, 14 mm tall) with a contact bump that touches the tray
        for y in (cy - 25, cy + 25):
            fingers.append(box(2, 10, 14, x1 + 2.5, y, 0).fuse(cyl_y(3, 10, x1 + 1.5, y, 10)))
        fingers.append(box(10, 2, 14, cx + 20, y1 + 2.5, 0).fuse(cyl_x(3, 10, cx + 20, y1 + 1.5, 10)))
    return parts + [(f"{px}_datum_bosses_x24", comp(bosses), "PEEK"),
                    (f"{px}_flex_fingers_x24", comp(fingers), "PEEK")]


COLORS = {"316L": (0.72, 0.74, 0.76), "PEEK": (0.85, 0.75, 0.55), "Hastelloy": (0.55, 0.6, 0.65),
          "tray": (0.2, 0.45, 0.85)}

CONCEPTS = {"C1_datum_spring_plungers": concept1, "C2_swing_hook_clamps": concept2,
            "C3_gang_cam_bar": concept3, "C4_flexure_fingers": concept4}


def build(name, fn):
    px = name[:2]
    asm = cq.Assembly(name=name)
    holder = cq.Assembly(name=f"{px}_HOLDER")
    for pname, shape, mat in fn():
        holder.add(shape, name=pname, color=cq.Color(*COLORS[mat]))
    trays = cq.Assembly(name=f"{px}_TRAYS_x8")
    t = tray_shape()
    for k, (cx, cy) in enumerate(centers(), 1):
        trays.add(t, name=f"{px}_tray_{k}", loc=cq.Location((cx, cy, 0)), color=cq.Color(*COLORS["tray"]))
    asm.add(holder)
    asm.add(trays)
    return asm, holder, trays


def check(name, holder, trays):
    """Holder parts must not penetrate the trays (touching is fine)."""
    tray_c = cq.Compound.makeCompound([c.obj.moved(c.loc) for c in trays.children])
    worst, ok = 0.0, True
    for c in holder.children:
        v = c.obj.intersect(tray_c).Volume()
        if v > 1e-3:
            print(f"  INTERFERENCE {c.name}: {v:.2f} mm3")
            ok = False
        worst = max(worst, v)
    allc = cq.Compound.makeCompound([c.obj for c in holder.children] + [tray_c])
    bb = allc.BoundingBox()
    print(f"{name}: bbox {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, "
          f"{len(holder.children)} holder parts + 8 trays, max interference {worst:.4f} mm3")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check-only", action="store_true")
    a = ap.parse_args()
    print(f"plate {PLATE_X:.1f} x {PLATE_Y:.1f} mm, pocket pitch {PX:.2f} x {PY:.2f}")
    ok = True
    for name, fn in CONCEPTS.items():
        asm, holder, trays = build(name, fn)
        ok &= check(name, holder, trays)
        if not a.check_only:
            out = os.path.join(HERE, "vecchi", name[:2], name + ".step")
            asm.save(out, exportType="STEP", mode="default")
            print("  wrote", out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

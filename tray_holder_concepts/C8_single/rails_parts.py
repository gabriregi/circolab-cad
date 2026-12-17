"""Rail version of the single-tray holder: it rides on the machine's roller rails (no legs).

Machine numbers come from circolab_cad.py (1 model unit = 100 mm).  Holder frame: X across the
rails, Y along the line, Z up, Z = 0 = tray seat = top of the rollers.  Reuses print_parts.py.
Usage: python rails_parts.py
"""
import json
import math
import os

import cadquery as cq

import print_parts as P
from print_parts import C8, S, V, Y_P, Z_P, T, TH, POS, W, L, TH_SHAFT
from print_parts import about_shaft, axis_x, block, circ, overlap, poly, radial_hole, revolve, turned, uv

P.OUT = OUT = os.path.join(S.HERE, "PRINT_PARTS_RAILS")

DROP = 5.5                                          # tray seat below the roller tops, so the tabs clear the wall slot

# ------------------------------------------------ machine, in the holder frame (mm): roller tops at Z = DROP
ROLL_X, ROLL_R, ROLL_W, ROLL_PITCH = 58.5, 3.2, 4.5, 19.0
BAR_X, BAR_Z = (56.5, 63.5), (DROP - 8.5, DROP - 2.5)
LIP_X, LIP_Z = (63.5, 65.5), (DROP - 4.5, DROP + 3.5)
SLOT_TOP, SLOT_HALF = DROP + 308.0 - 287.5, 74.0
DRY_X, DRY_Y, DRY_Z = 45.75, 62.0, DROP - 14.55          # drying lift frame under the tray
TANK_X, TANK_Y = 42.0, 62.0                         # wash / ultrasonic tanks rising from below

# ------------------------------------------------ holder
HALF_X, Y0, Y1 = 55.0, -74.0, Y_P + 10.0            # body hangs between the rails
RUN_IN, RUN_OUT, RUN_T = 49.0, 62.5, 3.0            # runners that sit on the rollers
BX = 35.0                                           # shaft blocks
LEVER, PEG_U = 36.0, 24.0
# rubber band: from the lever peg straight up to a hooked tooth on the end of the plate
PEG_Y, PEG_Z = uv(0, -PEG_U, 0, TH_SHAFT)[1:]
ARM_X = (15.0, 20.0)                                # beside the lever peg cap
HOOK_Z0, HOOK_Z1 = 2.0, 6.0                         # bar the band loops over
BAND_SPAN, BAND_R, BAND_T = (7.0, 10.0), 2.5, 1.0
PEG_CLR, PEG_V = 0.3, -35.0                          # side pegs: play per side, position along the tray
SIDE_X = S.SKIRT_W / 2 + 2.5 + PEG_CLR
LOC = [(52.0, -60.0), (52.0, 68.0)]                 # runner locating pins (mirrored in X)
PIN_LEN = 7.0

u0, v0 = C8.face0(POS)
NOSE_TOP = v0 + max(C8.solve(length, S.H, POS)[1] for length in C8.SIZES_L) + 1.5   # just above contact
NOSE = [(C8.STEM_T, v0 - 4), (8.0, v0 - 4), (u0 + C8.FACE_HEEL, v0 + C8.FACE_HEEL),
        (u0 + NOSE_TOP - v0, NOSE_TOP), (C8.STEM_T, NOSE_TOP)]


def drill(x, y, z0, depth, d=3.0):
    return circ((x, y, z0), (0, 0, 1), d, depth, "sub")


def base_plate():
    ops = [block(-HALF_X, HALF_X, Y0, Y1, -T, 0),
           block(C8.DATUM_X, -C8.DATUM_X,
                 C8.DATUM_Y + C8.LEDGE, C8.DATUM_Y + C8.SIZES_L[0] - C8.LEDGE, -T, 0, "sub")]
    ops.append(block(-48.3, 48.3, -64.5, 64.5, -T, DROP - 9 + 0.1, "sub"))   # clears tanks and drying frame
    for _, x, _ in C8.JAW_X:
        us = [C8.rot(u, v, th)[0] for th in (C8.TH_OPEN, C8.TH_MAX)
              for u in (0, C8.STEM_T) for v in (-Z_P - T, -Z_P)]
        half = C8.JAW_W / 2 + 0.7
        ops.append(block(x - half, x + half, Y_P - max(max(us), u0 + NOSE_TOP - v0) - 1.0,
                         Y_P - min(us) + 0.7, -T, 0, "sub"))
    for s in (-1, 1):
        ops.append(block(*sorted((s * (BX - 4 - P.PKT_GAP), s * (BX + 4 + P.PKT_GAP))),
                         Y_P - 8 - P.PKT_GAP, Y_P + 8 + P.PKT_GAP, -T, -T + P.PKT, "sub"))
        ops.append(block(*sorted((s * RUN_IN, s * HALF_X)), Y0, Y1, -0.5, DROP, "unite"))   # riser under the runner
        ops += [drill(s * x, y, DROP - 4, 4) for x, y in LOC]
    ops.append(block(*ARM_X, Y1 - 0.5, PEG_Y + 2, -T, 0, "unite"))
    hook = [(ARM_X[1], -T), (ARM_X[0], -T), (ARM_X[0], -5.0), (8.0, HOOK_Z0), (4.5, HOOK_Z0),
            (4.5, HOOK_Z1 + 2.5), (6.0, HOOK_Z1 + 2.5), (6.0, HOOK_Z1), (ARM_X[1], HOOK_Z1)]
    ops.append(poly([(x, PEG_Y - 2, z) for x, z in hook], (0, 1, 0), 4.0, "unite"))   # 45 deg underside
    for x, y in ((-25, C8.DATUM_Y - 2.5), (25, C8.DATUM_Y - 2.5), (-SIDE_X, PEG_V), (SIDE_X, PEG_V)):    # side pegs clear of the notches
        pin = revolve([(x, y, -0.5), (x + 2.5, y, -0.5), (x + 2.5, y, 7), (x + 1.5, y, 8), (x, y, 8)], (x, y, 0))
        pin["op"] = "unite"
        ops.append(pin)
    return ops


def runner(s):
    return ([block(*sorted((s * RUN_IN, s * RUN_OUT)), Y0, Y1, DROP, DROP + RUN_T)]
            + [drill(s * x, y, DROP, RUN_T) for x, y in LOC])


def rubber_band():
    """Closed state: a loop over the hook bar and under the lever peg (not printed)."""
    def loop(grow):
        r = (BAND_R + grow) / math.cos(math.pi / 24)
        pts = [(PEG_Y - 2 - grow, HOOK_Z1 + grow)]
        pts += [(PEG_Y - r * math.cos(math.pi * i / 12), PEG_Z - r * math.sin(math.pi * i / 12)) for i in range(13)]
        pts.append((PEG_Y + 2 + grow, HOOK_Z1 + grow))
        return [(BAND_SPAN[0], y, z) for y, z in pts]

    width = BAND_SPAN[1] - BAND_SPAN[0]
    return [poly(loop(BAND_T), (1, 0, 0), width), poly(loop(0.0), (1, 0, 0), width, "sub")]


def mirrored(ops):
    """Mirror image across the middle plane of the holder (X -> -X)."""
    out = []
    for op in ops:
        m = dict(op)
        for k in ("c", "vec"):
            if k in m:
                m[k] = [-m[k][0], *m[k][1:]]
        if "pts" in m:
            m["pts"] = [[-p[0], *p[1:]] for p in m["pts"]]
        out.append(m)
    return out


def shaft_block(x):
    return [block(x - 4, x + 4, Y_P - 8, Y_P + 8, Z_P - 7, -T + P.PKT - 0.1),
            axis_x(x - 4, x + 4, P.BORE_RUN, "sub")]


def jaw(x, skew):
    x0, x1 = x - C8.JAW_W / 2, x + C8.JAW_W / 2
    ops = [axis_x(x0, x1, C8.HUB_OD),
           poly(turned([(0, 0), (C8.STEM_T, 0), (C8.STEM_T, NOSE_TOP), (0, NOSE_TOP)], x0, TH),
                (1, 0, 0), C8.JAW_W, "unite"),
           poly(turned(NOSE, x0, TH), (1, 0, 0), C8.JAW_W, "unite")]
    if skew:
        k = math.tan(math.radians(skew))

        def ue(v):
            return u0 + (v - v0) - (C8.JAW_W + 0.1) * k

        pts = turned([(ue(v0 - 6), v0 - 6), (ue(v0 + 14), v0 + 14),
                      (ue(v0 + 14) + 40, v0 + 14), (ue(v0 - 6) + 40, v0 - 6)], x0 - 0.1, TH)
        du, dv = C8.rot(k, 0.0, TH)
        n = math.sqrt(1 + k * k)
        ops.append(poly(pts, (1 / n, -du / n, dv / n), (C8.JAW_W + 0.2) * n, "sub"))
    return ops + [axis_x(x0, x1, P.BORE_RUN, "sub"), S.drive_slot(x)]


SHAFT_HALF = BX + 10.5
PIN_X = [x for _, x, _ in C8.JAW_X] + [0.0]


def shaft():
    flat = C8.SHAFT_D / 2 - 0.6
    pts = turned([(-5, flat), (5, flat), (5, 6), (-5, 6)], -SHAFT_HALF, TH_SHAFT)
    return ([axis_x(-SHAFT_HALF, SHAFT_HALF, C8.SHAFT_D), poly(pts, (1, 0, 0), 2 * SHAFT_HALF, "sub")]
            + [radial_hole(x, TH_SHAFT) for x in PIN_X])


def paddle():
    """Lever pointing away from the tray; press it down to release."""
    lever = turned([(0, -4), (-LEVER, -4), (-LEVER, 4), (0, 4)], -4, TH_SHAFT)
    return [poly(lever, (1, 0, 0), 8), axis_x(-5, 5, C8.HUB_OD, "unite"),
            circ(uv(4, -PEG_U, 0, TH_SHAFT), (1, 0, 0), 5, 8, "unite"),
            circ(uv(12, -PEG_U, 0, TH_SHAFT), (1, 0, 0), 8, 2, "unite"),
            axis_x(-5, 5, C8.SHAFT_D, "sub"), radial_hole(0, TH_SHAFT, length=9)]


def ring(x0, x1):
    return [axis_x(x0, x1, C8.HUB_OD), axis_x(x0, x1, P.BORE_PRESS, "sub")]


def rails():
    """Reference only (not printed): the machine's two roller rails."""
    out = {}
    for s, t in ((-1, "left"), (1, "right")):
        out[f"rail_{t}"] = [block(*sorted((s * BAR_X[0], s * BAR_X[1])), -125, 128, *BAR_Z),
                            block(*sorted((s * LIP_X[0], s * LIP_X[1])), -125, 128, *LIP_Z, "unite")]
        out[f"roller_{t}"] = [circ((s * ROLL_X - ROLL_W / 2, 0, DROP - ROLL_R), (1, 0, 0), 2 * ROLL_R, ROLL_W)]
    return out


ORIGIN = P.ORIGIN
FLAT = P.FLAT
ROLL_POS = [(0, -114 + ROLL_PITCH * n, 0) for n in range(13)]
PARTS = {
    "base_plate":  (1, "Base plate with 4 pegs", base_plate(), 130, ORIGIN, "HOLDER", (0, 0, 0), []),
    "runner":      (2, "Side runner", runner(-1), 87, ORIGIN + [(RUN_IN + RUN_OUT, 0, 0)], "HOLDER",
                    [(-30, 0, 30), (30, 0, 30)], []),
    "shaft_block": (3, "Shaft block", shaft_block(-BX), 130, [(0, 0, 0), (2 * BX, 0, 0)], "HOLDER",
                    [(-28, 95, -55), (28, 95, -55)], FLAT),
    "jaw_a":       (4, "Jaw A (angled, left)", mirrored(jaw(*C8.JAW_X[1][1:])), 42, ORIGIN, "HOLDER", (-14, 95, -55), FLAT),
    "jaw_b":       (5, "Jaw B (angled, right)", jaw(*C8.JAW_X[1][1:]), 6, ORIGIN, "HOLDER", (14, 95, -55), FLAT),
    "paddle":      (6, "Release lever", paddle(), 186, ORIGIN, "HOLDER", (0, 115, -55), FLAT),
    "shaft":       (7, "Shaft", shaft(), 159, ORIGIN, "HOLDER", (0, 95, -115), []),
    "pin":         (8, "Pin 7 mm", [radial_hole(PIN_X[0], TH_SHAFT, "new", P.PIN - 0.05)], 216,
                    [(x - PIN_X[0], 0, 0) for x in PIN_X], "HOLDER",
                    [(-14, 95, -90), (14, 95, -90), (0, 115, -90)], []),
    "collar":      (9, "Shaft collar", ring(-BX - 10.25, -BX - 4.25), 181, [(0, 0, 0), (2 * BX + 14.5, 0, 0)],
                    "HOLDER", [(-45, 95, -55), (45, 95, -55)], FLAT),
    "tray_frame":  (10, "Tray frame (optional)", S.tray_frame(), 1, ORIGIN, "TRAY", (0, 0, 85), []),
    "tip":         (11, "Tip x96 (optional)", P.tip(), 216, S.TIP_XY, "TRAY", (0, 0, 170), [((1, 0, 0), 180)]),
    "rubber_band": (12, "Rubber band (not printed)", rubber_band(), 216, ORIGIN, "HOLDER", (25, 60, 45), []),
}
P.PARTS = PARTS
P.PIN_X = PIN_X
P.QTY = {"pin": 7}                                  # 3 in the shaft, 4 in the runners


def check(built):
    items = [(f"{k}#{i}", built[k].translate(V(p))) for k, v in PARTS.items() for i, p in enumerate(v[4])]
    press = {"shaft", "pin", "collar", "paddle"}

    def clashes(named):
        out = []
        for i, (a, sa) in enumerate(named):
            for b, sb in named[i + 1:]:
                if a.split("#")[0] in press and b.split("#")[0] in press:
                    continue
                v = overlap(sa, sb)
                if v > 0.5:
                    out.append((a, b, round(v, 1)))
        return out

    def moved(state_open):
        out = []
        for name, s in items:
            key = name.split("#")[0]
            if state_open and key.startswith("jaw"):
                s = about_shaft(s, C8.TH_OPEN - TH)
            elif state_open and key in ("shaft", "pin", "paddle"):
                s = about_shaft(s, C8.SHAFT_OPEN - TH_SHAFT)
            out.append((name, s))
        return out

    env = []
    for k, ops in rails().items():
        sh = P.bodies(ops)[0]
        env += [(k, sh.translate(V(p))) for p in (ROLL_POS if k.startswith("roller") else ORIGIN)]
    for s in (-1, 1):
        env.append(("dry_bar", cq.Solid.makeCylinder(2.2, 124, V((s * DRY_X, -DRY_Y, DRY_Z)), V((0, 1, 0)))))
        env.append(("dry_cross", cq.Solid.makeCylinder(2.2, 2 * DRY_X, V((-DRY_X, s * DRY_Y, DRY_Z)), V((1, 0, 0)))))
    tank = cq.Solid.makeBox(2 * TANK_X, 2 * TANK_Y, 60, V((-TANK_X, -TANK_Y, DROP - 69)))
    for label, state_open in (("closed", False), ("open", True)):
        state = [(n, s) for n, s in moved(state_open)
                 if not (state_open and n.startswith("rubber_band"))]      # the band stretches
        holder = [(n, s) for n, s in state if PARTS[n.split("#")[0]][5] == "HOLDER"]
        print(f"{label}: part clashes", clashes(holder if state_open else state))
        print(f"{label}: rail / drying lift clashes",
              [(n, e) for n, s in state for e, q in env if overlap(s, q) > 0.5][:10])
        print(f"{label}: holder in tank space", [n for n, s in holder if overlap(s, tank) > 0.5])
        boxes = [s.BoundingBox() for _, s in state]
        half = max(max(abs(b.xmin), abs(b.xmax)) for b in boxes)
        top = max(b.zmax for b in boxes)
        print(f"{label}: width {2 * half:.1f} (lips 127, slot {2 * SLOT_HALF:.0f}), top {top:.1f} (slot {SLOT_TOP}), "
              f"length {max(b.ymax for b in boxes) - min(b.ymin for b in boxes):.1f}")
    opened = [(n, s) for n, s in moved(True)
              if PARTS[n.split("#")[0]][5] == "HOLDER" and not n.startswith("rubber_band")]
    drop = cq.Solid.makeBox(W, L + C8.OPEN_CLR - 0.05, 60, V((C8.DATUM_X, C8.DATUM_Y, 0.01)))
    print("open: tray drop path blocked by", [n for n, s in opened if overlap(s, drop) > 0.5])
    for k in ("jaw_a", "jaw_b"):
        upright = about_shaft(built[k], -TH)
        print(f"{k}: insertion overlap",
              round(max(overlap(upright.translate(V((0, 0, -d))), built["base_plate"]) for d in range(0, 56, 2)), 1),
              "| distance to tray", round(built[k].distance(built["tray_frame"]), 3))


def on_rails(built):
    """Pictures of the holder sitting on the rails."""
    acts = [P.actor(built[k].translate(V(p)), P.RGB[v[3]], 0.45 if k == "tray_frame" else 1.0)
            for k, v in PARTS.items() for p in v[4]]
    for k, ops in rails().items():
        sh = P.bodies(ops)[0]
        for p in (ROLL_POS if k.startswith("roller") else ORIGIN):
            acts.append(P.actor(sh.translate(V(p)), (0.75, 0.6, 0.25) if k.startswith("rail") else (0.2, 0.2, 0.2)))
    P.snapshot(acts, (1800, 1300), (0.7, 0.65, 0.45), os.path.join(OUT, "ON_RAILS.png"), zoom=1.3)
    P.snapshot(acts, (1600, 900), (0.0001, 1.0, 0.0), os.path.join(OUT, "ON_RAILS_END_VIEW.png"), zoom=1.3)


def main():
    os.makedirs(os.path.join(OUT, "STL"), exist_ok=True)
    built = {}
    for key, v in PARTS.items():
        b = P.bodies(v[2])
        assert len(b) == 1 and b[0].isValid() and len(b[0].Solids()) == 1, f"{key}: {[len(x.Solids()) for x in b]}"
        built[key] = b[0].Solids()[0]
    check(built)
    printable = {}
    for key, v in PARTS.items():
        if key == "rubber_band":
            continue
        printable[key] = P.for_printing(key, built[key])
        qty = P.QTY.get(key, len(v[4]))
        cq.exporters.export(printable[key], os.path.join(OUT, "STL", f"{v[0]:02d}_{key}_x{qty}.stl"),
                            tolerance=0.02, angularTolerance=0.15)
        bb = printable[key].BoundingBox()
        print(f"{v[0]:2d} {key:12s} x{qty:<3d} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f}")
    P.exploded(built)
    P.PARTS = {k: v for k, v in PARTS.items() if k != "rubber_band"}
    P.part_sheet(printable)
    P.PARTS = PARTS
    on_rails(built)

    spec = {k: {"ops": v[2], "color": v[3], "inst": v[4], "group": v[5], "explode": P.offsets(k),
                "volume": built[k].Volume()} for k, v in PARTS.items()}
    # the upright runner pins (NX assembly only)
    up = [circ((0, 0, DROP - 4), (0, 0, 1), P.PIN - 0.05, PIN_LEN)]
    spec["locating_pin"] = {"ops": up, "color": 216, "group": "HOLDER", "volume": P.bodies(up)[0].Volume(),
                            "inst": [(s * x, y, 0) for s in (-1, 1) for x, y in LOC],
                            "explode": [(s * 30, 0, 55) for s in (-1, 1) for _ in LOC]}
    for k, ops in rails().items():
        inst = ROLL_POS if k.startswith("roller") else ORIGIN
        spec[k] = {"ops": ops, "color": 216 if k.startswith("roller") else 6, "group": "MACHINE",
                   "inst": inst, "explode": [(0, 0, 0)] * len(inst), "volume": P.bodies(ops)[0].Volume()}
    with open(os.path.join(S.HERE, "geom_rails.json"), "w") as f:         # read by nx_constraints_journal.py
        json.dump({"y_p": Y_P, "z_p": Z_P, "datum_y": C8.DATUM_Y, "skirt_w": S.SKIRT_W, "plate_y0": Y0,
                   "plate_x": HALF_X, "drop": DROP}, f)
    with open(os.path.join(S.HERE, "spec_rails.json"), "w") as f:
        json.dump(spec, f)


if __name__ == "__main__":
    main()

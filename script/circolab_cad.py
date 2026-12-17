#!/usr/bin/env python
"""
Circolab Reusable Pipette Tip Cleaner -> CadQuery multi-part B-Rep assembly -> STEP AP214 (mm).

Rebuilds the three.js web model from the written spec (source frame: Y up, +X along
the line, +Z = operator/front, 1 MU = 100 mm). The root node carries the Y-up -> Z-up
transform (+90 deg about X, +535 mm Z) so that in the CAD frame X = line, -Y = front,
Z = up and the casters stand on Z = 0.

Usage:
  python circolab_cad.py [--lod low|medium|high] [--no-racks] [--liquids]
                         [--explode 0..1] [--out FILE] [--check-only]

The default (--explode 0) writes circolab_pipette_cleaner.step in assembled position as a
multi-part AP214 assembly (exportAssembly mode="default", nothing fused), ready for
Siemens NX Assemblies > Explosions. --explode > 0 is for preview files only and may not
overwrite the base file.

--check-only builds and runs the in-memory checks (geometry, names, structure,
bounding box) without writing or re-reading a STEP file.
"""
import argparse
import functools
import math
import os
import re
import sys
import time

import cadquery as cq
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeTorus
from OCP.gp import gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf
from OCP.Interface import Interface_Static
from OCP.TopLoc import TopLoc_Location

# =============================================================================
# 3. Global constants (MU, verbatim)
# =============================================================================
P = 2.9
TY = 2.9; PLATE_H = .05; TIP_LEN = .55; SKIRT_BOT = TY - .105
RAIL_Z = .6; ROLL_R = .032
BX = 1.3; BZ = 1.1; FLOOR = .4; ROOF = 3.85; SLOPE = .1; WALL_T = .02
FUN_H = .9; FUN_Y0 = FLOOR - FUN_H; HOLE = .09; GROUND = -1.0
SLOT = dict(z=.74, y0=2.16, y1=3.08)
WIN = dict(x=1.06, y0=1.15, y1=3.62)
RPORT = (-.18, 1.05, .18, 1.35)
DOOR_H = SLOT['y1'] - SLOT['y0'] + .06; DOOR_W = 2 * SLOT['z'] + .08
DOOR_Y = (SLOT['y0'] + SLOT['y1']) / 2; DOOR_X = BX + WALL_T / 2 + .022
CAB_H = 3.4; CAB_TOP = GROUND; CAB_BOT = CAB_TOP - CAB_H; FLOORY = CAB_BOT - .95
CAB_Z = 1.3; PS_UP = .15; PS_CAB = .3
RES = dict(z=-.4, d=1.0, w=2.2, bot=CAB_BOT + .1, top=CAB_BOT + 1.85, lvl=1.45)
PUMPP = (.55, CAB_BOT + 2.02, .72)
CATCH_Y = 2.18
TW = 1.24; TD = .84; RIM_LO = 2.2
INLET_TOP = ROOF + .3; LOW_Y = 1.92
PAD0 = SKIRT_BOT - .0055
F_ANG = math.atan(SLOPE / (ROOF - FLOOR)); F_LEN = math.hypot(ROOF - FLOOR, SLOPE)
frontZ = lambda y: BZ - SLOPE * (y - FLOOR) / (ROOF - FLOOR)
floorL = lambda x, z: FUN_Y0 + FUN_H * max(abs(x) / BX, abs(z) / BZ)
TIPS = [(-.495 + i * .09, -.315 + j * .09) for i in range(12) for j in range(8)]
BOLTS = [(x, s * .47) for x in (-.48, -.24, 0, .24, .48) for s in (-1, 1)] + \
        [(s * .72, z) for z in (-.235, 0, .235) for s in (-1, 1)]
CORNERS = [(-.72, -.47), (.72, -.47), (-.72, .47), (.72, .47)]
STATIONS = ['wash', 'chem', 'rinse', 'us', 'rinse', 'dry']
N = len(STATIONS)
X0 = [-N * P / 2 + P / 2 + i * P for i in range(N)]
WET = ('wash', 'chem', 'rinse', 'us')

EXPECTED_BBOX = dict(x=(-1120.0, 1120.0), y=(-141.0, 141.0), z=(0.0, 978.0))

# runtime options (set in main)
OPT = dict(lod='medium', racks=True, liquids=False, e=0.0)
LOG = []          # sweep fallbacks and notes


def mm(v):
    return v * 100.0


# =============================================================================
# 5. Materials
# =============================================================================
def hexc(h, a=1.0):
    return cq.Color(int(h[0:2], 16) / 255.0, int(h[2:4], 16) / 255.0, int(h[4:6], 16) / 255.0, a)


_MAT_HEX = dict(
    steel='8d9ba2', dark='51626b', frame='3e4b53', prof='c4ccd1', bracket='8f9aa1', cab='b7c1c6',
    wall='b2c1c8', door='8597a0', bolt='b7c2c7', alu='a9b6bc', motor='c3ccd0', gear='c9a35a',
    ss='d5dde1', galv='d6dcdf', duct='a3b1b8', duct2='7d8b92', stand='3f78a8', rail='d9a13a',
    latch='d9a13a', roller='2c3b42', rubber='1b1f22', hot='d9482b',
    manifold='6d7f88', cover='7e9099', spacer='4b5f69', gasket='15191b',
    pumpBody='2f3b41', headClear=('d9ecf3', .3), tube=('cfe3ec', .6), tubeChem=('b7e2cc', .6),
    transducer='2e86bf', impeller='3a4c55', fanBlade=('3a4c55', .55), funnel=('aebdc4', .42),
    hepa='e7e2d6', heater='8a3a22', coil='9b8f88',
    glass=('cfe7f1', .25), acrylic=('e2f2f8', .25),
    tip=('f4f6f7', .82), rackMold='2e3c48', rackNotch='141b21', rackClip='415566',
    ebox='434f56', pcb='1d6b3e', pcbBlue='1d4f8a', pcbBlack='1b1f22', chip='15191b',
    relay='2f6fb0', term='2f9a4f', jst='e6dfcc', capNavy='22306b', breaker='eceae4',
    earth='9bbf3a', yellow='f2c230', cable='1d2429', trunk='59646b', led='1d3a2a',
    wR='c62f2f', wK='1a1a1a', wB='2f62c6', wY='e0b52a', wW='e8e8e8',
    jug=('eef1f2', .82), chemDrop='3fa37a', water=('2e86bf', .3),
    s_inlet='8f7556', s_wash='6f8fae', s_chem='3fa37a', s_rinse='2e86bf', s_us='55aee0',
    s_dry='b3bec4', label='e3e9ec', black='000000',
    ledG='46d488', ledA='f2a93b', ledR='d9482b', ledB='5fa8d6',
    portB='2e86bf', portR='d9482b', portO='e8622a',
)
MAT = {k: (hexc(*v) if isinstance(v, tuple) else hexc(v)) for k, v in _MAT_HEX.items()}


def stream(st):
    return 's_' + st


# =============================================================================
# geometry primitives (inputs in MU, output solids in mm, source frame)
# =============================================================================
def need(*vals, what="?"):
    for v in vals:
        if not (v > 0):
            raise ValueError(f"degenerate input {v!r} in {what}")


def V(p):
    return cq.Vector(mm(p[0]), mm(p[1]), mm(p[2]))


def T(x=0.0, y=0.0, z=0.0):
    return cq.Location(cq.Vector(mm(x), mm(y), mm(z)))


def Rx(a):
    return cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), math.degrees(a))


def Ry(a):
    return cq.Location(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), math.degrees(a))


I = cq.Location()


def E(dx=0.0, dy=0.0, dz=0.0):
    """Explode offset scaled by --explode."""
    e = OPT['e']
    return T(dx * e, dy * e, dz * e) if e else I


def box(w, h, d, c=(0, 0, 0)):
    need(w, h, d, what=f"box{(w, h, d)}")
    return cq.Solid.makeBox(mm(w), mm(h), mm(d),
                            cq.Vector(mm(c[0] - w / 2), mm(c[1] - h / 2), mm(c[2] - d / 2)))


_AX = {'x': cq.Vector(1, 0, 0), 'y': cq.Vector(0, 1, 0), 'z': cq.Vector(0, 0, 1)}


def cyl(r, L, axis='y', c=(0, 0, 0)):
    need(r, L, what=f"cyl{axis}{(r, L)}")
    d = _AX[axis]
    return cq.Solid.makeCylinder(mm(r), mm(L), V(c) - d * (mm(L) / 2), d)


def cylX(r, L, c=(0, 0, 0)): return cyl(r, L, 'x', c)
def cylY(r, L, c=(0, 0, 0)): return cyl(r, L, 'y', c)
def cylZ(r, L, c=(0, 0, 0)): return cyl(r, L, 'z', c)


def spanY(r, y0, y1, x=0.0, z=0.0):
    if not y1 > y0:
        raise ValueError(f"negative/zero y-span {y0}..{y1}")
    return cylY(r, y1 - y0, (x, (y0 + y1) / 2, z))


def sphere(r, c=(0, 0, 0)):
    need(r, what="sphere")
    return cq.Solid.makeSphere(mm(r), V(c), cq.Vector(0, 0, 1), -90, 90, 360)


def torus(R, r, c=(0, 0, 0), axis='y'):
    need(R, r, what="torus")
    return cq.Solid.makeTorus(mm(R), mm(r), V(c), _AX[axis])


def torus_seg(R, r, ang, c, start):
    need(R, r, ang, what="torus_seg")
    s = cq.Solid(BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), mm(R), mm(r), ang).Solid())
    return s.rotate((0, 0, 0), (0, 1, 0), math.degrees(start)).translate(V(c))


def cone(r, h, base, apex_dir):
    need(r, h, what="cone")
    return cq.Solid.makeCone(mm(r), 0, mm(h), V(base), cq.Vector(*apex_dir))


@functools.lru_cache(None)
def hex_base(r, h, axis):
    need(r, h, what="hex")
    if OPT['lod'] == 'low':
        return cyl(r, h, axis)
    pts = [cq.Vector(mm(r) * math.cos(k * math.pi / 3), mm(r) * math.sin(k * math.pi / 3), -mm(h) / 2)
           for k in range(6)]
    s = cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [], cq.Vector(0, 0, mm(h)))
    if axis == 'y':
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)
    elif axis == 'x':
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    return s


def hexS(): return hex_base(.02, .022, 'y')
def hexL(): return hex_base(.032, .032, 'y')
def boltZ(): return hex_base(.016, .012, 'z')


def comp(shapes):
    shapes = [s for s in shapes if s is not None]
    if not shapes:
        return None
    return cq.Compound.makeCompound(shapes)


def arr(base, pts):
    """Array of one base solid placed at MU points -> ONE compound (no booleans)."""
    return comp([base.moved(T(*p)) for p in pts])


def jsround(x):
    return int(math.floor(x + 0.5))


def bolts_rect(u0, v0, u1, v1, z, step):
    nu = max(1, jsround((u1 - u0) / step)); nv = max(1, jsround((v1 - v0) / step))
    pts = []
    for i in range(nu + 1):
        u = u0 + i * (u1 - u0) / nu
        pts += [(u, v0, z), (u, v1, z)]
    for j in range(1, nv):
        v = v0 + j * (v1 - v0) / nv
        pts += [(u0, v, z), (u1, v, z)]
    return arr(boltZ(), pts)


def rect_pts(u0, u1, v0, v1):
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]


def _wire2d(pts, z0=0.0):
    return cq.Wire.makePolygon([cq.Vector(mm(u), mm(v), z0) for u, v in pts], close=True)


def plate(outer, holes, t, plane='XY', off=0.0):
    """Flat plate with holes as inner wires of ONE extrude.
    plane 'XY': coords (x,y), normal Z.  'ZY': coords (z,y), normal X.  'XZ': coords (x,z), normal Y.
    Thickness centred on the plane, then offset along the normal by off."""
    need(t, what="plate t")
    z0 = -mm(t) / 2
    inner = []
    for h in holes:
        if h[0] == 'rect':
            inner.append(_wire2d(rect_pts(*h[1:]), z0))
        else:
            _, cu, cv, r = h
            need(r, what="plate hole")
            inner.append(cq.Wire.makeCircle(mm(r), cq.Vector(mm(cu), mm(cv), z0), cq.Vector(0, 0, 1)))
    s = cq.Solid.extrudeLinear(_wire2d(outer, z0), inner, cq.Vector(0, 0, mm(t)))
    if plane == 'ZY':
        s = s.rotate((0, 0, 0), (0, 1, 0), -90).translate((mm(off), 0, 0))
    elif plane == 'XZ':
        s = s.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, mm(off), 0))
    else:
        s = s.translate((0, 0, mm(off)))
    return s


def basin(w, h, d, t, base=(0, 0, 0)):
    """Open-top box, bottom at base y, one boolean."""
    x, y, z = base
    return box(w, h, d, (x, y + h / 2, z)).cut(box(w - 2 * t, h, d - 2 * t, (x, y + t + h / 2, z)))


# ---- T-slot profiles --------------------------------------------------------
@functools.lru_cache(None)
def tslot(sz, L):
    need(sz, L, what=f"tslot{(sz, L)}")
    h = sz / 2; w = .3 * sz; d = .2 * sz
    pts = [(-h, -h), (-w / 2, -h), (-w / 2, -h + d), (w / 2, -h + d), (w / 2, -h), (h, -h), (h, -w / 2),
           (h - d, -w / 2), (h - d, w / 2), (h, w / 2), (h, h), (w / 2, h), (w / 2, h - d), (-w / 2, h - d),
           (-w / 2, h), (-h, h), (-h, w / 2), (-h + d, w / 2), (-h + d, -w / 2), (-h, -w / 2)]
    bore = cq.Wire.makeCircle(mm(.11 * sz), cq.Vector(0, 0, 0), cq.Vector(0, 0, 1))
    return cq.Solid.extrudeLinear(_wire2d(pts), [bore], cq.Vector(0, 0, mm(L)))


def loc_dir(p1, p2):
    d = (p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2])
    L = math.sqrt(sum(c * c for c in d))
    need(L, what=f"profile {p1}->{p2}")
    tr = gp_Trsf()
    tr.SetDisplacement(gp_Ax3(), gp_Ax3(gp_Pnt(mm(p1[0]), mm(p1[1]), mm(p1[2])), gp_Dir(*d)))
    return cq.Location(TopLoc_Location(tr)), L


def prof(node, name, sz, p1, p2, mat='prof', pre=I):
    loc, L = loc_dir(p1, p2)
    node.part(name, tslot(sz, round(L, 4)), mat, pre * loc)


# ---- L brackets -------------------------------------------------------------
@functools.lru_cache(None)
def lbr_base(sx, sy):
    pts = [(0, 0), (.16, 0), (.16, .035), (.035, .035), (.035, .16), (0, .16)]
    pts = [(sx * a, sy * b) for a, b in pts]
    return cq.Solid.extrudeLinear(_wire2d(pts), [], cq.Vector(0, 0, mm(.012)))


def lbr(x, y, z, sx, sy, side=False):
    base = lbr_base(1 if sx > 0 else -1, 1 if sy > 0 else -1)
    return base.moved(T(x, y, z) * (Ry(math.pi / 2) if side else I))


# ---- tubes (centripetal Catmull-Rom like three.js) ---------------------------
def _cr_dense(P, per=10):
    n = len(P)
    out = []
    dist = lambda a, b: math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
    for i in range(n - 1):
        p1, p2 = P[i], P[i + 1]
        p0 = P[i - 1] if i > 0 else tuple(2 * a - b for a, b in zip(p1, p2))
        p3 = P[i + 2] if i + 2 < n else tuple(2 * a - b for a, b in zip(p2, p1))
        dt0 = dist(p0, p1) ** .5; dt1 = dist(p1, p2) ** .5; dt2 = dist(p2, p3) ** .5
        if dt1 < 1e-4: dt1 = 1.0
        if dt0 < 1e-4: dt0 = dt1
        if dt2 < 1e-4: dt2 = dt1
        coef = []
        for k in range(3):
            x0, x1, x2, x3 = p0[k], p1[k], p2[k], p3[k]
            t1 = ((x1 - x0) / dt0 - (x2 - x0) / (dt0 + dt1) + (x2 - x1) / dt1) * dt1
            t2 = ((x2 - x1) / dt1 - (x3 - x1) / (dt1 + dt2) + (x3 - x2) / dt2) * dt1
            coef.append((x1, t1, -3 * x1 + 3 * x2 - 2 * t1 - t2, 2 * x1 - 2 * x2 + t1 + t2))
        for s in range(per):
            t = s / per
            out.append(tuple(c0 + c1 * t + c2 * t * t + c3 * t * t * t for c0, c1, c2, c3 in coef))
    out.append(tuple(P[-1]))
    clean = [out[0]]
    for p in out[1:]:
        if dist(p, clean[-1]) > 1e-5:
            clean.append(p)
    return clean


def _sweep_ok(solid, r, path):
    try:
        if solid is None or solid.isNull() or not solid.isValid():
            return False
        exp = math.pi * mm(r) ** 2 * path.Length()
        return 0.85 < solid.Volume() / exp < 1.15
    except Exception:
        return False


def _chain(r, pts):
    parts = []
    for a, b in zip(pts[:-1], pts[1:]):
        d = cq.Vector(*[mm(q - p) for p, q in zip(a, b)])
        if d.Length > 1e-6:
            parts.append(cq.Solid.makeCylinder(mm(r), d.Length, V(a), d.normalized()))
    for p in pts[1:-1]:
        parts.append(sphere(r, p))
    return comp(parts)


def tube(r, pts, label):
    need(r, what="tube r")
    dense = _cr_dense(pts)
    # 1) centripetal Catmull-Rom (three.js fidelity), corrected-Frenet trihedron
    # 2) same path, Frenet trihedron
    # 3) interpolating B-spline through the source points (allowed by spec)
    for path_pts, frenet, how in ((dense, False, None), (dense, True, 'Catmull-Rom path, Frenet frame'),
                                  (pts, False, 'B-spline through source points')):
        try:
            path = cq.Wire.assembleEdges([cq.Edge.makeSpline([V(p) for p in path_pts])])
            prof_w = cq.Wire.makeCircle(mm(r), V(path_pts[0]), path.tangentAt(0))
            s = cq.Solid.sweep(prof_w, [], path, True, frenet, None, 'round')
            if _sweep_ok(s, r, path):
                if how:
                    LOG.append(f"sweep for {label}: used {how}")
                return s
        except Exception:  # noqa
            pass
    LOG.append(f"sweep fallback (cylinder chain) used for {label}")
    sub = dense[::2]
    if sub[-1] != dense[-1]:
        sub.append(dense[-1])
    return _chain(r, sub)


def sweep_wire(r, wire, label):
    prof_w = cq.Wire.makeCircle(mm(r), wire.startPoint(), wire.tangentAt(0))
    s = cq.Solid.sweep(prof_w, [], wire, True, False, None, 'round')
    if not _sweep_ok(s, r, wire):
        raise RuntimeError(f"sweep failed for {label}")
    return s


# =============================================================================
# assembly node tree
# =============================================================================
NAME_RE = re.compile(r'^[A-Za-z0-9_]+$')


class Node:
    def __init__(self, name, loc=None):
        self.name = name
        self.loc = loc if loc is not None else cq.Location()
        self.parts = []   # (fullname, shape, color, loc)
        self.kids = []

    def sub(self, nm, loc=None):
        n = Node(f"{self.name}__{nm}", loc)
        self.kids.append(n)
        return n

    def part(self, nm, shape, mat, loc=None):
        if shape is None:
            return
        col = mat if isinstance(mat, cq.Color) else MAT[mat]
        self.parts.append((f"{self.name}__{nm}", shape, col, loc if loc is not None else cq.Location()))

    def parts_from(self, plist, loc=None, override=None):
        for nm, shape, mat in plist:
            m = override.get(mat, mat) if override else mat
            self.part(nm, shape, m, loc)

    def to_cq(self):
        a = cq.Assembly(name=self.name, loc=self.loc)
        for n, sh, c, l in self.parts:
            a.add(sh, name=n, color=c, loc=l)
        for k in self.kids:
            a.add(k.to_cq())
        return a

    def walk(self, world=None):
        w = (world * self.loc) if world is not None else self.loc
        for n, sh, c, l in self.parts:
            yield n, sh, c, w * l
        for k in self.kids:
            yield from k.walk(w)

    def all_names(self):
        out = [self.name] + [p[0] for p in self.parts]
        for k in self.kids:
            out += k.all_names()
        return out

    def count_nodes(self):
        return 1 + sum(k.count_nodes() for k in self.kids)

    def depth(self):
        return 1 + max([k.depth() for k in self.kids] + [1 if self.parts else 0])


# =============================================================================
# 6.1 reusable shapes
# =============================================================================
@functools.lru_cache(None)
def jug_parts(st):
    return [('body', box(.26, .6, .42, (0, .3, 0)), 'jug'),
            ('band', box(.265, .06, .425, (0, .372, 0)), stream(st)),
            ('cap', cylY(.055, .06, (0, .63, -.08)), stream(st)),
            ('handle', box(.03, .04, .22, (0, .62, .08)), 'jug')]


@functools.lru_cache(None)
def fan_parts(size, depth):
    hf = size / 2; bw = .035
    frame = comp([box(size, depth, bw, (0, 0, s * (hf - bw / 2))) for s in (-1, 1)] +
                 [box(bw, depth, size - 2 * bw, (s * (hf - bw / 2), 0, 0)) for s in (-1, 1)])
    ro = hf - .03
    h = depth * .9
    shroud = cq.Solid.extrudeLinear(
        cq.Wire.makeCircle(mm(ro), cq.Vector(0, -mm(h) / 2, 0), cq.Vector(0, 1, 0)),
        [cq.Wire.makeCircle(mm(ro - .02), cq.Vector(0, -mm(h) / 2, 0), cq.Vector(0, 1, 0))],
        cq.Vector(0, mm(h), 0))
    bolts = arr(cylY(.014, .012), [(sx * (hf - .02), depth / 2 + .006, sz * (hf - .02))
                                   for sx in (-1, 1) for sz in (-1, 1)])
    gy = depth / 2 + .004
    guard = comp([torus((hf - .035) * f, .006, (0, gy, 0)) for f in (.4, .78)] +
                 [box(size - .07, .006, .012, (0, gy, 0)), box(.012, .006, size - .07, (0, gy, 0))])
    hub = cylY(.05, depth * .8)
    bl = hf - .09
    rc = .05 + bl / 2
    blade = box(bl, .01, .07)
    blades = comp([blade.moved(Ry(k * 2 * math.pi / 7) * T(rc, 0, 0) * Rx(.45)) for k in range(7)])
    return [('frame', frame, 'dark'), ('shroud', shroud, 'dark'), ('bolts_x4', bolts, 'bolt'),
            ('guard', guard, 'steel'), ('hub', hub, 'impeller'), ('blades_x7', blades, 'fanBlade')]


@functools.lru_cache(None)
def caster_parts(swivel, a):
    H = .95; wr = .22
    out = [('top_plate', box(.28, .025, .28, (0, -.0125, 0)), 'steel'),
           ('plate_bolts_x4', arr(cylY(.016, .012), [(sx * .1, .004, sz * .1) for sx in (-1, 1) for sz in (-1, 1)]),
            'bolt')]
    if swivel:
        out.append(('swivel_bearing', cylY(.11, .06, (0, -.055, 0)), 'steel'))
    fy = -.085 if swivel else -.025
    tr = -a * .08 if swivel else 0.0
    wy = -(H - wr) - fy
    L = -wy + .05
    fl = T(0, fy, 0) * (I if swivel else Ry(math.pi / 2))
    f = lambda s: s.moved(fl)
    out += [('fork_crown', f(box(.13, .03, .24, (tr * .4, -.015, 0))), 'steel'),
            ('fork_plates_x2', f(comp([box(.13, L, .022, (tr * .5, -L / 2, s * .085)) for s in (-1, 1)])), 'steel'),
            ('wheel', f(cylZ(.22, .12, (tr, wy, 0))), 'rubber'),
            ('hub', f(cylZ(.085, .14, (tr, wy, 0))), 'steel'),
            ('axle', f(cylZ(.018, .22, (tr, wy, 0))), 'bolt')]
    if swivel:
        out.append(('brake_pedal', f(box(.12, .02, .06, (tr - a * .17, wy + .15, 0))), 'hot'))
    return out


def nose(back, cx, rr, y, t):
    need(t, rr, cx - back, what="nose")
    y0 = mm(y)
    p = lambda x, z: cq.Vector(mm(x), y0, mm(z))
    w = cq.Wire.assembleEdges([
        cq.Edge.makeLine(p(back, -rr), p(cx, -rr)),
        cq.Edge.makeThreePointArc(p(cx, -rr), p(cx + rr, 0), p(cx, rr)),
        cq.Edge.makeLine(p(cx, rr), p(back, rr)),
        cq.Edge.makeLine(p(back, rr), p(back, -rr))])
    return cq.Solid.extrudeLinear(w, [], cq.Vector(0, mm(t), 0))


def gear(x, z, r, n, gy):
    ri, ro = r - .008, r + .008
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n; w = math.pi / n
        for rad, ang in ((ri, a - .5 * w), (ro, a - .25 * w), (ro, a + .25 * w), (ri, a + .5 * w)):
            pts.append(cq.Vector(mm(x + rad * math.cos(ang)), mm(gy - .02), mm(z + rad * math.sin(ang))))
    bore = cq.Wire.makeCircle(mm(min(.012, .35 * r)), cq.Vector(mm(x), mm(gy - .02), mm(z)), cq.Vector(0, 1, 0))
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [bore], cq.Vector(0, mm(.04), 0))


@functools.lru_cache(None)
def pump_parts():
    """Pump geometry local to PUMPP. Material 'TUBE' is replaced per station."""
    HX = .05
    head = [('base_disk', cylY(.13, .015, (HX, .0075, 0)), 'pumpBody'),
            ('clear_cover', cylY(.13, .075, (HX, .0525, 0)), 'headClear'),
            ('tube_loop', torus_seg(.1, .015, 1.35 * math.pi, (HX, .05, 0), .82 * math.pi), 'TUBE'),
            ('rotor_hub', cylY(.03, .06, (HX, .05, 0)), 'alu')]
    bars, rollers = [], []
    for k in range(3):
        ang = k * 2 * math.pi / 3
        cx, cz = math.cos(ang), -math.sin(ang)
        for dy in (-.02, .02):
            bars.append(box(.075, .012, .02).moved(T(HX + .0375 * cx, .05 + dy, .0375 * cz) * Ry(ang)))
        rollers.append(cylY(.022, .05, (HX + .075 * cx, .05, .075 * cz)))
    head += [('rotor_arms_x6', comp(bars), 'alu'), ('rotor_rollers_x3', comp(rollers), 'roller')]

    housing = [('nose_lower', nose(-.2, .05, .15, .09, .07), 'pumpBody'),
               ('nose_upper', nose(-.17, .05, .12, .16, .05), 'pumpBody')]
    for k, t in ((-1, 'B'), (1, 'F')):
        housing += [(f'lug_{t}', box(.07, .07, .06, (-.06, .125, k * .16)), 'pumpBody'),
                    (f'boss_{t}', cylY(.036, .07, (-.06, .125, k * .195)), 'pumpBody'),
                    (f'gasket_insert_{t}', cylY(.014, .072, (-.06, .125, k * .195)), 'gasket'),
                    (f'standoff_{t}', cylY(.018, .09, (-.06, .045, k * .195)), 'steel')]
    base_plate = [('plate', nose(-.2, .05, .15, .21, .02), 'alu')]
    top_plate = [('plate', nose(-.2, .05, .15, .29, .02), 'alu')]
    GY = .235
    gears = [(.05, 0, .085, 24), (-.085, 0, .05, 14), (-.115, .072, .028, 9)]
    gear_train = [(f'gear_{i + 1}_z{n}', gear(x, z, r, n, GY), 'gear') for i, (x, z, r, n) in enumerate(gears)]
    gear_train += [('shafts_x3', comp([cylY(.006, .07, (x, GY, z)) for x, z, _, _ in gears]), 'steel'),
                   ('posts_x3', comp([cylY(.01, .07, p) for p in [(-.19, .255, .13), (-.19, .255, -.13),
                                                                    (.05, .255, -.135)]]), 'steel')]
    MX, MZ = -.115, .072
    bracket = [('standoffs_x2', comp([cylY(.016, .1, (MX + s * .08, .36, MZ)) for s in (-1, 1)]), 'steel'),
               ('plate', box(.22, .02, .16, (MX, .42, MZ)), 'alu'),
               ('shaft', cylY(.007, .12, (MX, .36, MZ)), 'steel'),
               ('key', box(.04, .018, .01, (MX, .38, MZ + .012)), 'latch')]
    motor = [('can', cylY(.07, .21, (MX, .535, MZ)), 'motor'),
             ('end_cap', cylY(.072, .03, (MX, .655, MZ)), 'pumpBody'),
             ('terminals_x2', comp([box(.012, .04, .03, (MX + s * .03, .685, MZ)) for s in (-1, 1)]), 'latch')]
    return [('HEAD', head, 0), ('HOUSING', housing, .12), ('BASE_PLATE', base_plate, .24),
            ('GEAR_TRAIN', gear_train, .38), ('TOP_PLATE', top_plate, .52),
            ('MOTOR_BRACKET', bracket, .66), ('MOTOR', motor, .82)]


@functools.lru_cache(None)
def manifold_parts(d):
    """bolted() built at y0 = 0. Returns [(sub, parts, explode)] and end offset."""
    lod = OPT['lod']
    plate_p = [('plate', box(1.56, .05, 1.06), 'manifold')]
    if lod != 'low':
        nz = cone(.012, .035, (0, 0, 0), (0, -d, 0))
        plate_p.append(('micro_nozzles_x96', arr(nz, [(x, -d * .025, z) for x, z in TIPS]), 'manifold'))
    plate_p += [('bolts_hexS_x16', arr(hexS(), [(x, -d * .036, z) for x, z in BOLTS]), 'bolt'),
                ('bolts_hexL_x4', arr(hexL(), [(x, -d * .041, z) for x, z in CORNERS]), 'bolt')]
    yS = d * .078
    spacer = [('gasket', box(1.5, .008, 1.0, (0, d * .029, 0)), 'gasket'),
              ('frame_bars_x4', comp([box(1.56, .09, .12, (0, yS, s * .47)) for s in (-1, 1)] +
                                     [box(.12, .09, .82, (s * .72, yS, 0)) for s in (-1, 1)]), 'spacer'),
              ('inner_gasket', box(1.32, .06, .8, (0, yS, 0)), 'gasket')]
    end = d * .163
    cover = [('cover', box(1.56, .04, 1.06, (0, d * .143, 0)), 'cover'),
             ('bolts_hexS_x16', arr(hexS(), [(x, end + d * .011, z) for x, z in BOLTS]), 'bolt'),
             ('bolts_hexL_x4', arr(hexL(), [(x, end + d * .016, z) for x, z in CORNERS]), 'bolt'),
             ('inlet_boss', cylY(.11, .03, (0, end + d * .015, 0)), 'cover')]
    return [('PLATE', plate_p, 0), ('SPACER', spacer, .32), ('COVER', cover, .64)], end


def bolted(node, nm, y0, d):
    subs, end = manifold_parts(d)
    m = node.sub(nm, T(0, y0, 0))
    for sname, plist, ex in subs:
        m.sub(sname, E(0, d * ex, 0)).parts_from(plist)
    return y0 + end


@functools.lru_cache(None)
def rack_parts():
    lod = OPT['lod']
    deck = plate(rect_pts(-.67, .67, -.47, .47), [('circ', x, z, .036) for x, z in TIPS], .04, 'XZ', off=-.005)
    out = [('top_deck', deck, 'rackMold'),
           ('ribs_x3', arr(box(.014, .02, .9), [(x, .025, 0) for x in (-.27, 0, .27)]), 'rackClip'),
           ('index_tabs_x4', arr(box(.08, .004, .03), [(x, .017, .44) for x in (-.405, -.135, .135, .405)]),
            'rackClip'),
           ('skirt_x4', comp([box(1.34, .12, .025, (0, -.045, s * .4575)) for s in (-1, 1)] +
                             [box(.025, .12, .89, (s * .6575, -.045, 0)) for s in (-1, 1)]), 'rackMold'),
           ('lips_x2', comp([box(1.30, .025, .17, (0, -.0125, s * .54)) for s in (-1, 1)]), 'rackMold'),
           ('notches_x4', arr(box(.12, .027, .05), [(sx * .38, -.0125, sz * .6) for sx in (-1, 1) for sz in (-1, 1)]),
            'rackNotch'),
           ('end_clips_x2', arr(box(.03, .07, .2), [(s * .684, -.05, 0) for s in (-1, 1)]), 'rackClip')]
    if lod == 'high':
        pts = [(.028, -.025), (.034, -.025), (.009, -.575), (.003, -.575)]
        tip = (cq.Workplane("XY").polyline([(mm(a), mm(b)) for a, b in pts]).close()
               .revolve(360, (0, 0, 0), (0, 1, 0)).val())
    elif lod == 'medium':
        tip = cq.Solid.makeCone(mm(.009), mm(.034), mm(.55), V((0, -.575, 0)), cq.Vector(0, 1, 0))
    else:
        tip = None
    if tip is not None:
        out.append(('tips_x96', arr(tip, [(x, 0, z) for x, z in TIPS]), 'tip'))
    return out


@functools.lru_cache(None)
def trough_parts(length, st):
    D = 2.1
    hx = length / 2 - .03
    return [('floor', box(length, .012, D).moved(Rx(.05)), 'ss'),
            ('side_walls_x2', comp([box(.01, .11, D, (s * length / 2, .045, 0)) for s in (-1, 1)]), 'ss'),
            ('back_wall', box(length, .13, .01, (0, .055, -D / 2)), 'ss'),
            ('front_lip', box(length, .04, .01, (0, -.04, D / 2)), 'ss'),
            ('stream_strip', box(min(.6, length - .04), .02, .004, (0, .08, -1.043)), stream(st)),
            ('hangers_x4', arr(box(.02, .51, .02), [(sx * hx, .355, sz * .62) for sx in (-1, 1) for sz in (-1, 1)]),
             'frame')]


# ---- cached chamber sheet parts --------------------------------------------
@functools.lru_cache(None)
def side_wall():
    return plate([(-1.1, .4), (1.1, .4), (1.0, 3.85), (-1.1, 3.85)],
                 [('rect', -SLOT['z'], SLOT['z'], SLOT['y0'], SLOT['y1'])], WALL_T, 'ZY')


@functools.lru_cache(None)
def rear_wall():
    return plate(rect_pts(-1.3, 1.3, .4, 3.85), [('rect', RPORT[0], RPORT[2], RPORT[1], RPORT[3])], WALL_T, 'XY')


V0, V1 = .750315, 3.221352


@functools.lru_cache(None)
def front_wall_parts():
    wall = plate(rect_pts(-1.3, 1.3, 0, F_LEN), [('rect', -1.06, 1.06, V0, V1)], WALL_T, 'XY')
    acr = box(2.12, V1 - V0, .003, (0, (V0 + V1) / 2, 0))
    flange = comp([box(2.32, .1, .012, (0, V1 + .05, .016)), box(2.32, .1, .012, (0, V0 - .05, .016))] +
                  [box(.1, V1 - V0, .012, (s * 1.11, (V0 + V1) / 2, .016)) for s in (-1, 1)])
    bolts = bolts_rect(-1.11, V0 - .05, 1.11, V1 + .05, .026, .2)
    return [('front_wall', wall, 'wall'), ('acrylic_window', acr, 'acrylic'),
            ('clamp_flange_x4', flange, 'cab'), ('flange_bolts', bolts, 'bolt')]


@functools.lru_cache(None)
def roof(dry):
    hole = ('rect', -.19, .19, -.15, .15) if dry else ('circ', 0, 0, .1)
    return plate(rect_pts(-1.3, 1.3, -1.1, 1.0), [hole], WALL_T, 'XZ')


@functools.lru_cache(None)
def funnel():
    def rw(w, d, y):
        return cq.Wire.makePolygon([cq.Vector(mm(sx * w / 2), mm(y), mm(sz * d / 2))
                                    for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))], close=True)
    outer = cq.Solid.makeLoft([rw(2.6, 2.2, .4), rw(.18, .1523, -.5)], True)
    kw = (2.56 - .14) / .9; kd = (2.16 - .1123) / .9; e = .01
    inner = cq.Solid.makeLoft([rw(2.56 + kw * e, 2.16 + kd * e, .4 + e),
                               rw(.14 - kw * e, .1123 - kd * e, -.5 - e)], True)
    return outer.cut(inner)


@functools.lru_cache(None)
def deck_panel():
    return plate(rect_pts(-1.45, 1.45, -1.3, 1.3),
                 [('circ', 0, 0, .1), ('circ', .92, -.9, .1), ('circ', -.3, -.92, .06), ('circ', .6, -.92, .06)],
                 .04, 'XZ')


@functools.lru_cache(None)
def hatch_bolts():
    return bolts_rect(-.38, -.42, .38, .42, .01, .19)


@functools.lru_cache(None)
def heater_coil():
    y = -4.17; z0 = -.4
    p = lambda x, zc: cq.Vector(mm(x), mm(y), mm(z0 + zc))
    e = [cq.Edge.makeLine(p(-.12, -.24), p(1.25, -.24)),
         cq.Edge.makeThreePointArc(p(1.25, -.24), p(1.33, -.16), p(1.25, -.08)),
         cq.Edge.makeLine(p(1.25, -.08), p(0, -.08)),
         cq.Edge.makeThreePointArc(p(0, -.08), p(-.08, 0), p(0, .08)),
         cq.Edge.makeLine(p(0, .08), p(1.25, .08)),
         cq.Edge.makeThreePointArc(p(1.25, .08), p(1.33, .16), p(1.25, .24)),
         cq.Edge.makeLine(p(1.25, .24), p(-.12, .24))]
    return sweep_wire(.022, cq.Wire.assembleEdges(e), 'reservoir heater coil')


# =============================================================================
# 6.2 / 6.3 / 6.4 station
# =============================================================================
FEED_BASE = [(.74, -2.33, .72), (.86, -2.26, .6), (.92, -1.93, -.4), (.92, -1.5, -.72), (.92, -.75, -.9),
             (.92, -.2, -1.3)]
FEED_TOP = FEED_BASE + [(.9, 1.0, -1.31), (.75, 3.65, -1.31), (.55, 4.2, -.95), (.2, 4.35, -.3), (0, 4.4, 0),
                        (0, 4.2, 0)]


def FEED_REAR(y, z):
    return FEED_BASE + [(.55, y - .4, z + .05), (.15, y - .02, z), (.065, y, z)]


def build_chamber(st, typ):
    c = st.sub('CHAMBER')
    dry = typ == 'dry'
    for k, t in ((-1, 'L'), (1, 'R')):
        c.part(f'side_wall_{t}', side_wall(), 'wall', E(k * .75, 0, 0) * T(k * 1.3, 0, 0))
    er = E(0, 0, -.8)
    c.part('rear_wall', rear_wall(), 'wall', er * T(0, 0, -1.1))
    hl = er * T(-.6, 2.45, -1.112) * Ry(math.pi)
    c.part('rear_hatch', box(.86, .95, .012), 'cab', hl)
    c.part('rear_hatch_bolts', hatch_bolts(), 'bolt', hl)
    c.part('rear_hatch_handles_x2', comp([box(.12, .03, .04, (s * .2, 0, .02)) for s in (-1, 1)]), 'dark', hl)
    ef = E(0, 0, 1.6)
    fw = ef * T(0, .4, 1.1) * Rx(-F_ANG)
    for nm, shp, mat in front_wall_parts():
        c.part(nm, shp, mat, fw)
    c.part('badge', box(.42, .14, .02, (.78, .78, 1.108986)), 'dark', ef)
    c.part('badge_label', box(.18, .04, .012, (.68, .78, 1.120986)), 'label', ef)
    c.part('badge_led', sphere(.028, (.92, .78, 1.123986)), 'led', ef)
    c.part('roof', roof(dry), 'wall', E(0, 1.2, 0) * T(0, 3.85, 0))
    eh = E(0, -.42, 0)
    c.part('hopper_flange_x4', comp([box(2.66, .04, .06, (0, .4, s * 1.1)) for s in (-1, 1)] +
                                    [box(.06, .04, 2.2, (s * 1.3, .4, 0)) for s in (-1, 1)]), 'dark', eh)
    c.part('hopper_funnel', funnel(), 'funnel', eh)
    drop = 'chemDrop' if typ == 'chem' else 'dark'
    c.part('drain_spigot', cylY(.07, .32, (0, -.66, 0)), drop, eh)
    if dry:
        c.part('return_line', spanY(.045, -3.68, -.86), stream('dry'))
    else:
        c.part('return_line', spanY(.05, RES['top'] - .05, -.86), drop)


def build_upper_frame(st):
    u = st.sub('UPPER_FRAME')
    for sx, tx in ((-1, 'L'), (1, 'R')):
        for sz, tz in ((-1, 'B'), (1, 'F')):
            prof(u, f'upright_{tx}{tz}', .15, (sx * 1.375, -1.0, sz * 1.175), (sx * 1.375, 3.95, sz * 1.175))
    for y, ty in ((3.875, 'TOP'), (.34, 'LOW')):
        for sz, tz in ((-1, 'B'), (1, 'F')):
            prof(u, f'ring_{ty}_x_{tz}', .15, (-1.3, y, sz * 1.175), (1.3, y, sz * 1.175))
        for sx, tx in ((-1, 'L'), (1, 'R')):
            prof(u, f'ring_{ty}_z_{tx}', .15, (sx * 1.375, y, -1.1), (sx * 1.375, y, 1.1))
    br = []
    for a in (-1, 1):
        for b in (-1, 1):
            br += [lbr(a * 1.3, 3.8, b * 1.252, -a, -1), lbr(a * 1.3, .415, b * 1.252, -a, 1),
                   lbr(a * 1.452, 3.8, b * 1.1, b, -1, True), lbr(a * 1.452, .415, b * 1.1, b, 1, True)]
    u.part('L_brackets_x16', comp(br), 'bracket')


def build_cabinet(st, typ, idx):
    cb = st.sub('CABINET_BAY')
    fr = cb.sub('FRAME')
    for sx, tx in ((-1, 'L'), (1, 'R')):
        for sz, tz in ((-1, 'B'), (1, 'F')):
            prof(fr, f'upright_{tx}{tz}', .3, (sx * 1.3, -4.4, sz * 1.15), (sx * 1.3, -1.0, sz * 1.15))
    for y, ty in ((-1.15, 'TOP'), (-4.25, 'BOT')):
        for sz, tz in ((-1, 'B'), (1, 'F')):
            prof(fr, f'ring_{ty}_x_{tz}', .3, (-1.15, y, sz * 1.15), (1.15, y, sz * 1.15))
        for sx, tx in ((-1, 'L'), (1, 'R')):
            prof(fr, f'ring_{ty}_z_{tx}', .3, (sx * 1.3, y, -1.0), (sx * 1.3, y, 1.0))
    prof(fr, 'back_mid_rail', .3, (-1.15, -2.7, -1.15), (1.15, -2.7, -1.15))
    br = []
    for y, sy in ((-1.3, -1), (-4.1, 1)):
        for a in (-1, 1):
            for b in (-1, 1):
                br += [lbr(a * 1.15, y, b * 1.302, -a, sy), lbr(a * 1.452, y, b * 1.0, b, sy, True)]
    fr.part('L_brackets_x16', comp(br), 'bracket')

    pn = cb.sub('PANELS')
    pn.part('deck', deck_panel(), 'cab', T(0, -1.02, 0))
    pn.part('floor', box(2.88, .03, 2.58, (0, -4.385, 0)), 'cab')
    pn.part('back_panel', box(2.88, 3.36, .02, (0, -2.7, -1.312)), 'cab')
    if idx == 0:
        pn.part('end_panel_L', box(.02, 3.36, 2.58, (-1.462, -2.7, 0)), 'cab')
    if idx == N - 1:
        pn.part('end_panel_R', box(.02, 3.36, 2.58, (1.462, -2.7, 0)), 'cab')

    e = OPT['e']
    for k, t in ((-1, 'L'), (1, 'R')):
        hinge = (k * 1.15 + k * .3 * e, 0, 1.314 + .95 * e)
        d = cb.sub(f'DOOR_{t}', T(*hinge) * Ry(k * 1.62 * e))
        d.part('leaf', box(1.14, 2.76, .02, (-k * .57, -2.7, 0)), 'cab')
        d.part('handle_bar', cylY(.022, .75, (-k * 1.02, -2.7, .07)), 'prof')
        d.part('handle_standoffs_x2', comp([box(.03, .03, .06, (-k * 1.02, -2.7 + s * .32, .035)) for s in (-1, 1)]),
               'prof')
        d.part('hinge_barrels_x3', comp([cylY(.028, .22, (0, -2.7 + o, .01)) for o in (-1.0488, 0, 1.0488)]), 'steel')
        d.part('louvres_x6', comp([box(.627, .025, .008, (-k * .57, -3.6 + i * .14, .014)) for i in range(6)]), 'dark')

    for nm, sw, a, x, z in (('FL', True, -1, -1.28, 1.13), ('FR', True, 1, 1.28, 1.13),
                            ('BL', False, 0, -1.28, -1.13), ('BR', False, 0, 1.28, -1.13)):
        cb.sub(f'CASTER_{nm}', T(x, CAB_BOT, z)).parts_from(caster_parts(sw, a))

    if typ in WET:
        ps = cb.sub('PUMP_SHELF')
        ps.part('shelf', box(.7, .03, .6, (.55, -2.41, .72)), 'cab')
        for x, t in ((.25, 'L'), (.85, 'R')):
            prof(ps, f'post_{t}', .06, (x, -4.37, .96), (x, -2.425, .96))

    cab = cb.sub('CABLES')
    pre = st.name
    if typ in WET:
        cab.part('pump_motor_cable', tube(.014, [(.6, -1.45, -.92), (.58, -1.7, -.3), (.455, -1.4, .692),
                                                 (.435, -1.68, .792)], pre + ' pump cable'), 'cable')
    if typ == 'us':
        cab.part('transducer_cable', tube(.014, [(-.3, -1.45, -.92), (-.3, -.8, -.92), (-.3, .1, -.55),
                                                 (-.25, .55, -.3)], pre + ' US cable'), 'cable')
    if typ == 'dry':
        cab.part('fan_heater_cable', tube(.014, [(.6, -1.45, -.92), (.6, -.8, -.92), (.6, -.3, -1.31),
                                                 (.6, 1.2, -1.32), (.6, 3.65, -1.32), (.45, 3.97, -.7),
                                                 (.18, 3.97, -.22)], pre + ' dry cable'), 'cable')


def build_rails(st):
    r = st.sub('RAILS')
    for s, t in ((-1, 'B'), (1, 'F')):
        r.part(f'rail_{t}', box(2.53, .06, .07, (0, 2.82, s * .6)), 'rail')
        r.part(f'lip_{t}', box(2.53, .08, .02, (0, 2.87, s * .645)), 'rail')
        r.part(f'rollers_{t}_x13', arr(cylZ(ROLL_R, .045), [(-1.185 + .19 * n, 2.843, s * .585) for n in range(13)]),
               'roller')
    r.part('wall_brackets_x4', arr(box(.08, .05, .362536),
                                   [(a * .9, 2.82, s * (.635 + .181268)) for a in (-1, 1) for s in (-1, 1)]), 'dark')


def build_side_doors(st):
    sd = st.sub('SIDE_DOORS')
    for k, t in ((-1, 'L'), (1, 'R')):
        d = sd.sub(f'DOOR_{t}', E(k * 1.0, 0, 0))
        d.part('guillotine_plate', box(.025, .98, 1.56, (k * 1.332, 2.62, 0)), 'door')
        d.part('seal_bar', box(.012, .05, 1.46, (k * 1.346, 2.19, 0)), 'dark')
        d.part('guide_posts_x2', comp([box(.03, 2.16, .03, (k * 1.33, 2.08, s * .805)) for s in (-1, 1)]), 'dark')
        d.part('actuator', cylY(.04, .5, (k * 1.332, .8, 0)), 'dark')
        d.part('rod', spanY(.018, 1.05, 2.13, k * 1.332, 0), 'steel')


def hangers(pr, y0, ex=I):
    pr.part('hanger_rods_x4', comp([spanY(.014, y0, 3.85, sx * .62, sz * .38) for sx in (-1, 1) for sz in (-1, 1)]),
            'steel', ex)
    pr.part('hanger_clips_x4', arr(box(.07, .02, .07), [(sx * .62, 3.825, sz * .38) for sx in (-1, 1) for sz in (-1, 1)]),
            'dark', ex)


def build_process(st, typ):
    pr = st.sub('PROCESS')
    lod = OPT['lod']
    if typ == 'wash':
        y0 = floorL(.5, .3)
        xz = [(sx * .5, sz * .3) for sx in (-1, 1) for sz in (-1, 1)]
        pr.part('lift_guides_x4', comp([spanY(.045, y0, 1.38, x, z) for x, z in xz]), 'dark')
        pr.part('lift_rods_x4', comp([spanY(.024, 1.28, 1.38, x, z) for x, z in xz]), 'steel')
        pr.part('tank_base', box(1.30, .04, .90, (0, 1.40, 0)), 'dark')
        pr.part('glass_basin', basin(1.24, .78, .84, .03, (0, 1.42, 0)), 'glass')
        pr.part('drain_fitting', cylY(.05, .05, (.4, 1.355, .2)), 'manifold')
        if OPT['liquids']:
            pr.part('water', box(1.21, .76, .81, (0, 1.42 + .38, 0)), 'water')
        en = E(0, .4, 0)
        pr.part('nozzle_plate', box(1.56, .06, 1.06, (0, 3.2, 0)), 'manifold', en)
        if lod != 'low':
            pr.part('nozzles_x96', arr(cone(.018, .06, (0, 0, 0), (0, -1, 0)), [(x, 3.17, z) for x, z in TIPS]),
                    'manifold', en)
        pr.part('inlet_pipe', spanY(.06, 3.23, 4.15), 'manifold', en)
        pr.part('inlet_cap', cylY(.045, .05, (0, 4.17, 0)), 'alu', en)
        hangers(pr, 3.23, en)
    elif typ in ('chem', 'rinse'):
        end = bolted(pr, 'MANIFOLD_TOP', TY + .29, 1)
        pr.part('inlet_pipe', spanY(.065, end, 4.15), 'cover')
        pr.part('inlet_cap', cylY(.045, .05, (0, 4.17, 0)), 'alu')
        hangers(pr, end)
        low = bolted(pr, 'MANIFOLD_LOW', LOW_Y, -1)
        pr.part('down_pipe', spanY(.065, 1.2, low), 'cover')
        pr.part('elbow', sphere(.075, (0, 1.2, 0)), 'cover')
        pr.part('rear_pipe', cylZ(.05, 1.35, (0, 1.2, -.675)), 'cover')
        pr.part('rear_pipe_end', sphere(.06, (0, 1.2, -1.35)), 'cover')
        y0 = floorL(.62, .4)
        pr.part('support_posts_x4', comp([box(.035, low - y0, .035, (sx * .62, (y0 + low) / 2, sz * .4))
                                          for sx in (-1, 1) for sz in (-1, 1)]), 'dark')
    elif typ == 'us':
        stand = pr.sub('STAND')
        stand.part('top_plate', box(1.5, .04, 1.0, (0, .5, 0)), 'stand')
        yb = -.015385
        for sx, tx in ((-1, 'L'), (1, 'R')):
            for sz, tz in ((-1, 'B'), (1, 'F')):
                prof(stand, f'leg_{tx}{tz}', .08, (sx * .7, yb, sz * .45), (sx * .7, .48, sz * .45), 'stand')
        stand.part('foot_pads_x4', arr(box(.16, .02, .16), [(sx * .7, yb + .01, sz * .45)
                                                            for sx in (-1, 1) for sz in (-1, 1)]), 'stand')
        for z, tz in ((-.45, 'B'), (.45, 'F')):
            prof(stand, f'cross_{tz}', .06, (-.66, .12, z), (.66, .12, z), 'stand')
            prof(stand, f'diag_L_{tz}', .05, (-.66, .15, z), (0, .46, z), 'stand')
            prof(stand, f'diag_R_{tz}', .05, (.66, .15, z), (0, .46, z), 'stand')
        stand.part('name_plate', box(.36, .12, .012, (.4, .38, .5)), 'cab')
        xz = [(sx * .5, sz * .3) for sx in (-1, 1) for sz in (-1, 1)]
        pr.part('lift_guides_x4', comp([spanY(.045, .52, 1.15, x, z) for x, z in xz]), 'dark')
        pr.part('lift_rods_x4', comp([spanY(.024, 1.05, 1.15, x, z) for x, z in xz]), 'steel')
        pr.part('transducer_housing', box(1.32, .2, .92, (0, 1.25, 0)), 'dark')
        pr.part('transducers_x6', arr(cylY(.14, .03), [(x, 1.365, z) for x in (-.4, 0, .4) for z in (-.2, .2)]),
                'transducer')
        pr.part('glass_basin', basin(1.24, .85, .84, .03, (0, 1.35, 0)), 'glass')
        pr.part('fill_inner_pipe', cylY(.03, .78, (0, .76, -.25)), 'manifold')
        pr.part('fill_sleeve', spanY(.045, .2, 1.10, 0, -.25), 'manifold')
        pr.part('fill_elbow_1', sphere(.06, (0, .2, -.25)), 'manifold')
        pr.part('fill_rear_pipe', cylZ(.045, 1.1, (0, .2, -.80)), 'manifold')
        pr.part('fill_elbow_2', sphere(.06, (0, .2, -1.35)), 'manifold')
        pr.part('roof_vent_stub', cylY(.06, .1, (0, 3.9, 0)), 'dark')
        pr.part('roof_conduit', cylZ(.025, 1.3, (0, 3.93, -.62)), 'dark')
    elif typ == 'dry':
        lift = pr.sub('LIFT')
        lift.part('pads_x4', arr(box(.08, .04, .05), [(sx * .45, 2.7695, sz * .4575) for sx in (-1, 1)
                                                      for sz in (-1, 1)]), 'dark')
        lift.part('bars_x_x2', arr(cylX(.022, 1.24), [(0, 2.7295, s * .4575) for s in (-1, 1)]), 'steel')
        lift.part('bars_z_x2', arr(cylZ(.022, .915), [(s * .62, 2.7295, 0) for s in (-1, 1)]), 'steel')
        lift.part('columns_x2', comp([spanY(.025, -.62, 2.7295, s * .62, -.4575) for s in (-1, 1)]), 'steel')
        lift.part('guide_bushings_x2', arr(cylY(.05, .03), [(s * .62, -.0558, -.4575) for s in (-1, 1)]), 'roller')
        lift.part('actuator', box(1.6, .3, .4, (0, -.77, -.4575)), 'dark')
        lift.part('actuator_motor', cylX(.1, .42, (1.0, -.77, -.4575)), 'dark')

        du = pr.sub('DUCT', E(0, .5, 0))
        du.part('cross_duct', box(.36, .22, 1.76, (0, 3.35, 0)), 'duct')
        du.part('intake_neck', box(.34, .43, .26, (0, 3.675, 0)), 'duct')
        du.part('flanges_x2', comp([box(.46, .02, .38, (0, y, 0)) for y in (3.9, 3.23)]), 'duct2')
        du.part('flange_bolts_x8', arr(cylY(.018, .02), [(sx * .19, y, sz * .15) for y in (3.92, 3.21)
                                                          for sx in (-1, 1) for sz in (-1, 1)]), 'bolt')
        du.part('diffuser_slats_x5', arr(box(.012, .012, .3), [(-.12 + k * .06, 3.215, 0) for k in range(5)]), 'dark')
        for k, t in ((-1, 'B'), (1, 'F')):
            z = k * .78
            du.part(f'upper_leg_{t}', box(.36, .18, .2, (0, 3.15, z)), 'duct')
            du.part(f'outlet_elbow_{t}', box(.36, .30, .2, (0, 2.57, z)), 'duct')
            du.part(f'inward_stub_{t}', box(.36, .30, .06, (0, 2.57, k * .65)), 'duct')
            du.part(f'outlet_flange_{t}', box(.46, .40, .02, (0, 2.57, k * .615)), 'duct2')
            du.part(f'outlet_flange_bolts_{t}_x4', arr(cylZ(.016, .02), [(sx * .19, 2.57 + sy * .16, k * .603)
                                                                       for sx in (-1, 1) for sy in (-1, 1)]), 'bolt')
            fi = pr.sub(f'FILTER_{t}', E(0, .25, k * .55))
            fi.part('frames_x2', comp([box(.40, .02, .24, (0, y, z)) for y in (3.05, 2.87)]), 'dark')
            fi.part('posts_x4', arr(box(.02, .16, .02), [(sx * .19, 2.96, z + sz * .11) for sx in (-1, 1)
                                                         for sz in (-1, 1)]), 'dark')
            pleat = box(.006, .16, .22)
            fi.part('pleats_x12', comp([pleat.moved(T(-.17 + j * .031, 2.96, z) * Ry(.3 if j % 2 == 0 else -.3))
                                        for j in range(12)]), 'hepa')
            he = pr.sub(f'HEATER_{t}', E(0, 0, k * .55))
            he.part('plates_x2', comp([box(.40, .015, .24, (0, y, z)) for y in (2.855, 2.725)]), 'dark')
            he.part('sides_x2', comp([box(.015, .13, .24, (s * .19, 2.79, z)) for s in (-1, 1)]), 'dark')
            he.part('fins_x9', arr(box(.005, .11, .2), [(-.16 + j * .04, 2.79, z) for j in range(9)]), 'alu')
            he.part('elements_x2', arr(cylX(.012, .36), [(0, 2.79, z + s * .05) for s in (-1, 1)]), 'heater')
            he.part('terminal', box(.06, .06, .06, (.23, 2.79, z)), 'dark')
            pr.sub(f'FAN_{t}', T(0, 2.57, k * .57) * Rx(-k * math.pi / 2) * E(0, -.45, 0)).parts_from(
                fan_parts(.38, .07))
        pr.sub('FAN_TOP', E(0, 2.0, 0) * T(0, 3.95, 0)).parts_from(fan_parts(.46, .08))


def build_pump_tubing_reservoir(st, typ):
    tube_mat = 'tubeChem' if typ == 'chem' else 'tube'
    pu = st.sub('PUMP', E(0, 0, 1.6) * T(*PUMPP))
    for sname, plist, ex in pump_parts():
        pu.sub(sname, E(0, ex, 0)).parts_from(plist, override={'TUBE': tube_mat})

    tb = st.sub('TUBING')
    pre = st.name
    if typ in ('wash', 'chem', 'rinse'):
        tb.part('feed_top', tube(.026, FEED_TOP, pre + ' feed_top'), tube_mat)
    if typ in ('chem', 'rinse'):
        tb.part('feed_rear', tube(.026, FEED_REAR(1.2, -1.35), pre + ' feed_rear'), tube_mat)
        tb.part('tee', sphere(.036, (.74, -2.33, .72)), 'alu')
    if typ == 'us':
        tb.part('feed_rear', tube(.026, FEED_REAR(.2, -1.35), pre + ' feed_rear'), tube_mat)
    tb.part('suction', tube(.026, [(.6, -2.33, .58), (.6, -2.30, .3), (.6, -2.40, 0), (.6, -2.49, -.05),
                                   (.6, -4.0, -.05)], pre + ' suction'), tube_mat)
    tb.part('suction_fitting', cylY(.05, .06, (.6, -2.52, -.05)), 'alu')

    z0 = -.4
    rs = st.sub('RESERVOIR', E(0, 0, 1.7))
    rs.part('base_frame', box(2.3, .06, 1.1, (0, -4.33, z0)), 'frame')
    rs.part('glass_tank', basin(2.2, 1.75, 1.0, .04, (0, -4.3, z0)), 'glass')
    rs.part('corner_posts_x4', arr(box(.045, 1.75, .045), [(sx * 1.1, -3.425, z0 + sz * .5)
                                                          for sx in (-1, 1) for sz in (-1, 1)]), 'frame')
    rs.part('lid', box(2.24, .03, 1.04, (0, -2.535, z0)), 'steel')
    rs.part('lid_rails_x2', comp([box(2.24, .05, .05, (0, -2.495, z0 + s * .51)) for s in (-1, 1)]), 'frame')
    rs.part('tag_plate', box(.3, .12, .012, (.55, -2.75, .108)), 'dark')
    rs.part('drain_valve', cylX(.03, .12, (1.16, -4.24, z0)), 'manifold')
    rs.part('temp_probe', cylY(.012, 1.63, (-.3, -3.365, -.1)), 'steel')
    rs.part('temp_probe_head', box(.07, .05, .07, (-.3, -2.495, -.1)), 'dark')
    if OPT['liquids']:
        rs.part('liquid', box(2.17, 1.45, .97, (0, -4.29 + .725, z0)), 'water')
    he = rs.sub('HEATER', T(-.9, 0, 0) * E(0, .95, 0))
    he.part('head', box(.04, .26, .62, (-.14, -4.15, z0)), 'dark')
    he.part('junction_box', box(.14, .16, .3, (-.24, -4.15, z0)), 'dark')
    he.part('terminal_latches_x2', arr(box(.03, .04, .04), [(-.32, -4.11, z0 + s * .08) for s in (-1, 1)]), 'latch')
    he.part('coil_supports_x2', arr(box(.03, .08, .56), [(x, -4.24, z0) for x in (.35, .95)]), 'dark')
    he.part('coil', heater_coil(), 'coil')


def build_station(i, typ, xc):
    st = Node(f"S{i + 1}_{typ}", T(xc, 0, 0))
    build_chamber(st, typ)
    build_upper_frame(st)
    build_cabinet(st, typ, i)
    build_rails(st)
    build_side_doors(st)
    build_process(st, typ)
    if typ in WET:
        build_pump_tubing_reservoir(st, typ)
    else:
        st.sub('DRAIN_JUG', T(0, CAB_BOT + .04, 0)).parts_from(jug_parts('dry'))
    if OPT['racks']:
        st.sub('RACK_96', T(0, TY, 0)).parts_from(rack_parts())
    return st


# =============================================================================
# 6.5 LINE
# =============================================================================
def build_table(line, kind, X):
    k = -1 if kind == 'entry' else 1
    gx = X[0] - 1.365 if k < 0 else X[-1] + 1.365
    t = line.sub('ENTRY_TABLE' if k < 0 else 'EXIT_TABLE', T(gx, 0, 0))
    m = (lambda x: x) if k < 0 else (lambda x: -x)
    st = 'inlet' if k < 0 else STATIONS[-1]
    for s, tz in ((-1, 'B'), (1, 'F')):
        t.part(f'rail_{tz}', box(2.585, .06, .07, (m(-1.2925), 2.82, s * .6)), 'rail')
        t.part(f'lip_{tz}', box(2.585, .08, .02, (m(-1.2925), 2.87, s * .645)), 'rail')
        xs = [-2.505 + .19 * n for n in range(13)] if k < 0 else [.08 + .19 * n for n in range(13)]
        t.part(f'rollers_{tz}_x13', arr(cylZ(ROLL_R, .045), [(x, 2.843, s * .585) for x in xs]), 'roller')
    t.part('cantilever_arms_x4', arr(box(.06, .05, .55), [(m(x), 2.765, s * .86) for x in (-2.435, -.6)
                                                          for s in (-1, 1)]), 'prof')
    for z, tz in ((-1.12, 'B'), (1.12, 'F')):
        prof(t, f'table_bar_{tz}', .06, (m(-.035), 2.765, z), (m(-2.435), 2.765, z))
        prof(t, f'table_strut_{tz}', .05, (m(-2.1915), 2.735, z), (m(-.035), 1.05, z))
        t.part(f'hinge_barrels_{tz}_x2', arr(cylY(.035, .12), [(m(-.035), y, z) for y in (2.685, 1.05)]), 'prof')
    xt = m(-1.2425)
    t.sub('TROUGH', T(xt, 2.18, 0)).parts_from(trough_parts(2.3, st))
    jx, jy = (-.27, -3.4) if k < 0 else (.27, -4.12)
    t.sub('JUG', T(jx, jy, .5)).parts_from(jug_parts(st))
    t.part('jug_shelf', box(.34, .03, .5, (jx, jy - .015, .5)), 'prof')
    t.part('shelf_posts_x2', arr(box(.03, .3, .03), [(m(-.17), jy - .16, .5 + s * .2) for s in (-1, 1)]), 'prof')
    jt = jy + .66
    pts = [(xt, 2.11, .99), (xt, .98, .99), (xt, jt + .9, .99), (.4 * xt + .6 * jx, jt + .5, .7),
           (jx, jt + .25, .45), (jx, jt + .02, .42)]
    t.part('down_pipe', tube(.022, pts, f'{kind} down-pipe'), 'ss')


def build_bridges(line, X):
    for i in range(1, N):
        b = line.sub(f'BRIDGE_{i}', T((X[i - 1] + X[i]) / 2, 0, 0))
        st = STATIONS[i - 1]
        b.part('rail_stubs_x2', comp([box(.17, .06, .07, (0, 2.82, s * .6)) for s in (-1, 1)]), 'rail')
        b.part('rail_stub_lips_x2', comp([box(.17, .08, .02, (0, 2.87, s * .645)) for s in (-1, 1)]), 'rail')
        b.sub('TROUGH', T(0, 2.18, 0)).parts_from(trough_parts(.18, st))
        b.sub('JUG', T(0, -4.09, .5)).parts_from(jug_parts(st))
        b.part('down_pipe', tube(.022, [(0, 2.11, .99), (0, 1.18, .99), (0, -2.83, .99), (0, -3.18, .6),
                                        (0, -3.41, .42)], f'bridge {i} down-pipe'), 'ss')


def warning_sign(node, nm, size, c, facing):
    x, y, z = c
    h = size * .86
    sgn = 1 if facing > 0 else -1
    tri = [cq.Vector(0, mm(y - h / 2), mm(z - size / 2)), cq.Vector(0, mm(y - h / 2), mm(z + size / 2)),
           cq.Vector(0, mm(y + h / 2), mm(z))]
    plate_s = cq.Solid.extrudeLinear(cq.Wire.makePolygon(tri, close=True), [], cq.Vector(sgn * mm(.006), 0, 0))
    node.part(nm, plate_s.translate((mm(x - sgn * .003), 0, 0)), 'yellow')
    s = h * .5
    bolt = [(.05, .5), (-.15, -.02), (.02, -.02), (-.05, -.5), (.15, .06), (-.02, .06)]
    bpts = [cq.Vector(0, mm(y - h * .1 + s * b), mm(z + s * a)) for a, b in bolt]
    bshape = cq.Solid.extrudeLinear(cq.Wire.makePolygon(bpts, close=True), [], cq.Vector(sgn * mm(.004), 0, 0))
    node.part(nm + '_bolt', bshape.translate((mm(x + sgn * .003), 0, 0)), 'black')


def build_ebox(line, X):
    lod = OPT['lod']
    EY = -2.15; dY = -1.41; pY = rY = -2.25; pZ = -.3; rZ = .55; eY = -2.15; eZ = -.6
    eb = line.sub('EBOX', T(X[-1] + 1.45, 0, 0))
    en = eb.sub('ENCLOSURE')
    en.part('back', box(.02, 2, 1.8, (.03, EY, 0)), 'ebox')
    en.part('top', box(.34, .02, 1.8, (.2, EY + .99, 0)), 'ebox')
    en.part('bottom', box(.34, .02, 1.8, (.2, EY - .99, 0)), 'ebox')
    en.part('sides_x2', comp([box(.34, 2, .02, (.2, EY, s * .89)) for s in (-1, 1)]), 'ebox')
    en.part('gasket_ring_x4', comp([box(.01, .025, 1.76, (.37, EY + s * .975, 0)) for s in (-1, 1)] +
                                   [box(.01, 1.96, .025, (.37, EY, s * .875)) for s in (-1, 1)]), 'gasket')
    en.part('mounting_lugs_x4', arr(box(.03, .1, .12), [(.015, EY + sy * .82, sz * .95) for sy in (-1, 1)
                                                        for sz in (-1, 1)]), 'prof')
    zs = (-.6, -.3, 0, .3, .6)
    en.part('cable_glands_x5', arr(cylY(.035, .06), [(.17, -3.18, z) for z in zs]), 'chip')
    en.part('gland_cables_x5', arr(cylY(.02, .18), [(.17, -3.30, z) for z in zs]), 'cable')
    en.part('feed_cable_to_trunk', tube(.03, [(.17, -3.18, -.3), (.17, -3.5, -.3), (0, -3.55, -.6),
                                              (-.25, -3.35, -.9), (-.3, -1.45, -.92)], 'ebox feed cable'), 'cable')

    cv = eb.sub('COVER', E(1.35, 0, 0))
    cv.part('cover', box(.025, 2, 1.8, (.375, EY, 0)), 'ebox')
    warning_sign(cv, 'warning_sign', .32, (.389, EY + .62, 0), +1)
    for z, mat, t in ((-.2, 'ledG', 'G'), (0, 'ledA', 'A'), (.2, 'ledB', 'B')):
        cv.part(f'indicator_led_{t}', sphere(.03, (.395, EY + .15, z)), mat)
    cv.part('handle', box(.02, .12, .05, (.397, EY, .78)), 'prof')
    cv.part('hinges_x2', arr(cylY(.02, .1), [(.375, EY + s * .7, -.9) for s in (-1, 1)]), 'steel')

    mp = eb.sub('MOUNT_PLATE', E(.12, 0, 0))
    mp.part('plate', box(.012, 1.88, 1.68, (.046, EY, 0)), 'galv')
    mp.part('bolts_x4', arr(cylX(.02, .015), [(.055, EY + sy * .9, sz * .8) for sy in (-1, 1) for sz in (-1, 1)]),
            'bolt')
    teeth = []
    for n, y in enumerate((EY + .46, EY - .66), start=1):
        mp.part(f'wire_duct_{n}', box(.1, .09, 1.58, (.105, y, 0)), 'trunk')
        teeth += [box(.102, .014, .012, (.106, y + .03, -.75 + i * .115)) for i in range(14)]
    mp.part('wire_duct_teeth_x28', comp(teeth), 'chip')

    dp = eb.sub('DIN_POWER', E(.42, 0, 0))
    dp.part('din_rail', box(.015, .035, 1.5, (.06, dY, 0)), 'steel')
    dp.part('psu_24V', box(.13, .36, .3, (.12, dY, -.58)), 'galv')
    dp.part('psu_vent_slots_x7', arr(box(.004, .016, .24), [(.187, dY - .12 + i * .035, -.58) for i in range(7)]),
            'dark')
    dp.part('psu_screws_x5', arr(cylX(.012, .012), [(.18, dY - .16, -.68 + i * .05) for i in range(5)]), 'steel')
    dp.part('psu_led', sphere(.012, (.19, dY + .14, -.47)), 'ledG')
    dp.part('breaker_2P', box(.12, .3, .1, (.11, dY, -.33)), 'breaker')
    dp.part('breaker_toggle', box(.03, .06, .05, (.18, dY + .02, -.33)), 'dark')
    dp.part('dcdc_pcb', box(.012, .22, .3, (.085, dY, -.08)), 'pcbBlue')
    dp.part('dcdc_ic', box(.05, .08, .08, (.115, dY + .02, -.13)), 'chip')
    dp.part('dcdc_caps_x2', arr(cylX(.025, .06), [(.12, dY + s * .06, .03) for s in (-1, 1)]), 'capNavy')
    dp.part('dcdc_cap_tops_x2', arr(cylX(.026, .004), [(.151, dY + s * .06, .03) for s in (-1, 1)]), 'alu')
    dp.part('dcdc_mini_relay', box(.02, .03, .03, (.1, dY - .07, -.17)), 'relay')
    groups = {'galv': [], 'wB': [], 'earth': []}
    screws = []
    for i in range(12):
        z = .15 + i * .055
        key = 'earth' if i == 11 else ('wB' if i % 3 == 2 else 'galv')
        groups[key].append(box(.09, .13, .045, (.105, dY, z)))
        screws += [cylX(.012, .012, (.152, dY + s * .04, z)) for s in (-1, 1)]
    dp.part(f'terminal_blocks_grey_x{len(groups["galv"])}', comp(groups['galv']), 'galv')
    dp.part(f'terminal_blocks_blue_x{len(groups["wB"])}', comp(groups['wB']), 'wB')
    dp.part('terminal_block_earth', comp(groups['earth']), 'earth')
    dp.part('terminal_screws_x24', comp(screws), 'steel')

    pc = eb.sub('MAIN_PCB', E(.7, 0, 0))
    pc.part('board', box(.016, .72, 1.1, (.1, pY, pZ)), 'pcb')
    pc.part('standoffs_x6', arr(cylX(.018, .05), [(.067, pY + sy * .32, pZ + dz) for sy in (-1, 1)
                                                  for dz in (-.5, 0, .5)]), 'gear')
    pc.part('esp32_headers_x2', arr(box(.035, .025, .42), [(.126, eY + s * .085, eZ) for s in (-1, 1)]), 'chip')
    pc.part('esp32_carrier', box(.012, .2, .46, (.15, eY, eZ)), 'pcbBlack')
    pc.part('esp32_rf_shield', box(.014, .13, .16, (.162, eY, eZ - .13)), 'motor')
    pc.part('esp32_antenna', box(.004, .12, .045, (.158, eY, eZ - .255)), 'gear')
    pc.part('esp32_usb', box(.03, .05, .05, (.165, eY, eZ + .21)), 'motor')
    pc.part('esp32_chip', box(.008, .05, .05, (.16, eY, eZ + .06)), 'chip')
    ics = [(-.12, -.2, .09, .09), (-.24, .05, .04, .08), (-.24, .17, .04, .08), (-.24, .29, .04, .08),
           (.02, .3, .05, .1), (.14, .06, .04, .08)]
    pc.part('ics_x6', comp([box(.008, h, w, (.112, pY + dy, pZ + dz)) for dy, dz, h, w in ics]), 'chip')
    if lod != 'low':
        pins = []
        pin = box(.004, .01, .006)
        for dy, dz, h, w in ics:
            n = max(3, jsround(w / .02))
            for s in (-1, 1):
                for j in range(n):
                    pins.append(pin.moved(T(.109, pY + dy + s * (h / 2 + .005), pZ + dz - w / 2 + (j + .5) * w / n)))
        pc.part(f'ic_pins_x{len(pins)}', comp(pins), 'steel')
        smd = box(.005, .012, .024)
        pc.part('smd_parts_x34', comp([smd.moved(T(.11, pY - .32 + ((i * 37) % 60) / 100,
                                                     pZ - .48 + ((i * 53) % 95) / 100)) for i in range(34)]), 'chip')
        pc.part('pin_header_pins_x16', arr(box(.03, .006, .006), [(.13, pY + .31, pZ - .17 + i * .025)
                                                                  for i in range(16)]), 'gear')
    pc.part('regulator', box(.02, .06, .04, (.12, pY + .2, pZ + .42)), 'chip')
    pc.part('regulator_fins_x5', arr(box(.06, .08, .006), [(.15, pY + .22, pZ + .38 + i * .016) for i in range(5)]),
            'alu')
    caps = [(.15, -.05), (.15, .12), (-.05, .42), (-.15, .42)]
    pc.part('electrolytics_x4', arr(cylX(.025, .06), [(.138, pY + dy, pZ + dz) for dy, dz in caps]), 'capNavy')
    pc.part('electrolytic_tops_x4', arr(cylX(.026, .004), [(.169, pY + dy, pZ + dz) for dy, dz in caps]), 'alu')
    for i, (mat, t) in enumerate((('ledG', 'G'), ('ledA', 'A'), ('ledR', 'R'), ('ledB', 'B'))):
        pc.part(f'led_{t}', sphere(.009, (.112, pY + .3, pZ + .32 + i * .03)), mat)
    pc.part('pin_header', box(.02, .025, .4, (.12, pY + .31, pZ + .02)), 'chip')
    pc.part('jst_x5', arr(box(.03, .05, .07), [(.125, pY + .28, pZ - .5 + i * .085 + (.6 if i > 2 else 0))
                                               for i in range(5)]), 'jst')
    pc.part('screw_terminal', box(.05, .06, .56, (.125, pY - .32, pZ - .18)), 'term')
    pc.part('screw_terminal_screws_x10', arr(cylX(.011, .01), [(.152, pY - .32, pZ - .43 + i * .055)
                                                               for i in range(10)]), 'steel')

    rb = eb.sub('RELAY_BOARD', E(.95, 0, 0))
    rb.part('board', box(.014, .6, .46, (.1, rY, rZ)), 'pcbBlue')
    rb.part('standoffs_x4', arr(cylX(.016, .05), [(.067, rY + sy * .27, rZ + sz * .2) for sy in (-1, 1)
                                                  for sz in (-1, 1)]), 'gear')
    ys = [rY + .2 - i * .135 for i in range(4)]
    rb.part('relays_x4', arr(box(.07, .11, .09), [(.145, y, rZ - .08) for y in ys]), 'relay')
    rb.part('drivers_x4', arr(box(.006, .02, .008), [(.112, y, rZ + .06) for y in ys]), 'chip')
    rb.part('leds_x4', arr(sphere(.008), [(.112, y, rZ + .1) for y in ys]), 'ledR')
    rb.part('terminal_strip', box(.05, .52, .07, (.13, rY, rZ + .16)), 'wB')
    rb.part('terminal_screws_x8', arr(cylX(.011, .01), [(.157, rY - .23 + i * .066, rZ + .16) for i in range(8)]),
            'steel')
    rb.part('mosfet', box(.02, .07, .05, (.12, rY - .24, rZ - .08)), 'chip')
    rb.part('mosfet_fins_x4', arr(box(.05, .07, .006), [(.145, rY - .24, rZ - .1 + i * .014) for i in range(4)]),
            'alu')

    if lod != 'low':
        hn = eb.sub('HARNESS', E(.7, 0, 0))
        for i, wc in enumerate(('wR', 'wK', 'wB', 'wY', 'wW')):
            o = i * .012
            runs = [
                [(.13, dY - .16, -.66 + o), (.12, EY + .48, -.6 + o), (.12, EY + .48, -.2 + o),
                 (.13, pY + .3, pZ + .02 + 2 * o)],
                [(.15, dY - .06, .3 + i * .06), (.12, EY + .48, .35 + o), (.12, EY + .48, .5 + o),
                 (.15, rY + .25, rZ + .16 - o)],
                [(.15, pY - .35, pZ - .4 + i * .06), (.12, EY - .64, pZ - .4 + o), (.12, EY - .64, .7 + o),
                 (.16, EY - .64, .75), (.17, EY - .95, .3 + (i - 2) * .1)]]
            for r, pts in enumerate(runs, start=1):
                hn.part(f'wire_run{r}_{wc}', tube(.007, pts, f'harness run{r} {wc}'), wc)
        hn.part('cable_ties_x3', comp([torus(.03, .006, (.12, EY + .48, z), 'x') for z in (-.45, -.3, .42)]), 'wK')


def build_utility(line, X):
    uY = -1.95
    u = line.sub('UTILITY_PANEL', T(X[0] - 1.45, 0, 0))
    u.part('plate', box(.03, .95, 1.1, (-.015, uY, -.35)), 'ebox')
    warning_sign(u, 'warning_sign', .24, (-.032, uY + .27, -.62), -1)
    u.part('power_inlet', cylX(.07, .05, (-.05, uY + .27, -.25)), 'chip')
    u.part('power_pins_x2', arr(cylX(.008, .02), [(-.08, uY + .29, -.25 + s * .02) for s in (-1, 1)]), 'alu')
    for z, mat, t in ((-.65, 'portB', 'water_in'), (-.35, 'portR', 'hot_in'), (-.05, 'portO', 'chem_in')):
        u.part(f'port_ring_{t}', torus(.055, .018, (-.04, uY - .2, z), 'x'), mat)
        u.part(f'port_nipple_{t}', cylX(.035, .08, (-.06, uY - .2, z)), 'alu')


def build_line(X):
    line = Node('LINE')
    timings = {}

    def trunk():
        line.sub('CABLE_TRUNK').part('trunk', box((X[-1] + 1.1) - (X[0] - 1.1), .1, .09,
                                                  ((X[0] + X[-1]) / 2, -1.45, -.92)), 'trunk')
    for nm, fn in (('ENTRY_TABLE', lambda: build_table(line, 'entry', X)),
                   ('EXIT_TABLE', lambda: build_table(line, 'exit', X)),
                   ('BRIDGES', lambda: build_bridges(line, X)),
                   ('CABLE_TRUNK', trunk),
                   ('EBOX', lambda: build_ebox(line, X)),
                   ('UTILITY_PANEL', lambda: build_utility(line, X))):
        t0 = time.time(); fn(); timings[nm] = time.time() - t0
    return line, timings


# =============================================================================
# build
# =============================================================================
def build():
    e = OPT['e']
    X = [(i - (N - 1) / 2) * P * (1 + .75 * e) for i in range(N)] if e else list(X0)
    root = Node('circolab_pipette_cleaner', cq.Location(cq.Vector(0, 0, 535), cq.Vector(1, 0, 0), 90))
    timings = {}
    t0 = time.time()
    line, lt = build_line(X)
    timings['LINE'] = time.time() - t0
    root.kids.append(line)
    for i, typ in enumerate(STATIONS):
        t0 = time.time()
        root.kids.append(build_station(i, typ, X[i]))
        timings[f'S{i + 1}_{typ}'] = time.time() - t0
    return root, timings, lt


# =============================================================================
# 8. checks
# =============================================================================
RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f" -- {detail}" if detail else ""))


def bbox_of(shapes):
    return cq.Compound.makeCompound(shapes).BoundingBox()


def check_geometry(root):
    bad = []
    seen = {}
    for n, sh, c, loc in root.walk():
        key = id(sh)
        if key in seen:
            if seen[key]:
                bad.append(f"{n}: {seen[key]}")
            continue
        msg = ""
        try:
            if sh is None or sh.isNull():
                msg = "null shape"
            elif not sh.isValid() or not BRepCheck_Analyzer(sh.wrapped).IsValid():
                msg = "invalid B-Rep"
            else:
                sols = sh.Solids()
                if not sols:
                    msg = "no solids (empty)"
                elif any(s.Volume() <= 1e-6 for s in sols):
                    msg = "zero/negative-volume solid"
        except Exception as ex:
            msg = f"exception {ex}"
        seen[key] = msg
        if msg:
            bad.append(f"{n}: {msg}")
    check("2 geometry validity (non-null, valid, positive-volume solids)", not bad,
          f"{len(seen)} unique shapes checked" + ("; " + "; ".join(bad[:15]) if bad else ""))


def check_names(root):
    names = root.all_names()
    dup = sorted({n for n in names if names.count(n) > 1}) if len(names) != len(set(names)) else []
    badre = [n for n in names if not NAME_RE.match(n)]
    check("4 unique ASCII names", not dup and not badre,
          f"{len(names)} names" + (f"; duplicates {dup[:5]}" if dup else "") + (f"; bad {badre[:5]}" if badre else ""))


def check_structure(root):
    kids = {k.name: k for k in root.kids}
    errs = []
    if 'LINE' not in kids:
        errs.append("LINE missing")
    for i, typ in enumerate(STATIONS):
        nm = f"S{i + 1}_{typ}"
        if nm not in kids:
            errs.append(f"{nm} missing")
            continue
        subs = {k.name.split('__')[-1] for k in kids[nm].kids}
        if typ in WET:
            for s in ('PUMP', 'TUBING', 'RESERVOIR'):
                if s not in subs:
                    errs.append(f"{nm} lacks {s}")
        else:
            if 'DRAIN_JUG' not in subs:
                errs.append(f"{nm} lacks DRAIN_JUG")
            if 'PUMP' in subs:
                errs.append(f"{nm} has PUMP")
    print(f"     tree depth: {root.depth()}")
    for k in root.kids:
        print(f"     {k.name:<24} leaves: {sum(1 for _ in k.walk())}")
    check("5 assembly structure", not errs, "; ".join(errs))


def check_bbox(root):
    world = [sh.moved(loc) for n, sh, c, loc in root.walk()]
    bb = bbox_of(world)
    print(f"     overall bbox mm: X {bb.xmin:.1f}..{bb.xmax:.1f}  Y {bb.ymin:.1f}..{bb.ymax:.1f}  "
          f"Z {bb.zmin:.1f}..{bb.zmax:.1f}")
    wheels = [sh.moved(loc) for n, sh, c, loc in root.walk() if n.endswith('__wheel')]
    wz = bbox_of(wheels).zmin
    if OPT['e'] == 0:
        ex = EXPECTED_BBOX
        dev = max(abs(bb.xmin - ex['x'][0]), abs(bb.xmax - ex['x'][1]), abs(bb.ymin - ex['y'][0]),
                  abs(bb.ymax - ex['y'][1]), abs(bb.zmin - ex['z'][0]), abs(bb.zmax - ex['z'][1]))
        check("6 overall bounding box vs spec (+/-15 mm)", dev <= 15.0, f"max deviation {dev:.2f} mm")
    else:
        check("6 overall bounding box vs spec (+/-15 mm)", True, "skipped for exploded view")
    check("6 casters touch Z=0 (+/-0.5 mm)", abs(wz) <= 0.5, f"wheel min Z = {wz:.3f} mm ({len(wheels)} wheels)")
    return bb


def check_file(path, t_start):
    ok = os.path.isfile(path) and os.path.getsize(path) > 0 and os.path.getmtime(path) >= t_start - 1
    check("7 STEP file exists, non-empty, written this run", ok)
    with open(path, 'r', encoding='latin-1') as f:
        txt = f.read()
    hdr = re.search(r"FILE_SCHEMA\s*\(\s*\(\s*'([^']*)'", txt)
    check("7 FILE_SCHEMA is AUTOMOTIVE_DESIGN (AP214)", bool(hdr and 'AUTOMOTIVE_DESIGN' in hdr.group(1)),
          hdr.group(1) if hdr else "no FILE_SCHEMA")
    check("7 contains MANIFOLD_SOLID_BREP / BREP_WITH_VOIDS",
          'MANIFOLD_SOLID_BREP' in txt or 'BREP_WITH_VOIDS' in txt)
    mesh = [k for k in ('TRIANGULATED_FACE', 'TESSELLATED_SHELL', 'TESSELLATED_SOLID', 'FACETED_BREP') if k in txt]
    check("7 no mesh/tessellated entities", not mesh, ", ".join(mesh))
    rgb = set(re.findall(r"COLOUR_RGB\s*\(\s*'[^']*'\s*,\s*([^,]+),([^,]+),([^)]+)\)", txt))
    check("7 COLOUR_RGB present, >= 20 distinct", len(rgb) >= 20, f"{len(rgb)} distinct RGB triples")


def check_roundtrip(path, root, bb_mem):
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorTool, XCAFDoc_ColorType
    from OCP.TDF import TDF_LabelSequence, TDF_Label
    from OCP.Quantity import Quantity_Color
    from OCP.IFSelect import IFSelect_RetDone
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    rd.SetNameMode(True)
    ok = rd.ReadFile(path) == IFSelect_RetDone and rd.Transfer(doc)
    check("8 round-trip XCAF read/transfer", ok)
    if not ok:
        return
    stl = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    types = (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen)
    cnt = dict(comp=0, leaves=0, colored=0)
    q = Quantity_Color()

    def has_col(lab):
        if any(XCAFDoc_ColorTool.GetColor_s(lab, t, q) for t in types):
            return True
        sub = TDF_LabelSequence()
        stl.GetSubShapes_s(lab, sub)
        return any(XCAFDoc_ColorTool.GetColor_s(sub.Value(j), t, q)
                   for j in range(1, sub.Length() + 1) for t in types)

    def walk(lab):
        ref = lab
        if stl.IsReference_s(lab):
            ref = TDF_Label()
            stl.GetReferredShape_s(lab, ref)
        if stl.IsAssembly_s(ref):
            ch = TDF_LabelSequence()
            stl.GetComponents_s(ref, ch)
            for i in range(1, ch.Length() + 1):
                cnt['comp'] += 1
                walk(ch.Value(i))
        else:
            cnt['leaves'] += 1
            if has_col(lab) or has_col(ref):
                cnt['colored'] += 1

    free = TDF_LabelSequence()
    stl.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i))
    created = root.count_nodes() - 1 + sum(1 for _ in root.walk())
    n_comp = cnt['comp']
    check("8 component labels match created nodes (>50)", n_comp > 50 and abs(n_comp - created) <= .02 * created,
          f"free shapes {free.Length()}, components {n_comp}, nodes created {created}")
    leaves, colored = cnt['leaves'], cnt['colored']
    check("8 colours on >= 90% of leaf labels", leaves > 0 and colored / leaves >= .9, f"{colored}/{leaves}")
    t0 = time.time()
    shapes = cq.importers.importStep(path).vals()
    bb = bbox_of(shapes)
    dev = max(abs(bb.xmin - bb_mem.xmin), abs(bb.xmax - bb_mem.xmax), abs(bb.ymin - bb_mem.ymin),
              abs(bb.ymax - bb_mem.ymax), abs(bb.zmin - bb_mem.zmin), abs(bb.zmax - bb_mem.zmax))
    check("8 re-imported bbox matches in-memory bbox (+/-1 mm)", dev <= 1.0,
          f"dev {dev:.3f} mm; importStep {time.time() - t0:.1f}s")


def report(root, timings, line_t):
    print("\n station / sub-assembly                     leaves  solids   build s")
    print(" " + "-" * 70)
    tot_l = tot_s = 0
    for k in root.kids:
        kl = sum(1 for _ in k.walk())
        ks = sum(len(sh.Solids()) for _, sh, _, _ in k.walk())
        tot_l += kl
        tot_s += ks
        print(f" {k.name:<42} {kl:>6} {ks:>7} {timings.get(k.name, 0):>9.2f}")
        for s in k.kids:
            sl = sum(1 for _ in s.walk())
            ss = sum(len(sh.Solids()) for _, sh, _, _ in s.walk())
            short = s.name.split('__', 1)[1]
            bt = line_t.get(short) if k.name == 'LINE' else None
            print(f"   {short:<40} {sl:>6} {ss:>7}" + (f" {bt:>9.2f}" if bt is not None else ""))
    print(" " + "-" * 70)
    if 'BRIDGES' in line_t:
        print(f" (BRIDGE_1..{N - 1} built together in {line_t['BRIDGES']:.2f}s)")
    print(f" TOTAL leaf parts {tot_l}, solids {tot_s}")
    return tot_l, tot_s


# =============================================================================
# main
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lod', choices=('low', 'medium', 'high'), default='medium')
    ap.add_argument('--no-racks', action='store_true')
    ap.add_argument('--liquids', action='store_true')
    ap.add_argument('--explode', type=float, default=0.0)
    ap.add_argument('--out', default=None)
    ap.add_argument('--check-only', action='store_true')
    a = ap.parse_args()
    if not 0.0 <= a.explode <= 1.0:
        ap.error("--explode must be in 0..1")
    OPT.update(lod=a.lod, racks=not a.no_racks, liquids=a.liquids, e=a.explode)
    out = a.out or ('circolab_pipette_cleaner_exploded.step' if a.explode > 0 else 'circolab_pipette_cleaner.step')
    out = os.path.abspath(out)
    # The base STEP must stay in assembled position: NX Assemblies > Explosions
    # does explode/unexplode on its own, so pre-exploded geometry would corrupt it.
    if a.explode > 0 and os.path.basename(out).lower() == 'circolab_pipette_cleaner.step':
        ap.error("refusing to write pre-exploded geometry to the base circolab_pipette_cleaner.step; "
                 "use --explode 0 or a different --out")

    import OCP
    print(f"cadquery {cq.__version__} | OCP {getattr(OCP, '__version__', 'n/a')} | python {sys.version.split()[0]}")
    print(f"options: lod={a.lod} racks={OPT['racks']} liquids={a.liquids} explode={a.explode}")
    print("note: pipette-tip-cleaner.html " + ("found" if os.path.exists('pipette-tip-cleaner.html') else
                                               "NOT found - spec numbers used without HTML cross-check"))
    t_start = time.time()
    try:
        root, timings, line_t = build()
    except ValueError as ex:
        check("3 no degenerate inputs", False, str(ex))
        return 1
    check("3 no degenerate inputs", True, "all dimensions asserted > 0 during build")
    print(f"build time {time.time() - t_start:.1f}s")
    for msg in LOG:
        print("  LOG: " + msg)

    check_geometry(root)
    check_names(root)
    check_structure(root)
    bb = check_bbox(root)

    if not a.check_only:
        Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
        Interface_Static.SetCVal_s("write.step.unit", "MM")
        t0 = time.time()
        assy = root.to_cq()
        from cadquery.occ_impl.exporters.assembly import exportAssembly
        exportAssembly(assy, out, mode="default", write_pcurves=False)
        t_exp = time.time() - t0
        size_mb = os.path.getsize(out) / 1e6
        print(f"export time {t_exp:.1f}s, file size {size_mb:.2f} MB")
        if t_exp > 300 or size_mb > 150:
            print("  WARNING: export slow/large - consider --lod medium or low")
        check_file(out, t_start)
        check_roundtrip(out, root, bb)
    tot_l, tot_s = report(root, timings, line_t)

    fails = [r for r in RESULTS if not r[1]]
    print("\n CHECK SUMMARY")
    for nm, ok, det in RESULTS:
        print(f"  {'PASS' if ok else 'FAIL'}  {nm}")
    if not a.check_only:
        print(f"\n STEP: {out}\n size: {os.path.getsize(out) / 1e6:.2f} MB\n parts: {tot_l}  solids: {tot_s}")
    print(f" {len(RESULTS) - len(fails)}/{len(RESULTS)} checks passed")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())

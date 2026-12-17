#!/usr/bin/env python
"""
Compute the explosion data of circolab_cad.py and write it into create_explosion_journal.py
(between the BEGIN/END OFFSETS markers).

The model is built at explode 0 and at explode 1 and the world location of every assembly
node and leaf part is compared. Written tables (absolute CAD frame = NX display-part frame:
X = line, -Y = front, Z = up, mm):

  OFFSETS  (name, dx, dy, dz)  each component's OWN move at explode 1 (its world delta minus its
           parent's), parents first. Module rows (BLOCKS) are always listed, even with a zero move.
  NODES    {name: (parent, x, y, z)}  assembled origin of every row and its ancestors.
  BLOCKS   {module: [(key, xmin, xmax, ymin, ymax, zmin, zmax), ...]}  assembled bounding boxes of
           each top-level module (station, bridge, table, E-box, ...), grouped by the deepest moving
           component that carries them (key None = parts that do not move inside the module).
           The journal uses them to space modules apart without collisions at any SCALE / BOOST.

Usage:  python make_explosion_table.py [--lod medium]
"""
import argparse
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import circolab_cad as cc  # noqa: E402

JOURNAL = os.path.join(HERE, 'create_explosion_journal.py')
LONG_MODULE_MM = 1.5 * cc.P * 100      # LINE children longer than this along X (rails, trunk) stay put


def world_table(e, lod, with_boxes=False):
    """({name: (parent_name, (x, y, z))}, [(part, node, bbox6)]) world data in mm."""
    cc.OPT.update(lod=lod, racks=True, liquids=False, e=e)
    root, _, _ = cc.build()
    out, leaves = {}, []

    def rec(node, parent_name, w_parent):
        w = w_parent * node.loc if w_parent is not None else node.loc
        out[node.name] = (parent_name, w.toTuple()[0])
        for pname, sh, _c, l in node.parts:
            out[pname] = (node.name, (w * l).toTuple()[0])
            if with_boxes:
                bb = sh.moved(w * l).BoundingBox()
                leaves.append((pname, node.name, (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)))
        for k in node.kids:
            rec(k, node.name, w)

    rec(root, None, None)
    return out, leaves, root


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lod', choices=('low', 'medium', 'high'), default='medium')
    a = ap.parse_args()
    t0, leaves, root = world_table(0.0, a.lod, with_boxes=True)
    t1, _, _ = world_table(1.0, a.lod)
    if set(t0) != set(t1):
        sys.exit("node/part names differ between explode 0 and 1 - cannot build a table")

    def total(n):
        return tuple(b - c for b, c in zip(t1[n][1], t0[n][1]))

    def depth(n):
        k = 0
        while t0[n][0] is not None:
            n = t0[n][0]
            k += 1
        return k

    def f(v):
        return round(v, 2) + 0.0   # +0.0 turns -0.0 into 0.0

    # ---- modules (blocks): stations + compact LINE children
    boxes = {}
    for pname, node, bb in leaves:
        n = node
        while n is not None and t0[n][0] not in (root.name, 'LINE'):
            n = t0[n][0]
        if n is not None and n != 'LINE':
            boxes.setdefault(n, []).append((pname, bb))

    def extent_x(items):
        return max(b[1] for _, b in items) - min(b[0] for _, b in items)

    blocks = {n: items for n, items in boxes.items()
              if t0[n][0] == root.name or extent_x(items) <= LONG_MODULE_MM}

    # ---- own deltas
    rows = []
    for name, (parent, _) in t0.items():
        d = total(name)
        if parent is not None:
            d = tuple(x - y for x, y in zip(d, total(parent)))
        if max(abs(v) for v in d) >= 0.01 or name in blocks:
            rows.append((name, f(d[0]), f(d[1]), f(d[2])))
    rows.sort(key=lambda r: (depth(r[0]), r[0]))   # parents before children
    moving = {r[0] for r in rows} - set(blocks)

    # ---- block boxes grouped by the deepest moving carrier inside the block
    btab = {}
    for b, items in blocks.items():
        groups = {}
        for pname, bb in items:
            n, key = pname, None
            while n is not None and n != b:
                if n in moving:
                    key = n
                    break
                n = t0[n][0]
            g = groups.get(key)
            groups[key] = bb if g is None else (min(g[0], bb[0]), max(g[1], bb[1]), min(g[2], bb[2]),
                                                 max(g[3], bb[3]), min(g[4], bb[4]), max(g[5], bb[5]))
        btab[b] = sorted(groups.items(), key=lambda kv: kv[0] or "")

    # every row plus all its ancestors: name -> (parent, assembled origin x, y, z in mm)
    need = set()
    for r in rows:
        n = r[0]
        while n is not None:
            need.add(n)
            n = t0[n][0]

    body = "OFFSETS = [  # (STEP name, dx, dy, dz) own move, absolute mm at explode 1, parents first\n"
    body += "".join(f"    ({n!r}, {x}, {y}, {z}),\n" for n, x, y, z in rows) + "]\n"
    body += "NODES = {  # STEP name: (parent STEP name, assembled origin x, y, z absolute mm)\n"
    body += "".join(f"    {n!r}: ({t0[n][0]!r}, {f(t0[n][1][0])}, {f(t0[n][1][1])}, {f(t0[n][1][2])}),\n"
                    for n in sorted(need, key=lambda n: (depth(n), n))) + "}\n"
    body += "BLOCKS = {  # module: [(moving carrier or None, xmin, xmax, ymin, ymax, zmin, zmax) assembled mm]\n"
    for b in sorted(btab, key=lambda n: t0[n][1][0]):
        body += f"    {b!r}: [\n"
        body += "".join(f"        ({k!r}, " + ", ".join(str(f(v)) for v in bb) + "),\n" for k, bb in btab[b])
        body += "    ],\n"
    body += "}\n"

    src = open(JOURNAL, encoding='utf-8').read()
    new, k = re.subn(r"(# BEGIN OFFSETS[^\n]*\n).*?(# END OFFSETS)", lambda m: m.group(1) + body + m.group(2),
                     src, flags=re.S)
    if k != 1:
        sys.exit("BEGIN/END OFFSETS markers not found in create_explosion_journal.py")
    with open(JOURNAL, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(new)
    print(f"{len(rows)} rows, {len(need)} nodes, {len(btab)} modules "
          f"({sum(len(v) for v in btab.values())} box groups) written to {JOURNAL}")
    print("modules:", ", ".join(sorted(btab, key=lambda n: t0[n][1][0])))


if __name__ == '__main__':
    main()

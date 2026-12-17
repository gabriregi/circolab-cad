# NX 2412 journal: adds assembly constraints to the rail holder built by nx_rails_journal.py.
# Run: run_journal.exe nx_constraints_journal.py   (nothing is saved unless the drag tests pass)
#
# R_HOLDER   base_plate = local ground; runners, shaft blocks, locating pins, rubber band bonded to it.
#            Lever group (paddle, shaft, 3 pins, 2 collars) bonded: 1 rotation about the shaft axis.
#            Each jaw: axis on the shaft + axial distance + angle to the paddle (follows the lever 1:1).
# TOP        rails fixed; holder slides along Y (1 DOF); tray located on the base plate.
# R_TRAY     frame and tips bonded.
# Not modelled: the lost motion of the pins in the jaw slots (assembly constraints are two-sided).
import itertools, json, math, os, traceback
import NXOpen, NXOpen.Assemblies, NXOpen.Positioning, NXOpen.UF

HERE = os.path.dirname(os.path.abspath(__file__))
DIR = os.path.join(HERE, "NX_RAILS")
G = json.load(open(os.path.join(HERE, "geom_rails.json")))
Y_P, Z_P = G["y_p"], G["z_p"]
TEST_DEG, TEST_MM = 10.0, 25.0
f = open(os.path.join(HERE, "nx_constraints.log"), "w")
def log(*a): f.write(" ".join(str(x) for x in a) + "\n"); f.flush()

s = NXOpen.Session.GetSession()
uf = NXOpen.UF.UFSession.GetUFSession()
C = NXOpen.Positioning.Constraint
TOUCH, DIST, ANGLE, BOND, FIX = C.Type.Touch, C.Type.Distance, C.Type.Angle, C.Type.Bond, C.Type.Fix


def position(comp):
    p, m = comp.GetPosition()
    return (p.X, p.Y, p.Z), (m.Xx, m.Xy, m.Xz, m.Yx, m.Yy, m.Yz, m.Zx, m.Zy, m.Zz)


def changed(a, b):
    """(translation change in mm, rotation angle in degrees) between two positions."""
    d = math.dist(a[0], b[0])
    tr = sum(x * y for x, y in zip(a[1], b[1]))
    return d, math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))


def faces(comp):
    """(occurrence face, type, point, normal, radius) in the coordinates of the work assembly."""
    out = []
    for body in comp.Prototype.Bodies:
        for face in body.GetFaces():
            occ = comp.FindOccurrence(face)
            d = uf.Modeling.AskFaceData(occ.Tag)
            kind, pt, dr, rad, sign = d[0], d[1], d[2], d[4], d[6]
            out.append((occ, kind, [pt[i] for i in range(3)], [dr[i] * sign for i in range(3)], rad))
    return out


def plane(comp, axis, value):
    """Planar face normal to `axis` (0=X 1=Y 2=Z) at coordinate `value`."""
    hits = [x for x in faces(comp) if x[1] == 22 and abs(abs(x[3][axis]) - 1) < 1e-6 and abs(x[2][axis] - value) < 1e-3]
    if not hits:
        raise RuntimeError("no plane %s=%s on %s" % ("XYZ"[axis], value, comp.Name))
    return hits[0][0]


def bore(comp):
    """Smallest cylinder on the shaft axis."""
    hits = [x for x in faces(comp) if x[1] == 16 and abs(abs(x[3][0]) - 1) < 1e-6
            and math.hypot(x[2][1] - Y_P, x[2][2] - Z_P) < 1e-3]
    if not hits:
        raise RuntimeError("no shaft-axis cylinder on " + comp.Name)
    return min(hits, key=lambda x: x[4])[0]


class Positioner:
    def __init__(self, part):
        self.part = part
        self.p = part.ComponentAssembly.Positioner
        self.p.ClearNetwork()
        self.p.PrimaryArrangement = part.ComponentAssembly.ActiveArrangement
        self.p.BeginAssemblyConstraints()
        self.net = self.p.EstablishNetwork()
        self.net.MoveObjectsState = True
        self.made = []

    def add(self, label, kind, refs, value=None, axis=False):
        """refs = [(movable component, geometry)]; geometry None means the component itself."""
        c = self.p.CreateConstraint(True)
        c.ConstraintType = kind
        for comp, geo in refs:
            c.CreateConstraintReference(comp, geo if geo is not None else comp, axis, False, False)
        if value is not None:
            c.SetExpression("%.6f" % value)
        self.net.AddConstraint(c)
        self.made.append((label, c))
        return c

    def finish(self):
        self.net.Solve()
        self.net.ApplyToModel()
        bad = []
        for label, c in self.made:
            st = c.GetConstraintStatus()
            log("   constraint", label, "->", st)
            if str(st) != str(C.SolverStatus.Solved):
                bad.append((label, str(st)))
        self.p.ClearNetwork()
        self.p.DeleteNonPersistentConstraints()
        self.p.EndAssemblyConstraints()
        return bad

    def drag(self, comp, translation, matrix):
        """Move `comp` as Move Component does: the constraint network drags the rest."""
        self.p.ClearNetwork()
        self.p.PrimaryArrangement = self.part.ComponentAssembly.ActiveArrangement
        self.p.BeginMoveComponent()
        net = self.p.EstablishNetwork()
        net.MoveObjectsState = True
        net.SetMovingGroup([comp])
        net.Solve()
        net.BeginDrag()
        net.DragByTransform(NXOpen.Vector3d(*translation), matrix)
        net.EndDrag()
        net.ResetDisplay()
        net.ApplyToModel()
        self.p.ClearNetwork()
        self.p.DeleteNonPersistentConstraints()
        self.p.EndMoveComponent()


def about_x(deg):
    """Rotation about the shaft axis as (translation, matrix)."""
    a = math.radians(deg)
    c, n = math.cos(a), math.sin(a)
    m = NXOpen.Matrix3x3()
    m.Xx, m.Xy, m.Xz = 1.0, 0.0, 0.0
    m.Yx, m.Yy, m.Yz = 0.0, c, -n
    m.Zx, m.Zy, m.Zz = 0.0, n, c
    return (0.0, Y_P - (c * Y_P - n * Z_P), Z_P - (n * Y_P + c * Z_P)), m


def open_part(name):
    part, st = s.Parts.OpenBaseDisplay(os.path.join(DIR, name + ".prt"))
    st.Dispose()
    comps = {c.Name.upper(): c for c in part.ComponentAssembly.RootComponent.GetChildren()}
    return part, comps


def snapshot(comps):
    return {n: position(c) for n, c in comps.items()}


try:
    ok = True

    # ---------------------------------------------------------------- R_HOLDER
    def build(read):
        holder, k = open_part("R_HOLDER")
        log("R_HOLDER components", sorted(k))
        static = ["BASE_PLATE_00", "RUNNER_00", "RUNNER_01", "SHAFT_BLOCK_00", "SHAFT_BLOCK_01", "RUBBER_BAND_00"] + \
                 ["LOCATING_PIN_%02d" % i for i in range(4)]
        static = [n for n in static if n in k]          # skip parts removed by hand
        lever = ["PADDLE_00", "SHAFT_00", "PIN_00", "PIN_01", "PIN_02", "COLLAR_00", "COLLAR_01"]
        P = Positioner(holder)
        P.add("fix base plate", FIX, [(k["BASE_PLATE_00"], None)])
        P.add("bond static parts", BOND, [(k[n], None) for n in static])
        P.add("bond lever group", BOND, [(k[n], None) for n in lever])
        P.add("shaft axis in blocks", TOUCH, [(k["SHAFT_00"], bore(k["SHAFT_00"])),
                                               (k["SHAFT_BLOCK_00"], bore(k["SHAFT_BLOCK_00"]))], axis=True)
        P.add("lever group axial", DIST, [(k["COLLAR_00"], plane(k["COLLAR_00"], 0, -39.25)),
                                           (k["SHAFT_BLOCK_00"], plane(k["SHAFT_BLOCK_00"], 0, -39.0))], 0.25)

        def side(comp):
            """Flat faces parallel to the shaft, with their normals."""
            return [(x[0], x[3]) for x in faces(comp) if x[1] == 22 and abs(x[3][0]) < 1e-6]

        for jaw, x_jaw, block, x_blk in (("JAW_A_00", -26.0, "SHAFT_BLOCK_00", -31.0),
                                         ("JAW_B_00", 26.0, "SHAFT_BLOCK_01", 31.0)):
            P.add(jaw + " on shaft", TOUCH, [(k[jaw], bore(k[jaw])), (k["SHAFT_00"], bore(k["SHAFT_00"]))], axis=True)
            P.add(jaw + " axial", DIST, [(k[jaw], plane(k[jaw], 0, x_jaw)), (k[block], plane(k[block], 0, x_blk))], 5.0)
            # the face pair closest to 45 degrees: the mirror solutions of the unsigned angle are then far away
            (fj, nj), (fp, np_) = min(((a, b) for a in side(k[jaw]) for b in side(k["PADDLE_00"])),
                                      key=lambda ab: (round(abs(abs(sum(u * v for u, v in zip(ab[0][1], ab[1][1]))) - math.sqrt(0.5)), 4),
                                                  [round(v, 3) for v in ab[0][1] + ab[1][1]]))
            ang = read[jaw](math.degrees(math.acos(sum(u * v for u, v in zip(nj, np_)))))
            log("   angle", jaw, "%.3f" % ang)
            P.add(jaw + " follows lever", ANGLE, [(k[jaw], fj), (k["PADDLE_00"], fp)], ang)
        before = snapshot(k)
        bad = P.finish()
        drift = max(max(changed(before[n], position(c))) for n, c in k.items())
        for n, c in sorted(k.items()):
            d, a = changed(before[n], position(c))
            if d > 0.01 or a > 0.01:
                log("   drift", n, "%.3f mm %.2f deg" % (d, a), "pos", ["%.3f" % v for v in position(c)[0]], "rot", ["%.3f" % v for v in position(c)[1]])
        log("R_HOLDER unsolved", bad, "| drift on creation %.4f" % drift)
        return holder, k, static, lever, bad, drift, P

    # NX angles are unsigned: try both readings for each jaw until nothing moves on creation
    forms = (lambda a: a, lambda a: 180.0 - a)
    for fa, fb in itertools.product(forms, forms):
        reading = {"JAW_A_00": fa, "JAW_B_00": fb}
        holder, k, static, lever, bad, drift, P = build(reading)
        if not bad and drift < 0.01:
            break
        s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)    # discards the attempt
    ok = ok and not bad and drift < 0.01
    before = snapshot(k)
    P.drag(k["PADDLE_00"], *about_x(-TEST_DEG))
    log("drag test: paddle rotated %.0f deg" % TEST_DEG)
    for n, c in sorted(k.items()):
        d, a = changed(before[n], position(c))
        log("   %-16s moved %7.3f mm  rotated %6.2f deg" % (n, d, a))
        moving = n in lever or n.startswith("JAW")
        ok = ok and (abs(a - TEST_DEG) < 0.1 if moving else (a < 0.01 and d < 0.01))
    P.drag(k["PADDLE_00"], *about_x(TEST_DEG))
    back = max(max(changed(before[n], position(c))) for n, c in k.items())
    log("returned to closed, error %.4f" % back)
    ok = ok and back < 0.05

    # ---------------------------------------------------------------- R_TRAY
    tray, t = open_part("R_TRAY")
    P = Positioner(tray)
    P.add("bond tray and tips", BOND, [(c, None) for c in t.values()])
    bad = P.finish()
    log("R_TRAY unsolved", bad)
    ok = ok and not bad

    # ---------------------------------------------------------------- top assembly
    top, m = open_part("RAIL_HOLDER_ASSEMBLY")
    log("TOP components", sorted(m))
    H, T, R = m["HOLDER"], m["TRAY"], m["RAILS_REFERENCE"]

    def child(comp, name):
        return next(c for c in comp.GetChildren() if c.Name.upper() == name)

    runner, plate = child(H, "RUNNER_01"), child(H, "BASE_PLATE_00")
    rail, frame = child(R, "RAIL_RIGHT_00"), child(T, "TRAY_FRAME_00")
    P = Positioner(top)
    P.add("fix rails", FIX, [(R, None)])
    P.add("holder height on rails", DIST, [(H, plane(runner, 2, G["drop"])), (R, plane(rail, 2, G["drop"] - 2.5))], 2.5)
    P.add("holder side on rails", DIST, [(H, plane(runner, 0, 62.5)), (R, plane(rail, 0, 63.5))], 1.0)
    P.add("tray on base plate", TOUCH, [(T, plane(frame, 2, 0.0)), (H, plane(plate, 2, 0.0))])
    P.add("tray sideways", DIST, [(T, plane(frame, 0, -G["skirt_w"] / 2)), (H, plane(plate, 0, -G["plate_x"]))],
          G["plate_x"] - G["skirt_w"] / 2)
    P.add("tray lengthwise", DIST, [(T, plane(frame, 1, G["datum_y"])), (H, plane(plate, 1, G["plate_y0"]))],
          G["datum_y"] - G["plate_y0"])
    before = snapshot(m)
    bad = P.finish()
    drift = max(max(changed(before[n], position(c))) for n, c in m.items())
    log("TOP unsolved", bad, "| drift on creation %.4f" % drift)
    ok = ok and not bad and drift < 0.01

    before = snapshot(m)
    ident = NXOpen.Matrix3x3()
    ident.Xx = ident.Yy = ident.Zz = 1.0
    P.drag(H, (5.0, TEST_MM, 5.0), ident)
    for n, c in sorted(m.items()):
        delta = [b - a for a, b in zip(before[n][0], position(c)[0])]
        log("drag test: holder pushed (5, %.0f, 5) ->" % TEST_MM, n, ["%.3f" % v for v in delta])
        want = [0.0, 0.0, 0.0] if n == "RAILS_REFERENCE" else [0.0, TEST_MM, 0.0]
        ok = ok and math.dist(delta, want) < 0.05
    P.drag(H, (0.0, -TEST_MM, 0.0), ident)

    if ok:
        s.Parts.SaveAll()
        log("SAVED")
    else:
        log("CHECKS FAILED - nothing saved")
    log("DONE")
except Exception:
    log(traceback.format_exc())
f.close()

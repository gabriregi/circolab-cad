# NX 2412 journal (rail version, spec_rails.json from rails_parts.py, output .\NX_RAILS): builds the single-tray holder as native features from spec.json (single_spec.py):
# one .prt per part, HOLDER and TRAY sub-assemblies and SINGLE_HOLDER_ASSEMBLY.prt in .\NX.
# Never overwrites an existing .prt.  Run: run_journal.exe nx_build_journal.py
import json, math, os, traceback
import NXOpen, NXOpen.Features, NXOpen.GeometricUtilities, NXOpen.Assemblies

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "NX_RAILS")
f = open(os.path.join(HERE, "nx_rails.log"), "w")
def log(*a): f.write(" ".join(str(x) for x in a) + "\n"); f.flush()

s = NXOpen.Session.GetSession()
spec = json.load(open(os.path.join(HERE, "spec_rails.json")))
P = lambda p: NXOpen.Point3d(float(p[0]), float(p[1]), float(p[2]))
V = lambda v: NXOpen.Vector3d(float(v[0]), float(v[1]), float(v[2]))
BOOL = NXOpen.GeometricUtilities.BooleanOperation.BooleanType
WITHIN = NXOpen.SmartObject.UpdateOption.WithinModeling

def unit(v):
    n = math.sqrt(sum(a * a for a in v))
    return [a / n for a in v]

def curves(part, op):
    if op["kind"] == "circle":
        n = unit(op["vec"])
        a = [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0]
        x = unit([n[1]*a[2]-n[2]*a[1], n[2]*a[0]-n[0]*a[2], n[0]*a[1]-n[1]*a[0]])
        y = [n[1]*x[2]-n[2]*x[1], n[2]*x[0]-n[0]*x[2], n[0]*x[1]-n[1]*x[0]]
        return [part.Curves.CreateArc(P(op["c"]), V(x), V(y), op["d"] / 2.0, 0.0, 2 * math.pi)]
    pts = op["pts"]
    return [part.Curves.CreateLine(P(pts[i]), P(pts[(i + 1) % len(pts)])) for i in range(len(pts))]

def section(part, cs, help_pt):
    sec = part.Sections.CreateSection(0.001, 0.001, 0.05)
    rule = part.ScRuleFactory.CreateRuleCurveDumb(cs)
    sec.AddToSection([rule], cs[0], NXOpen.NXObject.Null, NXOpen.NXObject.Null, P(help_pt),
                     NXOpen.Section.Mode.Create, False)
    return sec

def feature(part, op, target):
    cs = curves(part, op)
    start = op["pts"][0] if "pts" in op else op["c"]
    if op["kind"] == "revolve":
        b = part.Features.CreateRevolveBuilder(NXOpen.Features.Feature.Null)
        d = part.Directions.CreateDirection(P(op["c"]), V((0, 0, 1)), WITHIN)
        b.Axis = part.Axes.CreateAxis(NXOpen.Point.Null, d, WITHIN)
        b.Axis.Point = part.Points.CreatePoint(P(op["c"]))
        length = 360.0
    else:
        b = part.Features.CreateExtrudeBuilder(NXOpen.Features.Feature.Null)
        b.Direction = part.Directions.CreateDirection(P(start), V(unit(op["vec"])), WITHIN)
        length = op["len"]
    b.Section = section(part, cs, start)
    b.Limits.StartExtend.Value.RightHandSide = "0"
    b.Limits.EndExtend.Value.RightHandSide = "%.6f" % length
    b.BooleanOperation.Type = {"new": BOOL.Create, "unite": BOOL.Unite, "sub": BOOL.Subtract}[op["op"]]
    if op["op"] != "new":
        b.BooleanOperation.SetTargetBodies([target])
    feat = b.CommitFeature()
    b.Destroy()
    for c in cs:
        c.Blank()
    return feat.GetBodies()[0] if op["op"] == "new" else target

def volume(part, bodies):
    u = [part.UnitCollection.FindObject(n) for n in
         ("SquareMilliMeter", "CubicMilliMeter", "Kilogram", "MilliMeter", "Newton")]
    m = part.MeasureManager.NewMassProperties(u, 0.999, bodies)
    return m.Volume

def new_part(name):
    path = os.path.join(OUT, name + ".prt")
    if os.path.exists(path):
        raise RuntimeError(path + " exists already - not overwriting")
    return s.Parts.NewDisplay(path, NXOpen.Part.Units.Millimeters), path

def save(part):
    st = part.Save(NXOpen.BasePart.SaveComponents.TrueValue, NXOpen.BasePart.CloseAfterSave.FalseValue)
    st.Dispose()

def assembly(name, items):
    part, path = new_part(name)
    identity = NXOpen.Matrix3x3()
    identity.Xx = identity.Yy = identity.Zz = 1.0
    for cname, cpath, pos in items:
        comp, st = part.ComponentAssembly.AddComponent(cpath, "Entire Part", cname, P(pos), identity, -1)
        st.Dispose()
    save(part)
    log("assembly", name, "components", len(items))
    return path

try:
    os.makedirs(OUT, exist_ok=True)
    made = {}
    for key, sp in spec.items():
        part, path = new_part("R_" + key)
        bodies, target = [], None
        for op in sp["ops"]:
            target = feature(part, op, target)
            if op["op"] == "new":
                bodies.append(target)
        dm = s.DisplayManager.NewDisplayModification()
        dm.ApplyToAllFaces = True
        dm.NewColor = sp["color"]
        if key == "tray_frame":
            dm.NewTranslucency = 60
        dm.Apply(bodies)
        dm.Dispose()
        vol, want = volume(part, bodies), sp["volume"]
        log(key, "bodies", len(list(part.Bodies)), "| volume %.1f expected %.1f" % (vol, want),
            "OK" if abs(vol - want) < max(1.0, 0.002 * want) else "MISMATCH")
        save(part)
        made[key] = path

    def items(explode, group):
        out = []
        for key, sp in spec.items():
            if sp["group"] != group:
                continue
            for i, (pos, off) in enumerate(zip(sp["inst"], sp["explode"])):
                p = [a + (b if explode else 0) for a, b in zip(pos, off)]
                out.append(("%s_%02d" % (key, i), made[key], p))
        return out

    tops = []
    for suffix, explode in (("", False), ("_EXPLODED", True)):
        holder = assembly("R_HOLDER" + suffix, items(explode, "HOLDER"))
        tray = assembly("R_TRAY" + suffix, items(explode, "TRAY"))
        parts = [("HOLDER", holder, (0, 0, 0)), ("TRAY", tray, (0, 0, 0))]
        if not explode:          # the machine rails, reference only
            parts.append(("RAILS_REFERENCE", assembly("R_RAILS", items(False, "MACHINE")), (0, 0, 0)))
        tops.append(assembly("RAIL_HOLDER" + (suffix or "_ASSEMBLY"), parts))
    s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    for top in tops:
        part, st = s.Parts.OpenBaseDisplay(top)
        st.Dispose()
        for k in part.ComponentAssembly.RootComponent.GetChildren():
            log("VERIFY", os.path.basename(top), k.DisplayName, "children", len(list(k.GetChildren())))
        s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    log("DONE")
except Exception:
    log(traceback.format_exc())
f.close()

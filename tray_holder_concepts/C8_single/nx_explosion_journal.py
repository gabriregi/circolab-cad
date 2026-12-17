# NX 2412 journal: adds the on/off explosion "EXPLOSION" to NX_RAILS/RAIL_HOLDER_ASSEMBLY.prt.
# Run after nx_rails_journal.py and before nx_constraints_journal.py.
import json, math, os, traceback
import NXOpen, NXOpen.Assemblies, NXOpen.UF

BASE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(BASE, "nx_explosion.log")
TOP = os.path.join(BASE, "NX_RAILS", "RAIL_HOLDER_ASSEMBLY.prt")
NAME = "EXPLOSION"
f = open(LOG, "w")
def log(*a): f.write(" ".join(str(x) for x in a) + "\n"); f.flush()

try:
    s = NXOpen.Session.GetSession()
    a = NXOpen.UF.UFSession.GetUFSession().Assem
    spec = json.load(open(os.path.join(BASE, "spec_rails.json")))
    offs = {("%s_%02d" % (k, i)).upper(): o for k, sp in spec.items() for i, o in enumerate(sp["explode"])}
    part, st = s.Parts.OpenBaseDisplay(TOP)
    st.Dispose()
    comps = [c for sub in part.ComponentAssembly.RootComponent.GetChildren() for c in sub.GetChildren()]
    existing = [e.Name for e in part.ComponentAssembly.Explosions]
    if NAME in [n.upper() for n in existing]:
        raise RuntimeError("explosion already present: %s" % existing)
    expl = part.ComponentAssembly.Explosions.Create(NAME)
    view = part.ModelingViews.WorkView
    expl.Show(view)

    def pos(c):
        t = a.AskCompPosition(expl.Tag, c.Tag)
        return [float(t[i][3]) for i in range(3)]

    moved, static, bad = 0, 0, []
    for c in comps:
        d = offs.get(c.Name.upper())
        if d is None:
            bad.append(("unknown", c.Name))
            continue
        if not any(d):
            static += 1
            continue
        t = a.AskCompPosition(expl.Tag, c.Tag)
        r = [[float(t[i][j]) for j in range(3)] for i in range(3)]
        p0 = pos(c)
        local = [sum(r[j][i] * d[j] for j in range(3)) for i in range(3)]
        a.ExplodeComponent(expl.Tag, c.Tag, [[1.0, 0.0, 0.0, local[0]], [0.0, 1.0, 0.0, local[1]],
                                             [0.0, 0.0, 1.0, local[2]], [0.0, 0.0, 0.0, 1.0]])
        err = math.dist(pos(c), [p0[i] + d[i] for i in range(3)])
        if err > 0.01:
            bad.append(("off", c.Name, err))
        else:
            moved += 1
    log("components", len(comps), "moved", moved, "static", static, "bad", len(bad), bad[:5])
    if bad:
        raise RuntimeError("not saved")
    expl.Hide(view)
    view.Fit()
    st = part.Save(NXOpen.BasePart.SaveComponents.TrueValue, NXOpen.BasePart.CloseAfterSave.FalseValue)
    st.Dispose()
    s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    part, st = s.Parts.OpenBaseDisplay(TOP)
    st.Dispose()
    log("reopened explosions", [e.Name for e in part.ComponentAssembly.Explosions])
    log("DONE")
except Exception:
    log(traceback.format_exc())
f.close()

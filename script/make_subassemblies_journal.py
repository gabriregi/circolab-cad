# NX 2412 journal: builds TRAY_96.prt, EMPTY_CHAMBERS.prt, EMPTY_CABINETS.prt in circolab_cad.
# Components reference the existing .prt files of circolab_pipette_cleaner.prt (no geometry copied),
# placed at the same absolute position/orientation they have in the main assembly.
import os, re, traceback
import NXOpen, NXOpen.Assemblies

DIR = r"C:\Users\webga\progetti\cad\circolab_cad\nx\macchina"
MAIN = os.path.join(DIR, "circolab_pipette_cleaner.prt")
OUT = r"C:\Users\webga\AppData\Local\Temp\claude\s\410554522266\scratchpad\make_log.txt"
STATIONS = ["S1_wash", "S2_chem", "S3_rinse", "S4_us", "S5_rinse", "S6_dry"]
f = open(OUT, "w")
def log(*a): f.write(" ".join(str(x) for x in a) + "\n"); f.flush()

s = NXOpen.Session.GetSession()

def collect(c, acc):
    acc.append(c)
    for k in c.GetChildren(): collect(k, acc)
    return acc

def find(comps, station, kind):
    pat = re.compile(r"^%s__%s\d*$" % (re.escape(station), kind), re.I)
    hits = [c for c in comps if c.Prototype is not None and pat.match(c.Prototype.Leaf)]
    if len(hits) != 1:
        raise RuntimeError("%s %s: expected 1 component, found %d" % (station, kind, len(hits)))
    return hits[0]

def build(name, items):
    path = os.path.join(DIR, name + ".prt")
    if os.path.exists(path):
        raise RuntimeError("%s exists already - not overwriting" % path)
    new = s.Parts.NewDisplay(path, NXOpen.Part.Units.Millimeters)
    for cname, comp, pt, mx in items:
        proto = comp.Prototype
        rs = comp.ReferenceSet or "Entire Part"
        added, st = new.ComponentAssembly.AddComponent(proto, rs, cname, pt, mx, -1)
        st.Dispose()
        log("  +", cname, "->", proto.Leaf, "refset", rs, "at", (pt.X, pt.Y, pt.Z))
    new.Save(NXOpen.BasePart.SaveComponents.FalseValue, NXOpen.BasePart.CloseAfterSave.FalseValue)
    log("saved", path)
    return path

try:
    main, st = s.Parts.OpenBaseDisplay(MAIN); st.Dispose()
    comps = collect(main.ComponentAssembly.RootComponent, [])
    log("main:", main.Leaf, "components:", len(comps))

    def at(c):
        p, m = c.GetPosition()
        return p, m

    # TRAY_96: one 96-tip rack (identical in every station), Z-up, origin at its own origin
    rack = find(comps, "S1_wash", "RACK_96")
    p, m = at(rack)
    build("TRAY_96", [("TRAY_96", rack, NXOpen.Point3d(0.0, 0.0, 0.0), m)])

    for out_name, kind, tag in (("EMPTY_CHAMBERS", "CHAMBER", "CHAMBER"),
                                ("EMPTY_CABINETS", "CABINET_BAY", "CABINET")):
        items = []
        for stn in STATIONS:
            c = find(comps, stn, kind)
            p, m = at(c)
            items.append(("%s_%s" % (stn.upper(), tag), c, p, m))
        build(out_name, items)

    # verification: reopen each file fresh and list component positions
    s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    for n in ("TRAY_96", "EMPTY_CHAMBERS", "EMPTY_CABINETS"):
        part, st = s.Parts.OpenBaseDisplay(os.path.join(DIR, n + ".prt")); st.Dispose()
        root = part.ComponentAssembly.RootComponent
        kids = list(root.GetChildren())
        log("VERIFY", n, "units", part.PartUnits, "components", len(kids))
        for k in kids:
            p, m = k.GetPosition()
            nb = len(collect(k, [])) - 1
            log("   ", k.Name, "|", k.Prototype.Leaf if k.Prototype else None, "| pos", (p.X, p.Y, p.Z), "| subcomponents", nb)
    log("DONE")
except Exception:
    log(traceback.format_exc())
f.close()

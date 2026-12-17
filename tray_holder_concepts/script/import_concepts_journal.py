# NX 2412 journal: imports C1..C4 *.step (from tray_holder_concepts.py) as native NX assemblies
# in this folder, then reopens each .prt and lists its structure.  Never overwrites an existing .prt.
import glob, os, traceback
import NXOpen

DIR = r"C:\Users\webga\progetti\cad\circolab_cad\tray_holder_concepts\vecchi"
# every *.step in this folder that has no .prt yet (concepts and DEMO states)
NAMES = sorted(n[:-5] for n in glob.glob(os.path.join(DIR, "C[1-5]", "*.step"))
               if not os.path.exists(os.path.join(DIR, n[:-5] + ".prt")))
LOG = os.path.join(DIR, "import_concepts.log.txt")
f = open(LOG, "w")
def log(*a): f.write(" ".join(str(x) for x in a) + "\n"); f.flush()

s = NXOpen.Session.GetSession()

def tree(c, d=0, acc=None):
    acc = [] if acc is None else acc
    acc.append((d, c))
    for k in c.GetChildren(): tree(k, d + 1, acc)
    return acc

try:
    for n in NAMES:
        stp, prt = os.path.join(DIR, n + ".step"), os.path.join(DIR, n + ".prt")
        if os.path.exists(prt):
            log("SKIP (exists):", prt); continue
        imp = s.DexManager.CreateStep214Importer()
        imp.InputFile = stp
        imp.OutputFile = prt
        imp.SettingsFile = r"C:\Program Files\Siemens\NX2412\step214ug\step214ug.def"
        imp.ObjectTypes.Solids = True
        imp.ImportTo = NXOpen.Step214Importer.ImportToOption.NewPart
        imp.FileOpenFlag = False
        imp.ProcessHoldFlag = True
        imp.Commit()
        imp.Destroy()
        log("imported", stp, "->", prt, "exists:", os.path.exists(prt))
    s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    for n in NAMES:
        part, st = s.Parts.OpenBaseDisplay(os.path.join(DIR, n + ".prt")); st.Dispose()
        root = part.ComponentAssembly.RootComponent
        nodes = tree(root) if root else []
        bodies = sum(len(list(c.Prototype.Bodies)) for _, c in nodes
                     if c.Prototype is not None and hasattr(c.Prototype, "Bodies"))
        log("VERIFY", n, "units", part.PartUnits, "| components", len(nodes) - 1, "| solid bodies", bodies)
        for d, c in nodes:
            if 0 < d <= 2:
                log("   " + "  " * d + c.DisplayName)
        s.Parts.CloseAll(NXOpen.BasePart.CloseModified.CloseModified, None)
    log("DONE")
except Exception:
    log(traceback.format_exc())
f.close()

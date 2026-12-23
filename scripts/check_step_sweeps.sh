#!/bin/sh
# Has OpenCASCADE read sweeps written here, and make some of the same ones itself, and compares the volumes.
# Usage: scripts/check_step_sweeps.sh <scratch folder>. Needs the neighbouring FreeCAD build that occt.sh uses, or the FreeCAD
# snap, which can't read /tmp.
set -e
work="$1"
mkdir -p "$work"
work=$(cd "$work" && pwd)
here=$(cd "$(dirname "$0")" && pwd)
rm -f "$work"/*.step "$work/sweeps.json"
cargo run -q --release -p coreshape --example sweeps_to_step -- "$work"
sh "$here/occt.sh" "$work" "$here/check_step_sweeps.py" 400 || true
if [ ! -f "$work/sweeps.json" ] && command -v freecad.cmd >/dev/null; then
    KR="$work" timeout 900 freecad.cmd "$here/check_step_sweeps.py" </dev/null >/dev/null 2>&1 || true
fi
python3 -I - "$work" <<'PY'
import json, sys
work = sys.argv[1]
got = json.load(open(work + "/sweeps.json"))
bad = 0
for line in open(work + "/expected.txt"):
    name, volume, faces = line.split()
    volume = float(volume)
    r = got["read"].get(name)
    if r is None:
        print("WRONG", name, "not read")
        bad += 1
        continue
    def told(r):
        text = "off by %.1e" % (r["volume"] / volume - 1)
        return text if r["mesh"] is None else text + " by its integral, %.1e by its mesh" % (r["mesh"] / volume - 1)
    # Where its integral differs, a fine mesh of its own shape settles which is wrong.
    near = r["mesh"] is None or abs(r["mesh"] / volume - 1) < 2e-3
    fine = r["valid"] and r["solids"] == 1 and near
    print("ok   " if fine else "WRONG", name, "here %.9g," % volume, "read back", told(r), "valid", r["valid"], "faces", r["faces"], "of", faces)
    bad += not fine
    m = got["made"].get(name)
    if m:
        print("        made by OpenCASCADE:", m["error"] if "error" in m else told(m) + ", valid %s" % m["valid"])
print("wrong:", bad)
sys.exit(1 if bad else 0)
PY

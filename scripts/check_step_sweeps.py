# Runs under OpenCASCADE. Reads the sweeps written here, measuring each by its own integrals, and by a fine mesh too where those
# come out different, and makes the ones it can for itself.
import glob, json, os
import Part, FreeCAD
work = os.environ["KR"]
v = FreeCAD.Vector
out = {"read": {}, "made": {}}
expected = {n: float(v) for n, v, _ in (line.split() for line in open(os.path.join(work, "expected.txt")))}
def mesh_volume(name, shape, deflection=0.001):
    if abs(shape.Volume / expected[name] - 1) < 1e-6:
        return None
    points, faces = shape.tessellate(deflection)
    return sum(points[a].dot(points[b].cross(points[c])) for a, b, c in faces) / 6.0
def save():
    with open(os.path.join(work, "sweeps.json"), "w") as f:
        json.dump(out, f)
for path in sorted(glob.glob(os.path.join(work, "*.step"))):
    name = os.path.basename(path)[:-5]
    shape = Part.Shape()
    shape.read(path)
    out["read"][name] = {"volume": shape.Volume, "mesh": mesh_volume(name, shape), "valid": shape.isValid(), "solids": len(shape.Solids), "faces": len(shape.Faces)}
    save()

points, knots, frame = [], [], None
for line in open(os.path.join(work, "path.txt")):
    kind, *rest = line.split()
    rest = [float(x) for x in rest]
    if kind == "p":
        points.append(v(*rest))
    elif kind == "k":
        knots.append(rest[0])
    else:
        frame = (v(*rest[:3]), v(*rest[3:]))
unique = sorted(set(knots))
curve = Part.BSplineCurve()
curve.buildFromPolesMultsKnots(points, [knots.count(k) for k in unique], unique, False, 3)
spline = Part.Wire(curve.toShape())
corner = [v(0, 0, 0), v(0, 0, 12), v(9, 3, 15), v(11, 14, 12)]
bent = Part.makePolygon(corner)
def rectangle(o, x, y):
    c = [o + x * a + y * b for a, b in ((-1.5, -1), (1.5, -1), (1.5, 1), (-1.5, 1))]
    return Part.makePolygon(c + [c[0]])
world = rectangle(v(0, 0, 0), v(1, 0, 0), v(0, 1, 0))
def made(name, spine, profile, mode, transition):
    try:
        pipe = Part.BRepOffsetAPI.MakePipeShell(spine)
        if mode == "keep":
            pipe.setTrihedronMode(v(0, 0, 0), v(0, 0, 1))
        else:
            pipe.setFrenetMode(False)
        pipe.setTransitionMode(transition)
        pipe.add(profile, False, False)
        pipe.build()
        pipe.makeSolid()
        shape = pipe.shape()
        out["made"][name] = {"volume": shape.Volume, "mesh": mesh_volume(name, shape), "valid": shape.isValid()}
    except Exception as e:
        out["made"][name] = {"error": str(e)}
    save()
made("tube", spline, Part.Wire(Part.makeCircle(1, points[0], frame[1])), "", 0)
made("corners", bent, world, "", 1)
made("round_corners", bent, Part.Wire(Part.makeCircle(1)), "", 1)
made("kept", spline, world, "keep", 0)
save()

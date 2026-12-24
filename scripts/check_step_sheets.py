# Runs under OpenCASCADE, by way of occt.sh. Reads the sheets written here and says what it finds, and writes some of its own
# for this kernel to read back.
import glob, json, math, os
import Part, FreeCAD
work = os.environ["KR"]
out = {"read": {}, "wrote": {}}


def measured(shape):
    """The area of a lone face from what it's made of, as read: a curve's length times how far it was swept, or a cap's height
    round its sphere. OpenCASCADE's own integral stops short on a curve whose curvature jumps, and on a cap with one edge loop:
    its meshes, refined, go past it toward these."""
    if len(shape.Faces) != 1:
        return None
    face = shape.Faces[0]
    kind = type(face.Surface).__name__
    edges = [e for e in face.Edges if not e.Degenerated]  # A point a face comes to is an edge with no curve.
    straight = [e for e in edges if type(e.Curve).__name__ == "Line"]
    others = [e for e in edges if type(e.Curve).__name__ != "Line"]
    if kind == "SurfaceOfExtrusion" and len(straight) == 2 and len(others) == 2 and abs(others[0].Length - others[1].Length) < 1e-9:
        return others[0].Length * straight[0].Length
    if kind == "Sphere" and len(face.Wires) == 1 and all(type(e.Curve).__name__ == "Circle" for e in others) and not straight:
        ball, rim = face.Surface, others[0].Curve
        off = rim.Center - ball.Center
        middle = face.CenterOfMass - ball.Center
        if all((e.Curve.Center - rim.Center).Length < 1e-9 for e in others):
            up = off.Length if off.dot(middle) > 0 else -off.Length
            return 2 * math.pi * ball.Radius * (ball.Radius - up)
    return None


for path in sorted(glob.glob(os.path.join(work, "*.step"))):
    name = os.path.basename(path)[:-5]
    if name.startswith("occt_"):
        continue
    shape = Part.Shape()
    shape.read(path)
    free = 0
    for s in shape.Shells:
        free += len(s.getFreeEdges().Edges)
    out["read"][name] = {"area": shape.Area, "valid": shape.isValid(), "shells": len(shape.Shells), "solids": len(shape.Solids), "faces": len(shape.Faces), "free": free, "measured": measured(shape)}

v = FreeCAD.Vector
def wrote(name, shape):
    shape.exportStep(os.path.join(work, "occt_%s.step" % name))
    out["wrote"][name] = {"area": shape.Area, "kind": shape.ShapeType, "faces": len(shape.Faces)}
wrote("plane", Part.makePlane(10, 20))
wrote("cylinder_side", Part.makeCylinder(5, 8).Faces[0])
wrote("sphere", Part.makeSphere(5).Faces[0])
box = Part.makeBox(10, 20, 30)
wrote("box_five_sides", Part.Shell(box.Faces[:5]))
wrote("two_apart", Part.makeCompound([Part.makePlane(10, 20), Part.makePlane(5, 5, v(50, 0, 0))]))
curve = Part.BSplineCurve()
curve.interpolate([v(0, 0, 0), v(5, 3, 0), v(10, 0, 0), v(15, 3, 0)])
wrote("extruded_spline", curve.toShape().extrude(v(0, 0, 4)))
points = [[v(i * 5, j * 5, math.sin(i) * math.cos(j)) for j in range(5)] for i in range(5)]
surface = Part.BSplineSurface()
surface.interpolate(points)
wrote("free_form", surface.toShape())
with open(os.path.join(work, "sheets.json"), "w") as f:
    json.dump(out, f)

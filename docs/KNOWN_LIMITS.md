# Known limits and open defects

What the kernel refuses, what it only approximates, and what hasn't been tested. The sketch solver's limits and results are in
[SKETCH_SOLVER.md](SKETCH_SOLVER.md), and the MCP server's in [MCP.md](MCP.md). Every section was last compared with the code on 2026-11-09.

Numbers come from the runs described here. To replay any fuzz case:

```sh
cargo run --release -p coreshape --example replay -- <grid|rot|prism|gen|al|ext|rev|loft> <seed>
```

## What isn't built

These are missing, not failing. [PLAN.md](PLAN.md) has the order.

- **Offset and shell through a neck with a smooth wall that isn't round,** such as an oval loft's, or a fillet onto a ball off its middle. Necks of most other shapes part, moving in and out: see [below](#offset-shell-and-draft). Necks made by a sweep, and shells with open faces through a flared neck, haven't been tested.
- **A saved import of anything but a file's parts as bodies of their own.** One merged into a body, or from `import_step_parts`, is built from its text each time. The bytes are a cache for one version and one kind of machine, not a format to keep parts in, and a display mesh read back has 32 bits to a number.
- **Saved steps of sketches, imports and copies of parts.** Sketches are quick, an import is saved as one, and a step holding copies that share their part (`import_step` with `new_body`, `import_step_parts`) isn't saved. Each is named in `step_sources` with why. Nor is a step with a body that doesn't check out as valid, which only shows once it's written. What's offered and not taken stays in memory until the next document is opened, or `drop_saved_offers`. Bytes go by the program's build, so a new version builds everything once. See [MCP.md](MCP.md#keeping-whats-built-between-sessions), and [Documents](#documents) for sizes and times.
- **A Boolean of two outlines in one plane that nearly touch along a stretch,** within about a thousandth for many millimetres. It's refused, saying where and for how far. Extrude the rim itself in place of a sketch drawn close to it.
- **An offset out past a bite that gets smaller but doesn't go,** where its faces can't be moved where they are: a ball's or a cylinder's cut through a rim, mostly. It's refused since 2026-12-24. Before, the bite was filled in without a word whenever its faces got in the way, however much of it should have been left: 14 of 600 random parts, of which the fuzzer noticed one. A bite smaller than the move goes, as it should. The same holds for a rounded boss moving in, as under a shell.
- **Thin lofts to a point along guides, through several outlines, or along an open curve.** Solid lofts along smooth guides made of several pieces can crease where the pieces join.
- **A draft that changes the topology,** other than taking a fillet off and putting it back, and a draft of a face that meets one that isn't drafted smoothly along a curve. Draft on spline, turned and free-form faces is built: see [below](#offset-shell-and-draft).
- **Sheets:** a fillet between sheets that aren't joined, a free-form patch carried on with its curvature (it goes straight on along its tangents), a union of a sheet with a solid, and three faces on an edge. Extending, trimming by each other, Booleans, offset, delete face, fillet, chamfer and draft are built since 2026-12-23: see [below](#sheet-bodies).
- **Sheet metal:** forming tools; and refused, each saying why: a round hole drilled through a bend laid flat, closed corners other than between flanges of 90 degrees on edges meeting square, rips along curves, and turning a round face with something cut into it into sheet metal. See [below](#sheet-metal).
- **Holes and drawings:** Rc, NPTF and UNEF threads and the sizes no source was found for, and moving dimensions that were placed by hand off each other. See [Holes](#holes) and [Drawings](#drawings).
- **More kinds of blend.** A corner where every edge is blended can be filled smoothly, since 2026-12-27; there are only mitres where a blend passes a vertex where an edge it doesn't blend turns sharp: see [below](#fillets-and-chamfers). Corners for fitted blends are built since 2026-11-30: three chains meeting in a ball, two in a mitre, three chamfers at a point, ends that narrow to nothing, and ends at a reflex corner. Since 2026-12-02: a chain passing a vertex where an edge it doesn't blend is sharp, or turns sharp a little way along, as at the start of a loft's rail, is split there and its halves meet in a mitre; four or more fillets at a corner; a second fillet of a smaller radius running on between the first ones; a convex fillet and a concave one at a corner with the third edge sharp; and a radius varying along a chain meets ball corners, passes creases and runs into edges with radii of their own. Since 2026-12-04: corners of any number of edges, some left sharp, convex mixed with concave, chamfered, or come to with different radii. The mitre is refused where that edge hardly bends near the blend and bends inwards, as the rails of a loft that narrows and widens again can (a 60 by 45 rectangle, a circle of 14 and an ellipse of 22 by 15.4, filleted at the ellipse by 0.2 or more): the two halves are within thousandths of a millimetre of each other for a millimetre, and what belongs there is a piece where the ball rolls round the edge. A radius so small that the ball never comes to where the edge bends works.
- **A round along a foot past a wall that turns by a degree or two** goes on beside that wall until it's past it, which can be a long way, and the usual route stops it square after about three times its width. Picking the next edge too avoids it. Where several edges in a row are much shorter than the round is wide, small steps can be left where their ends meet.
- **Sweeps:** rounding a corner in place of mitring it, more than one guide, and a twist or guide round a corner. Spline paths, corners, keeping the orientation, twist, a guide and keeping to a face are built since 2026-12-23: see [below](#sweeps).
- **A split of a solid by a free-form face that doesn't reach across it.** The face can be extended as a sheet first, and the solid split by that.

## Fuzz results

25,000 randomized cases, each running union, subtract and intersect. Every returned result is
checked three independent ways: validity with a watertight mesh, the volume identities, and
point membership against both inputs.

| Category | Cases | Refused | Wrong |
|---|---|---|---|
| Boxes on an integer grid | 5,000 | 0 | 0 |
| Boxes in arbitrary orientations | 5,000 | 0 | 0 |
| Prisms and plates on a grid | 5,000 | 0 | 0 |
| Any primitive in general position | 5,000 | 4 (0.08%) | 0 |
| Primitives aligned on a grid | 5,000 | 198 (4.0%) | 0 |

"Refused" counts cases where at least one of the three operations returned an error.

**General-position refusals,** all still unexplained at the level of a root cause. They are
not tangency cases by construction, so they deserve a closer look:

| Seed | Message |
|---|---|
| 1305 | A sphere region crosses the other body but was not cut there |
| 1881 | The result does not close: an edge is used by 1 face |
| 2056 | Two edges claim the same continuation, on a cone |
| 4609 | Two edges claim the same continuation, on a sphere. Comes right since 2026-12-24 |

**Aligned refusals** are nearly all exact tangency between surfaces with no closed-form
intersection, which integer grids produce often: a torus touching another or a cylinder, for
example, gives a curve that crosses itself there. A few of these report as internal errors
("two edges claim the same continuation", "the result does not close") rather than naming the
tangency, because the curve touches a face boundary tangentially at a vertex.

Since 2026-12-24, edges that leave a vertex nearly together are put in order at one distance from
it. Of the first 2,000 aligned cases that leaves 37 refused where it was 56, with none of the 37 new
and none wrong. The table above is from before that.

**Spline shapes,** in the same three checks, against a primitive or another of their kind. Run with `SPLINES=1`:

| Category | Cases | Refused | Wrong |
|---|---|---|---|
| Free-form splines and ellipses, extruded | 1,000 | 1 (0.1%) | 0 |
| Spline profiles, revolved | 1,000 | 1 (0.1%) | 0 |
| Lofts through mixed sections | 1,000 | 1 (0.1%) | 0 |

Rerun on 2026-11-09 after solving ray crossings directly: 1,000 of each category here, with 0 wrong and the same three refused, and 3,000 of each in the table above, with 0 wrong.

A loft fuzz case on 2026-11-09 (`loft 535`) showed that whether a curve just grazing a free-form face got found depended on where the search's range happened to be halved, which could put a point on the wrong side of a part. The fix keeps halving wherever a dip could hide, and a test holds that ray over ranges from 4 to 40. It's an old fault that a faster ray test happened to expose, so earlier runs' 0 wrong were lucky on this one.

The refusals are "extrusion and torus meet in a loop too small to trace" (`ext 775`) and "plane and torus are tangent at a point on their
intersection" (`rev 115`). The loft's is "two edges claim the same continuation" (`loft 912`), an internal error near a tangency that should name it. About one generated loft in twelve is refused when it's built, as a fold or as sides that cross, and doesn't count as a case. An earlier run reported one wrong result, a mesh that wouldn't close on a seed-96 extrusion. The profile really did cross
itself, within the last sample before a corner, and outlines are now checked more closely toward corners, so that one is now refused.

**In OpenCASCADE,** all 63 parts of the gallery read back valid: 15 swept spline parts, 13 lofts and free-form parts, and the rest analytic. On the 15 spline parts, volumes agree to 3e-7 or better on 13. On `spline_outline` and `spline_drilled`, OpenCASCADE's
reported volume is 1.8e-4 and 1.6e-4 above this kernel's. Its own numbers settle this in the kernel's favour: for `spline_outline`, a polygon through 20,001 points
of OpenCASCADE's own edges gives a cap area of 812.6155, and this kernel's is 812.6155, while its `Area` for that face says 812.9296. A mesh of the solid made by OpenCASCADE
has volume 8126.09, against this kernel's 8126.16 and its reported 8127.58.

## Real parts

`crates/mcp/tests/real_parts/` holds 62 parts and 5 assemblies: brackets, flanges, housings, gears, shafts, fasteners with real threads, enclosures, manifolds, pipes and a spring. Each is modelled the way a person does it, feature by feature through the tools an app uses, with flush faces, centred holes, ribs that meet walls exactly and fillets late in the history. If a step is refused, that's written down and it's turned off, so the rest still gets tried.

Each one is then checked by things that don't depend on this kernel's own answer: a volume formula where one is easy (43 of the 61), the holes through it, where its bounds should be, a watertight mesh, its STEP file read by OpenCASCADE for validity, volume and solids, dimensions changed and changed back, and saved and reopened. `scripts/check_real_parts.sh <folder>` makes the table, and `scripts/real_parts_sheet.py` a picture of them all. `crates/mcp/tests/real_parts.rs` holds it to what's expected, with volumes from OpenCASCADE or a formula: a part that stops working fails it, and so does one that starts to, until the file says so.

| | Whole | A step refused | Something wrong |
|---|---|---|---|
| First run | 46 of 63 | 12 | 5 |
| With the real parts' fixes | 56 of 63 | 5 | 2 |
| With the fillet work too | 59 of 63 | 4 | 0 |
| With a boss's root fillet beside a rib fixed | 60 of 63 | 3 | 0 |
| With fillet corners, on 2026-11-30 | 61 of 63 | 2 | 0 |
| With shells of blended bodies, on 2026-12-26 | 62 of 63 | 1 | 0 |

A part is only whole if everything above holds, at its own dimensions and after each change. Of the first run's 5 wrong, 2 were really wrong, on fillets and chamfers, and the fillet work fixed both (below), 2 were assemblies coming to rest a degree or so off, now fixed, and 1 was OpenCASCADE's: see the spring below.

The table's own count for the last row says 1 wrong, the drafted cup, and that one is OpenCASCADE's. Hollowed after its fitted fillet, the cup reads back 1.8% to 2.5% short in OpenCASCADE's volume, while OpenCASCADE's own mesh of the same files, at 0.005, comes to within 3e-5 of this kernel's, at the cup's own dimensions and after each change. Its walls, measured on that mesh at about 490 places each, are 2 and 2.5 thick as asked, to 0.007.

Merging the fillet work also showed that one part counted whole was wrong all along: the plate with drafted bosses and a rib. Its fillet around the bosses' roots came out at half, and the old checks had no formula for that step. The fillet's own checks then refused it, and on 2026-11-12 it was fixed: see fillets below. The part is whole, and its fillets match a numerical integral to 5e-6, at its own dimensions and after each change.

**What was refused or wrong, most common first, and what happened to it:**

| What | Parts | Now |
|---|---|---|
| A rounded rectangle whose corners meet, which is what a slot is, was refused for having sides of no length | 5 | Fixed |
| Fillets and chamfers: see below | 6 | Four fixed by the fillet work, two open |
| An assembly's new mate left its part a degree or so off, and turned by however its origin was placed | 2 | Fixed: a part turns about where it's held, and a new mate comes to rest at zero if it's that part's only one |
| A pattern of a pattern, as for a grid of countersinks | 1 | Fixed |
| A tangential inlet: a cylinder just touching another's wall from inside, as in a cyclone | 1 | Fixed: the curve is two loops crossing where they touch, and it's worked out directly |
| Shelling a square-to-round duct | 1 | The shell is fixed, since 2026-12-23. Flanges on its own rims go on, since 2026-12-24, and ones whose holes nearly follow the opening are refused, see below |

**The duct adapter's flanges.** Flush flanges go on by carrying the duct's own rims on: extrude `f3:start` and `f3:end` by the flange's thickness, and put a ring round each. The rims' inner edges are traced curves, and an extrude takes those. That's `p64_duct_flush_flanges`, whole at every change. Its volume is the duct's, 5 times each rim's area and the two rings together, and OpenCASCADE reads it as one valid solid 1.2 mm³ off in 136,113, its integrator being 2.4 out on the duct by itself.

Flanges drawn with their holes at the wall's thickness, as in `p53_duct_adapter`, are still refused, and now say why. The wall is 3 thick measured square to it, and the sides lean and twist, so the opening isn't a rectangle 3 in all round: each long side touches that rectangle at one end, running along it as it does, and is 0.22 off at the other, and the short sides are 0.06 to 0.47 off. 13 mm from where they touch, they're still only 1e-4 apart, so the ledge left between them comes to nothing over many millimetres. The refusal says that the outlines of the two parts nearly touch, near which point, and for how far they stay within 0.001 mm of each other: 25 mm for the square flange, and 30 for the round one, whose hole touches the opening at a tangency in several places. With the hole 2, 2.5, 3.03 or 3.2 in, either flange goes on, and the volume is the duct's and the ring's together. A round hole 3.03 in crosses the opening at a very slight slant, which used to fail with an internal error, as which edge was on which side of the other was judged at different distances from where they cross.

**Fillet and chamfer failures the real parts found:**

| Part | What happened | Now |
|---|---|---|
| Gusset bracket | **Wrong.** Rounding a rib where it meets the plate, when the rib ends in a sharp wedge, left strips of fillet standing in the air past the tip | Fixed, and whole at every change |
| Shelf bracket | **Wrong.** A chamfer on an edge that ends on another feature's face did nothing or almost nothing | Fixed, and whole at every change |
| Gearbox housing | Refused: the bottom edge of a box whose corners were filleted | Fixed. Its script then named the rim's top face wrongly and expected the wrong bounds, which nothing had reached before, and both are corrected |
| Connecting rod | Refused at one other length | Fixed. Its fillet also came out 5.4 mm³ bigger on each edge than it should, hanging out past the web's sides, and now matches a numerical integral of the ideal fillet kept over the web to 6e-6 |
| Moulded cup | Refused: the bottom edge of a drafted box | The fillet works and matches OpenCASCADE's own fillet to 1.2e-5. The shell after it is refused, as a smooth edge of a fitted face can't be moved to within the tolerance |
| Pipe tee | Refused: the crotch of a tee, as two blended edges meet at an angle | Fixed on 2026-11-30: the pipes' walls are tangent at the crotch, so each half of the fillet narrows to nothing there. OpenCASCADE refuses it. The 334.077 it adds is the tee closed by the ball, worked out with none of the kernel by `crates/kernel/examples/tee_oracle.rs`, to 1e-4 |
| Plate with drafted bosses and a rib | Counted whole, but **wrong**: half the fillet around each boss's root was missing | Fixed: 118.6363 added, as a numerical integral of the drafted ring less the rib's strip says, 118.63631 here. See fillets below |

**Moving dimensions at random.** Each part that takes under 30 seconds was also rebuilt with all its dimensions moved by up to 5%, six times over: 306 rebuilds fine, 10 refused, 12 wrong. All 12 wrong are the two fillet and chamfer parts above. Of the 10 refused, 4 are the parts above that can't be drawn at all yet, 4 are a fillet rightly running into a hole that's near it, and 2 are a splined shaft, whose relief groove is exactly tangent to the groove floors and flush with their ends: "two edges claim the same continuation", at some dimensions and not others, and that's not been fixed. Some dimensions are held still for this where a part's design depends on them together, as `scan_fixed` in its script says.

**What this says about the Boolean fuzz below.** Its refusal on aligned primitives, 5.1% and now 4.0%, is mostly exact tangency among tori, and none of these parts hit that. Tangency they do have, they come through: a rib tangent to a boss, an ear tangent to its round end, a rabbet level with where a fillet starts, a ball on a shank of its own size, a thread on a shaft, a hinge's knuckle tangent to its plate, and equal cross drillings. So this measure and that one aren't the same thing, and this one is closer to what someone modelling will meet.

**Speed.** Most parts take under 5 seconds, including all those checks, and the handwheel and the duct about 13. Threads and springs take minutes that way, as those checks rebuild them. Cutting an M8 thread 30 mm long took 28 to 57 seconds on a busy machine, and changing a dimension on it takes as long again. A person would notice that.

**Clumsy in the tools, as opposed to wrong in the kernel.** These all got in the way of modelling, and none were refused:

- **A sketch's circular repeat moves its region and doesn't turn it,** so a gear's tooth space or a groove around a shaft needs a pattern feature rather than the repeat that looks right for it.
- **A list of parts can't follow a count.** A Boolean that welds a pattern's copies names them, as `f5` and `f5.1`, so changing the count breaks it.
- **Connector places, instance places and relation amounts are numbers,** where a feature's are expressions. A connector given as a place doesn't follow a dimension.
- **A face's axis points go by which piece a key finds first.** On a bore through two walls, that's one wall's middle, and which wall isn't obvious. `connector_candidates` shows them, but it takes that step.
- **An edge is hard to name when there are many like it.** Rounding all the roots of a heat sink's fins takes a box and a direction together, where `between` takes one pair of faces at a time.
- **Which way an axis point's z goes** depends on how the feature was drawn, and it decides whether the start or the end of a knuckle is the one that's wanted.

## STEP import

`coreshape::import::step::read_step`, or the `import_step` feature. It reads closed solids on planes, cylinders, cones, spheres, tori, curves swept along a line or around an axis, and rational B-spline surfaces, in millimetres, metres, inches and so on.

- **The `import_step` feature brings in what it can.** Each solid is built on its own, and one that can't come in is left out with a note naming it, by its place among the file's solids, its part's name and its entity number, and saying why. Only a file with nothing that can come in fails the feature. `read_step` and `read_step_parts` still refuse a whole file for one solid, as the refusals below say, and now name the solid; `read_step_each` is what the feature uses.
- **A solid whose faces meet at a single point** is read with a corner for each side, in the same place, as a Boolean leaves such a point, and the feature notes it. A file has them as one vertex, which this kernel can't have, and refused the whole file for it.
- **Copies in a file are built once.** A part used many times is one solid placed many times, and some writers also write a part out again, entity for entity, for each use. Those are found by comparing the entities and built once. A mirrored copy is a different shape, and is built on its own.

- **Refused, naming the surface and how many faces use it:** any other surface, so that no result has faces missing.
- **Refused, naming the solid:** a solid that isn't a boundary representation, such as `CSG_SOLID` or `EXTRUDED_AREA_SOLID`. An earlier version quietly dropped any solid it didn't recognise: one file's second solid went missing, 68,722 for 868,722, with no error. Faceted solids are read now.
- **Refused, saying why:** a B-spline surface with a fold or of degree above 16, a face that runs across its surface's seam, or a closed one with no edges of its own at all, as OpenCASCADE writes a whole sphere or torus converted to B-splines. A closed one whose seam is on the face's own boundary is fine: it's cut into two faces along its parameter. A pole is fine too, where a whole side shrinks to a point.
- **Refused:** a solid bounded by an open shell, a shell the file calls closed that has a face on only one side of some edge, and a surface of revolution of a curve other than a line or circle that turns too far for one face, which an extrusion's curve can do because it gets cut up.
- **Assemblies come in as one body per use of each part,** placed by item-defined transformations and mapped items, nested to any depth, and each copy after the first gets a key of its own (`@f.k`). Writers disagree on which way round a placement's items go, so this looks up which representation really holds each. Going by the order alone put one file's part on the wrong side of the assembly. A shape that only describes a part, such as validation properties or the history of how a feature was made, is no further copy of it.
- **A placement listed beside a solid, in a part nothing else places, moves that part.** That's how ACIS writes a body's own transform, and OpenCASCADE reads it that way by default, so the two agree on where these parts are: 6 files here. The standard doesn't actually say so. It's a reference for assemblies, and a reader going strictly by it would leave them where their coordinates say.
- **A document keeps an assembly's parts apart with the mode `new_body`,** as [separate bodies](#several-bodies). With the default `add` it merges them by Boolean, as one body, which can't always work. Of 4 assemblies tried: `cubcylso` (2 solids) merged in no time; `bernetl` (7) merged, and rightly lost volume where its parts overlap; `as1` (18) was refused after 56 s and `rear` (40) after 14 s, with a message saying to use `new_body`.
- **Exact forms where they're hiding.** A straight line revolved is read as a plane, cylinder or cone, and a circle revolved as a torus or sphere, including the apple and lemon a circle makes when the axis goes through it. A straight line extruded is a plane. Some writers give a circle's trim in degrees whatever unit they declare, so more than a whole turn counts as a whole turn, and as degrees when working out which side of the axis the arc is on.
- **Faces change shape on the way in.** This kernel's edges have two different ends and its curved faces stay within half a turn, so a seamed full cylinder comes in as two halves under one name, and so on. Volumes and areas don't change.
- **Traced edges.** A B-spline edge between two surfaces, which is how other systems store an intersection curve, gets resampled onto both surfaces, so it follows them to this kernel's tolerance and not the file's. That's why `tee` and `cross_drilled` differ from OpenCASCADE by about 1e-6 relative.
- **A file's flags aren't trusted.** Writers get these wrong in practice: `FACE_BOUND` senses that OpenCASCADE's own reader repairs by looking at the shape, an edge's sense against its line when the two ends say otherwise, and a hole listed before a face's outer loop. So this works out each loop's direction from its neighbours, lets simple faces vote on which way round the group goes, takes a line's direction from its two ends, and puts the largest loop first.
- **Units are the ones the geometry is assigned,** through its representation's context. An earlier version took the first in the file, and read every inch part as millimetres.
- **A file's gaps are healed or stated, within a limit.** Vertices move onto the surfaces around them, by up to a thousandth of the part and never more than 0.25 mm. Where surfaces cross, edges get traced onto both exactly. Where they're tangent or close to it, as around a fillet, nothing useful can bring them together, so the file's curve and vertices stay. Close to tangent means a move more than 8 times the gap it would close: following one of those moved a vertex 0.018 mm to close a much smaller gap, put a kink in an edge, and took 2% off a small face. The widest gap left over becomes `Body::tolerance`, which that body's validity is held to in place of the kernel's own 5e-7, and which Booleans on it inherit. So a body read this way is not as exact as one built here, and a gap can make a later Boolean refuse: of the parts below, 1 of 30 refused a box cut through it. Past the limit, a part is refused, unless its file states that it's no better than that, in its `UNCERTAINTY_MEASURE_WITH_UNIT`, as a CAD system writes for a part that it got from elsewhere itself. Then it's healed by up to what the file states, a hundredth of the part or 0.25 mm, whichever is least, as long as every edge keeps its length and direction within half and the solid comes out closed and valid, and a note says how far apart it was. Such a part's volume and area are only as good as its gaps: on one 6 mm across with gaps of 0.009 mm, this kernel and OpenCASCADE differ by 0.3% in volume and 0.75% in area.

**Checked on real parts** with two sets of files from other systems, neither kept in this repository. `scripts/step_import/check_nist.sh <folder> <scratch>` reads any folder of `.stp` files with this kernel and OpenCASCADE and compares volume, area and where it all is.

**NIST's public MBE PMI test files,** 33 STEP files of 11 parts from CATIA, NX, Creo, SolidWorks and others, up to 671 faces. `NIST-PMI-STEP-Files.zip` is from nist.gov.

- **31 of 33 read, all watertight.** The refusals are one file holding no solid at all, which is right, and one cone in `ctc_02`'s AP203 file that can't be cut into half turns, whose boundary doesn't alternate in and out along the cut. A Boolean cut through the part was refused on 1 of the 31.
- **25 of those 31 match OpenCASCADE's reading of the same file** to 1e-3 in volume and area. Most are far closer. Two of the 25 match by OpenCASCADE's solid alone, as `ftc_07` and `stc_07` have two more faces outside the solid that move the middle of its whole shape.
- **In the other 6, OpenCASCADE's own reading disagrees with itself.** On CTC 02 it gives 47.85M, 47.10M and 45.47M from three files of one part, where this reads 47.10M and 47.11M. On CTC 05 it gives 12.83M, 12.69M and 12.69M, where this reads 12.69M from all three. On STC 08 it gives 388,155 against 503,592 from its own reading of the sibling file, which is what this reads.
- **The first run read 5 of 33,** and quietly read every inch part at the wrong scale. Those bugs are fixed, with tests, but it says what to expect from a set this hasn't met yet.

**75 sample files from STEP Tools,** 55 AP203 and 20 AP214, from ACIS, Pro/ENGINEER, CATIA, Unigraphics, AutoCAD and others, up to 2,604 faces and 108 solids. They came from steptools.com, whose pages state no licence, so they were only used locally.

- **The first run read 13 of 75,** and silently lost a solid from one. Now 69 of 75 read, all watertight, and a Boolean cut through the first solid of each worked on all 69.
- **66 of those 69 match OpenCASCADE** to 1e-3 in volume and area and to 1e-2 of the part's size in position, counting all the assemblies' parts. Most are far closer.
- **In the other 3, OpenCASCADE's reading is broken.** On `socks` it reports a volume of -43,703 and this reads 24,089. On `piston` and `filler` it reports no solid and loses faces, 38 of 66 and 11 of 19, where this keeps them all. Refining this kernel's own mesh converges on its exact values: `piston` goes 11,681, 11,697, 11,700 for an exact 11,701.
- **3 of the 6 refused ought to be:** `snet` has no geometry, `gear` is surfaces only, and `chair` is 36 shells called closed that are each one open face.
- **3 of the 6 are this kernel's failures.** `jack_in_the_box` has an extruded face it can't cut along its curve, where OpenCASCADE reads 56 solids. `tork` and `st203-bapl` have B-spline surfaces it finds folded, which OpenCASCADE reads as no solid, with a volume of -13.9M from the mesh of `st203-bapl`, so they may be bad files, but that hasn't been shown.

**What those files found in the kernel itself,** beyond the reader:

- **Volume and area were wrong on a spline face ending in a tip.** The integral runs around the face's boundary in its parameters, and no edge runs along the side that's all one point, so everything between that side and its reference was missed: exactly a quarter of a cone, with no error. `moon_buggy` was off by 1e-3 overall and 25% on two faces. Fixed, with a closed-form test.
- **OpenCASCADE was off too on that file.** On `moon_buggy`, its own area is about 1e-3 high on many of the faces. Its fine mesh, face by face, agrees with this kernel to about 7e-5, from below as a mesh should.
- **A band thinner than a chord strays failed.** A 1.6 micron chamfer on `boxy`, 7 files, made polygons through its two rims cross, so it was refused as wound the wrong way, and then couldn't be meshed. Winding now gets a careful second look before it counts, and the mesher adds samples to every face that fails in one pass, up to 8 passes.

Checked further by `scripts/check_step_import.sh`, which has OpenCASCADE write 31 shapes, then reads each, compares volume and area, meshes it, cuts a box out of it, writes it back, and has OpenCASCADE check the result. 29 are read, watertight, and valid in OpenCASCADE afterwards. Most match to about 1e-13. Four flagged ones are B-spline conversions of a cylinder, a cone, a frustum and a drilled box, where the formulas agree with this and not with OpenCASCADE's own reported volume: this reads 4021.2385965950 for a true 4021.2385965949, where OpenCASCADE reports 4058.05, and 1272.345 for a cone of a true 405 pi. The two refused are a sphere and a torus as B-splines with no edges at all. 3,000 randomly damaged files were each read as a valid solid or refused, with no panics, and everything this kernel writes comes back the same.

**How long a large file takes.** `moon_buggy` used to take about 35 s to read and 30 s to write, nearly all of it working out each shell's exact volume to see its sign. A rough volume decides that now, and the exact one is only for a shell too close to call: 7 of the 396 shells in the 100 files, and the rough sign was never wrong on any of them. Since 2026-12-28 rays decide those first, and the exact volume is only for a shell that they can't tell. It reads in about 5 s and writes in under 2 s, on this desktop with other work running. **Its exact volume still takes about 95 s,** by the same integrals along traced curves on free-form surfaces, and nothing has been done about that. `rear` still takes 12 to 25 s to read, depending on what else is running, and neither has been looked at further.

**A 711-part assembly from Autodesk's exporter,** a rover modelled in Fusion 360, 114 MB, 2,218 uses of 711 parts. It isn't in this repository. Before, one solid in it refused the whole file after 3½ minutes in SchmiShape: a gear whose faces met at one point. One more, a pin used 4 times, was refused for a notch with an edge on the line of the pin's seam, which the cut into half turns didn't allow for. Both come in now, and `crates/kernel/tests/m19_step_parts.rs` builds each case as a small file of its own.

- **All 2,218 come in, all valid.** OpenCASCADE reads the same 2,218, all valid. 2,194 agree with it to 1e-3 in volume and area, and most to far better. The other 24 are one small part used 24 times, with two spline faces, where OpenCASCADE's own fine mesh gives 0.371807 mm³ against its exact 0.370333, and this reads 0.371807. Its bounding boxes differ by over 1 mm on 17, all where its quick box is loose: its tight box and its mesh agree with this kernel's on those checked. A wheel part differs by 2e-4, all on one spline face, where this kernel's meshes go to its own exact volume as they get finer, 131,933, 131,962, 131,968 for 131,970.5, and OpenCASCADE's mesh area comes out above its own exact one.
- **Reading it takes 29 s,** on this desktop with other work running: 1.5 s to parse and 27 s for the 273 different solids, as 438 more are copies, entity for entity. It took 184 s before, nearly all of it on solids with spline edges between a free-form face and another, as resampling each onto both surfaces searched the whole free-form surface for each point near it. It now steps from the point before, in a few Newton steps, and takes 4 points per knot span where it took 12. OpenCASCADE reads it in 32 s.
- **Through the tools, as SchmiShape does it,** adding the feature takes 96 s, of which the summary is 67 s, measuring each different shape once, and a rebuild after that takes 0.3 s. The exact volume of the two joints is 36 s of it: their traced edges on free-form faces, 2,600 points each, cost the most. A rough volume would take 1 s each, and is 2e-5 out. A display mesh of all 2,218 bodies as one is 14 million triangles and took 91 s, and of each of the 273 shapes once, to be drawn at each of its places, 0.95 million in 11 s, before the work on [big files](#big-parts-and-big-files): `NamedBody::copy_of` says which body is a copy of which. Thin tori used to be meshed as finely along as across, which took the rover's mesh to 26 million triangles.

## Several bodies

A Part Studio with several parts, as in Onshape: a body is one connected solid, and a feature acts on all of them unless it lists some, its merge scope. [FILE_FORMAT.md](FILE_FORMAT.md#bodies) has the rules, and `Outcome::bodies` has each one in code.

**Checked** by putting every readable file from the [two sets above](#step-import) through a document with `new_body`, then checking every part of the result. All 100 came through: each with the same parts as `read_step`, all valid and watertight together, and each with its STEP export reading back with the same solids and volume. A second rebuild reused all of it. The slowest is `moon_buggy`, 77 faces, which takes about 35 s to read and 30 s to export. That's its free-form faces, and not its being in a document. With 2,604 faces and 40 solids, `rear` reads in 10 s and takes 12 s to validate, measure and mesh.

- **What `Outcome::body` is, with several.** All of them side by side in one `Body`, each keeping its own shells, so anything that shows, measures or exports the outcome sees everything. It validates and meshes like any other body. It's not for further Booleans, as parts can touch. `body_of_face` and `body_of_edge` say whose each one is.
- **A volume counts twice wherever parts overlap,** as each part is whole. MCP's summary says so whenever there's more than one body.
- **Merging is one Boolean at a time.** With several parts in scope, `add` tries each that its box reaches. So many overlapping boxes make it slower, and any refusal among them fails the feature, even for a part it would turn out not to touch.
- **A body's name can move between pieces,** if a change makes a different piece of a split the larger one. Anything naming it then acts on the other piece. Onshape has this problem too, in its way.
- **A sketch on a face follows its plane only.** Onshape's does too, as a sketch plane is just a plane. Its position within the plane stays as it was, so a face moved sideways leaves the sketch behind.
- **A reversed revolve axis with part of a turn** swaps which end is called the start cap, as it's built from the far end. The shape is right.
- **A color in a STEP file belongs to a part,** not to one use of it, so uses of one part in two colors have the part in the file twice. Colors are written and not read.
- **`write_step_bodies` writes one product with many solids,** without names. With names, as MCP's `export` does since 2026-12-25, `write_step_parts` makes each a product of its own, as FreeCAD takes a part's name from there and not from its solid. Every body comes back as its own solid in the same place, in this kernel and in OpenCASCADE, but nor is it known that two bolts are the same bolt: an [assembly](#assemblies) is what says that, and its export does. OpenCASCADE reads all 100 exports with the same solids and the same volume. It calls one of them invalid, `daratech`, for wires it finds crossing themselves, and it says the same about that file's original.
- **The page tints bodies by turns from 6 colours,** so an assembly of many has repeats, and it doesn't yet pick one out, list them, or say which one was tapped.

## Sheet bodies

Open surfaces that are bodies of their own: [the design](SHEET_BODIES_DESIGN.md), [what they do](FILE_FORMAT.md#sheets). Solids don't go through any of this: a body has to be declared a sheet, and an edge with one face is still a defect in anything else.

**Checked** by formula, by an identity, and against OpenCASCADE:

- **Formulas:** the area of each kind of sheet, cut or not, a tube, cone, ring, sphere, cap and torus's part among them, and the volume of what they thicken to.
- **`fuzz_sheets`:** random sheets cut by random solids and planes. The part outside and the part inside have to add up to the whole, each valid and torn nowhere but its boundary, and sewn back they have to come to the whole again. Of 2,000 seeds in general position, all 2,000 were right, 0 wrong, with 653 of them not reached by the cutter, and all 1,347 of the others sewn back right. With `ALIGNED=1`, on a grid and along the axes, where surfaces lie on each other and touch: 1,997 of 2,000 right, 0 wrong, and 3 refused for surfaces tangent at a point, as a Boolean refuses them. Of those sewn back, 1,194 were right, 0 wrong, and 7 refused as an edge came out shorter than the sewing tolerance. The identity found one real mistake: this used to keep what lay on a solid's face on both sides, so it counted twice.
- **`fuzz_sheets`, what's done to one,** 2,000 seeds of each, and as many with `ALIGNED=1`, 0 wrong in all of them:
  - *Extended* round its boundary's length times the distance bigger, and a square at each corner, then pulled back to what it was: 1,701 and 1,723 right. The refused were cones and holes whose rim would shrink away to nothing, but for 4 domes taken too far round.
  - *Offset* and back: 1,850 and 1,816 right. The refused were rims and curves with no room to move in, but for one, whose edge couldn't be fitted closely enough on the way back.
  - *Two trimmed by each other,* tubes, domes, plates and wavy bands, in all four ways, which come to twice the two: all right.
  - *Two that lie on each other:* shared and not shared are the first, and together they're both less what's shared. All right.
  - *A fold rounded or cut off,* against its formula, and the blend deleted again: all right.
- **`scripts/check_step_sheets.sh`:** ten kinds of sheet written here, flat, holed, tube, dome, closed ball, panels at a corner, spline, cut by a solid, cut by a plane, and beside a solid, all read back valid in OpenCASCADE with the area a formula says to 1 part in a million, and its count of free edges the same as this kernel's count of boundary edges. Another ten, extended, joined, trimmed by each other, offset, rounded, cut off and healed, do the same, but for the area OpenCASCADE integrates for two of them, an extended curve's 4e-4 out and an extended dome's 1.4e-5. Its meshes go past those toward the formula, and the lengths it reads off their edges give the formula to 1 part in a million. Seven written by OpenCASCADE, a plane, a cylinder's side, a whole sphere, five sides of a box, two apart, a spline's extrusion and a free-form patch, all read here with its area to the same.
- **Real files:** 12 of the sample files have surfaces beside their solids, which `read_step` leaves out as it always did. Asked for with `read_step_sheets`, 11 read, every sheet valid and untorn, and all within 1e-7 of OpenCASCADE's area for those surfaces. **The failing one:** STEP Tools' `st203-bapl`, of 43 open shells and 712 faces, is refused: "a cone couldn't be cut into pieces of half a turn", and its solid was already refused for a folded surface. NIST's `ftc_08` `-tg` file was refused for having no solids, and still is: it's tessellated, with no surfaces in it to read.

**What can be done to one, since 2026-12-23** (`tests/m26` to `m29`, `document/tests/sheet_edits.rs`):

- **Extending and pulling back** boundary edges by a distance along the surface, or up to a face, plane, solid or sheet. Exact on planes, cylinders, cones, spheres and tori, and on extruded and turned curves, which carry on straight from their ends. **A free-form patch carries on straight along its tangents** across the side: a ruled strip, exact in itself, with one tangent plane where it meets the patch and not one curvature. An edge that comes out neither a line nor a circle is fitted within 1.5e-7. Held to formulas: strips on flat, folded, cylindrical, conical, spherical, toroidal and swept faces.
- **Splitting one along another, since 2026-11-23:** the first is cut where the second crosses it, and each piece goes to the side of the second it's on, found by which side of the cutting face a point just into the piece is on, next to each stretch of the cut, and carried across the piece's other edges to its neighbours. A cutting sheet that ends partway across, which would only slit it, is refused, and so is a piece found on both sides. Checked: a plate cut by a wall into 120 and 80 of its 200, a tube cut by a floor into rings of the heights they must be, a quarter tube cut by a slanted plane into two parts that add up to it and lie each on its side, two walls in an X cutting each other in half, and slits refused.
- **Trimming with a sheet that stops short,** which is carried on until it cuts right across, and **trimming two by each other.**
- **Union, intersection and difference of two sheets that lie on each other,** curved or flat.
- **Offsetting** with sharp folds, **fillets, chamfers and drafts** on edges and faces between a sheet's own, which end at its boundary, and **deleting faces,** healed or left open. A solid with a face left open becomes a sheet.
- **How far they go is checked by looking for the sheet running into itself,** to the size of the mesh, so two faces that only graze can get by.
- **Offsetting a sheet out and back can leave fewer faces than it had,** as seams a surface doesn't need are merged away. The names stay.

**Not built, and refused saying so:**

- **A union that would put three or four faces on an edge,** as where two sheets cross or one ends partway across the other, an intersection or difference of two that only have a curve in common, and a union of a sheet and a solid. A mutual trim joins crossing sheets. [What each Boolean means](FILE_FORMAT.md#sheets).
- **Shell on a sheet.** It has no inside. The refusal points to `thicken`.
- **A fillet between two sheets that aren't joined,** and a blend too big for the faces beside it, which would run off a side of the sheet.
- **A free-form patch carried on with its curvature.** It goes on straight along its tangents.
- **A loft between open curves is built, since 2026-12-23,** with the mode `surface`: half circles to half circles are half a cone, exactly. Three or more go through one smooth cubic, spaced by how far the curves' ends move from one to the next. **Along guides, to a point, round in a ring and with square or rounded ends since 2026-12-24** (`tests/m30`):
  - **Two curves and two rails are their Coons patch,** the rails its sides exactly. The tests hold it to the formula at points and by area, on 60 random sets too, and OpenCASCADE reads one back valid, its area right to 1.1e-8. Straight curves along arcs are a cylinder and flat ones a plane, whatever the guides' weights, half circles between straight rails half a cone, and spokes round two circles a flat ring, all to 1e-9 or better.
  - **Smooth guides leave no crease where their pieces join,** however differently they're made up, as each is gone along at a pace that doesn't jump. With three or more sections, their spacing comes from the guides' pace, not from how far the curves' ends move. Where two guides call for different spacings at a middle section, that section can be left with a slight crease, and the faces are split there. A loft between outlines doesn't do this yet: its guides go by length, so a line running into an arc can crease its sides.
  - **A sheet that turns over partway,** as between rails that cross, is refused as a fold, saying how far across and along it is. That's looked for as in any patch, by sampling: see [Free-form surfaces](#free-form-surfaces-and-lofts).
  - A point reads back valid in OpenCASCADE, but its integral of half a cone's area is 1.4e-3 high, as it is for other rational patches here; its mesh, refined, goes to this kernel's number.
- **A sheet sewn at an edge shorter than the sewing tolerance.** It's refused as such. On a grid, 7 of 1,199 cuts sewn back came to this, where a cut ran within a tolerance of a corner.
- **A non-manifold joint.** A sew that would put three faces on an edge is refused, and a sketch's chain stops where three curves meet. Each stays a body of its own.

**Other limits:**

- **A sheet's tolerance when sewing.** Two boundaries are one within `tolerance`, 1e-6 by default. The first one's curve is kept, and a wider gap is recorded on the body as an imported solid's is. Nothing moves to close it.
- **A sheet's edge can't be named by a connector's `edge`,** which takes the two faces it's between. A mate connector can go on its faces, or a point on one.
- **`Outcome::body` holding a sheet and solids together** is validated by the sheet rules, as it can't tell which shell should close. Each solid has passed the strict check on its own by then.
- **Copied faces keep their names,** and a plain name covers the original and its copies, so a feature picking `f2:end` after a copy picks both unless it says which by `bodies` or a key: `f2:end@f5.1`.
- **`read_step` reads a file's solids and not the surfaces beside them,** as it always did, so its numbers against OpenCASCADE don't move. `read_step_all` and `read_step_sheets` read those, and construction geometry is left out, as OpenCASCADE leaves it out. An assembly's surfaces are the same: with solids in a file, its parts are its solids.
- **STL of a sheet** is an open mesh, as it must be.

## Assemblies

Instances, mate connectors, the ten mates, limits, groups, gear, rack and pinion, screw and linear relations, sub-assemblies, tabs, patterns, replicate, exploded views and named positions, as Onshape has them: see [FILE_FORMAT.md](FILE_FORMAT.md#projects-and-assemblies). The solver is checked against closed formulas for a slider-crank over two turns and a four-bar linkage. A STEP assembly goes out with each part once and a use of it for each instance, and OpenCASCADE reads it with every solid valid and where a formula says, with the part names: `scripts/check_step_assembly.sh`.

**Real files.** Every one of the 100 files `read_step` reads from [the two sets above](#step-import) also came in through `Project::import_step` as a Part Studio and an assembly: the same uses, each in exactly the same place with exactly the same volume. Written out as an assembly and read back, each has the same uses and distinct parts, among them `weldment` with 108 uses of 33 parts. OpenCASCADE, given the 17 files with more than one solid, read each export as valid, with every solid matched to the original's. On plain parts such as `as1` the volumes and centers of mass agree to about 1e-14. The worst was `rear`, at 2e-4 in volume and 0.014 mm in center of mass. That isn't the assembly: OpenCASCADE finds the same part of `rear` written as plain bodies within 3e-13 of the assembly's. Four files come back between 1e-6 and 5e-5 different in volume, by this kernel's measure: `rear`, `socks` and two of `ctc_05`. They do the same written as plain bodies, so it's the reader and writer, and it isn't explained yet.

How long the solver takes grows with how many moving parts are joined into one mechanism, measured on this desktop on a chain of revolutes. A drag here moves its end 1 mm:

| Moving parts in one chain | Solve | Drag |
|---|---|---|
| 10 | 0.1 ms | 0.5 to 2 ms |
| 30 | 3 ms | 12 to 22 ms |
| 60 | 22 ms | 100 to 180 ms |
| 100 | 105 ms | 0.5 to 1 s |
| 200 | 1 s | 4 to 7 s |

Parts held by a fastened mate that's already met move as one and cost next to nothing: an arm with 1,000 parts fastened to it stays well within 5 seconds for a solve and a drag, and is checked by a test. Mechanisms separated by something fixed are solved apart. So past about 30 moving parts in one connected mechanism, this stops being fit for dragging by hand, as its matrices are dense. Nothing has been measured with real part geometry or on a phone.

- **A drag gets as close as it can, and says how far off that is.** A chain at full stretch can't reach a point beside its end, and `remaining` is the right distance, by formula.
- **Whether two faces start out facing each other.** A mate brings z axes together, and Onshape's help says the same, with a flip to reverse them. I couldn't find it stated what Onshape picks by default for two faces, so here, nothing is picked for you. Two outward faces end up with one inside the other until flipped.
- **A sub-assembly's parts in STEP are flattened** into uses under one top product: the positions and parts are right, and its tree isn't kept. Reading a file keeps uses and part names, and also flattens.
- **A mate connector's centroid on a curved outline** comes from 64 straight pieces per edge. On a 40 mm plate with a 10 mm hole a test holds it within 0.01 mm, which is fine for a place to put something, and it isn't used for anything measured.
- **A connector found from a key that covers several faces** uses the first, which for a whole round face's two halves is the same
  surface either way. A key made for one piece that comes to fit several is refused rather than read as the first. An edge connector
  takes the first edge between its two faces, so on a whole rim, which is two half edges, its middle is the middle of whichever half
  comes first: use the arc's center there.
- **A mate in a sub-assembly can't be given a value from above,** or a relation added on it there. It moves when it's dragged, and its relations go on working. Those are for the tab that has it.
- **One mechanism is on the page,** a slider-crank. It's a model with an assembly step, moved by its sliders, and one step of a drag took 11 to 37 ms on this desktop, in a browser, with other work running. There's no dragging parts or building an assembly on the page: that's the tools', and an app's.
- **A crank that can't go round stays on its side of the gap.** With the rod shorter than the crank, it can't cross the angles the rod can't reach, so which stop it comes to depends on where it came from, as with the real thing. It says which.
- **Interference is by Boolean,** so what a Boolean refuses can come back in `couldnt_tell` rather than as an answer, and every pair whose boxes meet takes a Boolean. It's only as fast as the Booleans: an assembly of many complicated parts close together will take a while.
- **Parts that only touch don't overlap, and nor do parts that a move of 2e-6 mm would take out of each other.** A mate or a file only places a part to some rounding, up to 9e-7 mm off in the assemblies looked at, and a ring that far off in its seat is neither in line with it nor clearly out of line. So where a Boolean refuses, or finds next to nothing, one part is laid exactly on the other by the smallest move that does it, and asked about there. A part moved by `d` changes what it shares by no more than `d` times the smaller part's area, and an overlap found that way says so in `off_by`. A part is moved by up to 2e-5 mm, but past 2e-6 only to show that there's an overlap: parts that touch and are 3e-6 to 1e-5 mm off are often still in `couldnt_tell`, with the most they can share. Every kind of contact in `overlaps.rs` is told right to 1e-6 mm, nudged and tilted every way. What can't be laid on each other is swept and free-form faces, and two parts sunk into each other whose outlines nearly match in a plane without their sides doing so.
- **The least distance between two parts is found from their meshes first,** and then exactly, on the faces, edges and corners that could hold it. Where every such place was followed to its end, `exact` is true. Two parts that keep the same distance over a wide area can have more places than are followed, and then `exact` is false: the distance is still one between two points of the parts, and `at_least` says how much nearer the meshes would allow them to be. Where the gap is small beside the meshes, it's looked at again with finer ones, which takes longer. Parts that overlap are at 0, however deep.
- **Tangent mates** take flat, cylindrical and spherical faces, not cones, tori or free-form faces, and a cylinder against a ball or another cylinder only along their sides, not their ends' edges. Which side is fixed by the mate: outside a flat face, outside each other, or the other way with `flip`. Onshape picks by where things are; this doesn't, so a part can jump across when the mate is added, and then stays there. Started standing straight up on a plane, a cylinder still lies down: the equation turns its axis toward where its x points, as there's no other way it leans.
- **Width mates** keep one origin on the other's plane: with both ends midway between two faces, the middles line up. Unlike Onshape's, they don't also keep the faces parallel, so a tab can turn in its slot; add a parallel mate for that.
- **Pattern and replicate copies can't be mated,** and nothing solves them: they're placed afterwards, from where their instances end up. A replicate finds the same radius to a billionth, so a hole drawn 6 and one drawn 6.000001 aren't alike. Holes found from their other end are turned to point the connector's way.
- **Exploded views and named positions** are as Onshape's in what they keep, but a step can only shift and turn, not move along a path, and a position only holds top-level mates, not those in sub-assemblies.
- **Mates aren't undone by failing.** A mate that can't be met stays there, named, as in Onshape, and the rest still solve.
- **Drive steps.** Taking a mate to a value goes in steps of 15 degrees, or 1/24 of the assembly's size, so it stays on its branch. Stopped by a limit or a mechanism's end, it narrows down the place, to about 0.004 of a degree, and says where it got to. A jump between branches at a step can't be told from a move along one, but a test holds a slider-crank to its formula over two turns at five sets of lengths.

## Swept spline surfaces

Curves swept along a line or around an axis: see [NURBS_DESIGN.md](NURBS_DESIGN.md).

- **Draft** along the extrusion, or along a turned face's axis, makes the face a fitted ruled patch: see [below](#offset-shell-and-draft). Offset and shell turn the face into the free-form surface it exactly is, moved: see [below](#offset-shell-and-draft). Fillets and chamfers are fitted: see [below](#fillets-and-chamfers).
- **Two different splines sharing part of their length** are refused when their faces overlap there. Identical curves are fine, so two extrusions from one profile work.
- **A spline can touch a revolve axis only at its ends.**
- **An outline that crosses itself is found by sampling,** 16 pieces per knot interval and closer toward its ends, so a crossing much smaller than that could get through to the mesher, which
  refuses it there.
- **Volumes are integrated,** so `MassProps::volume_error` reports an estimate from comparing two rules, typically about 1e-12 relative. It isn't a proof, but tests hold it against known answers: an ellipse's prism, a torus, a sphere, a spheroid and a slanted cut.
- **Speed.** Each distance on one of these surfaces costs a search of about a microsecond, where an analytic one costs nanoseconds. Run natively, the spline demos take about 130 ms a rebuild, 230 ms for a full mesh of the vase, and 510 ms for the cam's mass properties, since its cross hole makes traced curves on spline faces. A slider's draft mesh skips mass properties. In the browser they're the slowest demos: see [Slider speed](#slider-speed).

## Free-form surfaces and lofts

Rational B-spline patches, from a loft or a file: see [NURBS_DESIGN.md](NURBS_DESIGN.md#phase-3-free-form-patches).

- **Draft** makes a free-form face the ruled surface through its curve on the neutral plane, fitted: see [below](#offset-shell-and-draft). A pole or a fold, found by sampling each knot interval at 25 to 169 points, fewer when there are many small intervals and with a closer look before refusing, for a normal that vanishes or turns over between neighbours, so one much smaller than that could get through.
- **Two surfaces lying on each other are refused unless they're the same patch.** A patch that's exactly a cylinder, against a real cylinder of that size, is refused as a tangency, and nothing guesses that they're the same.
- **The proof has edges.** The closest point is proven for every point of the patch. Past its boundary the surface carries on along its tangent planes, where the value is only a height, and that's only used near faces' edges. Far from a surface, if a great many points are almost equally close, a search can run out of budget and report a smaller distance it can prove. A patch's tightest bend, which sets how fine a trace is, is sampled and not proven, so a very small feature between samples could be stepped over. The checks on every result still apply.
- **Lofts take one outline per section, with the same number of holes,** or as sheets, [open curves](#sheet-bodies). Since 2026-11-23 they can also start or end at a point, close into a ring, follow guide curves, and leave their ends square or round over an end point. Their limits:
  - **A point** can only be the first or last section, and goes with outlines without holes. A circle to a point is exactly a cone, to 1e-9, and a rectangle to one a pyramid of planes; point, circle, point is the shape a quadratic gives, also exactly. Meshing a point where a patch shrinks to one needed a fix: the mesher put the point at one place in the patch's chart, so the loop cut a corner off and a cone's mesh came out 1.3% small, shrinking only slowly as it got finer. It now goes in as the whole shrunk side, and the mesh converges.
  - **A ring** takes three or more sections and goes through them along a closed cubic, in two bands of faces split at the first section and the one halfway round. It isn't a true torus: circles round a circle come within 3% of one's volume with 4 sections and 2e-4 with 16. Whether the ring passes through itself is checked within each band, as an open loft's sides are, and by the validator, but nothing looks for one band through the other.
  - **Guides** bend the outer outline only; holes go through unbent. A guide has to cross each section's plane on its outline, within a millionth of the loft's size. Between two guides, the bend is shared out by how far along the outline each piece is, so one guide moves every level alike, and two make each side between them lean from one to the other. The sections are kept exactly, and the edges along the guides are the guides, exactly, arcs too: weights are carried by multiplying through, which raises the degree, up to 16, which an arc per guide stays well within. A guide with several pieces between two sections puts its breaks into every line across the loft there. **Where it turns sharply there, the loft's sides are split into faces at the crease since 2026-12-04,** with an edge along it; a flat side stays whole, and only its edges get the corner. Before, the crease ran through the middle of a face, which no fit of it could follow: a circle to a circle along a guide with one corner took 2 to 3 s to mesh, at 179,476 triangles, and takes 3 ms now, at 312, with the same volume. **With set ends, round a ring and along a thin wall since 2026-12-23.** A loft leaves an end the way its guides do, so a square or rounded end needs every guide to leave that way, within 1e-5 radians, and is refused otherwise. A ring's guides go all the way round and close. Four squares round an axis with a circle through each corner are the square ring Pappus has, to 1e-15. A wall's guides run through what was drawn, and each of its sides goes along a guide of its own, off the drawn one by as much as the wall is at each section, changing smoothly between; the ways off are measured in the sections' planes, as the wall's thickness is. A bowed duct matches its integral to 1e-15. Guides that share their weights, as the same arc at each corner does, raise the sides' degree once and not once each, and they can be given in any order. Since 2026-12-24 a guided wall takes several outlines and curves a section, and outlines with holes: each guide bends the wall of the one it meets, and the others go straight. Nothing stops one wall bending into another, which joins them.
  - **A thin loft to a point, since 2026-12-24** (`tests/m31`), is two lofts, one in the other, each to a point of its own. Near its point a loft is a cone, and the hollow stops at the middle of the biggest circle that fits in that cone, where its radius is the wall's thickness; an outside wall goes on past the drawn point by as much. So with one section the wall is nowhere thinner than asked, measured in the section's plane, for an outline that doesn't turn in on itself: a cone in a cone and a pyramid in a pyramid match their formulas to 1e-14. On a rectangle that isn't square the wall is exactly as thick on the two long sides, and thickens toward the tip on the other two. A tip rounded over has its two sides straight above each other, as far apart as the wall is thick. Whether this is what Onshape does isn't known. Points at both ends leave a closed hollow. **Refused:** a hollow that comes out through its wall, or leaves under half of it somewhere, looked for at 25 stages and 12 points a piece, as in a U whose arms are thinner than its base; one that would end below the last section, on a loft drawn out to a needle; more than one outline a section; an open curve; and a point together with guides.
  - **Square ends** are exact: the sides leave square to the section everywhere along it. A rounded end is level at its point, with the side's slope there going to nothing, and is checked so. The pull is relative to the loft's length.
  - Holes and more than one outline per section are as before.
- **Sections are matched without twist where one is smooth, since 2026-12-25** (`loft_match.rs`, `tests/m34`). Corners go to the place on a circle or ellipse at their own angle round the section's middle, and a circle goes to a circle as a cone, however each was drawn. Before, a circle was only cut where it was drawn to start and by halves, so a square to a circle twisted by 45 degrees and held 9% less. A square to a circle now matches the integral of the straight lines between the matched points to 1e-9, and so do hexagons, triangles, pentagons and rectangles to circles and ellipses. A smooth outline made of several curves, such as a rounded rectangle, keeps its joints as edges, so the sides with it are cut at its joints and at the corners both. What's left:
  - **Outlines that both have corners are matched by counting,** as before: in order, with the longest piece cut in half until the counts agree, starting from the rotation that moves them least. So is a smooth outline with as many joints as the other has corners, as a slot of lines and half circles to a rectangle. A square to one turned by 45 degrees is a tie, and goes clockwise.
  - **An outline that turns back on itself seen from its middle,** such as an L or a U, goes by how far round it its corners are, turned to fit best.
  - **An outline with even one corner counts as one with corners,** so a D or a closed spline with a corner keeps its own pieces, and only circles, ellipses and smooth outlines are cut to suit.
  - **Between tilted planes** the angle is carried over by the smallest turn that takes one plane to the other.
  - A section's `start` turns the match from there, on the outer outline only: see [FILE_FORMAT.md](FILE_FORMAT.md#lofts).
- **A loft through itself is refused:** one section through another, or sides that cross, by looking at 23 stages along it at 12 points per piece. A crossing much smaller than that could get through. It only looks along the direction of travel, so a loft that turns back on itself sharply may be refused when it needn't be.
- **Volumes are integrated,** so `MassProps::volume_error` reports an estimate from comparing two rules, typically about 1e-10 relative. Tests hold it against known answers: a true cylinder, frustum and ring, a tilted cut and a revolved curve.

**Checked by comparing with real surfaces.** A loft between circles is exactly a cylinder or cone, written as rational splines. 24 random solids of that kind, each with a random box, sphere, cylinder or torus through all three Booleans, have to match the analytic version to 1e-5 relative, and they do, as does the fixed set in `crates/kernel/tests/m11_loft.rs`. Closest points are checked against brute force, and a torus written as a patch has a torus's distance to 1e-9. The fuzz above found two real bugs on the way: a face's bounding box missed its bulge past its edges, which gave wrong answers and refusals, and a Gauss rule ran across a traced curve's crossing of a knot line, which left volume identities off by about 1e-4 until the rule stopped there, bringing them to about 1e-11.

**In OpenCASCADE,** all 13 lofts and Booleans on them read back valid. 10 agree on volume to 7e-6 or better. On `loft_cylinder`, `loft_frustum` and `loft_ring`, OpenCASCADE's reported volume is 2e-3 above this kernel's, and its circle's area is off too: 314.117 for a true 314.159. These three have exact answers, which this kernel matches to 1e-9, and a fine mesh of OpenCASCADE's own shape goes to the same place, 9424.71 on a true 9424.78. It's the same effect as on `spline_outline` above. A first version was wrong in the other direction: OpenCASCADE read one trimmed sphere face as the rest of the sphere, by repairing a loop around the sphere's pole, so the STEP writer now puts poles and seams off a face where it can.

**Speed is the weak point.** A distance takes about 3 microseconds on the surface and 10 near it, where a swept spline's takes one and an analytic one takes nanoseconds, and that's after three rounds of work on it. Booleans on two lofts took about 1.5 s natively in the fuzz, with a similar time for their mass properties, while the simpler nozzle demo takes under 200 ms a rebuild. What makes the searches quick took about 170 kB for each knot interval that got touched, or 370 kB for a rational cubic one, for as long as the surface was there. Since 2026-12-26 it's made as it's needed, and all surfaces' together keep to about 64 MB in WebAssembly and 256 MB elsewhere: past that, what hasn't been used for longest goes, and is made again if it's wanted. A lofted handle of 193 faces and its other parts took 700 MB to build before, and take 370 MB now in the same time, or 205 MB with the smaller limit, about a tenth slower. No result changes by a bit. What two surfaces, or a curve and a free-form surface, were found to have in common is kept as well, in three tables of at most 32 MB each, or 8 MB in WebAssembly, and used again where the same is asked to the last bit. So a rebuild after a change follows only those surfaces along each other that the change moved.

Since 2026-12-26 a Boolean between bodies with 20 to 30 free-form faces each takes about half the time it did, to the same last bit: the slowest of six went from 18 to 8 s natively on one core, and from 32 to 19 s in WebAssembly. Most of what's left is still finding closest points while tracing where two free-form faces meet, and after that integrating volumes along traced edges, to see whether the tool reached the body at all and which way each shell faces. Outside the browser, where edges meet faces, where pairs of faces meet, which side each piece is on and the points a result is checked at are shared among the cores. One pair of faces isn't split up, so the slowest pair sets how far that goes.

Since 2026-12-28 two free-form faces that are clearly apart, by more than 0.001 mm wherever both are, aren't traced: boxes along each small piece show it, and the parts of the surfaces off the faces are left out. On a part of 148 features that was so for 467 of the 526 pairs of free-form faces whose boxes overlap, and none of the other 59 met either. Building it the first time went from 21.4 to 16.8 s on one core and from 10.6 to 9.4 s on twelve threads, with the same results to the last bit. A trace that was refused only over something off both faces can now go through.

Since the same day a thin-walled part no longer has its exact volume worked out only to count its solids. The rough volume of a thin wall is never clear, so every join of such a part paid for the exact one. Rays from outside now tell which way the shell faces: two that cross it cleanly have to agree, and otherwise the exact volume decides as before. Joining the two halves of a lofted handle, 193 and 194 faces, by an extrude took 15.4 s of processor time the first time and 8.5 s after a change, and now takes 11.0 and 4.3 s, with the same results to the last bit. Most of what's left the first time is finding where the free-form faces of one half meet those of the other.

## Cases OpenCASCADE handles and this kernel used to refuse

An independent review harness found these: `--example review named <file>` reruns them. A skin 1e-5 thick around a cylinder, and a crescent as thin as that from one a hair off the other's axis, were both refused as "the result does not close". They come out now, to 1e-8 of their formulas, 0.00314 and 0.001. Fillets on an elliptical rim and a tee's saddle, also from it, work too: see [below](#fillets-and-chamfers).

A thin wall beside a large circle used to be refused here, because a chord of the circle at the resolution those checks used stray about 0.5. A profile's crossing check is exact on arcs now, and so is the check on where a region's sample points are, so a 128-sided hole just inside a circle of radius 100 works at a wall of 0.1 by Boolean, and down to 0.001 as a profile, each to the formula: `crates/kernel/tests/m18_thin_walls.rs`.

## What Booleans refuse by design

- **General tangency:** a cylinder internally tangent to a sphere, or a torus touching a cylinder,
  where the intersection crosses itself. Slide to "Known limit: tangent bore"
  in the Stress cases demo to see one. Tangency handled in closed form does work: coaxial
  surfaces, a plane tangent to a cylinder, tangent parallel cylinders, a cylinder touching a larger
  one's wall from inside, a plane along a torus's axis touching its waist, equal cylinders whose axes cross, and since
  2026-12-02 two tori side by side with tubes of one size whose middle circles cross, as two fillets of one radius on a
  wall thinner than twice it make: there the curves are an ellipse and a hyperbola lifted onto the tubes, cut where the
  tubes touch.
- **Very small features:** intersection loops under roughly 1/100 of the smaller surface's radius,
  and edges within tolerance of each other.
- **Faces of two parts nearly in line,** from 1e-7 to about 1e-5 mm apart. They're neither one surface nor clearly two. Since
  2026-12-25 the refusal names the faces, where they are and how far apart, where it was often an internal error, and two
  equal cylinders 1.6e-7 mm out of line no longer keep a Boolean busy for ever. `boolean::settle` gives the smallest move that
  lays one part exactly on the other, for a caller that may move it. A Boolean never does so itself.
- **Tiny differences:** the tolerance is 1e-7 mm, and nothing shorter than 1e-6 mm can be built.

## Fillets and chamfers

Supported:

- Straight edges between planes, or between a plane and a cylinder parallel to the edge.
- Circular edges between surfaces sharing the circle's axis: plane, cylinder, cone, sphere, torus.
- Convex and concave edges. Picking one piece of a circle selects the whole rim.
- Tangent chains of those edges, such as the rim of a rounded rectangle. Volumes match
  OpenCASCADE to 1e-9 where the ball's path is unique.
- A rim whose corner radius equals the fillet radius: a sphere at each corner, matching
  OpenCASCADE to 1e-9.
- A rim whose corner radius is below the fillet radius: see the difference below.
- A sphere patch where three edges between planes meet, all convex or all concave.
- Corners where convex and concave edges meet, or where one of three is too short to be a wall for the others. The odd one is done first, and the other two then run smoothly around it. OpenCASCADE gets the same volume to 1e-15 on an L's rim and uprights and a pocket's floor, walls and mouth.
- Two edges meeting at an angle with the third left sharp: a mitre, in a reflex corner as well, where they used to stop short with a step.
- **The same at any angle, since 2026-12-26.** Along the foot of a hexagonal boss, or the top of an inside corner, two straight blends met with a notch between them where the angle wasn't a right one: rounding 2 mm at a turn of 60° came to 33.893 mm³ where it's 34.779. They now meet in the same mitre as at a right angle. `crates/kernel/tests/m40_slight_kinks.rs` holds turns from 2° to 140°, inward and outward, and bosses and pockets with three to eight sides, to closed formulas.
- **A line that leaves an arc a hair beside tangent,** as in an outline drawn by hand, since 2026-12-26. The blend goes round the kink where it was refused with "crosses the blend's way before the edge gets there". Picking either side alone goes on round kinks under 0.8° and stops square at larger ones; the straight side alone used to stop at any. It does so wherever an outline turns by less than that, also between two straight pieces. A chamfer's cone, carried on past the arc's end to meet the other, isn't quite the cone it is before it: up to 0.02 mm³ out at a kink of 50° for 3 mm, and 0.00003 at 6°.
- **A second fillet beside a first of the same radius, since 2026-12-26.** Where the second's edge ends at the first's round, both are made at once, as if they had been picked together, and each keeps its name. That's so at every square corner since 2026-12-27, where the second used to run on over the first's round and take the third edge too, and at other corners where the second would be refused on its own. `crates/kernel/tests/m42_square_corners.rs` holds two, three and four edges of boxes and pockets, in every order, to the single fillet and to closed formulas. It only does that where taking the first's round off and putting it back gives the same part, so not over a hole drilled through the round. OpenCASCADE runs on into the third edge there, as this did: a bracket's rib rounded by 3 along the plate and then along the upright gets the long edge between those two rounded as well, 76,326.61 mm³, where one fillet of the rib's four edges gives 76,226.18 in both kernels. At a corner that isn't square, with `propagate` false, the second still stops short of the first's round where that builds. A wider second radius is joined at corners that aren't square, see the next point; chamfers and fillets with radii of their own for each edge aren't.
- **Rounding a rib's side with its slanted edge, since 2026-12-31.** The edges round one side of a stiffening rib or gusset: those along the wall and the plate go in, the slanted one sticks out. Picked together, or any two that meet, they ended in an internal error ("boundary crosses itself"). The slanted edge's round goes on round the end of the foot's at its full radius now, and the floor cuts it, which is what an upright end always got: as the end stands up, the result becomes that one. OpenCASCADE shapes this corner a little differently, at upright ends too, and takes off slightly more. It's a last try, so what was built before is unchanged. An end within about a tenth of a degree of upright, but not upright, can still be refused. `crates/kernel/tests/m64_ribs.rs`.
- **A fillet whose chain comes back to a face in another place, since 2026-12-31.** All edges of the inner side of a fork's arm are such a chain: its rim fades out along the foot's round at both ends. That was refused ("touches one face in separate places"), and is built now, for fillets and chamfers with one size, as a last try, so what was built before is unchanged. What it takes is twice what the existing way takes from half the fork, which has one such corner. Still refused where the two places are so close that the face between them would cross itself. `crates/kernel/tests/m63_touching_a_face_twice.rs`.
- **A wider fillet that runs smoothly on round an earlier, smaller one, since 2026-12-31.** A ball doesn't fit into a round smaller than itself, so at a corner that isn't square this was refused. Now the smaller round is taken off and everything is made again with each edge's own radius, as `fillet_radii` makes them when they're picked together: the largest first, and the smaller one up to it. Each keeps its name. Only where the plain way refuses, where the fillet follows on, where all of it sticks out or all of it goes in, and where putting the smaller rounds back alone gives the part as it was. A square corner builds as it did before, with the wide round run along the small one and clipped at its axis, which takes off up to 0.5 % less. OpenCASCADE's corner differs by as little (24 leaning bars: it builds 5, within 0.5 % of these). `crates/kernel/tests/m62_round_over_smaller_rounds.rs`.
- **An arc blended without its tangent neighbours** (`propagate` false) stops square at its end. It ran on and cut a groove into what follows.
- **A ball rolled over whatever it comes to, since 2026-12-31** (`crates/kernel/src/rolling/ball.rs`), the last thing tried for a fillet with one radius. It goes from face to face over smooth edges, also out onto a face and back, as along a flute that comes up through a rounded rim onto the top; at a sharp edge a face ends at, it rolls over that edge, which stays; and its ends may be cut by several faces, as where a bolt's head is turned off at the corners. Pieces that are cylinders or tori are exact, the others fitted to 1.5e-7 mm. `crates/kernel/tests/m65_rolling_over_what_it_meets.rs` checks a bolt's head against rounding first and turning after, a bar against its formula, and a flute by the ball itself: wherever the round is, a ball of its radius has to fit in the part and touch both sides. Still refused: chains that meet at a corner; an edge that fades out where its two faces become tangent; and a contact that goes exactly through some corners.
- **Fillets that end where a side comes down smoothly to the face across, since 2026-12-31.** The slanted edge of a rib whose foot was rounded before: its round goes down over the foot's to the floor, which cuts it. And a wall's foot between rounded corners, where the floor's edge is rounded too: at one end it stops at the side the corner turns into, at the other it narrows to a point. Both were refused, at any radius. It's tried once everything else has refused, so what was built before is unchanged. `crates/kernel/tests/m66_ends_that_settle.rs` checks the rib by the ball itself, and the foot against its two ends made another way. Still refused, and rightly: a ball larger than about 2.4 times the radius of a wall's and floor's rounded corner. It turns tighter there than its own radius, and what it leaves would fold over.
- **Fillets round a pipe that comes into a round tank along its wall, since 2026-12-31.** The edge goes once round and fades to nothing where the pipe and the tank are tangent, so the fillet starts and ends at one point. It was refused ("edge is a closed loop"), and is made in two halves now, as the round of any closed edge is. Both have the same name. The same shape as a hollow works too. `crates/kernel/tests/m67_tangential_inlets.rs` holds it to the ball that touches both walls, and to pipes a little further in, whose edge is an ordinary closed one. Still refused: chamfers there, and a pipe-shaped hole that leaves a knife edge along the tank's wall.
- **An edge that goes with its neighbours is refused.** Where edges at a corner are too short for the ball they're rounded first, and if that leaves nothing of another edge that was picked, the fillet is refused and says where that edge was.
- **Full rounds, since 2026-12-27.** On solids, where a face with a side on either side of it is equally wide all along: ribs with upright or leaning sides, slots, and rims all the way round, with round corners or sharp ones, where the rounds meet in mitres. `crates/kernel/tests/m47_full_round.rs` checks them against formulas. Refused: a face whose width changes, sides too low for the ball to touch, a middle face that goes on past where its sides are across from each other, and sheets. The faces can't be picked by a query yet.
- **Fillets with two radii, and conic ones, since 2026-12-27.** On solids and sheets, on straight, round and other edges, along smooth chains, and at corners where two meet in a mitre. They're fitted surfaces everywhere, to 1.5e-7 mm, also where a plain fillet is exact. `crates/kernel/tests/m46_shaped_fillets.rs` checks square and slanted edges, a block's and a rounded slab's rim against formulas, and that they're tangent to the faces beside them. Refused: corners of three or more, corners of two with different radii on the face they share, and a convex edge meeting a concave one. They can't have a width or be on part of an edge yet.
- **Fillets as curved as their faces, since 2026-12-27** (`curvature`, a magnitude from 0 to 0.999). The section is a quintic with the tangent and the curvature of each face at its ends, with one radius or two, and what else holds is as for conic ones. `crates/kernel/tests/m49_curved_fillets.rs` measures the jump in curvature across the sides on the finished surfaces, on flat, round, ball-shaped, traced and free-form edges, chains and a corner of two: under 0.005 per mm, where a conic jumps by 0.28 to 1.02. 400 random bosses, holes, balls and dents at a slant, 0.3 to 3 mm, were all valid with no jump. The curvature is matched square to the edge, at the places the surface is fitted through. Where two such fillets meet in a mitre, the crease between them stays.
- **Smooth fillet corners, since 2026-12-27** (`smooth_corners`). At a corner where every edge is rounded, a surface fills what the fillets leave open, tangent to them and to the faces, and free to bend otherwise as little as it can. It has their tangents, not their curvature. `crates/kernel/tests/m50_smooth_corners.rs` checks blocks, a pocket's corner and a step's end, where edges going in and out meet. Of 289 random corners of blocks cut at a slant, plain, conic, with two radii and with matched curvature, 275 were built, all valid and turning by 1.6e-5 radians at most between their own faces. 14 were refused, most of them because a fitted fillet can't yet finish at the slanted face at an edge's far end; a plain fillet with ball corners manages those. Fillets with smooth corners are fitted surfaces everywhere, and where only two of three edges are rounded the mitre stays.
- **Fillets on part of an edge, since 2026-12-27.** On straight and round edges and smooth chains of them, wherever a fillet of all of it is exact, on edges that stick out and that go in. It stops square at each place. `crates/kernel/tests/m45_part_fillets.rs` checks them against formulas, and that the parts either side of a place add up to the whole. Refused: other edges, whose fillet is a fitted surface, and sheets. A radius that varies, or a width, can't be on part of an edge yet.
- **Fillets whose ends run past an edge of a free-form face, since 2026-12-28.** On the side edges of a loft that leans or bends, the ball's path goes on past the loft's end, where a face carries on only along its tangents, so it has a kink there. One smooth fit across that was up to 1e-4 mm off, and refused with "ends past where a neighbouring edge does" or "didn't come out valid". A refused fillet beside a free-form, extruded or turned face now gets a second try in which the fit starts afresh there. Of 2,136 fillets tried on lofts, 114 more build, every one that was built before is the same to the last bit, and `crates/kernel/tests/m51_fits_past_ends.rs` holds a bent bar's to the ball touching both faces. If the second try is refused too, the first refusal is the one that's told. Chamfers, radii that vary, several radii at once and sheets don't get it yet. Since 2027-01-01 the last thing tried, for chamfers of one distance too, starts afresh at every such place, also where both sides leave their walls between the same two stations, as at the top of any block lofted to a turned top: `crates/kernel/tests/m75_twisted_walls.rs`.
- **Every edge of a pocket whose walls lean, at once, since 2026-12-28.** At a pocket's mouth its uprights are the odd ones out, so they went first and all the rest after, and with leaning walls the floor's round couldn't get past them: "doesn't fit on this edge". Once that's refused, all the edges that go in are now rounded together, and then the others, which run on smoothly round them. Only plain fillets get it, and only if nothing that wasn't picked would be rounded with them. `crates/kernel/tests/m52_inside_edges_first.rs` holds trays with walls at 3 and 10 degrees to a volume worked out in slices from what a ball does, to within 0.003 mm³ of about 49,582 at a radius of 1 mm. The mouth's round is a fitted one in two halves there, both named by the same two faces, as any fitted rim's are, where with upright walls each side of it has a name of its own.
- **Fillets past a narrow gap, since 2026-12-28.** Where a flat ear on a turned part has an underside that leans back along it, there's a gap of a few degrees between the two, and the ear's side edges end where it starts. A ball too big for the gap touches the ear's side further out than the gap reaches, and rolls on to the ear's foot. That was refused with "it runs off a neighbouring face" or "boundary crosses itself". Once a plain fillet is refused there, the gap is now filled, the edges are rounded, and the gap is opened again under the fillet, whose back closes it at the side. It's done for gaps up to 10 degrees, and only if the ball touches the part itself all the way. `crates/kernel/tests/m55_over_a_narrow_gap.rs` holds it to an integral of what the ball leaves, to 2e-5 of it. **The shape jumps there as the radius grows:** a fillet small enough to be made directly stops at the plane of the ear's underside, as it did before, and one that needs this goes on to the foot. Still refused: some larger radii over wider gaps.
- **Rounds on a chamfer along a slanted rim, since 2026-12-31.** Where the wall under the chamfer turns from flat to round, as at a slot's round end, the chamfer's face has a ridge across it of a tenth of a degree or so, and the ball gets over it in a jump of a few thousandths of a millimetre. No smooth fit follows that, so it was refused: "only came within 1.4e-6 of them with 1024 stations". Once a plain fillet, or one told to keep or move edges, is refused beside a fitted face, it now gets a last try in which its side is slid along the face, to get to the ridge just where the jump is. `crates/kernel/tests/m60_round_over_a_ridge.rs` holds slots in blocks at slopes from 0.3 to 0.7, with radii from 0.5 to 3, to a ball that touches both faces, to 2e-6 mm. Right at the ridge the round meets the chamfer at up to half the ridge's angle. **Still refused:** a round wider than the faces beside it there, also when told to move their edges, and with several radii at once.
- **An ear's own edges, rounded past its foot, since 2026-12-29.** Along an ear's slanted underside, a few degrees off the part it stands on, what a round takes off goes in under the part's surface long before the edge ends, and a round over a certain size takes the foot of the ear's whole side with it. That gave "boundary crosses itself at tessellation resolution", after half a minute with all twelve edges of an ear with a hole, or a step with too little taken off, without a word. The exact tools now run on past the wall, and what they take out of it is put back, so what's left is what rounding the ear before it was put there would leave. Chamfers too. It's done where the ear stands on a curved wall, all the edges picked stick out, and the ear can be taken off again. It's also what's done with `propagate` false where edges that weren't picked carry on smoothly from the picked ones, as round the ear's end: those were rounded as well. Where the ear can't be taken off, they still are. `crates/kernel/tests/m58_past_the_wall.rs` holds ears on a bell, a cone and a drum to integrals over slices of the drawing, to 2e-5 of what's taken off and 1e-4 mm³. Where a tool was only kept to what's over the underside and that left no step, the body is the same to the last bit as before. Still off, as before: where the underside comes out of the wall again further along, a thin sliver there that no ball touches stays on (three of 1,971 random ears by up to 0.02 mm³, and one of 784 with the smooth edges followed by 0.03 mm³), and with chamfers on two of those ears 0.07 and 0.24 mm³ too little goes, which hasn't been looked into. A foot that goes in, with a ball too big for it over a gap wider than 10 degrees, is refused where it uses up the whole of a neighbouring edge, with the place.
- **An ear's rim first and then its foot, since 2026-12-29.** On an ear like that whose rim is already rounded, the foot's edge goes on smoothly along the rim's rounds, and once the gap is filled it goes all the way round the ear. A plain fillet refused there now does that, with the rim's radius or another one, and also when rim and foot are picked together with one radius, where the rim is done first. **The gap stays filled then:** the foot goes round it on every side and shuts it in, so opening it again would leave a hollow that nothing leads to, and the ear's slanted underside isn't in the result any more. `crates/kernel/tests/m56_round_an_ear.rs` holds rims of 1 mm with feet of 1, 1.5 and 3 mm to an integral of what the ball leaves, to 2e-5 of it. Refused: **the foot first and then the rim**, where the rim's round would have to run out between the foot's two rounds; put the rim first. A few radii in between are refused too, mostly below the rim's own, where the fit next to a rim's round doesn't get close enough.
- **Fillets by their width, since 2026-12-27.** Between flat faces, and wherever the angle between the faces is the same all along, that's a plain fillet with the radius it comes to, on each chain of edges its own. Where the angle changes, as where a pin stands on a round bar, the radius follows it, and the width, measured square to the edge, is held to 1e-5 in `crates/kernel/tests/m44_fillet_width.rs`. Refused: an edge whose faces come into line with each other, where the radius would grow without end; a chain along which a face starts to bend beside it, where the radius would jump; and corners where radii that change don't come to the same.
- **Chamfers with two distances, since 2026-12-27.** On every edge a chamfer takes, on solids and sheets, in chains and at corners of straight edges between flat faces, with each edge either way round. `crates/kernel/tests/m43_two_distances.rs` checks blocks, rounded and L-shaped rims, discs, holes and bosses against formulas, every way round three edges can go at a block's corner, and on a fitted edge that each side is at its distance. Where a convex edge and a concave one meet at a corner, the concave one goes first and the convex one runs on to it, as if done one after the other by hand, since 2026-12-30. Not yet, and refused: on edges that need a fitted surface, a corner of three chamfers or more, and one of two whose distances on the face they share differ. A distance longer than its face is wide is refused as well.
- **An outline that joins up behind a wall, since 2026-12-30.** Where a block stands in the side of a plate, and the plate's outline would run smoothly into itself just behind the block's flat wall, the fillets or chamfers from either side met there tangentially and were refused. Now both run on to where they meet, as round the whole outline, and the block stays whole. That takes straight and round edges with both ends at one flat wall. `crates/document/tests/belts_and_blocks.rs` holds it to integrals. Where they end at the wall before they'd meet, each goes straight on to the wall by itself, as before.
- **A wall too short for the ball.** If a face beside the edge ends before the ball can touch it, all along the edge, the fillet stays tangent to the other face and runs through that face's far edge, which stays where it was. That takes straight and round edges, convex and concave: thin plates, the rims of holes in them, low bosses and ribs, steps and shaft shoulders. Each is checked against a formula, as OpenCASCADE refuses every one of them. A chamfer told to keep that edge does the same and is flatter. Without being told it keeps its angle, since 2026-12-30: see below.
  **A wall in pieces is one wall, since 2026-12-31.** Where the same flat or round surface goes on past that edge, as in an outline drawn in several strokes or an import that cuts a cylinder in two, nothing ends there. Before, a fillet ran through the seam as if it were the wall's far edge and took off too little, without a word: beside a seat cut 0.6 mm from the corner, a tenth of what it should. A chamfer there was refused. Both now come out as beside the whole wall. `crates/kernel/tests/m68_walls_in_pieces.rs` holds them to that.
  The same goes for corners beside such a seam, as when all the edges round a tooth's tip are picked and its seats come in pieces. Fillets were refused there ("tangent at a point on their intersection", "uses up the whole of the edge left sharp at its corner"), and chamfers stopped square at the seat and left a bit of the edge sharp. Once refused or stopped square, a blend is now made on the part without those seams, as a Boolean leaves it, and the faces keep their names. A wall that goes round by more than half a turn needs a seam somewhere, so that one moves to the middle of its two faces. `crates/kernel/tests/m69_corners_beside_seams.rs` compares teeth with whole and cut seats.
  A wide blend on one tooth used to trim the next one too, as its tool runs on past the end of the edge and reached over the gap. It's now kept in the gap. Where the blend goes deeper than the gap's floor, nothing but the next tooth ends it, so that's refused. `crates/kernel/tests/m70_next_to_a_gap.rs` compares a tooth of a wheel and of a rack with the same tooth alone.
- **Two rounds that meet almost side by side.** At a corner whose third edge stays sharp, as a tooth's flank and the edge at its tip, the two rounds start out tangent to each other on the face they share. Where they cut each other could zigzag by a hair there, or be drawn through too few points, and the corner was refused, sometimes at one end of a tooth and not at the other. It's drawn more finely now, to the fit's 1.5e-7 (`crates/kernel/tests/m73_rounds_meeting_beside_each_other.rs`). Still refused where the third edge is hardly a crease and bends inwards, so that the two really don't meet at it.
- **All the edges round a rib's side.** The round of a rib's slope runs on round the end of its foot's, down into the floor or the wall. Where the slope's face is turned a little, seen from above, the ball gets down to the floor beside the end of that edge, not right at it, and those were refused ("boundary crosses itself at tessellation resolution", "never gets past the face that should cut it"). So were ribs where that happens at one corner and at another the rib is flush with the edge of its plate, so that the round has to fade out there. The same goes for a pocket with leaning walls, all its inside edges and only some of its mouth's: the mouth's round fades out round the corners, and the edges that weren't picked stay sharp (`m52_inside_edges_first.rs`). All of these build now, the sum of the single edges but for the corners (`crates/kernel/tests/m71_round_a_ribs_side.rs`). Turned the other way, the foot's round by itself stops square under the slope and leaves a small ledge, and all of them together are refused.
- **A face that ends part of the way along the edge.** A hole across the contact line just cuts the fillet. Where the blend would otherwise cut into what's beyond a wall or hang out over nothing, it's kept to what's under or over that face, so a boss's fillet near the plate's edge stops at the plate's side, which rises to meet it. Where that face ends at a curved wall the part stands on, that left a cliff on the foot, and since 2026-12-29 the wall itself is what the blend ends on, as below an ear.
- **Fillets told to keep or move the edges they run into, since 2026-12-27** (`fillet_overflow`, `overflow` in a document). `crates/kernel/tests/m48_overflow.rs` checks walls too low along straight and round edges, holes near an edge and bosses near a plate's side against integrals, and a kept hole's round against the ball's own path. 400 random holes and bosses had 0 wrong: moving did 392 and refused 8, keeping did 273 and refused 127. What keeping gives is checked to have every edge beside it left whole, or it's refused. Refused: keeping a pocket's edges, where the ball would go round their corners, and a hole's when the radius reaches past its middle, as the ball then takes the near rim whatever it rolls on. An edge can only move where the face past it is flat, or straight in the section all along. Not on sheets, and not with two radii, a conic, a width or a part. **Since 2026-12-30** a ball told to move also rolls on over a smooth edge onto a round face past it, as from an ear's flat sides onto its round tip, if that face has its axis along the edge and the ball lands on it; without being told, or told to keep, it stops at the smooth edge, which leaves a crease there. Ears of three heights are held to integrals.

- **Chamfers told to keep or move the edges they run into, since 2026-12-30** (`chamfer_overflow`, `overflow` in a document). Told to move, a chamfer wider than its wall is high stays at its angle, and the face past the wall is carried on to it. Steps, plates and round bosses are held to integrals in `crates/kernel/tests/m48_overflow.rs`, and of 600 random arms with a boss at the end 582 were right and none wrong; the other 18 weren't tried, as the test picked their edges wrongly. Told to keep, it goes to the wall's far edge and is flatter than 45 degrees. **Without being told, it keeps its angle as well,** since 2026-12-30; before, it was flatter. Where the face past the wall can't be carried on, as a round one can't, it's refused, and the message says so. Not with two distances, and not on sheets.
- **A chamfer whose wall runs out to nothing, since 2026-12-30.** Round a slot in a floor that rises over a round into a ramp, the slot's walls get lower than the chamfer, down to nothing. There it ends on the floor and gets narrower as the wall does. That worked where the whole rim is straight and round edges, and now does with other edges in the chain, such as the ellipse of a slot's round end. `crates/kernel/tests/m48_overflow.rs` holds it to a deeper slot's chamfer, above the floor. Of 150 random slots 80 are built, where 24 were, and each was that or, at a square end whose wall is lower all along, the flatter chamfer that was built there then. Since 2026-12-31 it can also be lower where a smooth edge crosses it, as on a shallow ramp or with a wide chamfer, and the ramp can meet the floor in a sharp crease: of 180 random slots, some with a round at the ramp's foot and some without, 150 are built, where 80 were, and all take off what they do with a deeper slot, above the floor. For that the floor has to be flat. Refused: a wall lower than the chamfer all along, as that isn't a chamfer running out.
- **A line that runs into an arc a hair off, since 2026-12-30.** Where an outline's line isn't quite tangent to its arc, by less than a millionth of a radian, as when the arc's center was rounded, the blend along the line and the one round the arc ended in planes too close to tell apart, and some of those were refused. If nothing else works, the straight one now ends in the arc's plane.
- **Different radii on edges that meet at a corner** (`fillet_radii`). The largest goes first, and the others then run smoothly around it as one chain, with the radius going from one to the other around the piece between them, so nothing at the corner is left sharp. An edge that's the odd one out at a corner, convex among concave or the other way round, always goes first.
- **A radius varying along a chain of edges,** in straight lines between places along it, on any edge the fitted route takes. On a straight edge between square faces, and around half a rim, the volume matches the integral of each section's area to 1e-8, as the sections there are exactly what a ball would make. **Round a closed chain too, since 2026-11-23:** measured from the point nearest `start`, or the chain's lowest point, the way the chain runs, and on from the last place back round to the first, so a whole rim from 2 up to 4 halfway and back matches its integral to 1e-7, started anywhere. Places at 0 and 1 with different radii are refused, as there they're one place.

Every fillet and chamfer is checked afterwards in two ways that don't depend on how it was made. Its result can't reach past the part's own bounds, as a blend only lies between points on the part's faces. And along each edge it was asked for, the edge has to have gone: taken off a convex edge and filled in on a concave one. Where the ball has its faces to stand on, all of it has to go, and where a face runs off, most of it. These would have turned both wrong results the real parts found into refusals: a rib's fillet that ran on past its tip, and a chamfer down a shelf bracket's sloped back that did nothing. A fitted blend is only checked at the middle of each edge, where an exact one is checked at every station, as finding a point among free-form faces is slow. A fitted blend's edges are never ones where the ball is sure of its faces, so all it checks there is that no middle is on the wrong side and most of them are gone. Checked at 7 points each, the tee demo took 76 ms for a step of its first slider natively, and 43 ms checked at the middle. The other demos are within the noise either way.

**A fillet around a boss whose root a rib interrupts,** which came out at half until 2026-11-12. The edge runs from one of the rib's walls most of the way round to the other, and each end runs on past its wall and is trimmed back to it. That trim kept whichever side of the wall the middle of the run was on, and cut away everything on the other side of the wall's plane. Round a circle, the middle of such a run is on the far side of both walls, so half the ring went. The other end wasn't trimmed at all, as the other half of the boss's side was taken for a wall. Now, on a circular edge, the side to keep is the side the edge is on just back from its end, as far back as halfway to where its circle next meets the wall's plane. Only what's past the wall within a wedge around that end is cut away, and each end goes on round only as far as leaves room for the other. A face on the same surface as the edge's own faces is no wall. Where there's no room for an end to get past its wall, or a wall crosses the blend's way before the edge reaches it, it's refused, saying where. Checked by numerical integrals of the ring less what's inside the rib: a boss's root, 64.55036 against 64.55037, its rim beside a taller rib, 59.73037 against 59.73038, and the real parts' drafted bosses, as above. Straight edges are trimmed as before, and all 63 fillet cases come out as they did. A wall the edge's circle only touches, as where a connecting rod's web runs tangent into its bosses, never brings an end back round, so it doesn't hold one back; that rod has a test of its own now, as the first try at this refused it. **Not reached by any test:** an end held back because going on round would bring it back past its wall, short of the other end (the crossing it's measured from is tested on its own), and a refused trim falling back to stopping short.

Supported, but fitted and not exact, which makes them the only results in this kernel that are neither exact nor refused:

- Traced intersection curves, ellipses, and any edge on a spline or free-form face, such as the rim of a hole through a cylinder or a tee's saddle.
- The surface is a cubic through exact sections of the true rolling-ball surface, with stations added until its two long sides are within 1.5e-7 mm of the faces they lie on. Between stations its middle is a fit too, and isn't measured directly.
- Stations go evenly along the edge first, twice as many each time. Where 1,024 of those aren't enough, since 2026-12-26 it's done again with the stations placed by length, and more of them only where the fit is off. In the sharp angle where a pipe leaves another at a slant, the ball's centre hardly moves while its sides sweep round, so nearly all the error is there; and a traced edge can have samples a hair's breadth apart, where stations placed by its own count bunch up and make the cubic swing. Both used to end in "only came within 2.1e-7 of them with 1024 stations", or in "doesn't fit on this edge". About 450 stations now do for most of those. Measured against the ball's own definition, all over the new faces and not only at their sides, they're within 1.5e-7 of it. Where the ball's centre turns more tightly than the ball itself, the true surface folds over, and that's still refused.

Not supported, returning an error:

- A radius too big for both of the faces beside the edge.
- Two edges running smoothly into each other with different radii and nothing between them for the radius to go from one to the other.
- A corner where the faces turn so far round that no plane faces all of them, or that's too tight for a smooth patch to turn by under 5e-5 radians; and a blend running out along an edge that comes back to its own corner.
- A fitted blend's end whose side runs past the neighbouring edge, where that edge is a curve its two faces can't be followed on along, as an edge on a spline extrusion's end.
- A surface so kinked that the fit doesn't reach its tolerance within 1,024 stations.

Each refusal says where, since 2026-12-26: a point on the edge that's at fault, or the corner. In a document it also names the edge by the two faces it's between, where the point is on just one of those picked. The exceptions are the refusals that aren't about any one edge, such as several blends together leaving a body that isn't valid.

**How fitted blends were checked.** On edges an exact fillet also handles, a straight edge, a concave one and whole rims, the fitted route has to match it, and does to 1e-7 relative. On an elliptical rim the solid is convex, so a fillet is by definition what's within the radius of the solid shrunk by the radius, and that volume can be worked out with none of the kernel: at radius 2 it removes 71.8840 and heading for about 71.8845 as that sum gets finer, this kernel removes 71.8850, and OpenCASCADE's fillet removes 71.768. Its fillets on a tee and a drilled wall are within 0.1 of these in added or removed volume, where its Booleans alone differ by about that much. All 6 fitted parts read back valid in OpenCASCADE, and 5 of them agree on volume to 4e-8 or better. The other, on a spline, is 1.1e-4 off, the same effect as on `spline_outline`.

**Fuzz** (`--example fuzz_blends`), on random curved edges of random Booleans: of 300 seeds, 210 have an edge to try, and each is checked for validity, a closed mesh, a believable change of volume, membership away from the edges, and surviving a later Boolean. Before the corner work, 79 blended and 131 were refused, 36 of those for passing a sharp edge's vertex and 36 for an end at a reflex corner. Since it, on 2026-11-30, 104 blend and 106 are refused, and 0 are wrong, 36 of those refusals passing a vertex where an edge that isn't blended turns sharp a little way along, nearly all at the start of a loft's rail. Since chains are split there to meet in mitres, on 2026-12-02, 116 blend and 94 are refused, and 0 are wrong. Of the refusals, 8 end where a neighbouring edge can't be followed on, 4 of them by less than 1e-4; 9 don't reach the fit; 4 never get past the face that should cut their end; 3 touch one face in two places; 7 come out with a face's boundary crossing itself or winding the wrong way; and most of the rest don't fit at a radius up to 3% of the part. It picks one edge at a time, so it rarely makes corners: the corner cases below are checked by their own tests.

**Corners, checked** in `crates/kernel/tests/m24_fillet_corners.rs`. Where the exact route has an answer, the fitted one matches it to 1e-9: a block's corner with three edges, two edges, its rim and every edge; a pocket's corner and floor; an L's rim, whose reflex corner both mitre, as OpenCASCADE does, all three agreeing to 1.4e-11; a wedge's rim and every edge, where the walls meet the top at different angles; chamfers on every edge of a block, held to a closed form, and of a wedge; an L's top edge into its reflex corner; and a boss over a block's edge. A spline pad, which only the fitted route can round, is held to closed forms worked out with none of the kernel, from its outline moved in: its rim to 1e-8, level by level; its uprights and every edge to 1e-8, by Steiner's formula for the pad moved in and grown by the ball. A tee of equal pipes, whose walls are tangent at the crotch, rounds there with each half narrowing to the crotch point.

**Fillets one feature after another, at one radius, since 2026-12-02.** Where a second fillet runs round the end of a first one of the same radius, as a top rim does round a rounded upright, or up into where two of a rim's fillets meet, its ball rests in the first one's groove, its centre on that fillet's spine, and doesn't roll. That stretch is taken out of the chain, the chain's parts end there at a ball corner, and the first fillet is cut back to the circle the ball touches it along, so the result is what rounding every edge at once gives. A stretch is taken to be one of those where the balls at its two ends, from the stretches either side, are one ball, or, at the chain's end, where its far end lies on the ball before it. Checked (`fillets_one_feature_after_another_come_out_as_if_done_at_once` in `m24_fillet_corners.rs`, and `examples/sequence_probe.rs`) on a spline pad, uprights then top then bottom and top then uprights then bottom, against Steiner's formula for every edge rounded to 1e-8, and on a block, top then uprights then bottom, to 1e-9. Before, on the pad, both orders were refused, and on a block the uprights after the top were.

**A second fillet of a smaller radius, since 2026-12-02.** After a rim rounded at R, mitred at its corners, an upright rounded at r below R runs on up the mitre where two of the rim's fillets meet and narrows to nothing at the top face's corner, where its ball touches the top and both of them at one point. Two things stood in the way. Up the mitre, the planes square to it fold over before they reach the ball's centre once r is over about R/2, so one plane cuts the centre's path twice; there the stations now follow the path of the ball's centre itself, marched along it and measured by how far the section moves as well, as a ball nearly the size of the fillets hardly moves its centre while its section sweeps across them. And where a side moves onto the next face a hair past a joint, a fit restart there made a stretch of stations nearly on top of each other that a cubic folded between; restarts that close to a joint are dropped, and the fit is still checked all along. Checked against a closed form worked out with none of the kernel: the prism is convex, so its top rim at R and the rest at r is what balls of r inside it reach, the prism moved in by r with its rim rounded at R - r, grown by the ball, by Steiner's formula with the mitres as edges (`a_second_fillet_of_a_smaller_radius_runs_on_up_between_the_first_ones` in `m24_fillet_corners.rs`, `examples/second_radius_probe.rs`). A block 40 by 30 by 20 with its rim at 2 matches to 1e-12 with the rest at 1, 1.5, 1.9 and 1.999; the spline pad, 12 high, to 7.5e-11 at 1, 5.4e-11 at 1.5, and at 1.9. **Still refused:** on the pad, a second radius within about 1% of the first, from 1.98 after 2: the ball's centre is then within 0.02 of the rim fillet's axis, and the rim fillet is a fit to 1.5e-7, which moves the centre about a hundred times that, so nearest points on it stop being well defined. On the block, whose rim is exact, 1.999 after 2 goes through.

**A radius that varies, since 2026-12-02,** meets ball corners, passes creases and runs into edges with radii of their own. At a ball corner the ball's radius is what each chain's comes to at the corner, which has to be the same for all of them, and each chain's radius gets there where it meets the ball, which is where the chain stops, instead of at the vertex. A block's corner, each edge going from 3 at the corner to 2 at its far end, matches the integral of each section's area plus the corner's ball to 1e-14 (`a_radius_that_varies_meets_a_ball_corner_at_the_radius_its_chains_have_there`); measured from ends where the chains come to the corner at different radii, the largest goes first and the others run on round its end, as with constant radii (`edges_coming_to_a_corner_with_different_radii_run_round_the_end_of_the_largest`). Past a crease, the chain is split into halves that meet in a mitre, as with one radius, its radius still measured along the whole chain as picked: round a loft's rim held at 1 it's the plain fillet exactly. And a radius along some edges runs smoothly into edges with constant radii, each edge with its own radius from start to end and edges with none going from one to the other, whichever set is given first: a rounded rectangle's rim with one side dipping from 2 to 1 and back matches the rim at 2 plus a closed form for the difference to 1e-11 (`a_radius_along_one_side_runs_smoothly_into_the_others_at_their_own`).

**A convex fillet and a concave one at a corner with the third edge left sharp, since 2026-12-02,** as an L's inside corner and the edge of its end along the floor. The two never meet: one is above the face they share and the other below it, so there's no mitre, and each done as if alone leaves the concave one overhanging the other's groove. So the concave one goes first, and the convex one then runs on round the end of it, along the arc where it meets the end face, its radius going smoothly to nothing where that arc meets the edge left sharp, which stays sharp from there. That's a choice: OpenCASCADE fills the corner with a free-form patch of its own, and at radius 2 on a 10-thick L its part comes to 11992.072 against this kernel's 11991.419. Round that arc the radius goes as r (1 - x²), level where it starts, so it carries on smoothly from the edge, and coming to nothing in a point; before 2026-12-04 it was level at both ends, a cusp so thin that nothing could tell its sides apart, and the part came to 11991.957. Each section is an arc in the plane square to the edge, which has a closed form there, and it matches to 2e-6 (`a_convex_fillet_meeting_a_concave_one_with_the_third_edge_sharp_fades_out_round_its_end`, `examples/mixed_probe.rs`). With the third edge blended too, it's the three-edge corner as before, matching OpenCASCADE exactly.

**The same corner turned inside out,** an upright edge of a block on a plate and the foot of only one of the sides beside it. The foot goes first there, and the upright's round runs on round its end at its full radius down to the plate, which leaves a small upright face at the end of the foot's round. Where that doesn't fit, as at an obtuse corner with a short foot, the upright goes first, and the foot's round runs on round its end and comes to nothing where the other foot begins, as at the corner above. What it adds is what the corner above takes off in the part's mould, to 1e-6 (`crates/kernel/tests/m72_round_the_foot_of_a_corner.rs`). So the end of the foot's round can look different at another radius.

**Fillets on a wall thinner than twice their radius, since 2026-12-02.** Two holes' rims, or a hole's and the outline's, filleted at one radius with less than twice it between them, meet in a ridge over the wall. Their tori touch where their middle circles cross, which the Booleans refused as a general tangency; they're done in closed form now (see [above](#what-booleans-refuse-by-design)). Each point keeps the cut of the nearer hole's fillet, so two equal holes have a closed form for what's taken off, which matches to 1e-10 at walls of 0.5 to 1.5 against fillets of 1.5 and 2 (`two_holes_closer_than_twice_the_fillet_meet_in_a_ridge` in `m18_thin_walls.rs`, `examples/thin_wall_probe.rs`). OpenCASCADE refuses these.

**Four or more fillets at a corner, since 2026-12-02.** Where four or more blended edges meet, every edge there blended and all convex or all concave, no one ball touches all their faces in general. What balls inside a convex corner reach is the corner moved in by the radius, which has corners of three of its faces each, joined by short edges between faces that aren't next to each other, grown by the ball. So the corner is split into triangles of its faces, the one way round where each triangle's ball keeps clear of all the other faces, each blend ends at the ball of the triangle it's a side of, and where two triangles share a side that isn't a blend, a short blend between those two faces runs from one ball to the other, along where the faces would meet: an edge the part doesn't have, added for the blend and gone afterwards. Balls that come out as one, as at an even pyramid's tip or an octahedron's corners, are one ball touching all their faces. Up to eight at a corner. Checked by `four_or_more_fillets_at_a_corner_meet_as_balls_of_three_joined_by_short_blends` in `m24_fillet_corners.rs` and `examples/corner_probe.rs` against a closed form worked out with none of the kernel: a convex polyhedron with every edge rounded is the polyhedron moved in, which is its half-spaces moved in, grown by the ball, by Steiner's formula from its volume, area and edges. An even pyramid on a block, pyramids off centre, an octahedron, and a hollow of each kind inside a block, every edge concave, all match to 1e-15. The exact route used to leave the peak its tools make at such a corner, valid but 0.2 to 0.9 more than any rounded corner, and hands them to the fitted route now.

**Corners close together.** Where corners are close on a slant, each ball's centre can be past the end of the short edge between them, along its line. Along a straight edge the blend runs on along the line to it now, where it used to be refused as having no room; it's refused only where the two balls come the wrong way round along it. The exact route's corner, a block from the corner to the plane through the ball's centre square to each edge, cut into the next corner there and came out valid but wrong, 15 too much taken off a tilted octahedron at radius 1 (2.1e-3 of it), and it hands those to the fitted route now too, as it does where two corners' planes come the wrong way round on one edge. And a short edge at a corner only goes first, as on a plate thinner than the ball, where the corner's ball doesn't keep clear of the faces at its other end: on a tilted octahedron it does, and all go at once. Tilted octahedra, solid and hollow, match the closed form to 1e-15 at radii 1 and 2.5.

**Any other corner, since 2026-12-04.** Where no ball fits, each blend stops a little way back from the corner, and what's open between them is filled with a surface tangent to everything around it. That's one four-sided patch for each corner of the opening, all meeting in the middle, bending as little as they can, and held to turn by under 5e-5 radians anywhere that's meant to be smooth. Where the opening is flat, as between six chamfers, it's a flat facet. That covers:

- **Convex edges and concave ones meeting,** as where steps of different heights meet or a roof's ridges meet its valleys, with one radius, one for each edge, or one that's still changing as it gets there. There's no closed form, as the surface is a choice. But steps of 15, 10, 10 and 5 turned inside out through their corner are the same steps, so what rounding all six edges takes off in one place it has to add in another, and it does. On roofs of three and four ridges, the whole change in volume is 1.6% and 1.8% from OpenCASCADE's for fillets and 4.0% and 0.5% for chamfers, all of it in the corner.
- **More than eight fillets,** and four or more chamfers.
- **Some of the edges left sharp.** Where the blended ones can meet in mitres, they do, and every subset of a pyramid's slanted edges matches a closed form. Where they can't, as at a tip between curved walls or with convex mixed with concave, the blend runs out along the edges left sharp, getting smaller until there's nothing of it, 5 radii from the corner or 45% of the edge if that's shorter. **So near such a corner, an edge you didn't pick gets rounded a little.**

Checked in `m24_fillet_corners.rs` and, over every subset of edges at curved tips of four and five sides, filleted and chamfered, by `examples/gap_probe.rs`, with none refused.

**A varying radius isn't quite a rolling ball.** Each section is an arc between the two points where a ball of the radius there touches, in the plane square to the edge. What a ball changing size as it rolls sweeps out is slightly different in between. Where the L's fade above comes to nothing over a quarter turn, that's 0.035 mm³ of 1.7.

**Open, in meshes of fitted blends:** at the corner of the L above, 221 of 2,415 triangles at radius 2 come out face down, 2.1 of the part's 3,963 mm². They're long and thin, where the blend is nearly flat but bends sideways, so they're within the mesh's tolerance of the surface and their normals are right, but they overlap their neighbours. Splitting them doesn't help, as the lines along the face's edges stay as coarse as they were beside them. It was there before this work. At very fine settings, a chord of 1e-4, a long free-form face's volume is off by 0.2 to 0.4 mm³, probably from the mesher's cap of 40,000 points a face.

**A chain passing a crease, since 2026-12-02.** Where a fitted blend's chain runs smoothly through a vertex but an edge there that it doesn't blend is sharp, or turns sharp within reach of the ball, as a loft's rail does a little way down from its round end, the chain is split at that vertex and the two halves meet in a mitre, as two blends ending at a corner with the third edge left sharp do. Each half is carried on past the vertex until it meets the other, and the fit is held to 1.5e-7 out to where they meet: past a face's surface's edge, where the surface carries on only along its tangents, and across its knot lines, the fit starts afresh, as it does at joints. Where the ball at the vertex already touches all three faces, as by a rail square to the rim, the halves' sides on the face they share only touch, and that's where the mitre starts. Checked on the rim at the circle end of a square-to-circle loft, straight and turned by 0.3 (`crates/kernel/examples/rail_probe.rs`, test `a_rim_passing_creased_rails_meets_itself_in_mitres`). OpenCASCADE fillets the same parts, read from STEP, into the same ten faces, with each rail cut short where the deeper half's side reaches it and a short cut across the other half's face from there. Each rail now ends where a ball of the radius under the top, touching the face beside it, touches the rail, worked out on its own along the rail: this kernel has those points to 1e-6 and better, and OpenCASCADE's are 0.0022 off at radius 2. The volumes differ by 2.4e-4, 4.2e-3 and 0.063 at radii 0.5, 1 and 2, as the 4th power of the radius: where the two halves meet on the top depends on how each kernel carries a face on past its rail, which is a choice, not a fact of the part. Fillets of 0.5 to 2 and chamfers of 0.5 to 2 all go through except the straight loft's chamfer of 0.5, which misses the fit at 1.5e-7; OpenCASCADE refuses the chamfers of 2 and its other chamfers on these parts aren't valid.

**An end on a curved wall** now goes to the fitted route, which cuts the blend by the wall, where the exact route used to stop square there and leave a step: 0.66 too little taken off a spline pad's straight top edge. Where the fitted route can't, the exact tools run on past the wall and what they take out of it is put back. Where more than one face is across the end, or the edge carries on smoothly into one that isn't blended, it still stops square, as wanted there. Where the fitted route can't either, as where a hexagon head's edge ends at the cone that turns its corners off, a ball rolled on over that face makes the end, since 2026-12-31; the square stop with its flat ledge stays only where the ball can't.

**When the exact route's Booleans fail** on a tangency between its own tools, the fitted route gets a try, and the exact route's reason stands if that fails too. A block with a quarter of a rod taken out of its upright corner is one: the exact route refuses its rim and every edge, as the tools meet tangentially where the arc meets the sides, and the fitted route rounds both, held to closed forms for the outline moved in to 1e-8.

Works, but differs from commercial CAD:

- **A rim tighter than the fillet radius has no exact rolling-ball solution.** This kernel uses
  the exact surface the section sweeps: the lens-shaped inner part of a self-intersecting torus,
  ending in a tip on the axis, with the straight fillets meeting in mitres. OpenCASCADE fits a
  free-form patch with a degenerate edge, which bulges 0.011 mm past the original wall. Volumes
  differ by 7e-4 of the total (43883.00 against 43851.31 on the review's case), so that case is
  tested against direct integration, not against OpenCASCADE. A later fillet on a neighbouring
  edge differs for the same reason (23801.82 against 23800.77).

- Two filleted edges meeting at a corner with a third edge left sharp end in a plain mitre, as OpenCASCADE's do, with
  no vertex blend.
- **OpenCASCADE's volume of a fitted blend can be wrong.** Its integrator gets B-spline faces with many knots wrong: on a rounded box whose bottom rim is fitted, this kernel's volume matches the formula to 1e-11, OpenCASCADE's reading of the same file comes out 0.26% short, and OpenCASCADE's own fine mesh of that file matches the formula again to 2e-6. So `scripts/check_fillets.sh` also measures its mesh wherever there are B-spline faces, and goes by that where the two disagree.
- **A web running exactly tangent into a boss.** The fillet where they meet runs off the web near each tangent point, where the plane of the web's side touches the fillet's surface at a single point. It's cut along that side and kept to what's over the web, as where any face runs off, and matches a 1D integral of the ideal fillet kept over the web to 2e-8. That cut used to fail, and the fillet then stopped short with the rest of the edge left sharp, until the Boolean worked out tangencies like this one directly. OpenCASCADE refuses this one. Real kernels can blend it all the way, rolling over the side's edge.
- **A face that ends part of the way along the edge: the blend rolls over its edge, by the fitted route since 2026-11-30,
  and by the exact route's handing it over since 2026-12-02.** Where the ball would touch past the face, the fitted route has it ride on the face's edge
  instead, touching the other face and that edge, and the blend's side runs along the edge there, as real kernels do. On a
  boss 2 mm from a plate's edge with a fillet of 5 that adds 348.374. The part closed by the ball, worked out with none of
  the kernel by `crates/kernel/examples/cliff_oracle.rs`, comes to 348.003, 348.242 and 348.327 with 10, 20 and 40 columns
  per unit, heading for about 348.374; with the edge out of reach it gives 374.374, 374.612 and 374.697, heading for the
  exact torus's 374.744. OpenCASCADE, which also rolls over the edge, adds 348.107 by its integral and its finest mesh
  alike, so its roll isn't quite the ball's. The exact route, which takes that boss's straight and circular edges, kept
  the usual arc, kept to the face, with a crease where it meets the face's side, adding 367.1. Now, where the ball runs
  off a face further than its radius twice over from both ends of the run, it hands the blend to the fitted route, so a
  plain fillet adds 348.374 too; it keeps to the face only if the fitted route can't. Nearer an end, the fitted route
  leaves a face that runs off to the end's cut, which comes to the same volume as keeping it to the face, so the exact
  route keeps those, with its exact surfaces: the first attempt handed those over too, and the gusset bracket's rib, its
  root filleted that way, came out with fitted surfaces that the next fillet, of the same radius, couldn't run along.
  That next fillet runs on round the first one's end, sitting in its groove, and a fitted blend can't yet follow a ball
  whose centre stays put. Riding where a side's face ends near the chain's own end, over more than one edge, or round
  where a closed chain's patches join, is refused.

**Realistic parts** (`--example fillet_cases`, `scripts/check_fillets.sh`): 63 parts, with one that should be refused. Of the first 51 tried, 13 were refused, and several more came out valid but with a shape OpenCASCADE or a formula disagreed with, in three ways: a step at a reflex corner, a sharp peak in a concave corner, and a fillet ending on a slanted face that stopped short of the far end of its edge, or that next to nothing was left of. All 62 now come out valid and closed, 24 of them match a formula, and all 62 read back in OpenCASCADE valid and with the same volume, rerun after the fillet work was merged with the real parts' Boolean work. Where it does them at all, it agrees to 1e-6 relative on all but the two known differences described here: a rim tighter than the radius, and a fillet running off part of a face.

**Random slider positions on the demos** (200 per model, `--example scan` in `crates/wasm`): no invalid bodies.

| Demo | Refused | Why |
|---|---|---|
| Bracket | 15 | The chamfer doesn't fit or runs off its neighbour (8), where a hole reaches the bend, or one of the two edges it picks no longer exists at those dimensions (5), and 2 more. Was 18 at the same positions before 2026-12-02's fixes |
| Mounting plate | 4 | The holes cross. A fillet on a wall between holes thinner than twice its radius was refused at 5 more until 2026-12-02, as their tori touch: see [Fillets on a wall thinner than twice their radius](#fillets-and-chamfers) |
| Stress cases | 14 | Always the deliberate known-limit case |
| Flange, sheet metal tray, ribbed tray, thin duct, hole plate, name plate, rocket, drafted mould, shelled dumbbell, rounded block, rounded spline pad, lofted transition, crossed cylinders, sliding pockets, vase, joint, crank, panel, spring, screw, cup, healed, walls, tee, nozzle, cam, knob, ring sector | 0 | The screw refused 6 until 2026-12-02, "the result does not close", for example at `[9.5, 40, 6, 1]`: see [Helix](#helix) |

Rerun on 2026-12-02 after the thin-wall and screw fixes, at the same positions: only the plate and screw changed. Before that, on 2026-12-02 with the lofted transition added, which moved the positions of every demo after it; the bracket, first, kept its positions. Before that, on 2026-11-30, with the rounded spline pad added. The positions are drawn in turn from one seeded generator, so adding a demo moves every later demo's positions: crossed cylinders were refused at 7 of 200 before, at exact tangencies, and now aren't, and the screw's refusals only showed up then.

The vase was refused at 13 of 200 until this scan was rerun on 2026-11-08. That was a bug and not a limit: when a point lay exactly where the closest-point search halves
a span, the search missed it and reported the point as 32 mm from its own curve. The validity check refused every one, so no wrong shape came out. It's fixed, with a test. The fuzz
hadn't found it because its curves have several spans, while the vase's single span puts the check's sample exactly on the midpoint.

## Offset, shell and draft

These move a body's surfaces, so they are exact.

- **A face that doesn't survive goes, and the change is tried again.** A fillet smaller than the wall of a shell, a chamfer that gets used up, a hole, pocket or slot that closes moving out, and a boss that goes moving in. By then the face is redundant, as its neighbours have moved past it, so this gives the same shape as a part that never had it. It uses [delete face](#delete-face), so what that refuses is refused here too.
- **Only if it's really redundant.** A face can give way only in part, such as a tapered chamfer whose narrow end is used up while its wide end isn't, and just deleting that would give a plausible, wrong shape. So points across every face that went have to be the full distance from the result, on the right side, or that route is abandoned for the next one. That's sampled at up to 121 points of each face.
- **Walls that cross are settled by taking the part apart.** Moving in, a part with a pocket is its surroundings moved in, less the pocket moved out, which is an exact identity: a point is that far inside the part if and only if it's that far inside the surroundings and that far from the pocket. Moving out, a part with a boss is the part without it moved out, together with the boss moved out. Neither piece crosses itself, and a Boolean settles what they do to each other, which covers a wall opening through, two pockets joining, a hole breaking out of an edge, two bosses growing together, and a part splitting into separate solids. The faces of the result keep the names they came from.
- **Overlapping bosses and pockets with flat faces square to each other are right or refused, since 2026-12-29.** Taking a
  part apart moves each boss and pocket on its own. Where the floor of a pocket moves out past the mouth it has in another
  pocket, or a boss's top moves in past its foot in another boss, that left a sheet of wall standing between two rooms, or a
  gap open between two walls, without a word. Every wall of a part put together again is now looked at: each place on it must
  be straight out from one of the part's faces, or by an edge, no further than where the moved faces meet. Otherwise it's
  refused, with the place, or taken apart another way. It goes by the faces near the place, so a round hole elsewhere doesn't
  matter. The measure doesn't use the kernel: moving every face of an upright box part in by t leaves exactly the places where
  a cube reaching t to every side fits. What it found on random plates with two or three upright boxes added or taken off,
  where every part that was right is the same to the last bit:

  | Moved | Plates | Wrong before | Refused now | Right now | Still wrong |
  |---|---|---|---|---|---|
  | In, as for a closed shell | 8,000 | 573 | 572 | 1 | 0 |
  | In, with one side open | 7,889 | 405 | 404 | 1 | 0 |
  | Out | 8,000 | 43 | 42 | 0 | 1 |

  Places are sampled, so a sheet that's only a thousandth of the walls' thickness wide could still get by.
- **Overlapping bosses and pockets that are round or lean are refused too since 2026-12-30,** where it's proven that a wall
  doesn't belong. All that's outside a part can be put together from pieces, each bounded by some of its faces' surfaces, and a
  wall belongs to one of those. Where the surfaces that reach a place bound no piece of the outside, there's nothing for a wall
  to belong to. It's done where every face is flat, a cylinder, a cone or a ball. The measure behind it doesn't use the
  kernel's offsets or Booleans: it holds a mesh of the shell to the plates, cylinders and cones the part was drawn from. Of
  2,586 random shells with one or two sides open that built before, 40 are refused now. The measure finds solid where no
  wall belongs in every one of them, up to 3.7 times the walls' thickness from the outside. All the others are the same to
  the last bit.
  With nothing open it's 10 of 807, all ten wrong as well.
- **Beside rounded edges, on tori and with faces moving out it's proven the same way since 2026-12-31.** A round's piece ends
  where the round does. What divides it from the next one is straight out and in from the edge between them, and once that's
  taken into account the proof holds there too. Faces moving out are the same thing with inside and outside changed over. A
  shell refused for it says where a piece of wall would be left standing, and what to do instead. Of 5,390 random shells and
  parts moved out that built before, with bosses, bites, balls and tori, most of them rounded, one is refused now, which had
  a sheet 1.4 times the thickness from the outside. All the others are the same to the last bit.
- **What still isn't checked:** walls near a free-form face, as its surface can't be followed far enough from itself to prove
  anything. In the same part, places away from such faces are. Of 175 random shells of lofts and elliptical blocks,
  three had a wall that nothing explains. Two are the one wall that bosses that hardly overlap get, see below, and one is 3 %
  too thick in a corner, so refusing all of that kind would refuse right ones. A few shells
  beside round and leaning faces have slivers up to 6 % of the thickness too much. In one there's a bit of wall right beside
  an opening that can be read either way, as an edge's corner or as too much.
- **Corners that only just move past each other are noticed since 2026-12-31.** The points looked at along the walls miss a
  crossing of a few hundredths of a millimetre, and the result's volume counted that bit twice. Now no edge of a result may
  run through one of its faces. The plate that's left as wrong in the table comes out right, and none of the 8,000 is refused
  for it.
- **Two bosses that hardly overlap get one wall between their rooms.** Where a round boss runs only a little into another, or
  into a plate's side, their moved sides don't meet any more once the walls are thick enough. The walls from the notches either
  side then run into one, all across, so there's no way through between the rooms, even where a ball as wide as the walls are
  thick would still fit. Thinner walls lead up to the same shape: the way through narrows to nothing where the sides just touch.
  Moving out, a bite in a part's rim closes in the same way.
- **A shell opened at a face that a wall stands on, such as the top of a foot with an upright on it, is right since
  2026-12-28.** Before, the wall was missing a strip as high as the shell is thick along its foot, without a word. Where the
  hollow can't go up to exactly that face, it's refused now: 24 of 600 random parts, most with slivers, walls thinner than
  the shell, or an opening squeezed between a pocket and a leaning boss. All 24 came out wrong before. 2 of them build by
  the second try below.
- **A step lower than the walls are thick, right beside such an opening, is refused since 2026-12-29,** where the faces round it
  are flat and square to each other. The hollow goes on level with the open face under the step, so the wall behind the step's
  outer side was only as thick as the step is high, without a word. Five of the 7,889 plates with one side open came out that
  way. Beside round or leaning faces it still can.
- **A refused shell with openings gets a second try, since 2026-12-28:** it's hollowed with nothing open, and then each
  opening is cut through into the hollow. That way the open face needn't move differently from one it meets smoothly, so a
  face with a rounded rim can be opened. There's no edge there for the wall to end at, so a flat lip as wide as the walls
  are thick is left inside the round, square down through the wall. Beside any other face the opening ends at that wall's
  inner side, as in any shell. Openings have to be flat. It's refused, with what was said first, where the opening would
  come nearer than the walls' thickness to a face that stays, as over a pocket from the other side, where nothing's left of
  it, where its outline would have to be untangled, or where the hollow itself can't be made. Blocks, discs and leaning
  walls match sums worked out by hand to 1e-6 mm³ (`crates/kernel/tests/m53_shell_cut_open.rs`), and random parts match
  the shell made in one go. A shell that's refused takes about twice as long to be, and up to about
  three times where the third try below is made too.
  With more than one opening there's a third try since 2026-12-30: only the openings that a round runs smoothly into are cut,
  and the hollow goes out through the others from the start. So a bell with a free-form side and its top rounded can be open
  at both ends. Its foot can't be cut, as its side leans there, and its top can't be opened at once
  (`crates/kernel/tests/m54_shell_across_an_axis.rs` holds it to an integral of its outline). A rounded end of a free-form
  side that can't be opened alone still can't be together with another. That happens with walls thinner than the round, where
  the cut's edge isn't always found, and with thicker ones, where the round's inner side only partly goes away.
  With walls thicker than the round, the lip hangs over the hollow a little, as the round's own inner side starts further in.
  That's so on a block. A disc or a round boss with walls thicker than its round never needed the second try: its hollow goes
  straight up through the opening, as when it's shelled first and rounded after, and the flat strip beside the round is only as
  wide as the walls are thicker than the round.
  - **The side of an upright with rounded corners, standing on a slab,** is still refused, though what the second try makes
    there looks right: a check against ledges left at inside corners takes the lip's foot for one. 9 of 600 random parts.
- **A neck between flat walls is cut across, since 2026-11-23.** Moving in past half a neck's width parts the part, and a neck needn't be a pocket or a boss of anything, as a dumbbell's in outline isn't. Where taking apart finds nothing, two flat walls facing each other closer than twice the distance are a neck: the part is cut across the middle of where they face each other, one way across them or the other, each side moves in on its own, and they're put together. That's what moving the whole would give as long as the cut's own faces have gone from both results, which is checked, as is every point of the result being the distance clear of the part. The dumbbell moved in 3, past its neck's 2, comes out as its two lobes exactly, and shells, closed or open at the top; at 1.9 it stays one piece with a neck 0.2 wide. At exactly 2 the neck's walls would meet and leave the lobes touching along a face, which is no solid, so walls that meet exactly are taken as a neck too, before anything else is tried; the shelled dumbbell demo found that, at 5 of 200 positions, as an internal error. A shell's faces move by different amounts, open ones out, and each side's faces move as the part's they're on. **Round necks too, since 2026-12-23.** A part whose faces all turn about one axis, made of planes, cylinders, cones, spheres and tori, is moved as its outline in the half-plane through the axis: lines and arcs move, corners go to where they cross, and what ends up across the axis is cut away. So a flared neck leaves each side with a point on the axis, exactly: two balls with a flared rod between match an integral of the outline to 1e-14, and a hole beside the neck is taken off first and put back. A rod that isn't on the axis of what it joins, such as one between two blocks or off the middle of two balls, is cut across halfway along, as a flat neck is. Both are checked two ways: no point of the result is nearer a face than it moved, and every point of a face, moved as far, is on the result unless something else is nearer, so nothing can go missing.
- **Any other neck is cut out where all of it goes, since 2026-12-24** (`necks.rs`). A mesh says where a part is narrower
  than its walls move, and the neck is followed both ways for as long as every section of it lies within reach of a wall that
  moves in. That stretch is cut away with a box, and what's left either side is moved. The walls around each cut are closed
  up in front of it before anything moves: walls that turn about one axis come to a point on it, and walls between three
  and eight sharp edges to ridges, as a hipped roof's do. The cut must have gone from the result, or it's refused. Where a
  neck's rim crosses the seam between a ball's two halves and, moved, doesn't reach it any more, the seam is closed
  behind it. So a cone, a filleted rod or a round loft parts off the middle of whatever it joins, as does a neck between
  lofted or extruded spline walls, a ring with a bite out of its side opens there and stays one solid, and
  each of them shells. Moving out, a gap that closes is a neck of what's around the part, so a slot that pinches shut
  and a hole sunk from both sides work the same way. Each is held to an integral of its moved walls, worked out in the tests
  from their outlines, to 1e-7 or better, and the results are checked as the ones above are, and that no place twice the
  distance from every wall has changed sides. Points a little way in from each face's edges are checked too: one lobe came
  out without the thin spike its neck's wall leaves in it, which points across the whole of the wall had missed.
- **That found wrong answers, in the last release too.** A face that partly gives way was sometimes deleted whole, without the
  check that it was redundant: two blocks joined by cones tip to tip, moved in 2.5, came out as the two blocks alone, 9826,
  where 10370.94 is right. Every face that goes is now held to the check above. Moving out, that also refuses what used to
  come out with a hollow filled in that wasn't used up: a dimple of radius 5 in a block moved out 4, where the block's top
  passes the dimple's but its middle is still 5 from all of the part, or a hole that breaks out of a wall and is wider
  than twice the distance. That's 13 of the 600 offsets fuzzed below, all of which came out filled in before.
- **Still refused:** a neck with a smooth wall that isn't round, such as an oval loft's, as its walls meet in a ridge that ends
  partway across the wall, where it folds; a fillet onto a ball off its middle, as that blend turns about nothing; a cut whose walls
  neither close up nor run straight on; a part with more than 8 necks at once, or whose mesh takes over 60,000 triangles, as
  a twisted loft's can. Each says where it got stuck.
- **Fuzz** (`--example fuzz_features -- 2000 offset`, and `curved`), on random parts with a random feature, moved by up to 35% of their smallest size. Whatever gave way, moving out, every point in the part or closer to it than the distance has to be in the result, and nothing more than twice that outside it can be. Moving in, every point in the result has to be in the part and at least the distance inside it, and nothing more than twice that inside the part can be left out. And a face that went has to be used up: a point of it, moved, that's clear of the part has to be on the result. On blocks: 281 right, 11 refused, 0 wrong and 8 skipped, of 300. On cylinders, lofts and spline extrusions: 229 right, 34 refused, 0 wrong and 37 skipped, of 300. And `necks`, two lobes of random shape with a random neck off their middles, or the same as a hollow, moved past half the neck's width: 181 right, 117 refused, 0 wrong and 2 skipped, of 300. Of those refused, many are fillets onto a ball off its middle, or parts with nothing left. Before taking parts apart, the blocks were 77% right.
- **Past the distance of a concave edge moving in, or a convex one moving out, edges stay sharp,** meeting further along. There are no rounded joins, so the result isn't the set of points at that distance, only what's inside the moved faces.
- **A free-form or swept spline face moves exactly.** Its offset isn't a spline, so it isn't stored as one: the surface is the patch plus a distance, and the distance to it is the distance to the patch less that one. Checked on a vase, by a one-dimensional integral from its own profile, at offsets from 0.25 to 3: 6152.276608 against 6152.276661 at 0.75, and 12447.1833 against 12447.1844 at 3. On a spline sphere, 5575.279763 against 5575.279763.
- **Past the end of a free-form face, a moved surface carries on along its tangent.** An outward offset of a part with caps needs that, as a side has to reach a cap that has moved away from it, and the true offset of the side isn't defined there. The extended part is a ruled surface and not a continuation of the curvature.
- **A fillet that narrows to nothing is moved by rounding its edge again, since 2026-12-25.** An offset or shell of a loft
  from a rectangle to a circle with a side edge rounded was refused wherever the radius was above the wall's thickness, with
  "a face only partly gives way". Moved in, the two walls run smooth into each other lower down than before, so what's left
  of the fillet ends partway along an edge, where moving faces can't follow it. Now such a fillet is taken off, the part
  moved without it, and the edge rounded by the radius that's left (`reblend.rs`). Only a fillet between two walls that move
  as it does, with one radius all along, is taken this way, and only where moving the faces fails. All 81 combinations tried
  work: three sizes, radii 1, 2 and 4, walls of 1, 1.5 and 3, and neither, one or both ends open. The walls' thickness was
  checked with a test's own distances to the outside's mesh. Still refused:
  - **Opening a face whose rim is rounded, where the second try can't take it,** as on a loft whose closed shell is refused.
    The face runs smoothly into the fillet, which leaves no edge for the wall to end at. The refusal says to shell first and
    round the edge afterwards, by less than the wall's thickness. That worked in all 36 cases tried with a radius below the
    wall's thickness, and in none with one above it.
  - **Some closed shells with the round end's rim filleted,** 16 of the 27 tried: the fillet there is four faces in a ring,
    which are given up together or not at all.
- **A refused offset or shell is refused soon, since 2026-12-26.** Whatever stopped it, every fillet was taken off to try
  without it, two at each step, and each of those parts was refused and taken apart in turn, so the work multiplied with
  every fillet: a lofted grip on a foot with four rounded corners took over ten minutes to be refused. A fillet is only
  taken off now if it's at the place that stopped the change, a piece that was refused isn't tried again, and one offset
  moves at most 40 parts and pieces in all, counted, so the answer doesn't depend on the machine. The most that anything in
  the tests and fuzzers took to build was 20. Refusals name the place, and the kinds of face that meet there.
- **Lofted grips joined to other parts can be offset and shelled, with their joints blended or sharp, since
  2026-12-26.** Many of these used to be refused, with "an edge can't be followed onto the new surfaces", "the new
  surfaces no longer meet at the corner" or "a smooth edge of this kind can't be moved". There were three causes. A
  fitted blend is level with its walls only to about 2e-6, which counted as a sharp edge between faces that hardly
  cross, and was solved for as one; now a fitted edge that's smooth all along to within 1e-5 moves as the smooth edge
  it is, which leaves it as near to both moved faces as it was before. A bent seam between a loft's sides, cut off
  where the grip goes into the other part, was carried straight on past there; now it follows the sides' own patches,
  as far as they go. And a smooth edge that crosses a line where its face changes how it bends can need points closer
  together than were tried; now it gets them close together there only. The tests check grips on a bar, on a foot with
  rounded corners and between the two, with sharp joints and blends of 2 to 10 and walls of 1 to 3: the thickness
  against distances to the outside's own mesh, which places are in the wall, and volumes. Shells with a flat end open
  and offsets outward are only checked by volume there. For a closed shell of free-form faces, meshes of the outside
  and the cavity, 40 times finer than the wall, show that the two don't meet, so the Boolean needn't look for where
  they do, which took most of its time. The exact volume of such a shell is still slow to work out, as every edge of a
  moved face is followed across that face's knots: see [the two ways of measuring](#two-ways-of-measuring). A blend on a strongly leaning grip can still fail before any shell,
  with "a ride with no station before it".
- **An offset or shell of a loft whose side edges go from sharp to smooth is right, since 2026-12-23.** The `nozzle` demo's
  loft, rectangle through circle to ellipse, taken out 0.25, used to come out with a volume of 84101.7, 1% high, and
  shelling a square-to-round duct was refused. Toward the round end the moved side faces come near tangent, and a point on
  both is hardly settled across the edge, so tracing it threw its points about. But off each point of the old edge, the new
  one is at the place as far along both faces' normals as they move, which is as well settled where they're tangent as where
  they're square. So the edge is worked out from that, moved onto both faces only as far as their angle allows, and fitted
  within 1.5e-7 of both. Three things around it were wrong too. The volume integral didn't stop where an edge crosses the
  line past which a moved patch carries on straight. A moved patch's chart, past a side that isn't square to the next, didn't
  give a point back where it took it from. And a traced edge started from the old one's points, so where a corner slid
  further along it than the first of them, the curve doubled back. The nozzle now matches an integral over level cuts, which
  uses none of the edges the offset made, to 4e-8 from 1.5 in to 1.5 out, and the duct's shells to 1.1e-8. Two such faces have to
  move by the same distance, or it's refused.
- **Refused on a free-form surface:** a move past a center of curvature, found by sampling, where it would fold; a surface with a sharp crease at a knot; and a pole with a point to it, like the tip of a cone, as each of those would need a gap filled. A smooth pole is fine.
- **The never-overstating promise is weaker on a moved surface.** It holds as long as the moved surface hasn't come back near its own unmoved one, which is what a fold or a thin neck does. A search out of budget reports where it got to, rather than a lower bound, as the difference between a lower bound and the offset would look like a real gap.
- **In a STEP file a moved free-form face is a fit, within 1e-5.** STEP has `OFFSET_SURFACE`, which this kernel reads, but OpenCASCADE refuses one on a surface that isn't C1 ("Offset with no C1 Surface"), and a circle's double knots aren't. So it's a B-spline of up to degree 9 on few pieces. A two-face vase goes from 10 KB to 185 KB, and reading that back here takes about 5 s, as closest points on degree 9 are slow to set up. The kernel's own copy stays exact.
- **OpenCASCADE disagrees about thin moved solids.** On `thick_vase` it gets a volume of 617.12, on `vase_hollow` 843.71, and on the `cup` demo 4322.14. Those differ by 0.4 to 1%, and a one-dimensional integral from each one's own profile gives 623.19315, 836.33638 and 4305.74617, which is what this kernel gets. The gallery flags these three, with the three lofts it has flagged before, for the same reason: 92 of 98 pass, and those 6 are the rest.

- **Faces that meet smoothly must move together.** Shelling with one of a smooth pair open is refused, as is
  drafting half of one.
- **Draft takes planes along the pull, cylinders on it, faces extruded from a curve along it, faces turned about it, and
  free-form faces.** Spheres, cones and tori aren't draftable. A drafted plane turns and a drafted cylinder becomes a cone,
  exactly. Any other face becomes the ruled surface through its curve on the neutral plane, each ruling leaning in from the
  pull by the angle, which is what drafting a plane does too. Along each ruling that's exact; across, the face's normal
  along a spline is no spline, so the rulings' ends are fitted as cubics through the same parameters, more of them until
  both are within 1.5e-7 everywhere between. Checked by closed forms: an elliptical prism drafted 3 and -2 degrees about its
  base and 4 about its middle matches Steiner's formula for its level cuts, the inward offset of a smooth convex outline
  having an area of A - P d + pi d^2, to 1e-7; a turned spline wall and a loft between equal circles, a cylinder written as
  a free-form patch, each come out the frustum they must, to 1e-7. Past the face, the fitted surface reaches a quarter of
  the face's height further, for its edges to be found on: reaching a whole height, it folded over where the face itself
  doesn't, which the drafted mould demo found. Leaning in past a curve's tightest radius folds the face itself, and is
  refused, saying so. A turned face is drafted from where its curve crosses
  the neutral plane, which it has to do once; a free-form face from where it crosses it, once across the whole face one
  way or the other, or it's refused, saying so. A smooth edge between drafted faces is the ruling through its point on the
  neutral plane: straight edges as before, and curved ones, as where a turned face's halves meet, moved onto the new face.
  A smooth curved edge between a free-form face and one that isn't drafted, as along a loft's rails, is still refused.
- **A fillet touching a drafted face comes off and goes back on,** at the same radius between the same two faces, which comes out the same as drafting first and rounding after. Its faces may get different slots, as those go by edge, so name them by the faces they're between: `f3:side.1[f2:end|f2:side.0]`.
- **A draft that changes the topology otherwise is refused.** Nothing there is redundant the way an offset's is, as the neutral plane leaves some of every face in place.

Checked in OpenCASCADE: `offset_out` and `offset_in` on a fully rounded box match its own `makeOffsetShape` volumes (12497.7143
and 5404.3606), and all the results read as valid solids.

## Two ways of measuring

Volumes, areas and meshes of parts with moved free-form faces, such as hollowed lofts, can be worked out quickly or as before
2026-12-26, and so can volumes and areas of parts with fillets on free-form faces. Building a part always goes as before. See [the switch](MCP.md#two-ways-of-measuring). On one core:

| Hollowed part | Volume before, natively | Quick | Before, in WebAssembly | Quick | Volumes apart by |
|---|---|---|---|---|---|
| Lofted grip on a motor housing | 39.9 s | 9.9 s | 26.6 s | 6.3 s | 8e-12 of it |
| A smaller one | 23.8 s | 9.4 s | 16.3 s | 5.4 s | 2e-11 |
| A whole handle with finger grooves, 86 faces | 181 s | 23 s | 155 s | 21 s | 4e-9 |

The native times are from a busy computer. No point of the display meshes is more than 7e-7 mm from the other way's, and a few
triangles are split along their other diagonal. Meshing takes about as long either way.

- **Which is closer to the truth:** on hollowed ovals, whose volume is known, both are equally right, to between 1e-13 and
  8e-10, and within 6e-14 of each other. On the whole handle the difference comes from narrow blends that meet. There the
  search from before stops 2e-6 mm short of points on a face's side, and the quick way finds them to within 1e-7. So the quick
  way is the closer one there, but that part's true volume isn't known.
- **Edges fitted in many pieces, since 2026-12-29:** the edges of a fillet on a free-form face are in hundreds of short pieces. On
  those that are nearly straight, on an edge with more than 30, the quick way takes 8 points instead of 24, and 6 instead of
  12 for the estimate of the volume's error. A loft with two round rims takes 120 ms to measure instead of 270 on one core. Of
  916 test and random parts, some tiny, huge, thin or strongly curved, no volume moved by more than 7e-12 of it, and no area by more
  than 4e-13. That's mostly within what a volume is said to be good to, but not always: of 744 parts one was off by three times that, 1e-11 mm³
  on 8 mm³. Parts with a moved free-form face, and those with nothing integrated numerically, keep all points.
- **What else differs:** areas, by up to 7e-10, the estimate of a volume's error, and STL files, as they're meshes. An
  assembly's parts list has the same volumes and areas as its parts.
- **What doesn't:** the parts themselves, whether features work, bounding boxes, names, STEP files, drawings and pictures.

## Helix

A profile carried by a screw motion: a spring, a thread, or with the section across the axis, a twisted bar.

- **Stated tolerance, not exact.** Each section is exact, as a section is carried rigidly. Between them the true surface has no rational form, so each control point follows a quintic matching its true position and first two derivatives at both ends of a piece, with enough pieces to keep the bound `r h^6 / 46080` under 1e-7. Measured at radii from 1 to 1000: 8.7e-8 to 9.5e-8 from the true helix.
- **Neighbouring faces share their control points,** so the fit can't open a gap between them.
- **A side is one face per half turn, counted from the start,** so more turns leave the earlier faces where they were. Each half turn has a key of its own, as `f4:side.0@f4.3`, and those are kept. What a thread cuts from a shaft isn't so lucky: the wall is many pieces under one name, numbered by position, so a slider move can change which is `#2`. Name a piece of a cut-up wall only if nothing moves it.
- **Checks that the turns clear each other,** by following 8 points per curve piece around their helixes to see whether any lands back inside the section, at 64 steps a turn. A section touching itself exactly counts as a collision. A narrower collision than those samples could get through.
- **Refused by name:** a section touching or crossing the axis while holding it, a section lying along the path, a pitch of zero, and over 200 turns.
- **A thread on a shaft of the same radius is a tangency,** as a helical face isn't exactly on the cylinder, so a ridge has to bury itself in the shaft, as the tests' does, and a groove has to reach past its surface.
- **Threaded shaft refusals,** fixed on 2026-12-02. Where the shaft's seam and a half-turn edge of the thread meet, as they do in the screw demo, whose thread starts at angle 0, the closest-point search on the thread's faces could stop at its depth limit right by the face's edge and report the most it could prove, which there was nothing, as the distance: a stretch of the seam then counted as on each face, each put a point on the seam a few millionths off the true one, and the result didn't close, as at `[9.5, 40, 6, 1]`. A search cut short now reports the nearest point it found where it can prove nothing better. That thread matches its closed form, half the ring between 8.5 and 9.5 taken off all the way up, to 3e-9 (`a_thread_whose_half_turns_meet_the_bars_seam_cuts_cleanly` in `m13_helix.rs`), and the screw demo's scan refuses none of 200 positions, where it refused 6.
- **Fuzz:** 300 random helixes (`--example fuzz_features -- 300 helix`) against the closed-form volume: 259 right, 0 refused, 0 wrong, and 41 skipped as too tall for their pitch, where a refusal is right.
- **OpenCASCADE:** the square spring's volume and area match it to 1.5e-11, the twisted bar's to 1.7e-10, and the thread to 9.6e-7. On round wire it differs by 7.6e-5 at 2131.67, where the closed form is 2131.8345, which is also what this kernel gets.

## Delete face

- **Takes:** holes, pockets, bosses and dimples, as islands whose whole border is inner loops of their neighbours. A void or one of several separate pieces. Fillets, chamfers and rabbets, as strips, including chains around a closed rim and corner patches where three chains meet. Corner notches and cut corners, with three sides. Slots across a face, with one plane on both sides.
- **Oracle:** taking away what a feature added has to give the part as it was, in volume and area. All 11 test groups do that, including fitted fillets on an elliptical rim and a free-form rim. Every combination of the 4 top edges of a block, with fillets and chamfers, comes back to exactly its volume.
- **Faces only grow,** along surfaces that are already there, so nothing new is approximate unless the two faces that now meet have no exact intersection.
- **Refused by name:** any other shape of gap. The commonest in practice is **a slot or boss cut through an earlier fillet,** whose gap has more sides than this handles. For example, `subtract(fillet(block, edge), slot_box)`, and delete the slot's faces.
- **Half a surface is refused** when what's left of it can't close, such as one half of a hole's wall. The hole has to go whole.
- **It doesn't check the faces that grew against the rest of the body.** Extending a face far enough to run into a distant part of the same solid isn't caught, except for a vertex that would land over three times the part's size away.
- **Fuzz:** 300 random parts with a random feature (`--example fuzz_features -- 300 delete`): 276 given back exactly, 16 refused, 0 wrong and 8 skipped. All 16 refusals are the case above.

## Thicken

A solid between faces of a body and a copy of them moved along their normals, with walls along those normals.

- **Walls along a traced edge, since 2026-12-27** (`tests/m15`), as where a cylinder cuts through a fillet: the samples along such an edge can be very unevenly spaced, and a wall fitted across them could swing back over itself and be refused ("it folds over itself"). Where that fails, the fit now stops at every sample. The same goes for moving, extending and cutting with a sheet that has such an edge. Whatever built before is as it was.
- **Faces of a solid or a sheet.** Faces meeting at a sharp edge stay sharp on the far side, since 2026-12-23, if the walls either side of the fold meet along one line there: they stand along the normals, or in the plane both boundary edges are in. Where neither does, it's refused.
- **Far faces are exact on every surface type,** including free-form ones, as those are a surface moved by a distance.
- **Walls are exact where they have a form of their own:** a plane from a straight edge whose normal doesn't change, and a plane, cylinder or cone from a round edge whose normal keeps its angle to the axis. Elsewhere they're ruled patches through the true normals, fitted to within 1.5e-7, with up to 1024 stations.
- **Oracles, all met to 1e-9 or better:** a flat face's area times the thickness, tube walls, spherical and toroidal shells, and a free-form cylinder against a true one. A thin layer on a free-form vase settles to its area. Steiner's formula checks a cone, and a 1D integral gives 623.19315 for the vase at 0.5, which is what comes out.
- **Fuzz:** 300 random faces (`--example fuzz_features -- 300 thicken`): 296 fine, 4 refused and 0 wrong, the refusals being an edge whose radius would go to nothing inward. Those are checked for validity and against their own mesh, since no closed form exists for most.

## Extrude ends and regions

An extrude can pick regions from any constrained sketches, and end through all, up to the next surface, or up to a face, a part or a vertex: see [FILE_FORMAT.md](FILE_FORMAT.md#extrude-regions-and-ends). Each result in `crates/document/tests/extrude_ends.rs` is held against a closed formula, or an integral done in the test. OpenCASCADE read 13 of them with every solid valid, and 12 matched in volume to 2.5e-7 and area to 1.2e-6. The other, a boss merged into a sphere's underside, came to 35,887.86 in OpenCASCADE, and 35,891.32 here and by formula. OpenCASCADE's own mesh of the same file goes past its figure as it gets finer, reaching 35,889.93, so it's its integrator on a sphere's face with a hole.

- **A new solid, or one that's added, ends on every face it meets,** since 2026-12-26, for `up_to_next` and `up_to_part`: a ridge, a step, a flat beside a cylinder. It used to follow the nearest one alone and leave a gap at the others, or was refused where that would run into something. Where one surface is all it meets, that's still followed past its edges, and over a hole right through it. A pocket with a floor is filled down to the floor. Where part of the sketch lies on material it would go into, nothing is made there. If several faces are in the way and some of the sketch never meets anything, it's refused. Regions in one sketch each find their own.
- **A cut's `up_to_next` follows one surface,** the nearest it comes out of, as before. Where the far side has a step or a ridge, it stops at the nearest of it and leaves the rest uncut. So does a solid that starts inside a part all over.
- **Up to next and up to a part look along rays,** a few for each triangle of a sketch's region. A feature too small for any of them to hit isn't seen as the nearest, though for a new solid the check above still catches it being run into. A cut has no such check, and could go on past a narrow gap in the material.
- **An end on a spline or free-form face isn't extended past the face's edges.** Since 2026-12-26 an extrude can end on one, cut with the solid it's on: the whole outline has to meet that solid, and start all outside or all inside it. `up_to_next` and `up_to_part` then follow every face of it they meet, and `up_to_face` is refused where another comes first. A cut `up_to_next` that starts clear of the solid is refused. A hole's end, and a sheet's free-form face, are refused as before.
- **An end on a cone can't take in its tip,** which is refused. Coming down from above the tip always does, as the check is on the tool's whole extent along the axis.
- **A surface that the sketch sits across is refused,** as is one that some of the sketch would go past, even extended, such as a sphere narrower than the sketch.
- **Through all, for a new solid, ends at the furthest part.** On a curved part, where the furthest point isn't on a vertex, this is only as close as the part's mesh gets. A cut always goes clear, so it leaves no sliver, which a test checks on a rod turned so that its top is on no vertex.
- **Not built, of what Onshape offers around these:** an offset from the surface, a second end in the other direction, symmetric, and a draft along the way.
- **A part's flat face can be extruded,** alone or with regions, each along its own normal: see [FILE_FORMAT.md](FILE_FORMAT.md#extruding-faces). `crates/document/tests/extrude_faces.rs` holds each against a formula, with every end. An edge held as samples, such as where a plane cuts a free-form face, is swept as a quintic spline within 2e-8 mm of it, and one with a corner in it, which no smooth curve follows, is refused saying where. A Boolean takes the spline and the traced edge for one edge. `crates/kernel/tests/m30_traced_faces.rs` holds the rims of a duct to an area found from its outer walls' distances alone, to 1e-8, and a torus's flat cut to its closed form. A cut going in along a wall that the part's own wall only touches, as from the duct's round end, where the two are upright together at four places, is refused as a tangency. Filling a hole made this way with a plug made the same way can be refused, as two such walls cut into pieces at different places aren't recognised as one. In `add` mode a wall that carries straight on from a face of the part merges into it, so `wall.N` only names walls that stand out.
- **Regions of a sketch** can be picked for an extrude, revolve, loft, sweep, helix, fill and sheet metal's plate. A tab, a trim and a thin wall's or a rib's open curves still take all of their sketch. `crates/document/tests/regions_everywhere.rs` holds sweeps, helixes and fills from picked regions, and sweeps along picked curves, against closed formulas.
- **A region can be picked by a point in it:** see [FILE_FORMAT.md](FILE_FORMAT.md#a-region-by-a-point-in-it). `crates/sketch/tests/region_by_point.rs` and `crates/document/tests/region_by_point.rs` hold what random points pick against areas and volumes by formula, while dimensions move other regions, or none, under them. The point is fixed in the sketch: it doesn't move with the geometry, and can't be an expression or a point of the sketch.
- **The edges of a sketch's face can close its regions,** for each of those: see [FILE_FORMAT.md](FILE_FORMAT.md#regions-with-the-edges-of-a-face). `crates/document/tests/imprint.rs` holds areas and volumes against closed formulas, with lines on an edge, just short of one and past one, projected edges, circles, an ellipse and edges held as samples, 150 sets of random lines across a plate with a hole, and 300 sketches that all but touch its edges. What's found is checked each time as well: every region has to be wholly on the face or wholly off it, and those on it have to add up to the face, or it's refused saying where. What it doesn't do:
  - Only the face the sketch is on takes part, and not other faces in the same plane under other names, or other parts' edges.
  - Two regions with the same curves and edges round them are told apart by order along a curve. When their number changes, a pick of any of them has to be made again, even if it's plain to the eye which it was. The same goes when a change to the part makes the edges' names ambiguous, or no longer so.
  - A spline that crosses an ordinary curve of the sketch within rounding of one of its knots can still give a body that's refused, with "edge has zero length". A region with a face's edge on its boundary is moved onto the knot, and one without isn't, as it's left exactly as it was.
- **The curves of other sketches in the plane can cut its regions,** for each of those: see [FILE_FORMAT.md](FILE_FORMAT.md#regions-cut-by-other-sketches). `crates/sketch/tests/others.rs` holds 400 sets of random lines, arcs, circles, ellipses and splines, drawn in three sketches turned, shifted and flipped, to the same drawn in one, and `crates/document/tests/regions_with.rs` areas and volumes to closed formulas. What it doesn't do:
  - Without a face's edges there's nothing to check the regions against, so curves of two sketches that nearly touch are taken as those of one sketch are.
  - Two splines, or a spline and a projected one, that run along each other for only part of their length, or with other knots, are cut into short pieces there. Ones that are the same all along count once.
  - `sketch_arrangement` can't always tell that a sketch in `with` is the sketch it's asked about, which it's given as data: only if it's the very one at `position`. A pick that lists its own sketch is always refused.
  - A tab, a trim, and a whole sketch without `regions`, take no other sketches.
- **Regions from a plain `sketch` feature can't be picked,** as only constrained sketches have stable region ids. A sketch with no closed region at all builds, so its points and lines can place a plane; what needs a region from it fails, saying why it has none. A constrained sketch that picks regions it doesn't have still fails itself.
- **Every part is looked at to decide where it ends,** so a change to any part reruns an extrude that ends anywhere but at a length. It's still only done when something changed.

## Sketch links to parts

A sketch can project a part's corners and edges onto its plane, worked out again at every rebuild: see [FILE_FORMAT.md](FILE_FORMAT.md#projected-geometry). `crates/document/tests/projected.rs` checks each kind of edge against where the part puts it, seen square on, end on, edge on and at a slant, and that a circle on a corner and a region closed by a part's edge follow the part when it changes.

- **A hole's rim comes in as two arcs,** one for each of the kernel's half edges, each projected on its own. Onshape's Use gives the whole circle.
- **An edge held as samples comes in as a spline fitted to it,** within 2e-8 mm, such as where a plane cuts a free-form face, as Onshape does.
- **A point can be on an edge that comes in as a spline,** and a tangency works at its ends. A tangency elsewhere along it, `normal`, and
  a distance to the whole of it are refused: see [SKETCH_SOLVER.md](SKETCH_SOLVER.md#splines).
- **Only edges and vertices project.** Onshape's Use also takes a whole face's outline, and its intersection takes where a part cuts the sketch plane. Neither is built.
- **A projection follows its edge or vertex by name,** so it lasts as long as the names do: see [FILE_FORMAT.md](FILE_FORMAT.md#face-keys). An edge selection by place, `near`, picks whatever is there after a change.

## Planes

All eight of Onshape's plane types are built, with `flip`, and sketches sit on them. What they don't take yet:

- A curve-point plane takes a part's edge, not a sketch's curve.
- A tangent plane touches a cylinder, cone or sphere: not a torus or a free-form face. On a sphere it takes a point, since an angle round a sphere means nothing without an axis.
- A line from a sketch is one of its lines, or a circle's, arc's or ellipse's axis through its center along the sketch's normal.
- An edge's direction, and an axis's, are the kernel's own, as `edges_list` and `faces_list` give them, and a change elsewhere in the model can turn one round: `flip`, a negative angle or a negative distance turns a plane made from one back.
- A plane on a face whose name covers several faces, such as a pattern's copies, needs them all in one plane, and otherwise one face's key.
- Mirror, trim, split, draft, an extrude's `up_to_face`, patterns, a transform's frames and rotation, a helix's axis and a revolve's axis take planes and lines. A revolve's line has to lie in its sketch's plane.

## Small features

Split, scale, rib, thin extrude and axes from lines (2026-11-22). Each volume in their tests is worked out by hand.

- **Split** cuts along a plane, along the whole of a flat, cylindrical, conical, spherical or ring-shaped face's surface, or by a solid part. Splitting a shaft along its own stem's cylinder works, the coincident faces and all.
- **Split along a sheet** (2026-11-22): by a sheet part, or along an extruded or turned curve's surface, or a free-form face. The Boolean cuts the part and the sheet against each other, keeps all of the part and each piece of the sheet inside it twice, facing each way, and pairs the faces round each cut edge into pieces. Each result is checked: the pieces' volumes add up to the part's, and 60 points in it are in exactly one piece. Checked against solid Booleans that cut the same: a V of two planes and a wave through a spline, a vase's spline face across a bar, and a loft's side across a slab. An extruded or turned curve's surface goes on past its faces, along the curve's end tangents, as the surface itself does, and past the part along its direction, or all the way round; faces a cut parted or a curve's turning split are one curve's pieces, put end to end. **A free-form face cuts only as far as it goes,** as a patch isn't carried on past its edges: one whose edges are inside the part is refused. Refused too: a sheet that ends inside the part, which would only slit it, saying where; one that leaves the part in one piece, like a ring cut once; and a sheet split by a sheet, which has no inside to tell the sides apart by. The piece in front of the sheet, the way its faces face, keeps the part's name: for a face, out of its part.
- **Scale** is the same in every direction, about a point, from 1e-6 to 1e6. A scaled face keeps its kind of surface, and its name. One that would shrink an edge below 1e-6 mm, or take the part past 10 km, is refused.
- **Stretch** (2026-11-22) goes along one direction, by 1e-6 to 1e6. It's an affine map, which takes any rational spline or patch exactly to the one with its control points moved, so planes, lines, splines, extruded curves and free-form faces stay exact, and circles become ellipses. A cylinder, cone or turned curve along the stretch stays one; turned about any other axis, or a sphere or a torus, it becomes a rational patch covering the face's own range, mapped. Checked on a holed block along, across and at a slant to its hole, a ball, a ring, a cone and a can, a loft turned and moved, a vase from a spline, crossed rods whose meeting is traced, and a spline extruded: every point of every face, moved as the stretch moves it, is on its new surface to 1e-8 of the part's size, and the volume is k times. Each stretch checks its own volume that way too. Refused: a face moved by an offset or a shell, whose stretch isn't a surface moved by a distance; and a round face going all the way round an axis that isn't along the stretch, which this kernel's own faces never do but an imported one could. A patch made from a round face is slower to work with afterwards than the round face was.
- **Thin extrude** follows lines and arcs. A spline or an ellipse is refused, as one moved sideways isn't one, and so are walls thicker than an arc is round, corners so sharp the wall's outside would reach out more than 50 thicknesses, and segments too short for the wall between two corners.
- **Thin revolve, sweep and loft** make their walls as a thin extrude does, so the same refusals apply. A thin loft's wall is as thick as it says in each section's plane, and in between it's what the loft makes of the sections' walls: where the loft runs at a slant to its sections, as from a wide section to a narrow one, the wall is thinner than that measured square to it. A wall thickened square to the loft would be even, but its ends wouldn't be flat in the sections' planes, so a duct couldn't sit flat on a part. A rectangle lofted to a circle twists 45 degrees one way or the other, which fit equally well: the loft now takes the clockwise one, about the way it goes, which is what rounding happened to choose for the demos, and a hole twists as its outline does, where it used to be left to rounding, which twisted a thin loft's two sides opposite ways and was refused.
- **Rib** runs across from straight lines in its sketch's plane, or along the sketch's normal from lines and arcs. It has no draft, and an arc across its plane is refused. A rib whose slab runs past the parts without meeting them is refused rather than left sticking out, so a rib sketched well above a part, whose carried-on ends pass over the walls, is refused too: sketch it on the rim, as Onshape's examples do, or leave `extend` off.

## Text in sketches

Text in a constrained sketch (2026-11-23), placed and sized by two of the sketch's points, so constraints and dimensions drive
it: see [FILE_FORMAT.md](FILE_FORMAT.md#text). The font is read by a TrueType reader written here, `crates/sketch/src/font.rs`,
so no library is needed, and the built-in font is 220 characters of Noto Sans Regular in this crate's own compact form, 60 kB,
made by `crates/sketch/examples/make_font.rs`. Noto Sans is under the SIL Open Font License, with no reserved name, which
allows a part of it to go with this code, changed, under the same license: `crates/sketch/fonts/OFL.txt`.

A run of points off a TrueType curve is exactly a uniform quadratic B-spline, which is how each comes into the sketch, so a
letter's straight parts sweep planes and its curves spline extrusions, with nothing approximated. **Checked:** every
character's regions have the area worked out straight from the font's points, by the polygon through those on the curve and
two thirds of each parabola's triangle, to 1e-7. Three characters' contours overlap, Å, Ç and ç, where an accent is laid over
its letter: TrueType fills where contours wind round a point at all, and the sketch's regions would leave the overlap out or
split the letter in regions that touch, which can't be swept as one. Those are filled by TrueType's rule, worked out on the
glyph's own arrangement, and held to a raster of the font's contours to 0.4%. Text raised from a plane and cut into a plate
comes out at the regions' area times its depth to 1e-8, and so does text sized by a dimension. The demo has a name plate.

- **Å's ring is lowered 8 font units** in the built-in font. In Noto Sans it sits on the A's flat top, touching it at one
  point, and two parts of a region meeting at a point can't be a solid's corner here. Lowered, it overlaps the A, as Ç's
  cedilla overlaps its C, and the two are one region, joined by a neck about 0.6 mm wide in text 8 mm high.
- **Not read:** kerning, so pairs such as AV are set at their plain advances; ligatures; OpenType fonts with PostScript
  outlines (`.otf` with a CFF table); hinting, which a solid doesn't want; and composite glyphs placed by matching points,
  which are rare.
- **Letters that reach into each other are one outline,** as `fT` in the built-in font, whose bars cross, or `AA` in italics. Every pair
  of letters, digits and a few signs was tried in all four fonts, and each that touches raised.
- **One family of fonts,** Noto Sans, with its bold, italic and bold italic, 60 kB each. There's no way yet to give a document a font
  of its own, though the reader reads any TrueType font a program hands it. No alignment but from the left, and a line's spacing is the font's.
- **Not in the font:** arrows, `√`, `∞`, `≈`, `≠`, `≤`, `≥`, `∅` and `⌀`, which Noto Sans keeps in its symbol and maths
  fonts. `⌀` is set as `Ø`, which drawings often use for it.
- **Slow on lots of text.** Each curve of a letter is a spline extrusion, so a few words make some hundreds of faces of
  those. "CoreShape 2026" raised and cut into a plate both take about a second natively. **Offsetting or shelling a part
  with text on it takes many minutes**, more than ten for the demo's name plate, and the demo tests leave that one out.
  It's the offset's way of trying faces apart one by one when they don't all move cleanly, which a face of every letter's
  curve makes long.

## Holes

The hole feature (2026-11-22): simple, counterbored, countersunk and tapped holes, blind with a drill point or a flat bottom,
through everything, or through the first wall, at a sketch's points or at points on any plane, sizes M1.6 to M36 from tables:
see [FILE_FORMAT.md](FILE_FORMAT.md#holes). Each volume in its tests is worked out by hand, or against plain extrudes,
cylinders and cones cutting the same, on a round bar, into a loft's free-form wall, and into faces at 30, 60 and 75 degrees.
The motor mount among the real parts was made again with one hole feature in place of a sketch, a cut, a cone and two
patterns, and comes out the same to 1e-11. A clamp block with a counterbored cross bolt up to its slot, tapped on through the
far side, and tapped mounting holes, matches its formula and OpenCASCADE. An angled sensor mount, with a counterbore down into
a 52 degree ramp and one reaching under the foot of a rib with a 3 degree draft, matches its formula to 4e-11; OpenCASCADE
reads it as valid and makes its volume 2.8e-8 more, where the counterbore's wall meets the ramp in an ellipse, which is
written exactly, so that's OpenCASCADE's integration.

**The tables, and where each was read** (2026-11-22):

- **Clearance holes:** ISO 273:1979's table, every size, from IS 1821:1987, the Indian standard identical with it
  ([law.resource.org](https://law.resource.org/pub/in/bis/S01/is.1821.1987.pdf)). All 16 sizes matched what was there.
- **Pitches and tap drills:** ISO 2306:1972's tables 1, 2 and 7, from the standard's sample pages
  ([iTeh](https://cdn.standards.iteh.ai/samples/7135/5bef5f85e78040d6b848307ffd62d83f/ISO-2306-1972.pdf)). The coarse ones
  matched. Fine pitches were drilled at the major diameter less the pitch, which is what ISO 2306 gives for most, but it
  rounds six to a drill that's made: M10×1.25 is 8.8, not 8.75, and M6×0.75 5.2, not 5.25. Its drills for every pitch of
  each size are in the table now.
- **Counterbores:** DIN 974-1:2008's table 1, series 1, from a reproduction in Beuth's *Tabellenbuch Schrauben, Muttern und
  Zubehör* ([preview](https://api.pageplace.de/preview/DT0400.9783410231622_A34075842/preview-9783410231622_A34075842.pdf)).
  All 16 matched. DIN 974-1 sets no depth: it recommends the head's height and an allowance, and leaves it to the designer.
  The counterbore was exactly as deep as the head is high before; now it adds the allowance, as a table of depths for
  M3 to M36 gives them ([neue-physik.de](https://www.neue-physik.de/353.9_Senkungen.php)): 0.4 from M3 to M6, 0.6 from M8 to
  M20, 0.8 at M24, 1 at M36. A forum thread quoting the 2008 edition gives M5's 0.4 too
  ([cad.de](https://ww3.cad.de/foren/ubb/Forum200/HTML/000551.shtml)). Two are assumed: 0.4 below M3, which no source I found
  gives, and 1 at M30, where that table prints 34, which fits nothing else in it. ISO 4762's head height is the size, as
  [Strobel](https://strobel-industry.de/wissen/senkung-fase-rechner) lists from M3 to M20.
- **Countersinks:** these were wrong. They were at an ISO 10642 head's theoretical diameter, 13.44 for M6, which a table of
  ISO 10642 heads confirms ([Westfield](https://westfieldfasteners.co.uk/Standards/ScrewBolt-SHCsk-M.html)). But the
  countersink made for that head is DIN 74:2003's form F, a little wider, 13.71 for M6, from the same Beuth reproduction, and
  Strobel's rounded figures agree. They're form F's now, M3 to M20 with M14 added, so a head sits just under the face.

**Inch and pipe thread tables, and where each was read** (2026-12-23):

- **Tap drills for UNC, UNF, G and Rp:** ISO 2306:1972's tables 3 to 6, from IS 10952:1984, the Indian standard identical with it
  ([law.resource.org](https://law.resource.org/pub/in/bis/S01/is.10952.1984.pdf)). Engineering Toolbox's UNF list is the same; its
  [UNC one](https://www.engineeringtoolbox.com/) gives other drills for the larger sizes, 5.35 for 1/4-20 where the standard has 5.1, and its G list differs by
  0.25 at 1 1/4 and 1 1/2 and 0.1 at 1 3/4. The standard's are used. Its table 6 is for ISO/R 7's threads without saying which, and its
  limits are the parallel Rp's.
- **Major diameters of G and Rp:** Engineering Toolbox and [gewinde-normen.de](https://www.gewinde-normen.de/), which agree. Of the
  inch screws: [mechanicalc.com](https://mechanicalc.com/reference/fastener-size-tables) and
  [webmachinist.net](https://webmachinist.net/screwscalculators.html), and #12 from Engineering Toolbox alone.
- **Inch clearance holes:** mechanicalc.com's table, "adapted from ASME B18.2.8". Only 1/4 was checked against a second source, a
  forum thread quoting the standard. The standard itself wasn't read.
- **Inch counterbores:** webmachinist.net's table for B18.3 socket heads; two others, mechcodex.com and openspindle.com, agree for
  the sizes they list. The head's height is the size in both. I found no standard allowance to add to it, so none is.
- **Inch countersinks:** B18.3's table 2A, the largest theoretical sharp diameter of the head, from
  [fasten.it](https://www.fasten.it/en/norms/norm/asme_b18.3_table_2a). openspindle.com agrees from #4 to 1/2. The rest is from one source.
- **NPT:** threads, pipe diameters and drills from Engineering Toolbox, threadspec.org, baetrocnc and mechcodex.com, which agree on the
  drills up to 2, but that baetrocnc has 11/32 for 1/8; for 2 1/2 to 4 the first three agree, and mechcodex gives drills for reaming. They
  are for tapping without a reamer. ASME B1.20.1 itself wasn't read, and threadspec.org gives another column of smaller drills as its own.
- **Left out, for want of a source or of sources that agree:** clearance holes for #1, #3, #12, 9/16 and above 1 1/2; counterbores for
  #0, #1, #12, 9/16 and above 1; countersinks for #12, 9/16 and above 1 1/2; NPT 1/16, for which one source says .246 and
  another 1/4; the taper Rc thread, whose drills no source I could read gives; UNEF, NPTF and 8UN.

**Spot faces, counterdrills, holes up to something and on a cylinder's face** (2026-12-23) are held against formulas, or slices
added up where they meet a curve. What's weak: a spot face finds how deep to go from the same rays as below, so a dip narrower than
the space between them isn't cleaned up; and a hole up to a surface that cuts across its counterbore's or countersink's own width,
though not its bore's, is refused, where a real cutter would do it. The hole's end follows one surface, as an extrude's does.

A countersink on a shaft's side was refused, with an internal error about two edges: its rim touches the shaft along the way the shaft is straight. Its cone now carries on a fiftieth past the rim where there's nothing behind it to cut, which takes nothing more.
`fuzz_holes` drills holes of every kind into blocks, wedges, shafts and tubes and holds up to 500 points of each against what its
dimensions say it takes: of 3,000, 2,838 were made
and none was wrong. Of the rest, 148 were spot faces on a face already flat, 12 ended across their own tops or short of their
bottoms, and two are refusals that shouldn't be, both with an internal error about a cone: one's edge crosses itself in the mesh, and
at the other's two edges claim the same way on. A tube with five of these features matches its formulas to 2e-9 where I worked
them out; OpenCASCADE reads it as valid and makes the volume 1.2e-6 more, off the same formulas by 1e-4 of what a hole takes.

**What changed on 2026-11-22, and what's still weak:**

- **Where a hole starts.** It starts where its axis meets the part. Its top used to carry on back by its top radius, which on a
  face steeper than 45 degrees wasn't far enough: a counterbore into a 60 degree face left a sliver of 31 mm³ inside its
  edge. And a wall beside a counterbore on a flat face was cut, 43 mm³ of it, up to the top radius above the face. Now rays
  along the axis in 6 rings of 24 out to the top's radius find the face it goes in through, and the top carries on back as far
  as that face stands proud, and a fiftieth more, as a ray between those cast could find it a little higher. A flat face square
  to the hole needs nothing carried back. Going out from the axis, a face that rises steeper than 80 degrees, or that a ray
  meets rising steeper than that, is something standing over the hole, and it and all beyond it on that side are left alone:
  a wall, or a rib or a pocket's side with a draft. Both old failing cases are tests, and fail with the old rule put back, and
  so is a counterbore wider than the floor of a pocket with a 5 degree draft, which a first try at the new rule cut 182 mm³
  too much from: beyond a ray at the wall's foot it had skipped, it took the next ray's rise of 10 over two rings' width for a
  79.6 degree face. Of 42 hole bugs put back on purpose, 41 are caught. The one that isn't stops going out at a steep face
  falling away, as well as at one rising; I know of no case where that matters.
  What's left: a counterbore that runs under a wall undercuts it, as nothing over the face is cut; a real counterbore cutter
  coming from above would cut the wall away. A face over the hole at 80 degrees or less, such as a fillet's lower part or a
  60 degree rib, counts as the face it goes in through, and is cut as high as it rises within the top, and anything standing
  over that within the top is cut to that height. A countersink carries on back as a cylinder at its widest, as a counterbore
  does; a real countersink cutter on a slanted face would cut a wider cone there.
- **A thread isn't modelled,** as in Onshape: a tapped hole is drilled at the tap drill, and its thread is in the outcome's
  `holes` and MCP's `holes_list`, for an app to draw as a cosmetic thread. [Drawings](#drawings) draw it; the 3D view doesn't. A blind tapped hole is
  threaded to its bottom by default, which a tap can't do: give the thread a depth.
- **The list of holes** has every copy of one, where it is. A scaled body's holes leave it, as an M6 hole at twice the size
  isn't one. A hole through two parts, of which one has moved, is in it twice, with one name.
- **Through the first wall** is found by 49 rays, down the middle and in two rings of 24 round it, so a wall that ends between
  them is missed: a hole whose edge just clips a step can stop short of it there. It was 13 rays. Parts that touch count as one
  wall. A hole half over a step, whose edge meets the wall below before its middle leaves the wall above, is refused.
- **A blind hole deeper than the part** goes through it, as asked, and now the feature notes it. One from a sketch inside a
  part that stops short of every face, which would leave a sealed hollow, is refused.
- **Callouts are as made.** A later feature that moves the part, or fills the hole, doesn't change what `holes` says.
- **Not built:** holes placed by position on a face that's round but not a cylinder, and callouts in inches.

## Gears

- **What there is:** spur and helical gears, outside and in a ring. There's no rack, bevel gear, worm or double helical gear
  (two gears of opposite hands, one on the other, make that), no tip relief, crowning or chamfers, and no strength calculation.
- **Flanks and feet are fitted,** within 5e-8 mm of the true curves, and a helical gear's faces within 5e-8 mm more. The tests hold
  flanks to the definition of an involute at 201 places along each.
- **The feet** of outside teeth are a rack's, not those of a gear shaper's cutter, which differ a little. A ring's are arcs. A
  ring's own undercut by its cutter isn't modelled, and nothing checks whether a planet can be put in from the side.
- **Two gears aren't checked against each other** when they're made: `interference_check` finds what overlaps. `center_distance` from
  `gears_list` leaves only the backlashes between the flanks. With shifts that add up to more than 0, tips come nearer the other
  gear's floors than usual, as nothing shortens the teeth for that: give a smaller `addendum`.
- **A ring that meshes with a gear of other than the default sizes,** a longer `addendum` or a sharper rack, can touch its feet
  with its default addendum.

## Sheet metal

Onshape's sheet metal, but for forming tools: a part from a sketch's one region (a plate) or one chain of lines and arcs
(walls with a bend at each corner), flanges on edges, hems of four kinds, tabs, bends along a line, open and closed corners, defaults the part
sets for what comes after, rips, joins, parts turned into sheet metal by their faces, and flat patterns. Each part is made by extruding outlines, so its Booleans only put
pieces together face to face.

Checked against hand formulas, and each laid flat. Stage 1: an L both ways round, a flange with each alignment both
ways, a tray of four flanges, and a hole through a wall coming out in the flat. Stage 2: each kind of hem, one flipped,
two meeting at a corner; a tray with its corners closed, at two gaps, and one of flanges at 120 degrees; tabs beside
and overlapping a plate from either face, and on a flange's wall; a bend along a line each way it can go, carrying a
flange with it, whose flat has to be the one it started from; and a bend and a tab following their sketches. Of 14 bugs
put in on purpose in stage 1, 13 were caught, and the one missed showed code that did nothing, which is gone. Of 20 in
stage 2, all were caught, two of them only once a test moved a bend's line and a tab's sketch on their own.

Since then: every choice, corners at 60 and 120 degrees, flats' DXF read back, blocks and shelled boxes turned into sheet
metal with walls at any angle, rips and joins, by hand formulas. Of 56 bugs put in on purpose, 52
are caught, 13 of them only once a test was added or sharpened for them. Of the other four, one showed code that did
nothing, which is gone, and three take out guards that nothing tested gets as far as: a second check for a sheet closing on
itself behind the first, one on which faces are a bend's, and one on which wall a flat starts from.

`cargo run --release -p coreshape-document --example fuzz_sheet_metal` makes random plates of any shape with flanges, hems,
spans, reliefs, corners and later features, and blocks turned into sheet metal. Each has to be sound, the same volume
however it's turned, and laid flat its own volume and what its bends add, or be refused with a reason. OpenCASCADE reads five
of the parts, and their flats, as sound solids of the same volume and area.

- **Every flange and hem is checked for running into the part,** by volume: what it adds has to all be new. So is the
  side that moves in a bend along a line. One that does is refused, saying where. Since 2026-12-23 one that only lies
  against the part is refused too, by area: one with its end against the side of an earlier bend used to be run together
  with it without a word. A `span` keeps it clear.
- **Where a plate goes on past the end of a flange's edge,** as on one side of a hexagon, between rounded corners, or at a
  corner turning in, it used to be left standing against the end of the bend, as one solid with it. Since 2026-12-23 it's
  cut back there by a relief, so such a part comes out a little lighter than it did.
- **Every flat pattern is checked by volume:** laid flat, a part has to come to its own volume plus what the bends'
  neutral lines add, width times thickness squared times angle times (k - 1/2). Anything not square through the sheet,
  or not reached across bends from the face it starts from, fails that and is refused. And by the area of its sides: two
  parts of the sheet that would lie against each other in the flat are refused, rather than run into one outline.
- **Corners.** Folds that meet at a corner leave it open: each stops short by as far as the other reaches back over the
  wall, which for a flange of 90 degrees or less is as far as the wall is cut back for it, leaving a square cut out of the
  corner, and for a hem or a flange leaning back over the wall is that and the minimal gap, so that they don't touch. At a
  corner sharper than square they stop where those lines cross: flanges there used to run into each other, and were refused.
  A closed corner is built for flanges of 90 degrees on edges meeting square at an outside corner, with a gap more than 0
  and less than the bend radius; others are refused, saying which. Its bends still leave a square hole. Which flange runs
  over the other follows one rule, going round anticlockwise, unless the corner says.
- **Corner reliefs** are holes centred where the bends would start to meet, and the bends stop short by as far as the hole
  reaches, straight across: Onshape's round one is also cut into the bends' ends, which here would be a cut that isn't
  square through the sheet. A square one needs a square corner. Reliefs scaled by a factor aren't built, only sized ones.
- **A fold beside an earlier feature's** makes the corner the two would have made in one feature, which is how it's tested,
  corner by corner, over ten kinds of fold. The earlier one has to be plain where it gives way: a bend and a flat wall with
  nothing on it or cut into it there. Along the side of a flange that ends flush with its plate, there's no corner to
  make without cutting the plate, so it's refused, and needs a `span`.
- **A tear** is a slit as wide as the minimal gap, not one of no width: two walls touching along a face can't be one solid.
- **Hems never touch their wall:** a straight hem keeps its gap, and a teardrop or a roll that would come back down onto
  the wall is refused. A straight hem with a gap of 0 is folded shut, and lies on its wall as one solid with it. A flat
  pattern can't see the wall under one, so it's laid out from the wall's other side, and a wall with one on each side is
  refused. The kernel makes an arc of more than half a turn as two faces, which the flat pattern takes together as one
  bend.
- **A tab is drawn in a wall's plane** and joins flat wall only: one over a bend is refused. Its relief beside a bend's end
  goes all the way out along the tab, as in the flat the flange lies beside it.
- **An arc in a chain** has to go smoothly into the lines or arcs beside it. A corner between a line and an arc is refused.
- **A bend along a line** takes one straight line, right across a flat wall, with nothing cut into or standing on the
  strip that becomes the bend. A line crossing a hole or a flange's bend is refused, as is one that stops short, and
  one of 180 degrees.
- **Turning a part into sheet metal** keeps flat faces, and round ones that go smoothly into them. A round one has to be a
  whole strip, with nothing cut into it, and edges between kept faces have to be straight. Walls are square through the
  sheet, so at a corner sharper than 90 degrees the one that runs over sticks out past the other's face, by the thickness
  over the tangent of the angle. A bend rounds its edge off inside the part, where the part had a sharp one. Walls either
  side of a corner that turns in lie over each other laid flat, which the flat pattern refuses.
- **A join** needs parallel edges, one from each wall, and a wall that has to be cut back can't be wider than the one it's
  joined to. Walls that end the same way, side by side, aren't joined. The part's sizes are those of whichever part's feature
  comes first.
- **A rip** is along straight lines in one flat wall. Edges are ripped by turning a part into sheet metal: a bend that's
  there already isn't turned into a rip.
- **Not built yet:** forming tools.
- **A cut across a bend, or into it,** is laid flat exactly if it's square through the sheet: its sides square to the
  bend's axis, or on planes through it, such as a slot across it cut from the side. Any other, such as a round hole drilled
  through a bend, is a different shape on the sheet's two sides, so no one outline is right, and it's refused.
- **A flat pattern refuses** a rounded edge where a bend would be, a sheet that closes on itself, which needs a rip, and a face going on smoothly from a wall that's neither flat nor a bend.
- **Up and down** in a flat are seen from the side it's unfolded from: a bend is up when what's beyond it rises toward the
  sheet's other side.

## Sweeps

A sweep goes along steps, a sketch's curves or a part's edges, of any kind and with corners: see [FILE_FORMAT.md](FILE_FORMAT.md#features). Volumes are held against Pappus, a profile's area times how far its centroid goes, or an integral worked out in the test: `crates/kernel/tests/sweep_path.rs` and `sweep_turning.rs`, `crates/document/tests/sweep_paths.rs` and `sweep_shapes.rs`.

- **What's exact.** A smooth path of lines and arcs square to the profile is made of extrusions and revolutions, as before. Beside anything else, a line's sides are still planes, cylinders and extruded splines and an arc's cylinders, cones, spheres and tori. A profile drawn at a slant, or one that keeps its orientation, gives rational patches that are exact too, along ellipses and splines as well for the second. A flat side is a plane, whatever its edges.
- **What's fitted.** Along a spline or an ellipse, and with a twist, a guide or a face to keep to, a side is a quintic patch within 1e-7 of the true sweep, measured as it's made at 7 places between each two that match exactly. Faces side by side share their control points, so nothing opens between them. The curve where a corner's sides meet beside a curved piece is a spline within 1e-8 of both.
- **The profile doesn't spin.** It's carried by a frame that never turns about the path, which has no flips where a path straightens or bends the other way. **Round a closed path that isn't flat** that frame comes back turned by some angle, which is taken out evenly by length, on top of any twist. One with corners that isn't flat can't be, as a twisted profile's sides don't match across a corner, so it's refused, saying by how much it would miss.
- **An edge where two surfaces meet,** held as samples, is swept along as a quintic through up to 385 points of it, checked to be within 1e-7 of it in between. One that can't be followed that closely is refused.
- **Turns up to 1e-4 radians beside a spline count as smooth** (1e-6 between lines and arcs), and the profile then leans by that much from there on. Round a ring the last fitted piece takes it out.
- **Corners.** A mitre beside a curved piece needs the path to stay in the corner's own plane as far as the mitre reaches. Arcs run on round past the corner and splines by their own last piece. A corner can't be rounded off instead, as Onshape also offers, and neither a twist, a guide nor a face to keep to goes round one, except a flat face.
- **Folds and crossings.** A bend that reaches the profile is refused, going by the outline's points at 8 places in each fitted piece. Whether a sweep runs into itself is found by carrying up to about 50 points of the outline along in steps of a quarter of the profile's width, or a 4000th of the path if that's longer, and seeing whether any passes through the section somewhere else, so a graze between those could get through. **Smooth lines and arcs square to the profile still don't look:** each step is built and joined by a Boolean, so a path that runs into itself gives the union.
- **A guide** has to be smooth, start on the profile's outline and go forward with the path. There's one at most, and it scales the profile evenly both ways. A profile drawn at a slant can't follow one.
- **Against OpenCASCADE** (`scripts/check_step_sweeps.sh`): ten sweeps written as STEP are read there as one valid solid each, with the volume they have here. Where its own integral on a fitted or slanted face is off, by up to 2e-3, its fine mesh agrees with ours to 5e-5. Four it also swept itself: a rectangle round corners and one that keeps its orientation along a spline agree to rounding, a circle round corners to 7e-11, and a tube along a spline to 4e-7.
- **Fuzz** (`--example fuzz_sweeps`), on random paths of every kind with round, square and spline outlines, some with holes, against Pappus, and beside curved corners by two halves of a profile adding up to the whole. Some are then cut by a random box, and the parts have to add up. Of 2,000 seeds, 1,972 were right, 28 refused and 0 wrong. Of the refusals, 24 keep their orientation along a path that turns back through the profile's plane, one runs into itself, and in three the Boolean with the box couldn't close the result.

## Many tools at once

Tools go in together if their bounding boxes don't touch, and are joined first if they do, one by one. So heavily overlapping tools
are no faster than before. 400 holes: 0.44 s at once, 7.9 s one by one, and 19.7 s in OpenCASCADE one by one. 1600 holes: 5.3 s at once. The one-by-one figures are from before the later speed work.

## Documents

- **Several changes at once,** by `document_edit`: `crates/mcp/tests/document_edit.rs` holds random series against the same tools one after another, for the document, ids, names and bodies to the bit, and refused ones against never having been made. What it doesn't do:
  - It changes one Part Studio. Tabs, assemblies and drawings have tools of their own, which can't be steps.
  - A refused step inside a series uses up no id. Alone, a `feature_add` that's refused over the `bodies` it names does.
  - Which step made a feature fail is where it starts to fail with those same words, making the steps one at a time. Where two steps only fail together, that's the later one.
  - For as long as it runs it holds what was built before as well as what's built now.
- **Going back and forth between states:** a step that took 100 ms or more keeps the last two results it had besides the one it has
  now, as long as all of those in one Part Studio take no more than about 200 MB, or what `set_earlier_limit` says, so undoing a change or trying a dimension both ways builds only quick
  steps again. The same goes for opening the document again in the other state. What was put away longest ago goes first. On a part of
  147 features a change near its start took 91 s, and then 0.1 to 0.2 s each way. A quick step keeps one result, and so do sketches,
  imports, and every step where no clock is set: see [MCP.md](MCP.md#keeping-whats-built-between-sessions).
- **Saved steps, measured** on 2026-12-26 on a part of 147 features, one thread on a busy desktop computer, natively. 41 of its
  steps took over 200 ms, 107 of its 109 s. Their bytes are 35 MB together, 33 KB to 1.9 MB each, as each holds the whole of the bodies
  it changed. Writing one takes up to 0.9 s, most of it checking the bodies, and all of them 13 s. With them the rebuild takes 0.4 s
  if the quick steps are saved too. `document_open` with only those 41 takes 7.3 s in place of 125 s, nearly all of it the quick steps
  and measuring the part for the summary, which isn't saved. `cargo run --release -p coreshape-document --example saved_steps --
  document.json --each` gives this for any document, and compares what comes out to the last bit.
- **The same in WebAssembly,** in Node 22 on the same busy computer, on 2026-12-26, with `set_clock` set. The memory is what the engine
  has grown to, as it never shrinks:

  | | Time | Memory |
  |---|---|---|
  | `document_open` without offers | 113 to 139 s | 598 MB |
  | with the 48 steps over 200 ms on offer, 35.5 MB | 9.7 s | 110 MB |
  | with all 94 on offer, 36 MB | 8.5 s | 104 MB |
  | a change near the start, opened without offers | about 130 s | 1,180 MB |
  | the same, opened with offers | about 120 to 130 s | 690 to 700 MB |
  | `saved_step`, one | 0.2 to 0.3 s in the middle, 0.8 to 1.8 s for the largest | |
  | all 94, in the engine that built them | 15 s | from 598 to 707 MB |

  Most of what a built step takes is what its fitted surfaces worked out while it was built, which stays with them: 582 MB are in use
  after building everything, and 97 MB with the same results from bytes. That's why going back after that change took 4 to 6 s, most of it
  measuring the part, if the document was opened with offers, but 91 s if it was built: one state's results alone come to more than the
  200 MB for earlier ones. With `set_earlier_limit(600000000)` it took 4 s then too, and the memory came to the same 1,180 MB, as
  a rebuild holds both states for a while anyway.
- **Breaking off, measured** on 2026-12-27: on a part of 148 features the answer came 0.5 ms after the flag was set in the middle case
  and 22 ms at worst, and on a STEP file of 114 MB within 0.2 s. Looking at the flag costs nothing that could be measured. On a
  plate with 2,400 holes cut at once it was 41 ms at worst.
- **After a break, the text of a sketch that isn't built** can differ in one place: projected entities of a sketch behind a failure, or a
  suppressed one, are saved where the last rebuild that got to them put them, and a broken off one may not have got there.
- **Saved answers, measured** on 2026-12-27 on a part of 148 features, natively on one thread: with its steps from bytes, the first edit
  of an early feature takes about half the time if the answers are offered too, 8 s in place of 17 s for one of them, and 12 to 15 s
  in place of 24 to 27 s for those near the very start. In the last third of the features it makes no difference. The bytes are 5.6 MB,
  2.7 MB with gzip, and take 12 ms to write and 27 ms to read. With at most 4 MB it's as quick, and with 1 MB hardly quicker than
  without any. This hasn't been measured in WebAssembly.
- **A saved step from another computer** is taken if the build and the kind of processor are the same. A native program takes its sines
  from the system it runs on, so two computers can differ in the last bit there. WebAssembly brings its own.
- **A face name is stable but not unique.** No feature renames a face, but a name means every face that has it:
  a pattern or mirror copy has the same name as its original, even in a different plane; all the faces of one fillet or chamfer
  feature share a name; a whole circle's wall is two faces under one name; and a later cut leaves pieces under one name. Offset
  and draft keep one face per name, and a shell's inner walls are `f3:side.N` after the face they follow. A name disappears when its face does.
  [FILE_FORMAT.md](FILE_FORMAT.md) has the table and `crates/document/tests/face_names.rs` holds it to that.
- **A face key tells them apart,** such as `f2:end@f5.1`, `f3:side.1[f2:end|f2:side.0]` or `f2:end{f6:side.1}`: see [FILE_FORMAT.md](FILE_FORMAT.md#face-keys).
- **How well picks follow, measured** on 2026-11-20. Every reference in the 58 real parts was rewritten into what an app saves when each face,
  edge and corner is clicked, and each dimension, counts aside, moved a quarter either way in steps of 2.5%. Each pick was followed by
  continuity, as the face or edge nearest where it was, and a step that seemed to lose one was taken again in smaller steps.
  `cargo run --release -p coreshape-document --example follow_picks -- '' 10 0.25` makes the table, and
  `crates/mcp/tests/real_parts_picks.rs` holds it to that.

  | | Moved to something else | Left out | Refused, saying why | Continuity couldn't tell |
  |---|---|---|---|---|
  | Keys before 2026-11-20 | 34 | 420 | 158 | 760 |
  | Keys now | 0 | 0 | 1,063 | 306 |

  The moves were a round face's two halves swapping numbers, in the pin-fin sink and the flanged bushing. What was left out was edges whose
  face had gone, which a fillet or chamfer quietly did without: a sprocket's tooth tips running into one face as its seats moved in, a waffle
  plate's outer pockets breaking through its sides, a bushing's groove. Those are now the refusals, and say which pick went. The demos'
  sliders over their whole range moved or left out nothing either way, as their references are mostly names:
  `cargo run --release -p coreshape-wasm --example follow_demos`.
- **Where a pick can still go wrong without saying so.** Position is the last resort, `~1` and `"nth"`, for pieces or places nothing they
  touch tells apart, such as the two halves of a slot's wall that a bore cuts in two, or the two lines where a round rail sits on a plate.
  It goes wrong if a dimension moves them past each other along the coordinate that decides. A corner shared by the same faces more than
  once is the one nearest where it was, with no check that it's clearly nearest, so a large change can swap two that are alike. A sheet's
  open edge is picked by where it is, and refuses once it moves.
- **What the measurement leaves out.** Counts: a copy keeps its number, so a pick on a copy stays on it and one on a copy a smaller count
  leaves out is refused, which `picks_follow.rs` tests, as continuity can't follow a count. A plane, a sketch's face and a projection keep
  the names they're written with, which pick a whole face, and aren't rewritten as clicks. Assemblies weren't measured. And the parts are
  ones I modelled: other people's will find more.
- **A face merged across a mirror plane** answers only to the original's key.
- **`shell` and `draft` take plain names,** so they can't open or tilt the face of only one copy, and refuse a key rather than ignore part of it.
- Coordinates beyond 10 km are refused, because tolerances stop meaning anything there.
- A sketch can make at most 4000 regions, and a region can have at most 999 holes before names stop
  being unique. Constrained sketches name faces by entity, so they have no such limit.
- **A query goes by lengths and areas of halves.** `length`, `longest`, `shortest`, `largest` and `smallest` go by what `edges_list` and `faces_list` show,
  and those show a whole rim or a whole round face in two halves. So an M3 hole's rim, 10.68 round, is found by `{"length": 5.3407}`, and of a rim and a straight
  edge that's longer than half of it, `longest` is the straight one.
- **A query's `most` for faces goes by centers from facets.** For a face that isn't flat they're good to about a hundredth of its size, so round faces
  equally high can miss being a tie by more than 0.0001 mm. Flat faces square to the direction are exact. Each part is measured by itself, and `faces_list` without `body` measures them all together,
  where a round or free-form face's center and area can be slightly different.
- **A query in a drawing or another tool that has only a body** can't ask for a `hole` by size or a `body` by name, and is refused saying so.
- **A plane at a point of a curve** (`curve_point`) takes one edge as the kernel has it, so a query that finds a whole rim is refused there, as a pick of one is.
- **A step whose query places it** (an axis, a plane or a projected edge) looks it up again at every rebuild, even if nothing has changed, as it does its other references.

## Numerics

- Arithmetic is `f64` with a tolerance, not exact arithmetic. Geometry within a few tolerances of
  degenerate is where failures concentrate.
- The same input gives the same bits on one platform, in any process. Results may differ in the last
  bits between platforms, because math libraries differ.
- Traced curves are refined samples with at most 12 degrees of turn between them. STEP gets them as
  C1 cubic B-splines through those samples, which approximate the true curve between samples.
  OpenCASCADE's volume agrees with ours to about 1e-7 relative on these models, compared with
  1e-15 on purely analytic ones.
- Bodies inside a multi-step operation get lighter checks. Only the final result gets the mesh check.
- OpenCASCADE's shell check depends on face order for shells that touch themselves: rotating the face
  list of a body with a zero-thickness pinch flips "Unorientable shape". The STEP writer emits faces
  in depth-first connected order, which passed from all 12 start faces tried (breadth-first 10 of 12,
  random about half). This is an observed property of that checker, not a rule from the standard.

## Big parts and big files

**Checked on 2026-11-23,** on this desktop's 12 cores with other work keeping the load at 21 to 25, so wall times are
rough; before and after were run side by side under the same load.

**A part of 200 features and more.** `crates/mcp/examples/big_part.rs` models a plate the way a person would: a base, then
cells of a pocket, a boss with a tapped hole, a round on the boss and a chamfer round the pocket, then rounds on the base's
corners. 28 cells make 199 features and 514 faces: modelled feature by feature in 3 s, rebuilt from the base's thickness in
2.2 s, 0.013 s with nothing changed, and its display mesh in 0.03 s. That was already quick. 112 cells make 787 features and
2,026 faces, where the time grew with the square of the size:

| 787 features, 2,026 faces | Before | After |
|---|---|---|
| Modelled feature by feature, each with a rebuild | 110 to 122 s | 16 to 17 s |
| Full rebuild after the base's thickness changes | 47 to 50 s | 13 to 16 s |
| Rebuild with nothing changed | 0.27 s | 0.007 s |
| All of it, in CPU time | 209 to 216 s | 40 to 48 s |

What was slow, found by sampling stacks with gdb (perf isn't open to a user on this machine):

- **Every rebuild worked out the whole body's box** to check whether a hole's face name picked faces on one surface, though
  it picked one. That was nearly all of a rebuild with nothing changed, and so a floor under every edit.
- **Every edge's box sampled 33 points,** with a sine and cosine each for a circle, and every face's box made its edges'
  boxes again, whenever a body was indexed for a Boolean. Circles' and ellipses' boxes are now exact from where they turn,
  and each edge's box is made once for all its faces.
- **Faces on tori and spheres were bounded closely** for every face of the body each time, which takes a trace of their
  boundary in their chart and 81 points on them. Now each face has a quick box, its edges' and the whole torus's or sphere's,
  and is only bounded closely when that comes near what's being cut. The body's box comes out the same.
- **A hole's check for a hollow** worked out every shell's volume, where a body of one shell is one solid.
- **A Boolean looked for new vertices on edges** by trying every vertex of both bodies against every edge of both. Only
  where the bodies' boxes overlap can that find anything, so only there is it looked for.
- **Smaller ones:** boundary points for every face when merging faces back, where only a few pairs are tried and a plane's
  never need them; 16 chart points per edge for a winding check where a line on a plane needs one; a box round the whole
  body only for a tolerance's scale, now `Body::rough_aabb`, which is never smaller and quick.

**What's left:** every Boolean still checks the whole result: it's validated, its faces are merged where they can be, and
points are tried against both bodies. That's about 20 ms a feature at 2,000 faces, and a chamfer or round does two
Booleans. Making Booleans work only where the bodies meet would change that, and is a bigger piece of work.

**Many cores.** `coreshape::par` shares independent pieces of work among the cores, with the standard library's threads and
nothing more. In WebAssembly there are no threads and it does them one after another. Work inside work already shared out
isn't shared again. `COSHAPE_THREADS` caps the threads, and 1 turns it off. It's used for: each distinct solid of a STEP
file, built biggest first; a body's mass properties, face by face, with each traced edge's points worked out once, when the
body has free-form faces or traced edges, or 256 faces or more; a mesh, face by face, with 32 faces or more; and the MCP
summary measuring the bodies it hasn't measured yet. The answers are the same to the last bit with one thread or twelve:
the rover's joint below gives 109383.92009300229 both ways, and the same 141,194 triangles.

**The rover,** 114 MB, 2,218 uses of 711 parts, 273 distinct shapes, through the tools as SchmiShape brings it in:

| | Before | After |
|---|---|---|
| Adding the feature | 113 to 142 s | 44 s |
| Of that: reading the file | 2.5 s | 2.5 s |
| Building the solids | about 40 s | 13 s |
| Measuring every shape for the summary | about 96 s | 26 s |
| A display mesh of all 2,218 as one body | 125 s | 46 s |
| One joint's exact volume | 27 s | 5.9 s |
| One joint's mesh | 6.5 s | 2.0 s |

The solids are held up by the two joints, which take 11 to 12 s each to build, as one solid is built on one core. 73% of
that is finding the nearest point of a free-form surface, with the certainty that search is built for. Searching its leaves
nearest first was tried and made no difference worth having, so it was taken out again.

**Following along edges, since 2026-12-04.** SchmiShape runs all of this on one thread, as WebAssembly, and took 2½ to 3½
minutes over the rover. Most of it was still full searches for the nearest point of a free-form surface, for points one after
another along an edge. Each is now found from the one before, in a few Newton steps, with the search left for wherever that
doesn't land on the surface: in reading a file, in volumes and in meshes. And which way a traced edge is going, which took four
searches more at each point, comes from the points themselves. On one core of this desktop, with other work running:

| | Before | After |
|---|---|---|
| Adding the rover, summary and all | 117 s | 48 s |
| Reading it, kernel only | 38 s | 18 s |
| Every shape's volume | 58 s | 20 s |
| Every shape's mesh | 16 s | 6 s |
| Most memory used | 3.5 GB | 3.4 GB |

All 2,218 solids come in with the same faces and the same verdict as before, and their volumes agree to 1.1e-10. It hasn't been
timed in a browser. **Memory is as it was,** and so is opening the page again, which translates the whole file again: the
translated solids would have to be kept by the app for that to be quicker.

**Numbers that moved.** As circles' boxes are exact now, a body's box is a little smaller where curved edges set it. A mesh
made `for_size` its box is then a little finer, as the rover's joint went from 137,616 triangles to 141,194, and the point
volume integrals are taken about moves, as the joint's volume went from 109383.92010227745 to 109383.92009300229, 8.5e-11
apart, well inside its estimated error. Every test passes as before, and every fuzz count is the same but the blend fuzz's,
which sizes each fillet or chamfer by its body's box: with the boxes a little smaller its 200 cases changed a little, and
53 blended and 91 were refused, where 54 and 90 were before, with none wrong either time. Run side by side under the same
load, the Boolean fuzz takes the same time as before, 37 s for 2000 cases of each kind: the fuzz times in the checks went
up with how busy the machine was that night. Programs that run threads of their own, as the fuzzers do, turn the
kernel's off with `coreshape::par::set_threads(1)`, and however many share work out at once, there are never more helper
threads than cores.

**Opening it again, and undoing, since 2026-12-10.** SchmiShape opens the whole document again after a crash, Stop or a
reload, and for undo once it has let go of an engine it kept aside, and every open built everything again. A rebuild where
nothing had changed took most of a second too, as its key copied the 110 MB text and wrote it all out to hash it, and the
2,218 bodies were put side by side again. Now an open keeps what the open document built for every feature the new one has
with the same id and the same inputs, and lets go of the rest before it builds anything; a deleted feature's result is kept,
for the last eight, for putting it back under its id with `feature_add`; a file's text is shared and hashed once, and keeps
its SHA-256; and the bodies are put side by side only when they've changed. Through the tools, natively on three cores of
this desktop, `crates/mcp/examples/reopen_timing.rs`:

| The rover in a document | Before | After |
|---|---|---|
| A rebuild with nothing changed | 0.30 s | 0.03 s |
| `planes_list`, `holes_list` | 0.3 s each | under 0.01 s |
| `document_show`, big texts left out | 0.5 s each time | 0.6 s the first time, then under 0.01 s |
| `document_open` of the same document | 23 s, and 5.4 GB at most | 0.5 s, and no more memory |
| Deleting the import and putting it back under its id | 23 s, under a new id | 0.2 s |
| `document_open` of it after `document_new` | 22 s, 5.7 GB at most | built again, 3.2 GB at most |

As SchmiShape runs it, its engine as WebAssembly in Node, the one before and this one side by side on the same cores at the
same time, `scripts/time_schmishape_engine.mjs`:

| The rover in SchmiShape's engine | Before | After |
|---|---|---|
| Adding it, summary and all | 118 s, 2.7 GB | 102 s, 2.4 GB |
| A rebuild with nothing changed | 0.5 s | 0.03 s |
| `planes_list`, `holes_list` | 0.4 s each | under 0.01 s |
| `document_open` of the same document | out of memory at 4 GB after 43 s | 1.6 s, 3.0 GB at most |
| Deleting the import and putting it back under its id | | 1.1 s, and the display mesh is kept |

What isn't kept: anything after `document_new`, a feature deleted more than eight deletes ago, and everything when the
WebAssembly instance is a new one, as after a crash, Stop or a reload. Those still build it all.

**The summary's bounds** came from a mesh of each shape at its finest, which was a third of measuring them. They come from
`reach_points` now, in half the time on the rover, 3.7 s against 7.0 s on one core: every edge's polyline and its extremes
along the axes, and meshes of only the faces that can bulge past their edges, four times coarser, followed from their
farthest points to the surface's top. Over the rover's 273 shapes their boxes are never short of the fine meshes' boxes,
and over its 2,218 placed copies, many turned, by at most 2.1e-4 of a part's size, inside the fine mesh's own 4e-4. Balls,
tori and circles are bounded exactly. The volumes are still most of measuring, 19 s of 29 s on one core.

**Fillets in WebAssembly, since 2026-12-26.** A 60 x 40 x 20 box with all 12 edges rounded at 3 mm took 63 ms at best on one thread
there and takes 27 ms, where OpenCASCADE takes about 9. A fitted fillet along the rib of a housing, whose document takes 6.5 s of
processor time to build and measure, takes 3.7 s. Every result is the same to the last bit. What was slow: a length, which the
standard library works out there with whole numbers for want of a fused multiply-add, a third of the time on the box; whether a
point is on a face, by adding up angles, now by counting crossings of the same polygon; and measuring a free-form face, which
worked out the surface's basis again at each point of a grid. **What's left** on the box is 50-odd small Booleans, each ball
corner taking six, with no one thing in them that stands out. Fewer Booleans would be the way on, which would move results in their
last digits. A build with WebAssembly's `simd128` takes another tenth off fitted fillets and nothing off the box.

## Slider speed

Measured in Chrome as WebAssembly on this desktop, for one step of a slider, in milliseconds. The two figures are the last and the first
slider, since the first usually affects more features. `python3 scripts/selftest_web.py` prints these.

| Model | Before | While dragging now | When a drag pauses now |
|---|---|---|---|
| Bracket | 22, 71 | 15, 32 | 16, 48 |
| Flange | 81, 119 | 29, 28 | 34, 50 |
| Rounded block | 178, 165 | 75, 68 | 121, 77 |
| Mounting plate | 188, 296 | 34, 100 | 59, 140 |
| Crossed cylinders | 73, 7 | 11, 4 | 23, 4 |
| Turned knob | 27, 31 | 3, 3 | 13, 12 |
| Ring sector | 88, 93 | 4, 6 | 31, 22 |
| Spline vase |  | 111, 94 | 168, 190 |
| Filleted tee |  | 93, 103 | 374, 513 |
| Free-form nozzle |  | 140, 117 | 426, 392 |
| Spline cam |  | 154, 121 | 676, 604 |
| Delete face |  | 7, 15 | 15, 15 |
| Helical spring |  | 120, 135 | 576, 456 |
| Shelled cup |  | 366, 413 | 992, 1009 |
| Threaded shaft |  | 516, 569 | 1301, 1520 |
| Crossing walls |  | 3, 5 | 5, 6 |

"Before" is before the speed work, and the rest were measured again on 2026-11-08 or, for the spline and free-form demos, on 2026-11-09. The spline and free-form demos came later, and they're the slowest: each distance on one of those surfaces costs a search. Most of the cam's pause is its mass properties.

**How many triangles the page sends,** as these demos stand at their default sizes:

| Model | For an STL | On screen | While dragging |
|---|---|---|---|
| Flange | 5,688 | 1,356 | 960 |
| Mounting plate | 11,610 | 3,028 | 1,188 |
| Turned knob | 5,504 | 2,018 | 654 |
| Ring sector | 8,796 | 2,712 | 948 |
| Spline vase | 9,336 | 3,912 | 972 |
| Free-form nozzle | 9,124 | 5,106 | 2,566 |
| Spline cam | 9,610 | 6,014 | 2,428 |
| Helical spring | 19,336 | 8,252 | 3,088 |
| Shelled cup | 8,124 | 6,428 | 2,808 |
| Threaded shaft | 2,548 | 2,148 | 1,836 |

While dragging, a slider gets a light mesh, where a circle has eight sides, and volume and area wait, shown dimmed. All of the
kernel's checks still run: skipping the slower ones was measured, and saved under 10%, so they stay on. About 140 ms after the slider stops,
the full mesh and the exact numbers follow. Saves and exports always use the finished result. What's shown isn't what's exported: the screen's mesh is within a thousandth of the part's size, which is under half a pixel on a phone, and an STL is within 4e-4 of it, which takes two to four times the triangles.

The kernel itself got two to four times faster on these models:

- **Choosing where to test a region** took about 40% of a rebuild. A quick search now settles most regions, and the old thorough search still runs
  if the quick points are too few or disagree, so it can't add a refusal. The same 258 fuzz cases are refused as before.
- **Blends** apply tools that don't touch together, as separate shells, instead of cutting a growing body again for each.

Free-form surfaces got a good deal faster for the helix demos, in ways that help every free-form part:

- **Most distances are to a point on the surface,** so a few Newton steps come first, and a patch only builds its search structures if something needs them. Rebuilding the spring went from 233 ms to 20 ms.
- **A ray's crossings with a free-form patch are solved for,** as two polynomials that vanish together, certified the same way the closest point is. A box with either one of one sign has no crossing, and one whose Jacobian is regular has one at most, for Newton to find. It used to follow the distance along the ray, which took a full search at each step. A test compares the two ways on random rays. Where a ray runs along the surface or through a pole, it says it can't tell, and a different ray is used.
- **A free-form face's own cell boxes rule things out** in point and edge tests, each chart position along an edge is only worked out once, and the closest point on a traced curve searches its stored cubic, solving onto the surfaces only at the end. With the above, that took cutting a thread from 2.6 s to 0.4 s natively.
- **A shell of free-form faces no longer integrates three times** to check a volume that the Boolean's own checks cover. That took the cup from 1.5 s to 0.3 s natively. A closed shell of analytic faces still checks it.
- **A long tube gets long triangles.** The mesher stretches a free-form face's chart by how much it bends each way, which took the spring's screen mesh from 21,532 triangles to 7,948. The boundaries don't change, so neighbours still match.

## Drawings

Projected views, sections, center marks and lines, dimensions, a border and a title block, written as SVG, PDF, DXF or
PNG by hand: see [FILE_FORMAT.md](FILE_FORMAT.md#drawings). Checked against where things have to be: a hole's hidden
lines exactly at its sides, a cylinder's outline exactly at its radius, a section's hatching over exactly its cut area,
and each format's structure.

- **What hides what is worked out on a mesh,** as fine as a twentieth of a millimetre on the sheet but no finer than a
  ten-thousandth of the part's size, and a point counts as hidden when a triangle is in front of it by more than twice that.
  A view drawn so large that this would show, as a detail can be, gets a mesh of its own, down to a hundred-thousandth.
  The edges themselves are exact. Where a curved face turns away, its outline is traced on the mesh, where the surface's
  true normal is square to the view, then moved onto the exact line on a cylinder or a sphere; on a cone, torus or
  free-form face it stays as traced, within the mesh's fineness. Such an outline used to be lost in stretches behind
  its own face's mesh, most of a thick ring's end among them; whether it's seen is now asked from just off the surface. A hidden line half under a seen one is drawn where it
  isn't under it; one wholly under it isn't drawn.
- **Round faces are cut in two by the kernel.** Where that cut is exactly where the face turns away from a view, as a
  vertical cylinder's is from the front, the cut is drawn as its outline; anywhere else it isn't drawn at all.
- **Layout** is a grid round the front view, with iso, sections, details and auxiliary views in the columns to its right. Views
  are 22 mm apart, or farther where their dimensions, marks and labels need it, by the text's estimated width, and the scale
  is picked to fit all of that. Automatic dimensions go where their text is clear of other text in their view, if one of the
  places tried is. They can still cross the part's lines, and dimensions added by hand stay where they're told, over each other if
  need be, apart from an ordinate dimension's own numbers. Text of another view and the title block aren't looked at. A view placed by hand
  is put where it's told, over another if need be. An auxiliary view isn't lined up with the view it's folded off, but marked
  with an arrow and a letter.
- **A view that can't be drawn** is left off with a note: a section that misses the part on either side or only touches it, a
  detail or auxiliary view whose view isn't there. The cutting line of a section isn't drawn on a view whose break leaves its
  place out, or that it would cross at a slant, and a detail's circle isn't where a break runs into it; each is said.
- **A section cuts each solid by itself,** so parts can touch or overlap, and hatches parts beside each other differently: up to the
  right, up to the left, and each with its lines halfway between. Where parts overlap, both hatchings are drawn. One solid that
  can't be cut leaves the view off, and the note says which it is. A sheet beside solids is trimmed and drawn; a section of nothing
  but one sheet is refused.
- **Dimensions** measure what the view shows, so on a view that isn't square to it a length or an angle is foreshortened,
  and nothing says so. A diameter or radius placed by a point needs its circle seen face on; one that names its face doesn't.
  One that a break cuts is refused, as is an angle across a break. An automatic
  diameter on a tapped hole is the drill's, not the thread's. Text is the reader's sans serif in SVG, PDF and DXF, so its width is only estimated for
  centering, from the built-in Noto Sans's; the PNG draws it with Noto Sans itself.
- **Center marks and lines without hidden lines** are for round edges and faces that can be seen: at least a quarter of the edge, or
  some of the face along a quarter of its length. So one behind a gap between two parts gets none, and one that shows less than
  that gets none either.
- **Parts a section leaves whole** (`whole`) are drawn as they are, and hide the hatching behind them. That's looked at every
  fifth of a millimetre on the sheet, so a stretch of hatching narrower than that can be missed. They're for assemblies'
  drawings, not for the parts of one Part Studio. The app has to say which ones: nothing guesses that a part is a bolt.
- **Threads** are drawn from what hole features say, for views that look along the hole or square to it. At a slant and in iso
  views there's none, nor for a thread that came with a STEP file.
- **The PDF and DXF** are the simplest that work: PDF 1.4 with Helvetica, every reader's, in WinAnsi, so characters
  outside Latin-1 become question marks, and R12 DXF, straight lines as LINEs, circles and arcs as CIRCLEs and ARCs, ellipses and other curves as short LINEs, no polylines or blocks, with × written x and other
  characters by their code, `\U+00FC`. Opened on 2026-12-23: the PDF in Poppler, MuPDF and Ghostscript, without a complaint, and
  Poppler's picture looks the same as the PNG; the DXF in FreeCAD 1.1.4's importer, all 1,091 lines of `examples/kinds.rs` there and their
  total length the same, from before circles and arcs were written as such. FreeCAD's importer wasn't asked for texts and left out the filled arrowheads, so those aren't checked
  in a CAD program.

## Not tested

- **Safari in depth.** The page has been used on a real iPhone, where it ran and looked right. Nothing has measured it there, and the self test only runs in headless Chrome.
- **Phone performance.** By hand on the iPhone after the speed work, sliders felt fast, with the mounting plate the slowest and acceptable. That was before the spline and free-form demos, which are now
  the slowest by far, and they haven't been tried on a phone. The slider times above are from this desktop.
- **The hosted page itself, as far as this repository's checks go.** Nothing automated opens it. If the host's content policy
  blocks WebAssembly, the page shows an error saying it could not start.
- **Whether the hosted page allows workers.** The kernel runs in a worker so that a rebuild can't hold up the page. If a host forbids
  workers it runs in the page instead, with the same results and checks, and the page can stall during a rebuild. The self test runs both
  ways, but not on the host itself.
- **Running on macOS and Windows.** The kernel compiles for both, but tests have only run on Linux.
- **The download path on the hosted page.** Saving uses the host's download capability with the
  file wrapped in a zip, because `.step` and `.stl` aren't on its allowlist.
- **Other CAD systems.** Files this kernel writes have only been read back in OpenCASCADE. Files from other systems have only been NIST's 33 test parts and STEP Tools' 75 samples, and their free-form surfaces are a small share. Those two sets took the reader from 5 of 33 and 13 of 75 to where it is, so a third set will find more. CAx-IF's newer rounds seem to be in a member area, and haven't been tried. Expect the next set to find problems these haven't. CAx-IF's benchmark files haven't been tried, and they're the obvious next test.
- **A real MCP client.** Only the test suite has connected to the server: see [MCP.md](MCP.md).
- **Splines in the sketch solver against PlaneGCS.** Lines, arcs, circles, ellipses and distances were compared, and splines only have the solver's own fuzz: see [SKETCH_SOLVER.md](SKETCH_SOLVER.md).

# The CoreShape document format

A `.cshape` file is UTF-8 JSON. Files named `.coreshape`, as they were until 2026-12-29, are the same and open as before. It holds what the model *is*: parameters and an ordered list of
features. Results are never stored, because a rebuild recreates them exactly.

```json
{
  "format": "coreshape-document",
  "version": 1,
  "units": "mm",
  "next_id": 4,
  "parameters": [
    {"name": "size", "value": 30},
    {"name": "h", "value": "size / 3"}
  ],
  "features": [
    {"id": 1, "name": "Outline", "type": "sketch",
     "regions": [{"outer": {"type": "rect", "w": "size", "h": "size"}}]},
    {"id": 2, "name": "Plate", "type": "extrude", "sketch": 1, "length": "h"},
    {"id": 3, "name": "Round", "type": "fillet", "edges": {"on_face": "f2:end"}, "radius": 1}
  ]
}
```

Readers refuse anything they don't fully understand, including unknown fields, since quietly dropping
part of a model would be worse than an error. Fields shown as defaulted may be left out; the writer
always writes them.

## Dimensions

Every dimension is a number or an expression in quotes: `"width / 2 - inset"`, `"sqrt(a^2 + b^2)"`.
Expressions use `+ - * / ^`, parentheses, parameters, `pi`, and `sin cos tan asin acos atan atan2 sqrt
abs floor ceil round min max`. Angles are in degrees, and lengths in millimetres.

## Names

A feature's `id` never changes and is never reused, and `next_id` keeps that true across saves. Faces
are named by the feature that made them:

| Name | Face |
|---|---|
| `f2:start`, `f2:end` | The caps of an extrude or partial revolve |
| `f2:side.3` | Swept from segment 3 of the outer wire |
| `f2:hole.1.side.0` | Swept from segment 0 of hole 1 |
| `f2:region.2.side.0` | Swept from segment 0 of the outer wire of region 2 |
| `f2:edge_wall.0[f1:end\|f1:side.3]` | Swept from an edge of the face a sketch is on, the one between those two faces: see [Regions with the edges of a face](#regions-with-the-edges-of-a-face) |
| `f2:sketch_wall.0[f4:side.7]` | Swept from entity 7 of the sketch `f4`, which cuts a region of another sketch: see [Regions cut by other sketches](#regions-cut-by-other-sketches) |
| `f2:wall.0` | The walls an extrude swept from the edges of the first face in its `faces`: see [below](#extruding-faces) |
| `f2:inner.side.3`, `f2:start_of.side.0`, `f2:end_of.side.4` | A thin wall's side to the left of segment 3, and the ends of a wall along an open curve: see [Thin walls](#thin-walls) |
| `f2:bore.7`, `f2:cbore.7`, `f2:cbore_floor.7`, `f2:csink.7`, `f2:tip.7`, `f2:floor.7`, `f2:top.7` | The faces of hole 7 of a hole feature: see [Holes](#holes) |
| `f2:tip`, `f2:bore`, `f2:rim`, `f2:left.3`, `f2:right.3`, `f2:left_foot.3`, `f2:right_foot.3`, `f2:root.3` | A gear's faces, those with a number by tooth, from 1: see [Gears](#gears) |

Segments number from 0 in drawing order. A rectangle runs bottom, right, top, left. Both halves of a
circle are segment 0. Primitives are built by the same sweeps, so `f2:end` is the top of a box.
A name stays with a face through Booleans, and can cover several pieces if the face gets split.

**A name is stable but not unique.** No feature renames a face, but a name means every face that has it, and it disappears if
they all do. `crates/document/tests/face_names.rs` pins this down:

| Through | What happens |
|---|---|
| Offset, draft | Every name kept, with one face each |
| Shell | Every name kept. An inner wall is named for the shell, after the face it follows: `f9:side.3` is behind `f2:side.3` |
| Fillet, chamfer | Every name kept. All the new faces of one feature share one name, `f9:side.1`, so one can't be picked out by name |
| Mirror, pattern | A copy has its original's name, so `f2:end` can mean several faces in different places, and different planes |
| A cut | Each piece of a split face keeps the name. They're all in the same surface |
| A whole circle | Two half faces under one name |
| A face swallowed by a later feature | The name is gone. Anything using it should fail and say so |

So to attach to a planar face by name, pieces of a split face are safe because they share a plane, while mirror and pattern
copies are ambiguous unless something else says which one is meant.

## Features

Common fields: `id`, `name`, `suppressed` (default false), `bodies` (default all of them): see [Bodies](#bodies), and `app`: anything an app wants kept with the feature, such as where a sketch's dimension labels sit. It's kept as it is and changes nothing in the model, and the document can have one too.

| `type` | Fields |
|---|---|
| `sketch` | `plane` (default XY; `{"on_plane": "top"}` or `{"on_plane": 7}` puts it on a [plane](#planes) and it follows it, and with `"on_face": "f2:end"` it lies in that flat face's plane and follows it, keeping its own origin. Its normal is then square to the face on the side its own `z` points to, which without one is up: on a part's underside it goes **into** the part, and on an upright face give `z`, or the side isn't said. `{"on_plane": "f2:end"}` takes the face's own normal, out of the part, and its own origin and x), `regions` |
| `plane` | A plane, not a part: `plane_type` and its fields, and `flip`. See [Planes](#planes) |
| `sheet_metal` | `sketch`, or one of a sketch's regions in `regions`: see [below](#extrude-regions-and-ends), `thickness`, `bend_radius` (default the thickness), `k_factor` (default 0.45), `depth` for a chain of lines, `flip`, and the part's defaults for what comes after: `minimal_gap` (default a tenth of the thickness) and `corner` (`open`, the default, or `closed`), `relief` and `corner_relief`, and [`bends`](#sheet-metal) for a chain's. A new sheet metal part. See [Sheet metal](#sheet-metal) |
| `flange` | `edges` (a [selection](#edge-selections)), `length`, `degrees` (default 90), `alignment` (`outer`, the default, `inner` or `bend`), `bend_radius` (default the part's), `flip`, `corner` (default the part's) and `gap` (default the part's minimal gap) where its edges meet, `span`, `relief`, `corner_relief`, `corners` and [`bends`](#sheet-metal). See [Sheet metal](#sheet-metal) |
| `hem` | `edges`, `kind` (`straight`, `rounded`, `teardrop` or `rolled`), `length` (not for `rolled`), `gap` (`straight` only, default the part's minimal gap, 0 to fold it shut), `bend_radius` (not for `straight`, default the part's), `degrees` (`teardrop`, default 225, and `rolled`, default 270), `alignment`, `flip`, `span`, `relief`, `corner_relief`, `corners` and [`bends`](#sheet-metal). See [Sheet metal](#sheet-metal) |
| `tab` | `sketch`, whose regions are drawn on the plane of a sheet metal wall, and `relief` beside bends. See [Sheet metal](#sheet-metal) |
| `bend` | `sketch`, holding one line on the plane of a sheet metal wall, `degrees` (default 90), `bend_radius` (default the part's), `position` (`center`, the default, or `start`), `moves` (`left`, the default, or `right`), `flip`, and [`bends`](#sheet-metal). See [Sheet metal](#sheet-metal) |
| `convert` | `faces` of a part to keep, by name or [key](#face-keys) or by a [query](#queries), `bend_edges` between them as an [edge selection](#edge-selections), `thickness`, and `bend_radius`, `k_factor`, `minimal_gap`, `corner`, `flip`, `relief`, `corner_relief` and `bends`. Turns the part into sheet metal. See [Sheet metal](#sheet-metal) |
| `join` | `edges`, one at the end of each of two sheet metal walls, `bend_radius` (default the part's) and `bends`. See [Sheet metal](#sheet-metal) |
| `rip` | `sketch`, holding lines on the plane of a sheet metal wall, and `gap` (default the part's minimal gap). See [Sheet metal](#sheet-metal) |
| `extrude` | `sketch`, `length`, `start` (default 0), `mode` (default `add`), and optionally `regions`, `faces`, `end`, `opposite` and `thin`: see [below](#extrude-regions-and-ends) and [Thin walls](#thin-walls) |
| `loft` | `sections`, in order, each a sketch id, for a sketch holding one outline, or a region `{"sketch": 2, "region": "r..."}` or `{"sketch": 2, "inside": [12, 4]}`, with `"imprint": true` or `"here"` for one closed by [a face's edges](#regions-with-the-edges-of-a-face), and `"with": [19]` for one cut by [other sketches](#regions-cut-by-other-sketches), so that one sketch with several outlines can feed it, and `mode`. Either form can say where the section [starts](#lofts): `{"sketch": 2, "start": [15, 0, 40]}`. Straight between two, and a smooth cubic through three or more. A region that has gone fails the feature, saying what's there. Optionally `thin`: see [Thin walls](#thin-walls), and the options in [Lofts](#lofts) below: to a point, round in a ring, along guides, and square or rounded ends |
| `revolve` | `sketch`, `degrees` (default 360), `mode`, and `axis`: `{"point": [x, y], "direction": [dx, dy]}`, a line in the sketch's plane, in its coordinates, to turn around as drawn, right-handed around its direction, or any [line](#planes) lying in the sketch's plane, which the revolve then follows: `{"sketch": 3, "line": 7}` for a line of its sketch, or a straight edge. One out of the plane is refused, saying how far off it is. Without an `axis`, profile x is the distance from the sketch's Z axis, and profile y the height along it. Optionally `regions`, as an extrude has them: see [below](#extrude-regions-and-ends), and `thin`: see [Thin walls](#thin-walls) |
| `sweep` | `sketch`, `path`, `mode`, and optionally `regions`, as an extrude has them: see [below](#extrude-regions-and-ends), and `thin`: see [Thin walls](#thin-walls). `path` is a list of steps, `{"sketch": 5}`, `{"sketch": 5, "curves": [3, 7]}` or `{"edges": selection}`, and one of `orientation`, `twist_degrees`, `twist_turns`, `guide` or `keep_to_face` can say how the profile turns along it: see below |
| `helix` | `sketch`, `pitch` (how far along the axis one turn goes), `turns`, `point` (default origin) and `axis` (default +z) for the axis, or `axis` alone naming any [line](#planes), which it then follows, `left_handed` (default false), `mode`. The sketch can hold the axis, for a spring or a thread, or lie across it, for a twisted bar. Optionally `regions`, as an extrude has them: see [below](#extrude-regions-and-ends) |
| `solid` | `shape`, its dimensions, `at` (default XY), `mode` |
| `pattern` | `of` (feature ids, which can be other patterns and mirrors; leave out for the whole body), and `direction`, `count`, `spacing`, or `center` (default origin), `axis` (default +z), `count`, `degrees` (default 360). `count` includes the original. `direction` is `[x, y, z]` or any [line](#planes), whose direction it takes, and `axis` is `[x, y, z]` through `center`, or a line, which gives the center too, so there's no `center` with one: `{"axis": {"axis_of": "f4:side.0"}, "count": 6}` goes round a boss. A circular pattern turns right-handed about the axis's direction. `mode` as for a mirror |
| `mirror` | `of` (as above), and `plane`, any [plane](#planes), or `point` (default origin) and `normal`. Copies of features act on the bodies that the feature they're of acts on, for a pattern too, unless this one has `bodies` of its own. A copy of a whole part that touches or overlaps what it's of joins it, and with `"mode": "new_body"` every copy is a part of its own: see [bodies](#bodies) |
| `fillet` | `edges`, `radius`, `propagate` (default true: follow tangent neighbours). `width` in place of `radius` is how far it is across the round, straight from one of its rims to the other. That's the same everywhere along the edges: where the angle between the faces changes, the radius changes with it. `part` rounds only part of each smooth chain of edges, as `{"from": 0.2, "to": 0.8}`, and stops square there. Each place is a share of the chain's length, or in mm `{"from_start": 5}` or `{"from_end": 5}`. It's measured from the end nearest `"start": [x, y, z]`, or without one from the end with the lowest x, then y, then z. Round a closed chain it's from the point nearest `start`, or the lowest, the way the chain runs. It goes with `radius`, not `width`, and not with `"propagate": false`. `overflow` says what to do where the round runs into an edge of a face beside its own, such as a hole's rim or the far edge of a wall lower than the radius: `"keep"` leaves such edges where they are, and the ball rolls along them; `"move"` keeps the section round, and they give way, cut into or moved to where the next face, carried on, meets the round, and over a smooth edge the ball rolls on onto a round face past it. Without it each case does what it always did: a wall's far edge stays, and a hole is cut into. Where what's asked can't be done the feature fails, saying where. It goes with `radius` alone, on solids. `radius2` and `rho`: see [fillets with two radii, and conic ones](#fillets-with-two-radii-and-conic-ones) |
| `chamfer` | `edges`, `distance`, `propagate` (default true: follow tangent neighbours). `overflow` is as in `fillet`: where a wall is lower than the distance, `"move"` keeps the chamfer at its angle and carries on the face past the wall to meet it, and `"keep"` leaves the wall's far edge where it is and makes the chamfer flatter. Without it such a chamfer keeps its angle too, or is refused where that can't be built; it never gets flatter by itself. With `distance2` it goes back a distance of its own along the face on either side, and can have `flip` and `flipped`: see [Two distances](#chamfers-with-two-distances) |
| `full_round` | `side1`, `middle` and `side2`, each a list of face names or [keys](#face-keys). The `middle` faces give way to a round that's tangent to them and to the faces on either side, as on top of a rib or at the bottom of a slot. It has no radius: that follows from how far the sides are apart. A side carries on along its smooth chain, so one face of it is enough. Which side is which makes no difference |
| `fillet_radii` | `sets`: a list of `{"edges": ..., "radius": r}`, or `{"edges": ..., "along": [{"at": 0, "radius": 2}, {"at": 1, "radius": 5}], "start": [x, y, z]}` for a radius going in straight lines between places along the chain of edges, from 0 to 1, measured from the end nearest `start`, or without one from the end with the lowest x, then y, then z. Round a closed chain, such as a whole rim, it's measured from the point nearest `start`, or the lowest, the way the chain runs, and goes on from the last place back to the first. Different radii can meet at a corner: see [KNOWN_LIMITS.md](KNOWN_LIMITS.md#fillets-and-chamfers) |
| `import_step` | `text`: a whole STEP file, kept in the document, and `mode`. Its faces are named by their place in the file: `f3:side.0` is the first. A wide face cut into pieces on the way in keeps one name for them all. An assembly's parts are placed where it puts them. With `mode` `new_body`, which is what an assembly wants, each solid is a part of its own. With `add`, those that touch are merged by Boolean, which can fail where they meet, and says to use `new_body`. Each solid is built on its own, and one that can't come in is left out: the feature still builds, with a note for each saying which it is and why, `left out solid 75 of 711, "Zahnrad Servo" (#61327): ...`, by its place among the file's solids, its part's name, and its entity number. Only a file with nothing that can come in fails the feature. A solid whose faces meet at a single point, which this kernel can't have as one corner, is given a corner for each side, in the same place, with a note `repaired solid ...`. Each body is named after its part, and a solid that's in the file more than once, entity for entity, is built once. |
| `import_step_parts` | `text`: a whole STEP file, kept in the document. Each distinct solid in it comes in once as a new body, in its own coordinates, for an assembly to use, however many times the file uses it. Its faces are named as for `import_step`, and one that can't come in is left out with a note in the same way |
| `transform` | `motion`, the `bodies` to move, and `copy` (default false), which leaves them and adds moved copies as new parts. `motion` is `{"type": "translate", "by": [x, y, z]}`, `{"type": "rotate", "point": [x, y, z], "axis": [x, y, z], "degrees": d}`, or with `axis` naming any [line](#planes) and no `point`: `{"type": "rotate", "axis": {"axis_of": "f4:side.0"}, "degrees": 90}`; `{"type": "frames", "from": placement, "to": placement}`; or `{"type": "scale", "factor": k, "point": p}`, the same in every direction about any [point](#planes) (default the origin), so 25.4 brings a part drawn in inches to millimetres. A scaled face keeps its name and its kind of surface. A factor from 1e-6 to 1e6 is allowed, and one that would take the part beyond 10 km or shrink an edge below 1e-6 mm is refused. Or `{"type": "stretch", "axis": [x, y, z], "point": p, "factor": k}`, or with `axis` naming any [line](#planes) and no `point`: stretched along that direction only, about the plane through the point square to it, which stays put, everything else going `k` times as far from it. Three stretches make any x, y and z scale. Every face keeps its name. A round face whose axis isn't along the stretch is no longer round, and becomes the free-form surface it exactly is; a face moved by an offset or a shell is refused, as stretched it's no longer a surface moved by a distance |
| `delete_bodies` | The `bodies` to delete, which it has to name |
| `boolean` | `operation`: `union`, `subtract` or `intersect`, `tools`: a list of bodies, solids or [sheets](#sheets), and `keep_tools` (default false). `subtract` cuts the tools from the `bodies`, its targets, which it has to name. The others take the `bodies` and `tools` together, and what's left has the first one's name. Bodies that don't meet are refused |
| `delete_face` | `faces` (names or keys, or a [query](#queries)): those faces go, and their neighbours grow to close the gap. It takes holes, pockets, bosses, fillets, chamfers, rabbets, slots and corner notches, and refuses by name what it can't close. With `"leave_open": true` they just go, and what's left is a [sheet](#sheets) |
| `thicken` | `faces` (names or keys, or a [query](#queries)), `thickness` (outward, or inward if negative), `mode` (default `add`). A solid between the faces and a copy moved along their normals. Near faces are this feature's `start`, far ones its `end`, and walls its `side.N`. Each keeps the face it came from in its key |
| `fill` | `sketch`: a flat [sheet](#sheets) filling each of its regions, facing along the sketch's normal, named as this feature's end cap: `f3:end`. Optionally `regions`, as an extrude has them: see [below](#extrude-regions-and-ends) |
| `copy_faces` | `faces` (names or keys, or a [query](#queries)): a copy of them as a sheet. What they're on stays as it is |
| `sew` | `tolerance` (default 1e-6), and the `bodies` to join, by default every sheet. See [Sheets](#sheets) |
| `rib` | `sketch`, holding open curves; `thickness`; `direction`, `parallel` (the default) or `normal`; `flip` (default false); `extend` (default true). A wall along each curve that runs until it meets the parts the rib acts on, and joins them: see [Ribs](#ribs) |
| `hole` | Where: `sketch`, a constrained sketch, with `points` naming its points as constraints do (`"7"`, `"9.center"`), or without them every point in it; or `plane`, any [plane](#planes), with `points` as `[x, y]` in its coordinates or `{"axis_of": ...}` for the middle of a round face or edge; or `face`, a cylinder's, with `points` as `[along, degrees]`. What: `style` (`simple`, the default, `counterbore`, `countersink`, `spot_face` or `counterdrill`), `size` (`"M1.6"` to `"M36"`, or `{"metric": "screw_d"}` for one from an expression, `"#0"` to `"2"` in inches, `"1/4-20 UNC"`, `"1/4 NPT"`, `"G 1/4"`, `"Rp 1/4"`), `fit` (`close`, `normal` or `loose`), `tapped`, `diameter`, `cbore_diameter`, `cbore_depth`, `csink_diameter`, `csink_angle`, `tip_angle`. How deep: `end` (`blind`, the default, with `depth`, `through_all`, `up_to_next`, or `{"type": "up_to_face"}`, `up_to_part` or `up_to_vertex` as an extrude's). And `from_sketch` and `opposite` (both default false). Cuts a hole at each point, from the parts it acts on: see [Holes](#holes) |
| `gear` | `module`, `teeth` and `width`, and what else a gear takes, spur or helical, outside or in a ring: see [Gears](#gears) |
| `split` | What cuts: `plane`, any [plane](#planes); `face`, a face's name or key, cutting along the whole surface it's on, as far as that goes: a plane, facing out of its part as the face does, a cylinder, cone, sphere or ring-shaped torus, an extruded or turned curve, carried on along the curve's end tangents and past the part, or a free-form face, as far as the face itself goes; or `tool`, a part's name, a solid or a sheet. And `keep_tool` (default true). Each part it acts on, those it names or any it reaches, sheets too, comes apart into pieces that are parts of their own. The piece in front of the plane or a sheet, the way its faces face (for a face, out of its part), or inside the round surface or the solid, keeps the part's name, and the others are new parts named for the split (`f9`, `f9.1`, ...). The cut faces are named for the split: `start` along a plane, and `side.N` along any other face; by a part, they keep that part's names. A part it names but doesn't cut through is refused, and so is a split that cuts nothing, a sheet that ends inside a part, which would only slit it, one that leaves a part in one piece, and a sheet that only slits another sheet. A sheet split along a sheet goes into the pieces in front of it, the way its faces face, which keep the name, and those behind it |
| `trim` | What cuts: `tool`, the name of a solid or a sheet, like `"f3"`, and for a sheet that stops short, `extend` (default false), which carries it on past its boundary as far as it takes to cut right across, leaving the tool itself as it is; or `plane`, any [plane](#planes), or `point` and `normal`, a plane as numbers, or `sketch`, whose regions cut straight through along its normal. And `keep`: `outside` (the default), `inside` or `both`. Acts on the `bodies` it names, by default every sheet. See [Sheets](#sheets) |
| `extend` | `edges` of a sheet's boundary, as a fillet picks them, and one of `distance`, `up_to_face` (a face's name or key, or any [plane](#planes)) or `up_to_part` (a part's name, a solid or a sheet). Moves them along the sheet's surface: out, or in if the distance is negative. Edges between two faces don't count, so a whole face can be picked. See [Sheets](#sheets) |
| `mutual_trim` | `tool`, a sheet's name; `keep` and `keep_tool`, each `outside` (the default) or `inside`. Trims the sheet it acts on and the tool by each other and joins what's kept into one, under the first one's name. See [Sheets](#sheets) |
| `offset` | `distance`: every face moves out, or in if negative. Sharp edges stay sharp. |
| `shell` | `thickness`, `open` (face names or a [query](#queries), default none). An inner wall is named for this feature, with the slot of the face it follows: `f9:side.3` lies behind `f2:side.3`. |
| `draft` | `faces` (names or a [query](#queries)), `degrees`, and `neutral`: the plane where faces stay put, any [plane](#planes), whose normal is the pull, or a point on it, `[x, y, z]` (default the origin), with `pull` (default +z). A positive angle narrows the part along the pull, and widens a hole, so a negative one drafts the other way. Planes along the pull, cylinders on it, faces extruded from a curve along it, faces turned about it and free-form faces can be drafted; the last three become the ruled surface through their curve on the neutral plane, which they have to cross |

A file's text can be large: a 711-part assembly is 114 MB. An app that keeps a document between visits can keep the text
apart from it. `document_show` with `"omit_texts_over": 100000` gives each such `text` as
`{"bytes": 114295480, "sha256": "3f2a..."}`, and `document_open` takes that form back with the texts as `"blobs"`, an object
of each text under its SHA-256 in hex. A text under a hash that isn't its own is refused. Saved files always have the text
itself.

`mode` is `add`, `remove`, `intersect`, `new_body` or `surface`. A placement is `{"origin": [x, y, z], "z": [x, y, z], "x": [x, y, z]}`,
where each part has a default: the origin, world Z, and world X (world Y if z runs along X). Or it's `{"on_plane": plane}`,
any [plane](#planes) by name, which it then follows, taking its origin, normal and x from it. An `origin` beside it, any
[point](#planes), is dropped square onto the plane and used instead, and an `x`, a direction, is laid flat into it. A sketch's placement can be one, a
solid's `at`, and a transform's `from` and `to`, so a transform by frames can carry a part from one plane onto another.

Solids: `box` (`dx dy dz`), `cylinder` (`radius height`), `cone` (`r0 r1 height`), `sphere` (`radius`),
`torus` (`major minor`).

**Sweep paths** are one of four things:

| `path` | Goes along |
|---|---|
| `[{"line": 10}, {"arc_radius": 5, "degrees": 90, "toward_degrees": 0}, ...]` | Steps from the sketch plane, heading along its normal. Each step carries on from the direction the last ended in, so a path is always smooth. A step is `{"line": length}`, or `{"arc_radius": r, "degrees": a, "toward_degrees": d}`, a bend around a center `r` away in the direction `d` degrees counter-clockwise from the sketch's x axis |
| `{"sketch": 5}` | That sketch's curves, end to end: its open curves, or if it has none, the outline of its one region. A constrained sketch's open curves are allowed when a sweep uses it as a path |
| `{"sketch": 5, "curves": [3, 7]}` | Those curves of a constrained sketch, by their entities' ids, whatever else is drawn in it: see below |
| `{"edges": {"on_face": "f2:end"}}` | Those edges of a part, end to end, picked by any [edge selection](#edge-selections) |

Along a sketch's curves or a part's edges, as Onshape's sweep does, the pieces can come in any order and run either way: lines, arcs, splines, ellipses, and edges where two surfaces meet. The profile goes along the path from its end in the profile's plane, or if the path is closed, from where it crosses that plane nearest the profile, so a closed path makes a ring with no ends. The profile keeps its place across the path and its angle to it. It needn't be centred on the path, or drawn square to it: one drawn at a slant is carried at that slant.

**Some of a sketch's curves.** `curves` lists the ids of lines, arcs, circles, ellipses and splines, in any order: which order makes no difference to what's built. They have to go end to end, or close into one loop, and each is taken whole, even where another curve crosses it. Construction curves can be used. Refused, naming the curves: one that doesn't join the others, three or more meeting at a point, one that's closed by itself among others, one picked twice, one that isn't in the sketch, and a point or a text. An empty list is refused too: leave `curves` out for all of the sketch.

The path can be drawn in the sweep's own `sketch`, as long as the `regions` it takes are from other sketches, on planes the path leaves. A region drawn in the path's own sketch is refused, as the path would run along its plane and sweep nothing.

```json
{"id": 6, "type": "sweep", "sketch": 4, "regions": ["r0123456789ab"], "path": {"sketch": 5, "curves": [7, 3]}, "mode": "add"}
```

**Corners are mitred.** The sides either side of a corner run on to meet each other. Between straight pieces that's in the plane halving the corner. Beside a curved piece the path has to stay in the corner's own plane as far as the mitre reaches, or the two sides wouldn't match, and it's refused.

**How the profile turns** is one of these fields of the sweep, or none, in which case it stays at the angle to the path it was drawn at and doesn't spin about it:

| Field | What the profile does |
|---|---|
| `"orientation": "keep"` | Slides along without turning. The path has to keep going through the profile's plane the same way. `"follow"` is the default |
| `"twist_degrees": 90` or `"twist_turns": 2` | Turns about the path by that much in all, evenly by length, right-handed about the way it goes. Round a closed path it has to be whole turns |
| `"guide": 7` | Follows a second sketch's curves, which start on the profile's outline and stay on it: the profile turns about the path and grows or shrinks evenly to keep to them. The guide has to be smooth and run alongside the path as far as it goes |
| `"keep_to_face": "f3:side.0"` | Keeps its angle to a face the path runs along, as a lip along an edge of it does |

Only the first and none at all go round corners.

What doesn't fit is refused, saying what and where: a path that starts off the profile's plane or sets off along it, pieces that branch or don't join, a bend tighter than the profile, so that it would fold, a sweep that runs into itself, and a mitre that has no room on the piece beside it.

Faces are named from the profile, as a sweep's always were: `f6:side.N`, and `f6:start` and `f6:end` for the ends. One side is a face for each piece of the path it goes along, except that flat ones in one plane join up under the first's name, and a twisted side is also cut at each half turn. Unless the path is smooth lines and arcs with none of the fields above, each has a [key](#face-keys) of its own, 1000 for each piece of path before it and one more for each cut since that piece began: `f6:side.0@f6.2` is the third face of side 0 along the first piece, and `f6:side.0@f6.1000` the first along the second. So they keep their keys when a dimension changes. Smooth lines and arcs have the names they always had.

**Copies keep names.** A face in a pattern's or mirror's copy has the name of the face it came from, so `f2:end` covers
the original and every copy, and a fillet between two named faces applies to them all. To pick one, use a [face key](#face-keys).
A pattern of features applies each one's solids as it did, adding or removing.


### Fillets with two radii, and conic ones

```json
{"id": 5, "type": "fillet", "edges": {"on_face": "f1:end"}, "radius": 6, "radius2": 3, "flip": true, "flipped": {"between": ["f1:end", "f1:side.2"]}, "rho": 0.5}
```

**Two radii.** On either side the fillet touches the face where a fillet of that radius alone would, and it's tangent to both.
Between flat faces the section is a circle's arc drawn out to one side, on a square edge a quarter of an ellipse. Which face
`radius` is along, and what `flip` and `flipped` do, is the same as for [chamfers with two
distances](#chamfers-with-two-distances), and the `chamfer_sides` tool says it for a fillet too.

**Conic.** `rho`, from 0.05 to 0.95, says how far the section's middle is from the line between its two ends toward where
its tangents meet. 0.5 is a parabola, less is flatter, an ellipse, and more is sharper, a hyperbola. On a square edge
0.4142 is the plain fillet. It goes with one radius or two.

**As curved as its faces.** `curvature`, from 0 to 0.999, in place of `rho`: at each side the fillet has not only the face's
tangent but its curvature square to the edge too, which on a flat face is none, so reflections run over the join without a
kink. The number is the magnitude: 0 is the flattest, and more is sharper, nearer to the edge that was there. It goes with one
radius or two, and what's refused is the same. It's `{"type": "fillet", "edges": …, "radius": 6, "curvature": 0.5}`.

**Smooth corners.** With `"smooth_corners": true`, a corner where every edge is rounded is filled with one surface tangent to
all the fillets and faces round it, in place of a ball. The fillets stop a little further back to give it room. It goes with
one radius or two, and with `rho` or `curvature`, which have no other corner where three edges or more meet. Edges that stick
out and edges that go in can meet there too. Where two of a corner's three edges are rounded, they still meet in a mitre.

**Refused,** the corners unless they're smooth ones: together with `width` or `part`; an edge that sticks out and one that goes in, meeting at one corner; corners of
three such fillets or more, and corners of two with different radii on the face they share; and `"propagate": false` where the
edge carries on smoothly.

### Chamfers with two distances

```json
{"id": 5, "type": "chamfer", "edges": {"on_face": "f1:end"}, "distance": 5, "distance2": 3, "flip": true, "flipped": {"between": ["f1:end", "f1:side.2"]}}
```

**A wall lower than its distance.** Both distances are kept, so it's refused, unless `"overflow": "move"` is there: then they
say how the chamfer leans, and the face past the wall is carried on to meet it. `"keep"` doesn't go with `distance2`.

**Which face `distance` is along.** The one whose name comes first: made by the earlier feature, and within one feature the
start cap, then the end cap, then the sides in order. `distance2` is along the other. So round the rim of `f1:end`,
`distance` is along that face and `distance2` down the walls. Edges that carry on smoothly from each other always go the same
way, by the lowest name on either side of the whole chain that isn't on both, whichever of them are picked and in whatever
order. Only where the names on both sides are the same does it go by shape: `distance` is then along the side that runs further
up from the edge, by z, then y, then x, and a changed dimension can swap the two.

**Turning it round.** `flip` swaps the two distances everywhere. `flipped`, an edge selection, picks edges that go the other
way round from the rest, each with all of its smooth chain. An edge there that the chamfer isn't on is refused. Neither can be
there without `distance2`. The `chamfer_sides` tool says which face each distance is along, edge by edge.

**Where an edge that goes in meets one that sticks out,** the ones that go in are done first, and the others run on to what they
leave there. It's the same as two chamfers one after the other.

**Refused:** a distance longer than its face is wide without `"overflow": "move"`, where a chamfer with one distance has the next face
carried on to it, and
what [KNOWN_LIMITS.md](KNOWN_LIMITS.md#fillets-and-chamfers) lists.

## Planes

A `plane` feature makes a plane, not a part, as Onshape's Plane feature does. It's worked out again at every rebuild from
what it names, so it moves when they do, and so does anything on it. It has a `plane_type`, the fields that type takes, and
`flip` (default false), which turns its normal round, keeping its origin and x. If what it names has gone or doesn't fit,
such as three points in a line or a face that isn't flat, the feature fails and says what's wrong, as other features do,
and what's after it waits.

| `plane_type` | Fields | The plane |
|---|---|---|
| `offset` | `plane`, `distance` | Parallel to `plane`, `distance` along its normal, with its x |
| `plane_point` | `plane`, `point` | Parallel to `plane`, through `point`, which is its origin |
| `line_angle` | `line`, `degrees` (default 0), `reference` (a plane) | Through `line`, turned about it by `degrees`, right-handed about the line's direction. At 0 it's the plane through the line that comes nearest to being parallel to `reference`, or without one, to whichever of Top, Front and Right the line is most nearly parallel to (in that order when it's equally so). Its origin is the line's point, and its x runs along the line |
| `point_normal` | `point`, `line` | Through `point`, square to `line`, facing along it |
| `three_point` | `points`: three points | Through them: its origin is the first, its x points toward the second, and it faces the side from which the three go round counter-clockwise |
| `mid_plane` | `planes`: two planes, or `points`: two points | Halfway between two parallel planes, facing as the first does, or for two that meet, the plane through where they meet that bisects the angle between them, facing between their normals once the second is turned to face the same side as the first. With x from the first. Between two points, it's square to the line from the first to the second, at its middle |
| `curve_point` | `edge` (a selection picking one edge), and `point`, or `fraction` from 0 to 1 | Square to the edge, facing along it, at the point on it nearest `point`, or a `fraction` of its length from its start. An edge runs from its start to its end as `edges_list` gives them |
| `tangent` | `face` (a cylinder, cone or sphere), and `point`, or `degrees` | Touching the face, facing out of the part, at the point on it nearest `point`, or on a cylinder or cone, at an angle round its axis, right-handed about the axis's direction, from the direction a plane facing along the axis would have as its x, at the height of the middle of the face. On a cylinder or cone its x runs along the axis |

```json
{"id": 4, "name": "Plane 1", "type": "plane", "plane_type": "offset", "plane": "f2:end", "distance": 5}
{"id": 5, "name": "Plane 2", "type": "plane", "plane_type": "three_point", "points": [{"sketch": 3, "point": "1"}, {"sketch": 3, "point": "2.start"}, {"faces": ["f2:end", "f2:side.1", "f2:side.2"]}]}
{"id": 6, "name": "Plane 3", "type": "plane", "plane_type": "line_angle", "line": {"between": ["f2:end", "f2:side.0"]}, "degrees": 30, "reference": "top"}
{"id": 7, "name": "Plane 4", "type": "plane", "plane_type": "mid_plane", "planes": ["f2:side.1", "f2:side.3"], "flip": true}
{"id": 8, "name": "Plane 5", "type": "plane", "plane_type": "curve_point", "edge": {"on_face": "f2:end"}, "fraction": 0.25}
{"id": 9, "name": "Plane 6", "type": "plane", "plane_type": "tangent", "face": "f4:side.0", "degrees": 90}
{"id": 10, "name": "Plane 7", "type": "plane", "plane_type": "plane_point", "plane": "front", "point": [0, -12, 5]}
{"id": 11, "name": "Plane 8", "type": "plane", "plane_type": "point_normal", "point": "origin", "line": {"axis_of": "f4:side.0"}}
{"id": 12, "name": "Sketch 3", "type": "sketch", "plane": {"on_plane": 4}, "regions": [...]}
```

Mirror, trim and draft take any plane, an extrude can end `up_to_face` at one, a pattern can go along or round any line,
and a placement can be `{"on_plane": ...}`: see [Features](#features). Each follows what it names.

Each plane has an origin, a normal and an x direction, and its y is the normal across x. The MCP's `planes_list` gives where
each is, as the history stands or as it stood after any position. Planes, points and lines are named the same way wherever
a feature takes one:

| Reference | Forms |
|---|---|
| A plane | `"top"`, `"front"` or `"right"`; a plane feature's id, like `4`; a flat face's name or key, like `"f2:end"`; or `{"point": [x, y, z], "normal": [x, y, z]}` |
| A point | `"origin"`; `[x, y, z]`; a corner, `{"faces": [...], "near": [x, y, z]}`, as `vertices_list` and `edges_list` give them; a constrained sketch's point, `{"sketch": 4, "point": "7.start"}`, with an entity's id for a point, or a curve's `start`, `end`, `center` or `major`, as constraints name them; or a place along an edge, `{"edge": selection, "fraction": 0.5}`, that fraction of its length from its start, halfway if it's left out |
| A line | A straight edge's [selection](#edge-selections), picking one edge, which runs from its start to its end, or the same as `{"edge": selection}`; a constrained sketch's line, `{"sketch": 4, "line": 9}`, from its start to its end, or with a circle, arc or ellipse there, its axis, through its center along the sketch's normal; `{"axis_of": "f3:side.0"}`, the axis of a cylinder, cone, torus or turned face, pointing the way `faces_list` gives it, or `{"axis_of": selection}`, of a circle, arc or ellipse; or `{"point": [x, y, z], "direction": [x, y, z]}` |

Top, Front and Right are Onshape's: Top is the XY plane facing +Z with x along X, Front is the XZ plane facing -Y with x along
X and y up, and Right is the YZ plane facing +X with x along Y and y up. A flat face's plane faces out of the part, and its
origin is where the world's origin is seen along its normal, so that it doesn't move when the face grows or gets a hole.
Where nothing gives a plane its x, it runs along X on a plane nearer level than upright, and on any other it's level, to
the right as you face the plane. A name that covers several faces, such as a pattern's copies, has to have them all in one
plane, or one surface for an axis or a tangent: otherwise use a [key](#face-keys) for one of them.

## Sheet metal

A sheet metal part is one thickness all through, made of flat walls and the bends between them, and it can be laid out
flat. `sheet_metal` makes one from a sketch, as a new part:

- **From one region,** a plate: the region `thickness` thick, on the side of the sketch its normal points to, or the
  other with `flip`. Its holes are holes in the plate.
- **From one chain of lines and arcs,** an `open_path` or a constrained sketch's open curves: walls `depth` deep along the sketch's
  normal, on the chain's left as it runs, or its right with `flip`, with a bend at each corner. The lines are one face of
  the sheet: where the chain turns toward the sheet, they're the bend's outside, and its inside radius is `bend_radius`.
  An arc is a bend at the radius it's drawn, and has to go smoothly into what's either side of it, a line or another arc.
  A chain needs a line somewhere, as the first is the wall it's laid flat from.

A `flange` adds a bend and a wall along each edge it's given, where a wall's face meets its side, the face that's the
sheet's thickness across. It bends toward the face the edge is on, by `degrees`, or away from it with `flip`. `length` is
from the outer virtual sharp, where the outsides of the wall and the flange would meet without the bend, to the flange's
end. `alignment` says where the bend goes: `outer` puts the flange's outside face through the edge, so the part's outside
size stays the same; `inner` puts its inside face through the edge; and `bend` starts the bend at the edge. For `outer`
and `inner`, the wall is cut back to make room for the bend. Where two edges of one flange feature meet at a corner, each
flange stops as far short of the corner as the wall is cut back, which leaves the corner open with a square cut out of it.

```json
{"id": 2, "name": "Tray", "type": "sheet_metal", "sketch": 1, "thickness": 2, "bend_radius": 2, "k_factor": 0.45}
{"id": 3, "name": "Sides", "type": "flange", "edges": {"any": [{"between": ["f2:end", "f2:side.0"]}, {"between": ["f2:end", "f2:side.2"]}]}, "length": 20}
{"id": 5, "name": "Bracket", "type": "sheet_metal", "sketch": 4, "thickness": 1.5, "depth": 30}
```

A flange's faces are named as an extrude's of its outline across the edge: `side.0` the bend's outside, `side.1` the
wall's outside, `side.2` its end, `side.3` its inside and `side.4` the bend's inside, with `start` and `end` at the
flange's two ends. The flange for the second edge a feature is given is `region.1`, and so on. A chain's faces go along
the lines first, a wall and then a bend at each corner, then across the far end, back along the other side, and across
the near end, so `side.0` is the first wall's face on the lines' side.

**Part of an edge.** `span` says how much of each edge a flange or hem takes: `left` and `right`, how far it stays from
the edge's ends, or `width` with either of those, or with neither, centred. Left and right are as seen from outside the
part, looking at the edge with the side it bends toward up. The wall is cut back only as far as the flange goes, and
beside each end that stops short a `relief` is cut out of the wall, so that the bend can be made:

- `rectangle`, the default: a slot `width` along the edge, and `depth` into the wall past where the bend starts. Both
  default to the thickness.
- `obround`: the same with a round end, so its depth is at least half its width.
- `tear`: a slit as wide as the part's minimal gap and only as deep as the bend's start, so nothing at all for a flange
  with its bend at the edge.

Where the plate goes on past an edge's own end, at an angle, round a corner or out past a corner turning in, it's cut back
there in the same way, whether or not a `relief` is asked for: a rectangle, unless it says otherwise, or only what's in the
bend's way if that's no wider. At a corner turning in, the relief goes on out beside the flange, as far as that reaches
laid flat.

A relief is its name, or `{"type": "obround", "width": 3, "depth": 4}`. An end that stops short of the edge's end but too
close to a flange round the corner is refused, saying how far clear it has to be.

**Corners.** With `"corner": "closed"`, two flanges of one feature that meet at a corner close it instead. Each one's
bend still stops short, but its wall runs on into the corner: going round anticlockwise, seen from the side they bend
toward, each flange's wall runs over the end of the next one's, out to that one's outside, and the next one's runs up to
within `gap` of the first one's inside. That leaves a square hole where the bends would meet. It's built for flanges of
90 degrees on edges that meet square at an outside corner of the wall, and `gap` has to be more than 0 and less than the
bend radius. Each piece that runs on is named as its flange's wall, and its underside, over the hole, is `side.5`.

`corner_relief` cuts a hole at each corner, centred where the two bends would start to meet: `square` or `round`, or
`{"type": "round", "size": 6}`, where the size is the square's side or the hole's diameter, by default one and a half
times the bend's outside radius. The bends stop as far short as the hole reaches. `simple`, the default, is only what the
bends leave. A square one needs edges that meet square.

`corners` makes some corners differently from the rest, each `between` two bends of the feature by their numbers:
`{"between": [0, 1], "corner": "closed", "gap": 0.5, "over": 1, "relief": "round"}`. `over` is the one whose wall runs
over the other's end at a closed corner.

A flange or hem can also meet one from an earlier feature at a corner. The earlier one gives way just as if both had
been made in one feature, and the corner is made as the later feature says. In `corners`, the earlier bend goes by its
name: `{"between": [0, "f3:bend.1"], "corner": "closed", "over": "f3:bend.1"}`. The faces the corner leaves on the earlier
one keep its names, and the underside of a wall it runs on over the corner is the later feature's `side.5`.

**Each bend's own sizes.** A bend has a name that stays the same when dimensions change:
`f3:bend.0` is on the first edge flange or hem `f3` is given, by its region's number, a chain's are numbered along it,
and a bend along a line is `bend.0`. `bends` gives some of a feature's bends sizes of their own:
`"bends": [{"bend": 1, "bend_radius": 3, "k_factor": 0.4}]`, and for a flange or hem a `span` and a `relief` too. An arc's
radius is the one it's drawn at, and a straight hem's is half its gap. The MCP's `bends_list` gives a part's bends as a
table, and `bend_edit` changes one by its name.

**Hems** fold an edge back over its wall, toward the face the edge is on, or the other way with `flip`:

- `straight`: half a turn with `gap` between the wall and what comes back over it, so the fold's inner radius is half
  the gap, then straight to `length`, from the outside of the fold. With a `gap` of 0 it's folded shut: what comes back over
  the wall lies on it, and they're one solid there.
- `rounded`: the same at `bend_radius`.
- `teardrop`: a turn of `degrees`, more than 180, at `bend_radius`, then straight on for `length`, leaning back toward
  the wall. One that would come back down onto the wall is refused.
- `rolled`: a turn of `degrees`, more than 180 and less than 360, at `bend_radius`, and nothing after.

`alignment` is as for a flange: `outer` puts the outside of the fold where the edge was, so the part's outside size
stays the same, `inner` puts the inside of the fold there, and `bend` starts the fold at the edge, and the wall is cut
back to make room. Hems on edges of one feature that meet at a corner each stop short of it by as far as they reach
back over the wall, and the part's minimal gap more, so that they don't touch, and so do flanges of more than 90
degrees, which lean back over it. A hem's faces are named as a flange's; a roll has no wall, so its end is `side.1`, the inside of its
fold `side.2`.

**A tab** is a region drawn on the plane of a wall, on either of its faces, made the sheet's thickness through the wall
and joined to it. It can overlap the wall or only meet its side. Where it overlaps the part, that has to be flat wall
square through the sheet: a tab over a bend is refused. Where it comes up beside the end of a bend on that wall, its
`relief`, or the part's, is cut between them, as deep into the wall past the bend's start as it says and all the way out
along the tab; without one, a tab that touches a bend's end is refused. Its faces are named as an extrude's of its region.

**A bend along a line** folds a part along the one line in its sketch, which is drawn on the plane of a wall and has to
go right across it, cutting the part in two. The part on the line's left moves, seen from along the sketch's normal, or
on its right with `"moves": "right"`, and it bends toward the side the sketch's normal points to, or the other way with
`flip`. The strip of wall that the bend's neutral line takes when laid flat becomes the bend, so the part's flat
pattern stays just as it was. With `"position": "center"` that strip is centred on the line, and with `start` it starts
at the line, on the side that moves. Everything on the side that moves goes with it, flanges included. The strip has to
be plain flat wall right across, and the side that moves mustn't run into the rest of the part.

**`convert`** turns a part, thin, shelled or solid, into sheet metal by its faces:
`{"type": "convert", "faces": ["f2:start", "f2:side.0", "f2:side.1"], "bend_edges": {"on_face": "f2:start"}, "thickness": 2}`.
Each flat face in `faces` becomes a wall, the face with the thickness put behind it, or outside it with `flip`, so its
holes and notches come with it. The rest of the part goes, and the part keeps its body's name. Two faces in the list that
share an edge get a bend there if `bend_edges` picks it, with both cut back to where the bend starts. If not, it's a rip:
the one listed first keeps its edge, and the other stops `minimal_gap` clear of it. A round face in the list, going smoothly
into the ones beside it, is a bend at the radius it has. Where a wall goes on past the end of a bend, `relief` is cut out
beside it, as for a flange. A list that doesn't hang together by its bends is refused.

The bends are numbered by where their two faces are in the list, and after them the round faces, by theirs:
`f3:bend.0`. A wall's kept side is `f3:start` and its other side `f3:end`, and its edges are `f3:wall.1` for the second face
listed, each with the part's own face in its key: `f3:start[f2:side.0]`, `f3:wall.1[f2:end]`. It's laid flat from the first flat
face listed that's still there. `bend_radius`, `k_factor`, `minimal_gap`, `corner` and the reliefs are what later features go by, as in
`sheet_metal`.

**`join`** puts a bend between two walls, of one part or of two, which then are one and keep the first edge's name:
`{"type": "join", "edges": {"any": [{"near": [50, 15, 2]}, {"near": [60, 15, 10]}]}}`. Each edge is where a wall's face meets its
end, on either face, and the two have to be parallel. Each wall is carried on, over the stretch where both run, to where
the bend starts, or cut back to it. Walls in line with each other are joined flat.

**`rip`** cuts a slit through the wall whose plane its `sketch` is on, `gap` wide with the line down its middle, such as to
open a tube so that it can be laid flat. A rip that would cut the part in two is refused, and so is one that runs into a
bend.

```json
{"id": 3, "name": "Sides", "type": "flange", "edges": {"any": [{"near": [50, 0, 2]}, {"near": [100, 30, 2]}]}, "length": 20, "corner": "closed"}
{"id": 4, "name": "Lip", "type": "hem", "edges": {"near": [50, 60, 2]}, "kind": "rounded", "length": 12, "bend_radius": 3}
{"id": 6, "name": "Ear", "type": "tab", "sketch": 5}
{"id": 8, "name": "Fold", "type": "bend", "sketch": 7, "degrees": 90, "moves": "right"}
```

The MCP's `flat_pattern` lays a part out flat. It's unfolded from the plate's face on its sketch, or the first wall's face
on the lines' side, which stays where it is, and each wall beyond a bend is laid down where it would be with the bend
undone, the bend itself a strip as long as its neutral line: its angle times its inner radius plus `k_factor` times the
thickness. Holes cut through walls come with it, and so do cuts across a bend or into it, if they're square through the sheet: their
sides square to the bend's axis, or on planes through it. It gives the outline and holes, and each bend's middle line, its angle,
inner radius, which way it goes, up toward the side away from the starting face or down, the strip's width, its name and its
k-factor. With a `path` it's also written as a DXF, in millimetres, with the layers `OUTLINE`, `HOLES`, `BEND_UP` and
`BEND_DOWN`.

## Face keys

A name can cover several faces. A key adds what tells them apart, and each part only narrows, so a plain name is still a key that means all of them:

| Key | Picks |
|---|---|
| `f2:end` | Every face with that name |
| `f2:end@f5.1` | Copy 1 made by pattern or mirror `f5`. Copy 0 is the original |
| `f2:end@f5.1@f7.0` | A copy of a copy: copy 1 of `f5`, in the original of `f7` |
| `f3:side.1[f2:end\|f2:side.0]` | The fillet or chamfer face that replaced the edge between those two faces |
| `f4:side.1[f2:side.1]` | A shell's inner wall following `f2:side.1` |
| `f5:wall.0[f2:side.3]` | The wall an extrude swept from the edge of its first face that's against `f2:side.3` |
| `f5:end[f2:end]` | The far end of the extrude of face `f2:end` |
| `f2:end{f6:side.1}` | The piece of `f2:end` that touches `f6:side.1`, where a cut has left several |
| `f2:side.0{f4:region.1.side.0,f4:region.2.side.0}` | The piece that touches both, where no one face tells it apart |
| `f4:side.0~1` | Piece 1 by where it is, where nothing it touches tells it apart |
| `f4:side.0#1` | Face 1 by where it is, as files written before 2026-11-20 count them. Still read, no longer written |

`face_keys(body)` gives each face a key, and `find_faces(body, key)` goes the other way. `{"on_face": key}` and `{"between": [key, key]}` take keys, so a
fillet can round one copy. `shell` and `draft` still take plain names, and refuse a key.

- **A whole round face is one face.** The kernel keeps a whole cylinder, cone, sphere or turned face as two halves, and a key picks both,
  as nothing but where the kernel put its seam tells them apart. The same goes for any faces with the same name, on one surface, that meet:
  they're one piece. So a rim between such a face and another is one edge, `{"between": ["f2:end", "f4:side.0"]}`.
- **A piece is told apart by what it touches,** not where it is, so that it keeps its key when a dimension moves pieces past each other, or
  another piece comes or goes. What it touches is named without saying which piece, and faces from earlier features are chosen first, as what
  a part started as lasts longer than what was done to it later.
- **A key for one piece that comes to fit several is refused,** saying it can't tell which was meant, rather than being read as all of them.
  So is a key whose piece has gone.
- **A key is worked out from the model and isn't stored,** except where a selection uses one. It adds nothing to files that don't.
- **A copy number stays with the copy,** so `@f5.1` stays the first copy when the pattern's count or spacing changes, and a key to a copy that
  a smaller count leaves out is refused.
- **Position is the last resort,** `~1`, for pieces that touch the same things, such as the two halves of a slot's wall that a bore cuts in
  two. It counts only the pieces that agree on everything else, by their place in the surface's own coordinates, which move with the part:
  first coordinate, then second, then third, to 10 nanometres. It goes wrong if a dimension moves them past each other along the coordinate
  that decides.
- **A face merged across a mirror plane** keeps the original's key, since it's now both.
- **Faces that became one,** as walls drawn as several lines in a row do at the next Boolean, go by the first one's name. A pick by another's
  name finds the whole face, as long as no face has that name itself. A [query](#queries) doesn't, and nor does a pick once a later cut has
  left the face in pieces.

## Sketch regions

```json
{"outer": <shape>, "holes": [<shape>, ...], "repeat": <repeat>}
```

| Shape `type` | Fields |
|---|---|
| `rect` | `x y` (default 0), `w h` |
| `rounded_rect` | `cx cy` (default 0), `w h r`. With `r` half of `w` or `h` it's a slot, and each side that's left keeps its number |
| `circle` | `cx cy` (default 0), `r` |
| `polygon` | `points`: a list of `[x, y]` |
| `path` | `start`, `moves`: `{"line_to": [x, y]}`, `{"arc_to": [x, y], "center": [x, y], "ccw": true}`, or `{"spline_through": [[x, y], ...]}`, a smooth curve on from where the path is. Closes itself with a line if needed. |
| `ellipse` | `cx cy` (default 0), `rx ry`, `degrees` (default 0) to turn it |

Repeats make copies, each of which counts as its own region:

- `{"type": "circular", "count": n, "radius": r, "start_degrees": a}`: the region is drawn centred on
  the sketch origin and moved out to evenly spaced angles.
- `{"type": "grid", "nx": a, "ny": b, "dx": x, "dy": y}`: copies from where the region is drawn.

## Edge selections

| Form | Meaning |
|---|---|
| `"all"` | Every edge. A fillet or chamfer leaves out those that are smooth all along, such as a loft's seams, and is refused if there's no other. Picked in any other way they're left out too, and the step's notes say so |
| `{"between": ["f2:end", "f2:side.0"]}` | Edges between two named faces, or faces two keys pick |
| `{"between": [a, b], "ends": [c]}` | Where faces `a` and `b` meet more than once: the place whose ends touch `c` |
| `{"between": [a, b], "nth": 1}` | Where nothing at the ends tells them apart: place 1 by where it is, as for `~1` above |
| `{"on_face": "f2:end"}` | Edges bounding a named face |
| `{"near": [x, y, z], "tolerance": d}` | Edges whose midpoint is within `d` (default 0.001) |
| `{"in_box": [[x, y, z], [x, y, z]]}` | Edges whose midpoint lies in a box |
| `{"parallel": [x, y, z]}` | Straight edges along a direction |
| `{"radius": r}` | Circular edges of a radius |
| `{"any": [...]}`, `{"both": [...]}` | Union and intersection of selections |
| `{"query": Q, "count": [4, 4]}` | Whatever a question finds: see [Queries](#queries) |

A place where two faces meet is a chain of edges on one curve, end to end, such as both halves of a rim, and a selection picks all of it.

**What an app saves for a click** is what `edges_list` gives as each edge's `select`: the two faces' names if they meet nowhere else, their keys
if the names fit other places, `ends` or `nth` if even the keys do, and `near` only for a sheet's open edge, which has one face.

**A list of picks needs each one.** In `{"any": [...]}`, a pick that names something, `between`, `on_face` or `near`, and picks nothing now
makes the feature refuse, naming the pick, rather than leaving that edge out without saying so. A query that asks for whatever fits,
`radius`, `parallel` or `in_box`, may pick nothing. A selection on its own that picks nothing is refused, as before.

## Queries

Edges and faces can be asked for by what they are, and not by name: "the top edges of the lid", "the walls of all M3 holes". The document keeps the
question, and the kernel answers it at every rebuild, in the model as the feature finds it. Any [edge selection](#edge-selections) can be one:

```json
{"id": 7, "type": "chamfer", "edges": {"query": {"both": [{"on": {"hole": "M3"}}, {"on": {"face": "f2:end"}}]}, "count": [4, 4]}, "distance": 0.5}
```

And so can the list of faces that a feature works on, `open` of a `shell` and `faces` of a `draft`, `delete_face`, `thicken`, `copy_faces`, `extrude` and `convert`:

```json
{"id": 8, "type": "shell", "open": {"faces": {"most": [0, 0, 1], "of": {"facing": [0, 0, 1]}}, "count": [1, 1]}, "thickness": 2}
```

`count` can be left out. It's the fewest and the most the query may find, from 1 up. The `find` tool tries a query out.

**Edges,** after `"query"`. `Q` is another of these, and `F` one for faces.

| Form | Finds |
|---|---|
| `"all"` | Every edge |
| `{"between": [a, b]}`, `{"on_face": a}`, `{"near": p, "tolerance": d}`, `{"in_box": [p, q]}`, `{"parallel": d}`, `{"radius": r}` | As in an [edge selection](#edge-selections). A name whose face has gone finds nothing here |
| `{"on": F}` | Edges of any of these faces |
| `{"between": [F, F]}` | Edges between one of the first faces and one of the second. A face's name can stand for either |
| `{"curve": "line"}` | By the curve `edges_list` gives: `line`, `circle`, `ellipse`, `traced` or `spline` |
| `{"length": x}` | Edges this long, to 0.0001 mm |
| `{"convex": true}` | Edges with less than half a turn of material round them, as a box's are. With `false`, the inside corners. One that faces go smoothly over, to within 0.06 degrees, is neither, and nor is a sheet's boundary |
| `{"made_by": 6}` | Edges of the faces feature 6 made |
| `{"body": "f6"}` | Edges of this [part](#bodies) |
| `{"most": [0, 0, 1], "of": Q}` | Of these edges, those furthest along a direction, **each by its lowest point along it** |
| `{"longest": Q}`, `{"shortest": Q}` | Of these edges, by the length in `edges_list` |
| `{"tangent_to": Q}` | These edges, and those that carry on smoothly from them, as a fillet's `propagate` follows them |
| `{"not": Q}`, `{"any": [Q, ...]}`, `{"both": [Q, ...]}` | All but these, those in any, and those in every one |

**Faces,** after `"faces"`, and wherever an edge query has `F`:

| Form | Finds |
|---|---|
| `"all"` | Every face |
| `{"face": "f6:end"}` | By name or [key](#face-keys) |
| `{"surface": "plane"}` | By the surface `faces_list` gives: `plane`, `cylinder`, `cone`, `sphere`, `torus`, `extrusion`, `revolution` or `free-form` |
| `{"radius": x}` | Cylinders, spheres and cones, by the radius `faces_list` gives |
| `{"facing": [x, y, z]}` | Flat faces that face this way, out of the part |
| `{"hole": "M3"}` | The bores of the holes of a size, whatever [hole](#holes) features made them. `{"hole": {"metric": "screw_d"}}` follows a parameter |
| `{"made_by": 6}` | The faces feature 6 made |
| `{"body": "f6"}` | Faces of this part |
| `{"touching": F}` | Faces that share an edge with any of these, without these |
| `{"most": [0, 0, 1], "of": F}` | Of these faces, those furthest along a direction, **each by the center `faces_list` gives** |
| `{"largest": F}`, `{"smallest": F}` | Of these faces, by the area `faces_list` gives |
| `{"not": F}`, `{"any": [F, ...]}`, `{"both": [F, ...]}` | As for edges |

Every number can be an expression over parameters. A direction can have any length.

- **The topmost edges are those that lie at the top.** `most` for edges goes by each edge's lowest point along the direction, exactly, along curves too. So
  an upright edge that only reaches the top isn't among them, though its upper end is as high as any. `{"most": [0, 0, 1], "of": "all"}` on a box
  finds the four edges round its top face. To get the upright ones, ask for them: `{"parallel": [0, 0, 1]}`.
- **Ties are all taken:** whatever is within 0.0001 mm of the best, or 0.0001 mm² for areas.
- **A round rim or face the kernel keeps in two halves is one,** for `count` too. A form that goes by something the halves differ in finds the whole if
  it finds either: `length`, `longest` and `shortest` go by the lengths `edges_list` shows, which for a whole rim are its halves', and
  `largest` and `smallest` by the areas of the halves. The lines where such halves meet, which `edges_list` has as well, are never found.
- **`made_by`** goes by names: the faces called `f6:...`, wherever patterns and mirrors have copied them. For a pattern or a mirror, it's the copies it made and not
  what it copied. So with a hole `f2` that `f3` patterns, `{"made_by": 2}` finds all of them, `{"made_by": 3}` the copies, and
  `{"both": [{"made_by": 2}, {"not": {"made_by": 3}}]}` the first one. A face keeps its name when a later feature cuts it, and a fillet's faces are the fillet's.
- **`hole`** goes by the feature's `size`, not by what the bore measures, and finds the wall at the hole's own diameter: not a counterbore, countersink, drill point or floor.
  A clearance hole and a tapped one of a size both have it, and so do copies. `1/4` finds holes of either thread, and
  `1/4-28` only of that one. A hole given by `diameter` alone has no size.
- **Where a query looks** is where its feature could take edges or faces from. With `bodies`, that's those. Without:

  | Feature | Looks on |
  |---|---|
  | `fillet`, `chamfer` | Edges between two faces, on solids, and on sheets if it finds none there |
  | `draft`, `delete_face` | Solids, and sheets if it finds none there |
  | `shell`, `convert` | Solids. `bend_edges` looks on the part whose faces are kept |
  | `flange`, `hem`, `join` | Sheet metal parts |
  | `extend` | The boundaries of sheets |
  | `thicken`, `copy_faces` | All parts and sheets |

  An extrude's `faces`, a sweep's path, and lines, axes, planes and projected edges come from everything there is, whatever `bodies` says. So `{"most": [0, 0, 1], "of": "all"}` is the
  top of the tallest part, and with `{"both": [..., {"body": "f2"}]}` inside `of` the top of that one.
- **A query that finds nothing fails its feature,** and so does a number outside `count`. The error says what it finds, and for nothing, which parts of a `both` find
  nothing by themselves. The step has the same as data beside its `error`:
  `"query_fault": {"query": Q, "found": 5, "expected": [4, 4], "which": [...], "empty": [...]}`, with a selection for each edge in `which`, or a key for each face, up to 200,
  `expected` only if there's a `count`, and `empty`, the parts of a `both` that find nothing, only if there are any.
- **It names what it names.** A feature in `made_by`, `body` or a face's name has to come before, and can't be deleted while the query names it. If it's
  suppressed, the query finds none of its faces. A `hole` names no feature.
- **In place of a list, a query is one entry.** Walls an extrude makes from faces a query finds are all `f9:wall.0`, told apart by their keys.
- **In a list of edges,** `{"any": [...]}` outside a query, a query can stand beside picks, as for a `join`, whose edges go in the order listed. Each has to find something.
- **At most** 32 deep and 1000 parts.

## Bodies

A body is a part: one connected solid, with any voids inside it, or a connected [sheet](#sheets). This works as Onshape's parts and merge scope do.

- **A feature acts on all the bodies unless it lists them,** in `bodies`, which is Onshape's merge scope: `{"id": 8, "type": "extrude", "mode": "remove", "bodies": ["f3.2"], ...}`. It leaves alone any it doesn't reach.
- **`mode`** says what a new solid does to them. `add` joins whatever it touches, into one under the first one's name, and if it touches nothing it's a new part. `remove` and `intersect` cut what they reach, and a part with nothing left is gone. `new_body` joins nothing, so that parts can touch or overlap. Regions of one sketch join if they touch, and are separate parts if they don't. Each solid of a STEP file is a part.
- **Features that pick faces or edges** work on whichever parts those are on.
- **A part's name** is the feature that made it, and which of that feature's parts it is, counting from 0: `f3` for the first or only one, and `f3.2` for the third. Whatever is done to it later, it keeps that name. Copies that a `pattern` or `mirror` with `"mode": "new_body"` makes go copy by copy: of two parts, `f5` and `f5.1` are the first copy of each, and `f5.2` and `f5.3` the second, so a higher `count` leaves the names there were.
- **A cut that splits a part** leaves the name on the piece with the most faces from before, or the larger of those, and the others are named for the feature that split it. So after a change that swaps which piece that is, the names swap too.
- **A change to one part leaves the others alone,** when what comes after names which parts it acts on. A feature with no list depends on all of them.

## Extrude regions and ends

An extrude can choose what it takes and where it stops, as Onshape's can. These are all optional, and an extrude without them is written as it always was.

**`regions`** takes these regions rather than whatever its sketch gives, so that one sketch can feed many extrudes without changing it. Ids are from the `sketch_arrangement` tool, and last through changes to the sketch's dimensions.

```json
{ "id": 5, "type": "extrude", "sketch": 2, "regions": ["r0123456789ab", {"sketch": 3, "region": "r00000000abcd"}], "length": 10, "mode": "new_body" }
```

A plain id is from `sketch`, and `{"sketch", "region"}` is from any constrained sketch before it, in which case `sketch` can be left out. Each goes along its own sketch's normal, and regions that touch become one part. A region that has gone fails the feature, saying what's there, and so does a sketch that's suppressed.

**A revolve takes `regions` the same way.** With an `axis`, the axis is drawn in the revolve's `sketch`, or the first region's sketch if that's left out, and a region from another sketch has to lie in the same plane, facing either way. One that doesn't is refused, saying how far off it is. Without an `axis`, each region goes around its own sketch's Z axis. A second sketch's faces are named `f5:region.1.side.N`, as an extrude's are.

**So do a sweep, a helix, a fill and sheet metal.** Left out, or empty, it's all of `sketch`, and `sketch` can be left out where every region says its own. Each region goes from its own sketch's plane, wherever that is, and a second sketch's faces are named `f5:region.1.side.N`:

- **Sweep:** steps go from the region's own sketch, along its normal, as an extrude's length does. A path of curves or edges is where it's drawn, so it has to have an end in the plane of each region's sketch, or if it's closed, cross it. One region can go from each end. A region whose plane doesn't fit is refused, saying which sketch it's from and how far off the path is.
- **Helix:** every region goes round the one axis.
- **Fill:** a sheet for each, in its own sketch's plane.
- **Sheet metal:** a plate from one region. More are refused. Its sketch can have other regions and open lines in it, which it leaves alone.

These four refuse a region picked twice.

### A region by a point in it

`{"sketch": 4, "inside": [12, 4]}` picks whichever region of the sketch that point is in, in place of a `region` id, wherever a region is picked: in `regions`, in a loft's sections, and with `"imprint": true` or `"here"` among the regions [a face's edges](#regions-with-the-edges-of-a-face) close. A constrained sketch's own `picked_regions` takes `{"inside": [12, 4]}` beside its ids.

```json
{ "id": 5, "type": "extrude", "sketch": 4, "regions": [{"sketch": 4, "inside": [12, 4]}, "r0123456789ab"], "length": 10, "mode": "new_body" }
```

- **The point** is two numbers in the sketch's own coordinates. They can't be expressions, as no place in a constrained sketch can.
- **It's kept as the point,** and looked up in the solved sketch at each rebuild. So when a dimension moves another region under it, that's the one it picks. An id stays with its region, and is the better choice where dimensions change a lot.
- **In a hole of a region it isn't in that region,** but it can be in the one that fills the hole.
- **On a boundary,** to within 1e-7 mm, it picks neither side, and in no region it picks nothing. Both fail the feature, saying which regions there are.
- **Two picks that come to one region** are refused, whether both are points or one is an id.

### Regions with the edges of a face

A sketch on a face, by `on_face` or `on_plane`, can have the face's edges close its regions, so that a line from edge to edge cuts the face in two without the outline being drawn again. Nothing is added to the sketch. `"imprint": true` on a pick says it's one of those, for everything that takes `regions` and for a loft's sections, next to ordinary picks of the same sketch if need be:

```json
{ "id": 6, "type": "extrude", "regions": [{"sketch": 4, "region": "r0123456789ab", "imprint": true}, "r00000000abcd"], "sketch": 4, "length": 10, "mode": "new_body" }
```

The ids are from `sketch_arrangement` with `"imprint": true`. The edges are those of the face as the features before the sketch leave it, holes and cuts included. Where the face's name covers several faces, it's all of them that lie in the sketch's plane. Construction geometry takes no part, as ever.

`"imprint": "here"` in place of `true` takes the edges the face has at the feature that picks, as the features before that one leave it. So a boss or a cut made after the sketch closes regions too, and the sketch stays where it is in the history. The ids are from `sketch_arrangement` with `"imprint": true` and `"edges_at"` in its context, the place in the history of the feature that picks. The sketch is taken as it was built, at its own place. The feature is built again when those edges change, and fails, saying so, when the face is gone by then or no longer in the sketch's plane. One feature can have picks of both kinds.

- **A region the edges don't touch** is the sketch's own, with the id it has without them. So is one the sketch closes by itself with curves lying on the edges: where a curve lies on an edge, it's the curve that counts.
- **A region with an edge on its boundary** has `"imprint": true` and an id made from the sketch's curves and the names of the edges round it, and never from an order. An edge's name is the [keys](#face-keys) of the two faces it's between. Ids last through changes to dimensions and to the rest of the part. Where the same curves and edges go round several regions, they're told apart by what the edges run between, and failing that by their order along the sketch's curve and how many there are, so that one more or one fewer makes the pick fail rather than land on another region.
- **`"face_only": true`** marks one with no curve of the sketch on its outline or holes, and **`"off_face": true`** one that isn't on the face: in a hole of it, or beside it. The others add up to the face.
- **A segment** of an edge has `"edge"`, a selection that picks the edge, where a curve's has `"entity"`.
- **Ends are joined to an edge** within 1e-7, as to another curve. A line that stops shorter closes nothing there, and is listed in `ignored`.

A pick that has gone fails its feature, saying which regions there are. The features that pick such a region are rebuilt when an edge of the face changes; a sketch nothing picks one from is built, and stored, as it always was.

A wall swept from an edge follows no curve of the sketch, so it's named by the edge: `f6:edge_wall.0[f2:end|f2:side.3]`, with the faces either side in the brackets as in any [key](#face-keys). The number is the sketch's place among those the feature takes from, 0 for the first. A thin wall's other side is `f6:inner.edge_wall.0[...]`. Walls on several pieces of one edge share a name, and so do the walls of two regions on the same edge. The sketch's curves keep the names they have without the edges, and numbers for them stay as they were.

### Regions cut by other sketches

The lines of other sketches in the same plane can cut a sketch's regions too. `"with"` on a pick lists those sketches, for everything that takes `regions` and for a loft's sections, with an id or a point, and with or without `"imprint"`:

```json
{ "id": 36, "type": "extrude", "regions": [{"sketch": 34, "region": "r0123456789ab", "imprint": "here", "with": [19]}, {"sketch": 34, "inside": [12, 4], "with": [19, 23]}], "length": 10, "mode": "new_body" }
```

The list is part of the pick, so a region never changes because a sketch is added. Neither its order nor a repeat means anything, and it's written in order. The ids are from `sketch_arrangement` with the same `"with"` in its context, and the same `"imprint"`.

- **Which sketches.** Constrained ones in the plane of the sketch they cut, within 1e-7 mm over all that's drawn in them. Where their own origin is, how they're turned and which side they face doesn't matter. Each has to come before the feature that picks. It can come after the sketch it cuts, which stays as it was built. The feature refers to them all: none can be deleted or moved after it, and it's built again when one of them changes. One that's suppressed or out of the plane fails the feature, which names it. A list with the sketch itself in it, or something that isn't a constrained sketch, is refused.
- **Which curves.** All that would make regions in their own sketch: drawn and projected ones and the outlines of texts, and no construction geometry. What a sketch picks in `picked_regions` doesn't matter here. Where curves run together, the sketch's own counts, then the others' in the order of their ids, and an edge of the face last.
- **A region none of the others' curves touch** is the one there is without them, id and all. One with such a curve on its outline or a hole has an id made from the curves round its outside, the others' by sketch and entity. As with a face's edges, regions with the same curves round them are told apart by their order along a curve and how many there are.
- **An area with only the others' curves round it,** such as a circle of theirs, is one of the regions as well, in the sketch's outline or out of it.
- **A segment** from another sketch has `"sketch"`, that sketch's id, beside `"entity"`: `{"entity": 7, "sketch": 19, "type": "line", ...}`. Without `"sketch"`, it's the sketch's own.

A wall swept from another sketch's curve is named by it: `f36:sketch_wall.0[f19:side.7]` for entity 7 of the sketch `f19`, written as a wall swept from that sketch would be. The number is the place of the sketch that's cut among those the feature takes from, 0 for the first. A thin wall's other side is `f36:inner.sketch_wall.0[...]`. The other walls keep the names they have without it.

**`end`** says where it stops, in place of `length`. If there's a `length` as well, it's kept, unused, for going back to it.

| `end` | Stops |
|---|---|
| `"blind"` | At `length`. This is the default |
| `"through_all"` | Past every part it acts on. A new solid stops flush with the furthest |
| `"up_to_next"` | At what's in the way among the parts it acts on, on every face it meets. Where that's one surface, it's followed past its edges and over a hole through it. A cut goes on through the material to the nearest surface of its far side. If it goes through a part it doesn't act on, the step's notes say so |
| `{"type": "up_to_next", "among": "all"}` | The same among all the parts there are, whichever it acts on. Not for a cut, or a hole. `"scope"` is the default |
| `{"type": "up_to_face", "face": "f1:end"}` | At that face's surface, extended as far as it needs to be, if it's a plane, cylinder, cone, sphere or torus. A spline or free-form face of a solid isn't extended: the whole outline has to meet that face, and nothing else of its part before it. `face` can also be a [plane](#planes): `"top"`, `"front"`, `"right"`, a plane feature's id, like `4`, or `{"point": [x, y, z], "normal": [x, y, z]}` |
| `{"type": "up_to_part", "part": "f3"}` | At that part, on every face of it that's in the way, going on past anything else |
| `{"type": "up_to_vertex", "vertex": {"faces": [...], "near": [x, y, z]}}` | At a plane through the vertex those faces share, square to the direction. `near` says which if they share several. `edges_list` gives these for each edge's ends as `start_vertex` and `end_vertex` |
| `{"type": "up_to_vertex", "vertex": {"point": [x, y, z]}}` | The same, through a place |

**`"opposite": true`** goes the other way. An end behind the sketch is refused, and the message says so. The far end is named as a blind extrude's is, however it's shaped: `f5:end` going forward, and `f5:start` in the opposite direction, as the kernel names caps by where they are.

### Extruding faces

**`faces`** takes flat faces of parts, by name or [key](#face-keys), as Onshape's extrude takes faces as well as sketch regions. It can be on its own, with no `sketch`, or with `regions` or a `sketch`, whose regions go as they always did. Each face goes along its own outward normal, holes and all, so the top of a block goes up and its side goes sideways. `start`, `end` and `opposite` work as they do for a sketch, with the face where the sketch would be: `"opposite": true` and `"mode": "remove"` cut into the part. `faces` can be a [query](#queries) too: `{"faces": {"facing": [0, 0, 1]}}`.

```json
{ "id": 6, "type": "extrude", "faces": ["f2:end", "f3:side.1"], "length": 5, "mode": "add" }
```

The new faces are named by this feature, as a sketch's are, and their keys say where each came from:

| Name | Key | Face |
|---|---|---|
| `f6:end`, `f6:start` | `f6:end[f2:end]` | The far end and the near one, holding the face they came from |
| `f6:wall.0` | `f6:wall.0[f1:side.3]` | A wall swept from an edge of the faces picked by the first entry in `faces`, holding the face across that edge. `wall.1` is for the second entry, and so on |

A name that picks several faces, such as a patterned boss's top, extrudes them all, and their walls share the entry's `wall.N`. A face two entries pick goes once, named for the first. A whole circle's edge gives two half walls, as a whole circle always gives two half faces, and they're one face with one key.

With `"mode": "add"`, a wall that carries straight on from a face of the part, as the walls over a block's top do, becomes part of that face, which keeps its name. So `f6:wall.0` names only the walls that stand out on their own, and with `new_body` or `surface` it names them all.

A face has to be flat: a curved one is refused, saying which, and so is one that has gone. Its edges can be anything. Lines, arcs, ellipses and splines go exactly. An intersection curve held as samples, such as where a plane cuts a free-form face or the rim a shell leaves on a loft, has no exact form, so its wall is swept from a smooth spline that keeps within 2e-8 mm of it. With `add` the new wall and the face it carries on from share the edge itself, so a bore carried on this way is flush.


### Lofts

Besides `sections`, a loft can take:

| Key | Value | What it does |
|---|---|---|
| `from` | a point: `[x, y, z]`, `"origin"`, a part's corner `{"faces": [...], "near": [x, y, z]}` as `vertices_list` gives it, or a sketch's point `{"sketch": 4, "point": "7"}` | Starts at that point, before the first section, as a cone starts at its tip. `sections` can then be a single outline |
| `to` | a point, as `from` | Ends at that point, after the last section |
| `closed` | `true` | Goes on from the last section back round to the first, as a ring, with no caps. At least three sections, and no points or ends. Guides for one go all the way round and close, as a circle does, starting anywhere |
| `guides` | a list of sketch ids | Each open chain of curves in each sketch is a guide the sides follow. A guide has to run through every section's outline, crossing each section's plane on its outline, and to the point if there is one. Where it meets an outline between corners, the outline is cut there. Either way round will do |
| `start`, `end` | `"normal"`, `{"normal": 1.5}`, `"round"` or `{"round": 1.5}`, or `"free"`, the default | `normal`: leave the first section, or come into the last, square to its plane. `round`: round over a point at that end, as a dome does, level there. The number is how hard it pulls, an expression above 0 and at most 100: at 1, as fast as going straight from end to end |

```json
{ "id": 9, "type": "loft", "sections": [5], "to": [0, 0, 30], "end": "round" }
{ "id": 10, "type": "loft", "sections": [5, 6, 7, 8], "closed": true }
{ "id": 11, "type": "loft", "sections": [5, 6], "guides": [12], "start": {"normal": 1.5} }
```

**What goes with what.** A loft matches its sections by itself. Corners go to corners, by the turn that fits best. To a circle
or an ellipse they go straight out: to the place at the angle the corner is at round its own section's middle, so a square to
a circle has no twist, whichever way either was drawn. To another smooth outline, such as a rounded rectangle, they do too,
and its own joints go straight out to the sides of the outline with corners, so a rectangle to a rounded rectangle has twelve
sides. A smooth outline with exactly as many joints as the other has corners is matched to it one to one.

**A section can be a part's flat face,** with its holes, by name or [key](#face-keys), in place of a sketch or beside others:
`{"face": "f2:end"}`, with a `start` if need be. The loft follows the face wherever it goes. If it's the first section, the
sides are `wall.0`, told apart by what was across each edge, as an extruded face's are. Not for a thin loft.

```json
{ "id": 16, "type": "loft", "sections": [{"face": "f2:end"}, {"face": "f4:start"}], "mode": "add" }
```

To turn a loft from there, give a section a `start`: a point on its outer outline, written as `from` and `to` are.

```json
{ "id": 14, "type": "loft", "sections": [5, {"sketch": 6, "start": [15, 0, 40]}] }
{ "id": 15, "type": "loft", "sections": [{"sketch": 5, "start": {"faces": ["f2:side.0", "f2:side.1", "f2:end"]}}, {"sketch": 6, "region": "r...", "start": {"sketch": 6, "point": "7"}}] }
```

An edge of the loft runs from each start to the next section's, and the rest of each outline, and its holes, follow round from
there. The point has to be on the outline to a thousandth of the outline's size. The nearest place on it is taken, or a corner
that's that near. One section's is enough: a section without one takes its corner that turns least from its neighbours', or if
it's smooth, the place that does. So a square to a circle is turned by the circle's `start` alone, and a `start` where the loft
goes anyway changes nothing. A thin loft takes starts on what's drawn, and turns both sides of its wall. They're refused along
with `guides`, which already say what goes with what, between open curves, which are matched by their ends, and on a thin loft
through several outlines a section or along open curves.

The sections are still gone through exactly: guides bend what's between them, and set ends only change how it leaves
them. A loft leaves an end the way its guides do, so with a `normal` end every guide has to leave that section square, and
with a `round` one come level to the point, or it's refused, saying by how many degrees one is off. A thin loft's guides run
through the outline or curve that's drawn, and both sides of its wall follow them, as far off as they are at the sections.
Where a section holds several, each guide belongs to the one it meets, and bends only that one's wall. A thin loft goes to a
point too, on its own and not along guides: see [Thin walls](#thin-walls).

With `"mode": "surface"`, the sections can all be open curves in place of outlines, for a sheet between them: the first
curve of each sketch, then the second, and so on, the same number in each. Which way each is drawn doesn't matter: the first
says which way the sheet faces, as an extruded one would, and the others are turned to match it. It takes everything in the
table:

```json
{ "id": 12, "type": "loft", "sections": [5, 6], "guides": [7, 8], "mode": "surface" }
{ "id": 13, "type": "loft", "sections": [5], "to": [0, 0, 30], "mode": "surface" }
```

- **Two profiles and two rails** is the first of these. A guide can meet the curves anywhere, at their ends too, and there
  the sheet's side is the guide, exactly. Between two curves with a guide at both ends, it's the Coons patch the four bound.
  Before the first guide and past the last, the sheet moves as that guide does. A guide between the ends cuts a face in two,
  and a sharp corner in one splits the faces there, as for outlines.
- Each guide has to meet every curve, within a millionth of the loft's size, and is refused if it doesn't, saying where it
  crosses that section's plane and how far off the curve that is, or how far short of the plane it stops. One that runs along
  the curves' ends at one section has to at every section. Where a sketch holds several curves, a guide belongs to the one it
  meets in the first section.
- With `closed`, curves are matched by which of their ends are nearer, one to the next, or by their guides. A ring that would
  come round turned over, with one side only, is refused.

### Thin walls

**`"thin": {"thickness": t, "side": "inside"}`** on an extrude makes a wall along the sketch's outlines and open curves, in place of its regions, as Onshape's thin extrude does: a ring round each outline of each region it takes, and a strip along each open curve of a whole sketch, with square ends. `side` is `inside` (the default), into the region an outline goes round, or to the left of an open curve as it's drawn; `outside`, the other way; or `both`, half each way. Everything else about the extrude, its `regions`, `end`, `opposite` and `mode`, works as it does without it, so a thin cut `through_all` makes a groove.

```json
{ "id": 4, "type": "extrude", "sketch": 3, "length": 20, "thin": {"thickness": 1.5, "side": "both"} }
```

A `revolve`, a `sweep` and a `loft` take `thin` too, and do with the walls what they do with regions: turn them round the axis, take them along the path, or go through them section by section.

- **Revolve:** an open curve from the axis, square to it, turns into a cup with a floor: its wall's end there lies on the axis. One that leaves the axis at a slant, or any wall that reaches across it, is refused.
- **Sweep:** a circle makes a tube, and an open curve a strip or a gutter. A bend tighter than the wall reaches round is refused.
- **Loft:** each section's walls are made in its own plane, as thick as it says there, and the loft goes through them: the first wall of each section, then the second, and so on, so each section needs the same outlines and curves in the same order, and a section that has an outline where the first has an open curve is refused, saying which. Between sections the wall is what the loft makes of them, so where the loft runs at a slant to its sections, its wall is thinner than `thickness` measured square to it.
- **Loft to a point:** each section holds one outline. The outline and the point are what's drawn, and the wall stays about as thick across, in the sections' planes, right up to its tip, so an `inside` wall's hollow stops short of the point, in a point of its own, and the tip above that is solid. The hollow ends where the loft is only just wide enough for the wall: a circle of radius r to a point is a cone in a cone, the hollow stopping `thickness` / r of the way short. An `outside` wall keeps the drawn shape as its hollow, right to the drawn point, and its outside goes on past it by the same rule, so the part is taller than what's drawn, by `thickness` / r. `both` does each by half. Over a `round` end, the two sides' tips are `thickness` apart instead. An open curve's wall can't go to a point, as it would have to thin to nothing.

```json
{ "id": 7, "type": "loft", "sections": [5, 6], "thin": {"thickness": 1.5} }
```

For a revolve and a sweep, the sketch's plane is square to the wall, so the wall is `thickness` thick everywhere.

Each curve is moved sideways exactly: a line along its normal, an arc to a larger or smaller radius about the same center. Where the moved curves part at a corner, each is carried on to where they cross, so a wall's corners stay sharp, and where they overlap, each is cut back to the same point. A wall follows lines and arcs, and a spline or an ellipse is refused, as one moved sideways isn't one. So is a wall thicker than an arc is round, a corner so sharp that its outside would reach out more than 50 times the thickness, and a wall too thick for a segment between two corners, whose other side would run backwards: each says where. It can't take a part's `faces`, or make a surface.

The faces on the right of a curve, as drawn, keep the names an extrude would give them, so on an outline that's the side away from the region. Those on its left are named `inner.` and the same, and a strip's ends after its first and last segments:

| Name | Face |
|---|---|
| `f4:side.3`, `f4:hole.0.side.1`, `f4:region.1.side.0` | The wall's side to the right of that segment |
| `f4:inner.side.3`, `f4:inner.hole.0.side.1`, `f4:region.1.inner.side.0` | Its side to the left |
| `f4:start_of.side.0`, `f4:end_of.side.4` | The ends of a strip along an open curve that starts with segment 0 and ends with segment 4 |
| `f4:start`, `f4:end` | The ends of the extrude, as always |

A constrained sketch's segments are its entities, so a wall's faces follow them through changes to its dimensions. One sketch can give a thin feature at most 200 regions and open curves.

## Ribs

A rib is a wall along each of a sketch's open curves, `thickness` thick, half each side, that runs until it meets the parts it acts on, and is joined to them, as Onshape's rib is.

```json
{ "id": 7, "type": "rib", "sketch": 6, "thickness": 2, "direction": "parallel", "flip": true }
```

With `"direction": "parallel"`, the default, it runs across from each line in the sketch's plane: to the line's left as it's drawn, or its right with `flip`, and is as thick across the plane. That's a gusset: sketch a line across the corner of a bracket on the plane through its middle, and the rib fills the triangle between the line and the bracket. It follows straight lines, and an arc or a spline is refused. With `"direction": "normal"` it runs along the sketch's normal, or against it with `flip`, and follows lines and arcs: a line sketched on an open box's rim gives a rib down to its floor.

With `extend`, the default, each curve's ends carry straight on until they meet the parts too, so a line short of a box's walls still reaches them. Without it the rib stops where the curve does. Each rib is what's left of a slab along its curve once the parts are cut out of it, next to the curve, so a curve that runs into a part stops there. One that runs on past the parts without meeting them is refused, saying which way it went, rather than left sticking out, and so is a curve inside a part. Its faces are named as a [thin wall's](#thin-walls) are: `side.N` and `inner.side.N` on its two faces along segment N, and `start` on the face where it begins: in the sketch's plane for a rib along the normal, and along the line for one across from it.

## Holes

A hole feature drills a hole at each of a sketch's points, or at points on a plane, as Onshape's does, and cuts them from the
parts it acts on.

```json
{"id": 7, "type": "hole", "sketch": 6, "style": "counterbore", "size": "M6", "end": "through_all"}
{"id": 8, "type": "hole", "plane": "f2:end", "points": [[10, 10], ["w - 10", 10]], "size": "M5", "tapped": {"depth": 10}, "depth": 14}
```

- **Where.** A constrained sketch's points: those `points` names, as constraints name them, so a circle's center or a line's end
  will do, or with no `points` every point entity in it. Or `[x, y]` points on any [plane](#planes): on a face's plane, they move
  with the face. Or places on a cylinder's `face`, by its name or key: see below. Each hole goes in against the sketch's or the plane's normal, which for a face's plane is into the part, or along
  it with `opposite`.
- **In the middle of something round.** Any of a plane's `points` can name it instead of saying where it is, as a
  [line](#planes) does: `{"axis_of": "f2:side.1"}` with a round face's name or key, `{"axis_of": {"between": ["f2:end",
  "f2:side.1"]}}` with a round edge, picked alone, or `{"sketch": 4, "line": 9}` with a sketch's circle or arc. The hole goes
  where its axis meets the plane, and so stays in the middle when the part changes. Part of a circle will do, as at an end
  rounded by two fillets. The axis has to be square to the plane, and anything that has none is refused. Kernels from before
  2026-12-29 don't open a document with such a point.
- **On a cylinder's face.** `{"type": "hole", "face": "f2:side.3", "points": [[20, 90]], ...}` puts a hole 20 along the axis and 90
  degrees round it, square to the face, into the part: toward the axis on a shaft, away from it in a bore. Along is measured from the
  axis's `point` and the way its `direction` goes, and round from its `zero`, all as `faces_list` gives them, counterclockwise looking
  against the direction. So holes stay where they are along and round when the radius changes. In Rust, `on_cylinder` gives both for a
  point picked on the face. A place off the face's end is refused; one where something has been cut from the face isn't, and the hole
  starts at the next material. `from_sketch` isn't for these.
- **Where it starts.** Where its axis first meets the parts, going in, even if the sketch is above the part or inside it: then
  it's where the axis comes out behind the sketch. On a curved or slanted face, its top, at its widest, carries on back from
  there as far as the face it goes in through stands proud within that width, and a fiftieth more, so it opens cleanly. On a flat
  face square to it, nothing is carried back. Something standing over the hole is left alone, and all beyond it on that side:
  a face that, going out from the axis, rises steeper than 80 degrees, such as a wall or a rib with a draft, which the hole
  undercuts if it's wider than the floor at the wall's foot. A countersink carries on back as a cylinder at its
  diameter, not as its cone, which would cut a slanted face ever wider. With `from_sketch` it starts at the sketch's plane
  instead, and goes no further back; one that would then leave a sealed hollow inside a part is refused.
- **What it's like.** `simple`, `counterbore` (`cbore_diameter`, `cbore_depth`), `countersink` (`csink_diameter`, and
  `csink_angle`, default 90, or 82 for an inch size), `spot_face` or `counterdrill`. A spot face is `cbore_diameter` wide and
  `cbore_depth` deep, or without that only as deep as it takes to leave a flat all round, and at most a twentieth more: a face
  falling away steeper than 80 degrees is taken for the edge of what's to be flat. On a face already flat it has to be given.
  A counterdrill is a wider hole, `cbore_diameter`, to `cbore_depth` at its full width, whose drill point, `csink_angle` (default
  118), leads into the hole's own; no table gives one. `diameter` is the hole's own. A blind hole has a drill point, `tip_angle` degrees (default 118), or
  a flat bottom at 180. A `size` fills in whatever isn't given, from the tables below: `M6`; `#10`, `1/4` or `1 1/4`, with a thread
  as `1/4-20 UNC`, `1/4-28` or `1/4 UNF`, coarse if it's not said; or a pipe thread, `1/4 NPT`, `G 1/4` or `Rp 1/4`, for a tapped hole.
  `{"metric": "screw_d"}` is a metric screw by its diameter, which can be an expression, so that the size follows a parameter: 5
  is M5. One the tables don't have is refused, with the nearest ones.
- **Tapped.** `"tapped": true`, or `{"pitch": p, "depth": d}`, needs a `size`. It's drilled at the tap drill, and the thread
  isn't modelled: it's in the outcome's `holes`, with its size, pitch and depth, as a cosmetic thread. The pitch is the size's
  coarse one by default. A fine one takes ISO 2306's drill for it, and one ISO 2306 doesn't list for the size is drilled at the
  major diameter less the pitch, with a note saying so. An inch or a pipe thread's pitch is in its size, and can't be given apart.
  A taper thread is drilled straight, for tapping without reaming, and says `tapered`. The thread goes as deep as the hole by default, or through.
- **How deep.** `"end": "blind"` with `depth`, measured from where the hole starts to the end of its full diameter, the drill
  point going on past it; `through_all`; or `up_to_next`, through the first wall it meets: as deep as rays down its middle and
  in two rings of 24 round it find that wall's far side, and half way on to what's behind. A blind hole deeper than the part
  along its axis goes through, as asked, and the feature notes it. Parts that touch are one wall. If what's behind
  comes within the hole's width before the wall ends all round, as with a hole half over a step, it's refused.
- **Up to something.** `"end"` can be `{"type": "up_to_face", "face": ...}`, a face's name or key or a plane, `{"type": "up_to_part",
  "part": "f3"}` or `{"type": "up_to_vertex", "vertex": ...}`, as an extrude's `end` takes them. The hole ends on that surface,
  extended as far as it needs, with no drill point past it, so `tip_angle` does nothing. Up to a part is up to the first of its
  faces the hole meets, and another part than the one it starts in. The surface can be a plane, cylinder, cone, sphere or torus, all
  of the hole's top has to be on one side of it, and it isn't cut from the part it goes up to. If that's where the material ends, the
  callout says `through`.
- **Names.** Holes are numbered by their point's entity id when the feature takes every point of a sketch, so that deleting
  one doesn't renumber the others, and otherwise by their place in `points`, from 0, as first given.
  When an edit changes `points`, the holes that stay keep their numbers, and a new one gets a number that none has had. The feature
  then says so itself: `numbers` is `{"1": 0, "3": 2}` for a sketch's points, those that have gone among them, in case they come
  back. For points on a plane or a cylinder it's a list, one for each point, and `gone` has the others, as
  `{"at": [30, 10], "number": 1}`. There, a point with other coordinates is the same hole moved if the list is as long as it was, and
  a new hole otherwise. An app that keeps features itself has to keep these two fields. An edit that leaves both
  out carries the numbers over. One that gives either is taken as it says, and `null` stands for none, which is how to take an edit
  back exactly. Neither is written while the numbers are only the holes' places in the list. Hole 7's faces are `bore.7` (its own diameter),
  `cbore.7` and `cbore_floor.7` (a spot face's too, and a counterdrill's wall), `csink.7` (its cone, and the cylinder carried back
  from it, or a counterdrill's cone), `tip.7` (a drill point),
  `floor.7` (a flat bottom, or the end of one that goes up to something) and `top.7` (the end of the top carried back, which shows only where something stands over the
  hole, as the ceiling of what the hole takes from under it). Two points at the same place make one hole,
  and the feature notes it.
- **Callouts.** The outcome's `holes` list each hole: where it starts, which way it goes, and what a drawing would say, such
  as `M6 clearance, ⌀6.6 through, counterbore ⌀11 6.4 deep` or `M6×1 tapped 12 deep, drill ⌀5 15 deep, 118° point`, or `1/4-20 UNC tapped through, drill ⌀5.1 through`, always in
  millimetres. One that ends on a slant or a curve is `⌀8 30 deep on its axis, ending on the face f2:side.3`.

| Size | Clearance, close / normal / loose | Tap drills (pitch) | Counterbore ⌀ × depth | Countersink ⌀ |
|---|---|---|---|---|
| M1.6 | 1.7 / 1.8 / 2 | 1.25 (0.35) | 3.5 × 2 | |
| M2 | 2.2 / 2.4 / 2.6 | 1.6 (0.4) | 4.4 × 2.4 | |
| M2.5 | 2.7 / 2.9 / 3.1 | 2.05 (0.45), 2.15 (0.35) | 5.5 × 2.9 | |
| M3 | 3.2 / 3.4 / 3.6 | 2.5 (0.5), 2.65 (0.35) | 6.5 × 3.4 | 6.94 |
| M4 | 4.3 / 4.5 / 4.8 | 3.3 (0.7), 3.5 (0.5) | 8 × 4.4 | 9.18 |
| M5 | 5.3 / 5.5 / 5.8 | 4.2 (0.8), 4.5 (0.5) | 10 × 5.4 | 11.47 |
| M6 | 6.4 / 6.6 / 7 | 5 (1), 5.2 (0.75) | 11 × 6.4 | 13.71 |
| M8 | 8.4 / 9 / 10 | 6.8 (1.25), 7 (1), 7.2 (0.75) | 15 × 8.6 | 18.25 |
| M10 | 10.5 / 11 / 12 | 8.5 (1.5), 8.8 (1.25), 9 (1), 9.2 (0.75) | 18 × 10.6 | 22.73 |
| M12 | 13 / 13.5 / 14.5 | 10.2 (1.75), 10.5 (1.5), 10.8 (1.25), 11 (1) | 20 × 12.6 | 27.21 |
| M14 | 15 / 15.5 / 16.5 | 12 (2), 12.5 (1.5), 12.8 (1.25), 13 (1) | 24 × 14.6 | 31.19 |
| M16 | 17 / 17.5 / 18.5 | 14 (2), 14.5 (1.5), 15 (1) | 26 × 16.6 | 33.99 |
| M20 | 21 / 22 / 24 | 17.5 (2.5), 18 (2), 18.5 (1.5), 19 (1) | 33 × 20.6 | 40.71 |
| M24 | 25 / 26 / 28 | 21 (3), 22 (2), 22.5 (1.5), 23 (1) | 40 × 24.8 | |
| M30 | 31 / 33 / 35 | 26.5 (3.5), 27 (3), 28 (2), 28.5 (1.5), 29 (1) | 50 × 31 | |
| M36 | 37 / 39 / 42 | 32 (4), 33 (3), 34 (2), 34.5 (1.5) | 58 × 37 | |

The first tap drill is for the coarse pitch, the default. Each column is from a standard, read on 2026-11-22 from a copy or a
reproduction of it: clearance holes are ISO 273's fine, medium and coarse series; pitches and tap drills are ISO 2306's tables 1
and 7; a counterbore is DIN 974-1:2008's series 1, for an ISO 4762 socket head cap screw with no washer; a countersink is
DIN 74:2003's form F, 90°, for an ISO 10642 countersunk socket head. DIN 974-1 leaves a counterbore's depth to the designer and
recommends the head's height, which for ISO 4762 is the size, and an allowance: 0.4 from M3 to M6, 0.6 from M8 to M20, 0.8
at M24 and 1 at M36, as one table of depths gives them, and M5's also a second source; 0.4 below M3 and 1 at M30 are assumed.
So a head sits just under the face, and a
countersunk head too, as form F is a little wider than the head. There's no countersink where form F has none. Where each
was read, and how sure each is: [KNOWN_LIMITS.md](KNOWN_LIMITS.md#holes).

Inch sizes, in inches but for the tap drills, which ISO 2306 gives in millimetres, each after its threads per inch:

| Size | Clearance, close / normal / loose | UNC: drill | UNF: drill | Counterbore ⌀ | Countersink ⌀, 82° |
|---|---|---|---|---|---|
| #0 | 0.067 / 0.076 / 0.094 |  | 80: 1.25 |  | 0.138 |
| #1 |  | 64: 1.55 | 72: 1.55 |  | 0.168 |
| #2 | 0.094 / 0.102 / 0.116 | 56: 1.85 | 64: 1.9 | 3/16 | 0.197 |
| #3 |  | 48: 2.1 | 56: 2.15 | 7/32 | 0.226 |
| #4 | 0.120 / 0.128 / 0.144 | 40: 2.35 | 48: 2.4 | 7/32 | 0.255 |
| #5 | 0.141 / 0.156 / 0.172 | 40: 2.65 | 44: 2.7 | 1/4 | 0.281 |
| #6 | 0.154 / 0.170 / 0.185 | 32: 2.85 | 40: 2.95 | 9/32 | 0.307 |
| #8 | 0.180 / 0.196 / 0.213 | 32: 3.5 | 36: 3.5 | 5/16 | 0.359 |
| #10 | 0.206 / 0.221 / 0.238 | 24: 3.9 | 32: 4.1 | 3/8 | 0.411 |
| #12 |  | 24: 4.5 | 28: 4.7 |  |  |
| 1/4 | 0.266 / 0.281 / 0.297 | 20: 5.1 | 28: 5.5 | 7/16 | 0.531 |
| 5/16 | 0.328 / 0.344 / 0.359 | 18: 6.6 | 24: 6.9 | 17/32 | 0.656 |
| 3/8 | 0.391 / 0.406 / 0.422 | 16: 8 | 24: 8.5 | 5/8 | 0.781 |
| 7/16 | 0.453 / 0.469 / 0.484 | 14: 9.4 | 20: 9.9 | 23/32 | 0.844 |
| 1/2 | 0.531 / 0.562 / 0.609 | 13: 10.8 | 20: 11.5 | 13/16 | 0.938 |
| 9/16 |  | 12: 12.2 | 18: 12.9 |  |  |
| 5/8 | 0.656 / 0.688 / 0.734 | 11: 13.5 | 18: 14.5 | 1 | 1.188 |
| 3/4 | 0.781 / 0.812 / 0.906 | 10: 16.5 | 16: 17.5 | 1 3/16 | 1.438 |
| 7/8 | 0.906 / 0.938 / 1.031 | 9: 19.5 | 14: 20.4 | 1 3/8 | 1.688 |
| 1 | 1.031 / 1.094 / 1.156 | 8: 22.25 | 12: 23.25 | 1 5/8 | 1.938 |
| 1 1/8 | 1.156 / 1.219 / 1.312 | 7: 25 | 12: 26.5 |  | 2.188 |
| 1 1/4 | 1.281 / 1.344 / 1.438 | 7: 28 | 12: 29.5 |  | 2.438 |
| 1 3/8 | 1.438 / 1.500 / 1.609 | 6: 30.75 | 12: 32.75 |  | 2.688 |
| 1 1/2 | 1.562 / 1.625 / 1.734 | 6: 34 | 12: 36 |  | 2.938 |
| 1 3/4 |  | 5: 39.5 |  |  |  |
| 2 |  | 4.5: 45 |  |  |  |

Clearance holes are ASME B18.2.8's least diameters, and tap drills ISO 2306's tables 3 and 4. A counterbore is for an ASME B18.3
socket head cap screw, as deep as its head is high, which is the size, so the head is level with the face. A countersink is as wide
as a B18.3 flat countersunk head is at its sharp corner. Where a cell is empty, no source was found, and the hole's own dimensions
have to be given.

| NPT | Threads per inch | Drill, in |
|---|---|---|
| 1/8 | 27 | R (.339) |
| 1/4 | 18 | 7/16 |
| 3/8 | 18 | 37/64 |
| 1/2 | 14 | 23/32 |
| 3/4 | 14 | 59/64 |
| 1 | 11.5 | 1 5/32 |
| 1 1/4 | 11.5 | 1 1/2 |
| 1 1/2 | 11.5 | 1 47/64 |
| 2 | 11.5 | 2 7/32 |
| 2 1/2 | 8 | 2 5/8 |
| 3 | 8 | 3 1/4 |
| 3 1/2 | 8 | 3 3/4 |
| 4 | 8 | 4 1/4 |

| G, Rp | Threads per inch | G drill, mm | Rp drill, mm |
|---|---|---|---|
| 1/8 | 28 | 8.8 | 8.6 |
| 1/4 | 19 | 11.8 | 11.5 |
| 3/8 | 19 | 15.25 | 15 |
| 1/2 | 14 | 19 | 18.5 |
| 5/8 | 14 | 21 |  |
| 3/4 | 14 | 24.5 | 24 |
| 7/8 | 14 | 28.25 |  |
| 1 | 11 | 30.75 | 30.25 |
| 1 1/4 | 11 | 39.5 | 39 |
| 1 1/2 | 11 | 45 | 45 |
| 1 3/4 | 11 | 51 |  |
| 2 | 11 | 57 | 56.5 |

NPT's drills are those for tapping without reaming first; G's and Rp's are ISO 2306's tables 5 and 6.

## Gears

```json
{"type": "gear", "module": 1, "teeth": 24, "width": 8}
{"type": "gear", "plane": "f1:end", "center": ["a / 2", 0], "module": "m", "teeth": "z", "width": "b", "backlash": 0.05,
 "helix_angle": 15, "hand": "left", "bore": 5, "phase": "180 / z", "mode": "new_body"}
{"type": "gear", "module": 1, "teeth": 48, "width": 8, "internal": true, "rim": 3}
```

A gear with involute teeth. Every number can be an expression.

| Field | Default | What |
|---|---|---|
| `plane` | `"top"` | Any [plane](#planes), as a hole's. The teeth start on it and go along its normal |
| `center` | `[0, 0]` | The axis, in the plane's coordinates |
| `module` | needed | In mm. For a helical gear it's square to the teeth |
| `teeth` | needed | A whole number, 3 to 500 |
| `width` | needed | In mm, along the axis |
| `pressure_angle` | 20 | In degrees, 10 to 35, square to the teeth as the module is |
| `profile_shift` | 0 | In modules, -3 to 3. In a ring, above 0 moves the teeth outward, so a ring and a planet with the same shift stay as far apart as without |
| `backlash` | 0 | In mm: how much thinner each tooth of this gear is along the pitch circle. A pair's play is the sum of both gears' |
| `helix_angle` | 0 | In degrees at the pitch circle, 0 to 45 |
| `hand` | `"right"` | Or `"left"`. Two outside gears in mesh have opposite hands, and a ring and its planet the same |
| `addendum` | 1, or in a ring what's below | In modules |
| `dedendum` | 1.25 | In modules |
| `root_fillet` | 0.38 modules, or 0.3 in a ring, or as much as fits | In mm. For an outside gear, it's the rounding of the rack that cuts it |
| `bore` | none | A diameter, for an outside gear |
| `internal` | false | A ring with its teeth inside. It takes one of the next two |
| `outer_diameter` | | The ring's |
| `rim` | | How thick the ring is outside its root circle |
| `phase` | 0 | In degrees, counterclockwise about the plane's normal, also with `opposite` |
| `opposite` | false | Goes against the plane's normal |
| `mode` | `"add"` | `add`, `remove`, `intersect` or `new_body` |

- **Outside teeth are what a rack cuts,** rolling round the gear: involute flanks, and feet as the rack's rounded tips leave
  them. Few teeth are undercut, below 17 or so at 20 degrees, and the step's `notes` say which `profile_shift` avoids it.
- **A ring's teeth** have an arc at each side of the gaps' floors. A whole module of `addendum` would run into the feet of a
  gear that meshes with it, so the default is as much as clears one with the default sizes: 0.836 for 48 teeth, and at most 1.
- **How close it is.** Flanks and feet are fitted within 5e-8 mm of the true curves, and a helical gear's faces within
  5e-8 mm more. Tips, floors, bore and rim are exact cylinders.

### Phase

At phase 0 the middle of **tooth 1** is on the plane's x axis from the center, and for a ring the middle of **gap 1**. Tooth or
gap k is at `phase + (k - 1) * 360 / teeth`. For a pair on one plane, with `d` the direction in degrees from the first one's
center to the second's:

- Two outside gears: `p2 = d + 180 + ((d - p1) * z1 - 180) / z2`
- A planet `p` in a ring `r`, `d` from the ring's center: `pp = d - (d - pr) * zr / zp`, or the ring's from the planet's,
  `pr = d - (d - pp) * zp / zr`

They share the play evenly on both sides, and hold for any teeth, shifts and `d`. Turning the first gear by `t` turns the second by
`-t * z1 / z2`, and a planet by `t * zr / zp`. In a planetary set each planet's phase comes from the sun's, and the ring's from
any one planet's, with planets where `(zs + zr) * angle / 360` is a whole number.

The centers are `m * (z1 + z2) / 2 / cos(helix)` apart, or `m * (zr - zp) / 2 / cos(helix)` in a ring, for shifts that add up to
0, or in a ring are the same. For others MCP's `gears_list` works the distance out with `pair`, and in Rust `GearCallout::meshing` does.

### A gear's faces

`f1:start`, on the plane, `f1:end`, `f1:tip`, all the tips together, `f1:bore` and `f1:rim` are the same for any number of
teeth. By tooth, from 1, there are the flanks `f1:left.3` and `f1:right.3`, seen with the plane's normal toward you and the
tooth's tip up, their feet `f1:left_foot.3` and `f1:right_foot.3`, and `f1:root.3`, the floor of the gap after tooth 3
counterclockwise. In a ring, gap 3 comes after tooth 3. One tooth's tip alone is `f1:tip@f1.3`. A helical gear's teeth that
wind on past half a turn are in several faces: the ones after the first are `f1:left.3@f1.1` and so on, and a tip's number goes up by
the number of teeth.

The outcome's `gears` list each gear, and each copy of one, with its numbers, center, axis, and the direction of tooth 1, where
they are after moves and mirrors. A mirror image has the other hand, and a scaled gear isn't listed.

## Sheets

A sheet is an open surface that's a body of its own. It has faces and edges like any body, and no inside: its volume is zero unless it closes. An edge with a face on only one side is its boundary. See [SHEET_BODIES_DESIGN.md](SHEET_BODIES_DESIGN.md).

**Making one:**

| Feature | What it makes |
|---|---|
| `fill` | A flat sheet for each of a sketch's regions |
| `extrude`, `revolve` with `"mode": "surface"` | The sides of what a region's outline sweeps, with no ends, and a sheet from each open curve in the sketch |
| `sweep`, `loft`, `helix` with `"mode": "surface"` | The sides of what they'd have made, with no ends. A `loft` also goes [between open curves](#lofts) |
| `copy_faces` | A copy of faces from a solid or another sheet |
| `import_step` | A file holding only surfaces comes in as sheets, in any mode. With `"mode": "surface"` it takes the surfaces from beside a file's solids, and leaves the solids |

Each connected piece is a body of its own, and each depends on nothing else in the document. A sheet from an open curve faces to the right of the way the curve runs, seen from along the sketch's normal, and its faces are named for their segments, as on a solid: `f3:side.0`.

**An open curve** in a plain sketch is a region whose `outer` is an `open_path`, with `start` and `moves` as a `path` has them, and nothing else in the region. In a constrained sketch it's any curves that close nothing, joined end to end into chains. A chain stops where three curves meet, so that no edge has three faces. A constrained sketch's open curves are refused, as they always were, unless a `surface` feature uses that sketch.

**Keeping out of the way.** A feature with no `bodies` acts only on solids, as Onshape's merge scope does, so a sheet lying around doesn't get in the way of a cut or a fillet. `transform`, `thicken`, `copy_faces`, `sew`, `trim`, `extend` and `mutual_trim` take sheets as well, and a `pattern` or `mirror` of a feature that made one makes more. `fillet`, `chamfer`, `draft` and `delete_face` go where the edges or faces they pick are: on sheets if that's where all of them are, and otherwise on the solids among them, leaving the sheets alone unless `bodies` names them. A sheet can be named in `bodies` by anything, as `offset` needs, and what needs a solid then refuses it, saying so: `shell`, which has no inside to hollow and points to `thicken`, and `remove`, `intersect` or `add` when they reach it.

**From a sheet to a solid.** `thicken` takes a sheet's faces by name, or with `"faces": []` and `bodies`, all the faces of the sheets it names. `sew` joins sheets along boundaries that run together, cutting an edge to fit where one runs along part of another, and turning over whatever faces the wrong way. If nothing is left open, what comes out is a solid. Otherwise it's still a sheet. It keeps the first one's name.

**Cutting.** `trim` cuts a sheet where a solid's surface, a plane or a sketch's outline crosses it. A piece keeps its face's name, and a sheet cut in two is two bodies. `outside` is what's outside a solid or a sketch's regions, or on the side a plane's normal points to, and `inside` is the rest. A sheet lying exactly on a solid's face or a plane isn't inside, so it's with `outside`, and the two parts always make up the sheet. With `both`, the part outside keeps the sheet's name. By a sheet, `outside` is what's in front of it, the way its faces face, and `inside` what's behind it. It has to reach right across, or be let to with `extend`. A sheet it doesn't reach isn't on either side of it: it's left as it is, or refused if it was named.

`mutual_trim` cuts two crossing sheets by each other and joins one part of each along where they cross. `keep` says which side of the tool stays of the sheet it acts on, and `keep_tool` which side of that sheet stays of the tool, `outside` being in front.

```
{ "type": "mutual_trim", "tool": "f4", "keep": "outside", "keep_tool": "inside", "bodies": ["f2"] }
```

**Extending.** `extend` moves edges of a sheet's boundary. A distance is measured along the surface, square to the edge: a tube's rim goes along the tube, a curved panel's straight side round the cylinder by an arc that long. Planes, cylinders, cones, spheres and tori are the same surface everywhere, so that's exact. An extruded or turned curve carries on straight from its ends, and a free-form patch straight along its tangents across the side, so either meets what was there with one tangent plane and not one curvature. The edges beside a moved one carry on as they are: a line stays straight, an arc goes on round, and one cut by a surface goes on along that surface. At a fold where only one face's edge moves, that face gets a new edge along the rest of the fold. `up_to_part` stops at the first thing it meets there, which all of each edge has to reach. A sheet that would run into itself is refused.

**Booleans.** `union` of two sheets is everything on either, once: where they lie on each other the first one's face stays, and boundaries that run together are joined. `intersect` is the area where they lie on each other, and `subtract` the first without that. What isn't a sheet is refused: a union that would put three or four faces on an edge, as where two cross, and an intersection or difference of two that only cross, which have a curve in common and no area. With a solid, `intersect` leaves the part of the sheet inside it and `subtract` the part outside. A union of a sheet and a solid is refused, and so is a sheet taken from a solid.

**Offsetting and blending.** `offset` moves a sheet along its faces' normals. Folds stay sharp, and the boundary goes straight along the normals. `fillet` and `chamfer` take the edges between a sheet's faces, and end at its boundary; the boundary edges among those picked don't count. `draft` tapers a sheet's faces as it does a solid's. `delete_face` closes the gap over a hole's or a boss's faces inside a sheet, and over a strip such as a fillet that runs across it between two faces. A flap at the edge has nothing on its far side to close toward, so it takes `"leave_open": true`, and a solid given that becomes a sheet.

## Projects and assemblies

A project is an Onshape document: tabs of Part Studios and assemblies. **A project with only one Part Studio is written as the plain document it always was,** and a reader takes either.

```json
{ "format": "coreshape-project", "version": 1, "next_id": 3, "tabs": [
  { "id": 1, "name": "Part Studio 1", "type": "part_studio", "document": { "format": "coreshape-document", "...": "..." } },
  { "id": 2, "name": "Assembly 1", "type": "assembly", "assembly": { "next_id": 7, "instances": [], "connectors": [], "mates": [], "groups": [], "relations": [] } }
] }
```

An assembly never changes a part. It holds uses of parts and where they are, so a part changed in its Part Studio changes in every assembly, what's mated to it follows, and nothing about moving an instance goes in a history. It can also have an `app`, kept for an app as a document's is.

| Thing | Fields |
|---|---|
| Instance | `id`, `name`, `source` as `{"tab": 1, "body": "f3"}` or `{"assembly": 2}`, `at` as `{"origin", "z", "x"}`, and `fixed`, `suppressed`, `locked` if true |
| Connector | `id`, `instance` as a list of ids down to a part, `on`, and `offset`, `rotation` in degrees, `flip`, `quarter_turns`, `implicit` if set |
| Mate | `id`, `name`, `type`, `a` and `b` as connectors' ids, and `offset`, `rotation`, `flip`, `quarter_turns`, `limits`, `suppressed`, `turned` if set |
| Group | `id`, `name`, `instances` as lists of ids, `suppressed` if true |
| Relation | `id`, `type`, `a` and `b` as mates' ids, its amount, and `reverse`, `offset`, `suppressed` if set |
| Pattern | `id`, `name`, `of` as top-level instances' ids, `type` `linear` with `spacing` or `circular` with `degrees`, `count` in all, the instances first, `axis` as `{"point", "direction"}` or `{"connector": id}`, and `suppressed` if true |
| Replicate | `id`, `name`, `of` as top-level instances' ids, `connector` they're placed at, `at` as a list of more `on` places on that connector's instance, or left out for every face like the connector's, and `suppressed` if true |
| Exploded view | `id`, `name`, `steps`, each `{"instances": [ids or paths], "shift": [x, y, z], "turn": {"point", "axis", "degrees"}}`, under `explodes` |
| Named position | `id`, `name`, `values`, each `{"mate": id, "dof", "value"}` in millimetres and degrees, under `positions` |

Patterns, replicates, exploded views and named positions are written only when there are some, so other assemblies save as
they did.

**A connector's `on`** is what it's found from, so it follows the part:

| `on` | Where |
|---|---|
| `{"face": "f1:end"}` | The centroid of a flat face, with z straight out of it, or the middle of a round face's axis, with z along it. `"point"` can also be `axis_start`, `axis_end` or `apex` |
| `{"face": "f1:end", "near": [x, y, z]}` | The nearest of the face's corners, edge middles and arc centers |
| `{"edge": ["f1:end", "f1:side.0"], "point": "middle"}` | On the edge between two faces: `middle`, `start`, `end`, or `center` for a round one. Its z runs along a straight edge, and along the axis of a round one |
| `{"between": ["f1:side.0", "f1:side.2"]}` | Midway between two parallel flat faces: the first's centroid moved halfway to the second's plane, z along the first's normal. For a width mate, across a slot and across a tab |
| `{"frame": {"origin", "z", "x"}}` | Just a place, in the part's own coordinates, which follows nothing |

If what it's found from has gone, that mate fails, says which face, and the rest of the assembly still solves. The first of a key's faces is used if it covers several.

**A mate's `type`** says what stays free between its two connectors, whose z axes end up pointing the same way:

| `type` | Free |
|---|---|
| `fastened` | Nothing |
| `revolute` | Turn about z |
| `slider` | Slide along z |
| `cylindrical` | Turn about z, slide along z |
| `pin_slot` | Turn about z, slide along x |
| `planar` | Turn about z, slide along x and y |
| `ball` | Any turn |
| `parallel` | Turn about z, any slide |
| `tangent` | Whatever keeps two faces touching: each connector on a face, flat, cylindrical or spherical. The other part goes outside a flat face, on the side its normal points, and round faces go outside each other; `flip` takes the other side, or one inside the other. A cylinder lies level on a plane, and two cylinders keep their axes parallel |
| `width` | Everything but `b`'s origin leaving `a`'s xy plane: with both ends `between` two faces, a tab centered in a slot |

Two faces' z axes both point out of them, so two faces need `flip` to lie against each other. `offset` is from `a` to `b` along `a`'s axes, `rotation` is about `a`'s z, and `flip` and `quarter_turns` act on `b`. `limits` is a list of `{"dof": "x", "y", "z" or "angle", "min", "max"}`, in millimetres and degrees. `turned` is how far it has turned in radians, with its turns, kept so that the next turn can be told from this one.

**A relation** ties mates' motions together, as `b = ratio * a + offset`:

| `type` | Between | Amount |
|---|---|---|
| `gear` | Two that turn | `ratio` |
| `rack_and_pinion` | One that turns, and one that slides | `distance` for each whole turn |
| `screw` | One cylindrical mate, named as both | `lead` for each whole turn |
| `linear` | Two that slide | `ratio` |

`offset` is set when it's added, from where they are, so that adding it moves nothing.

**A pattern or a replicate** makes copies of instances. Each copy's path is the pattern's or replicate's id, which copy it
is from 1, and the instance's own path, so `[12, 2, 4]` is pattern 12's second copy of instance 4. Copies are placed after
the rest is solved, from wherever their instances are, so they follow them and their mates, and they can't be mated
themselves. A pattern's axis given as a connector follows that connector's part. A replicate places each copy on its
place as the instances are placed on the connector, turned to point the way the connector does, and without `at` finds
its places itself: every other face of the connector's instance like the connector's own, a cylinder of the same radius
and the same way, a ball of the same radius, or a flat face facing the same way. Each place is found from its face's key,
so the copies follow the part when it changes.

**An exploded view** only moves what's shown. Its steps go one after another, each moving the instances it lists,
everything under them included, by its shift and turn, in the assembly's coordinates; shown part of the way through, each
step moves its share.

**A named position** keeps each top-level mate's values. Going back to one takes all of them there together, a little at a
time, and stops where other mates stop them, as taking one mate to a value does.

**A sub-assembly** is an instance of an assembly tab, and as in Onshape its mates go on working in the assembly above, so its parts can move there. Where they've got to is kept in that assembly's `moved`, by path, relative to the top-level instance they're in, so moving the instance takes them along, and how far its mates have turned there in `moved_turns`, by the sub-assembly's path and the mate's id. `fixed` counts only in the assembly it's set in. `locked` keeps the parts as their own tab solves them, moving as one. A connector reaches into a sub-assembly by a longer `instance` list, which has to go all the way down to a part.

## Drawings

A drawing is a tab of its own, as in Onshape, of a Part Studio's parts, one or all, or of an assembly as it solves. It's
made again from its source each time it's shown or written, so it follows the model.

```json
{ "id": 3, "name": "Drawing 1", "type": "drawing", "source": {"tab": 1, "body": "f2"},
  "drawing": { "sheet": "A3", "projection": "first_angle", "auto_dimensions": true, "next_id": 7,
    "views": [ {"id": 1, "type": "front"}, {"id": 2, "type": "top"}, {"id": 3, "type": "right"}, {"id": 4, "type": "iso"},
               {"id": 5, "type": "section", "point": [0, 20, 0], "normal": [0, -1, 0], "letter": "A"} ],
    "dimensions": [ {"id": 6, "view": 1, "type": "distance", "a": [0, 0, 10], "b": {"faces": ["f1:end", "f1:side.1", "f1:side.2"]},
                     "along": "horizontal", "offset": 12, "text": "<> wide"} ],
    "title": {"title": "Plate", "material": "S235"} } }
```

`source` is `{"tab": id}` for all of a Part Studio's parts, `{"tab": id, "body": "f2"}` for one, or `{"assembly": id}`.
`sheet` is `A4` to `A0` or `ANSI A` to `ANSI E`, landscape; `projection` `first_angle`, as in Europe, with the top view below
the front and the view from the right to its left, or `third_angle`, the other way round; `scale` is a number, 0.5 for
1:2, or left out for the largest standard scale at which the views fit above the title block. `language` is `de` for `SCHNITT`,
`EINZELHEIT`, `ANSICHT` and a title block in German, and a decimal comma in what's measured; without it they're in English.

| View `type` | Looks |
|---|---|
| `front`, `back` | Along +y, or -y, z up |
| `top`, `bottom` | Down, or up, y up or down |
| `left`, `right` | From -x, or +x, z up |
| `iso` | From (1, -1, 1), z up |
| `section` | The part cut by the plane through `point` square to `normal`, the half `normal` points to taken away, seen from that side, its cut faces hatched at 45 degrees, parts beside each other leaning different ways, labelled `SECTION A-A` by its `letter`, with its cutting line on a view that sees the plane edge on. `whole` lists an assembly's instances that aren't cut, as shafts, bolts and pins are drawn: `[3, [4, 1]]`, each an id, or the ids down into a sub-assembly, whose own id means all its parts |
| `detail` | At what's within a circle on the view `of`, about the model point `center`, `radius` in the model's units, the way that view looks. Twice that view's scale unless it has its own. The circle and `letter` are drawn on that view |
| `auxiliary` | Against `normal`, which the view `of` must see across the sheet, such as a slanted face's normal, so that the face shows its true shape. It's turned as if folded off that view, where an arrow and its `letter` show which way it looks |
| `flat` | At a sheet metal part laid out flat, with x and y as in its flat pattern. A line along the middle of each bend says whether what's beyond it goes up, toward you, or down, how far, and at what inner radius: `UP 90° R2`. Dimensions on it are between places on the flat part, `[x, y, z]`, not names. Not for assemblies |

A view can also have `at`, its middle on the sheet in millimetres from the bottom left, `scale`, times the sheet's, and
`hidden`, which is on for the six views and off for iso, sections, auxiliary and flat views; a detail has them as its view does.
`breaks` leaves stretches out of a long part's view: `[{"along": "horizontal", "from": [30, 0, 0], "to": [170, 0, 0]}]` takes out
what's between those two model points as the view shows them, `horizontal` or `vertical`, and leaves a gap of 3 millimetres on the
sheet with a zigzag line either side. A detail can't be broken. Seen edges are thick, hidden ones dashed, edges
where faces meet smoothly thin, and circles seen face on get center marks and axes seen side on center lines, but for faces
that go less than half round, such as fillets. Without hidden lines, only those that can be seen get them. In SVG, PDF and DXF, circles
and arcs are true ones. A tapped hole that a hole feature made has its thread drawn, as ISO 6410 does: a thin
three-quarter circle at the major diameter seen end on, thin lines seen side on or cut, with a line across where it stops, and
dashed where it's hidden.

| Dimension `type` | Measures |
|---|---|
| `distance` | Between `a` and `b`, `along` `horizontal`, `vertical` or `aligned` on the sheet, as the view shows them. To a face or an edge it's measured square to it |
| `diameter`, `radius` | The round face or edge that `near` names, in any view, or the circle seen face on nearest the point `near` |
| `angle` | Between the lines from `vertex` to `a` and to `b`, or the line through `a` and `a2` and the one through `b` and `b2`, on the side of where they cross that each reaches farther, as the view shows them. Or between the faces or edges `a` and `b`, without `vertex`. `offset` is how far its arc is past their near ends |
| `chamfer` | A chamfer seen side on, from `a` to `b`, as `2 × 45°`: its length along the edge that ran into `a`, and its angle to it. `edge` is another point on that edge; without one it's across or up the view, whichever way the chamfer goes farther |
| `ordinate` | How far each of `points` is from `origin`, `along` `horizontal` or `vertical`, all in one row with the origin's 0. Ones closer than 5 millimetres on the sheet are spread. A negative `offset` puts the row below, or to the right |

A dimension across a break says the true length. A point is `[x, y, z]`, or, for a
drawing of a part, anything a feature can name a point by (a corner as `vertices_list` gives it, or a sketch's point),
which is looked up each time. `offset` is millimetres on the sheet from what's measured to the dimension line, 10 by
default; `text` replaces the value, with `<>` in it standing for the value.

**Faces and edges by name** follow the model where a point given as numbers doesn't: `{"face": "f7:side.1"}`, by its key in
`faces_list`, or `{"edge": {"between": ["f1:end", "f1:side.0"]}}`, as a feature picks one. A distance, an angle, an ordinate, a
diameter and a radius take them; a chamfer takes points only. A flat face has to be seen edge on, and a round one stands for its axis.
A diameter named and seen side on, as a bore is in a section along it, is a line across it, `offset` past its end above or to the
right, or below or to the left if it's negative. In a drawing of an assembly, each name also says which instance it's on, with `"instance": 3`,
or `[3, 5]` for one in a sub-assembly.

**What's said of a dimension that's drawn.** A point given as numbers that's on nothing in its view any more, or partway along an
edge that runs the way it's measured, is still drawn, with a note that names the dimension. So is a diameter from a file whose
place fits several circles; a new one is refused, with the names to choose from. `Page::warnings` has these, and `Page::notes` what was left off.

A dimension that can't be drawn, as when its
point has gone, or is in what a break or a detail's circle leaves out, is left off, and said, and so is a view, such as a section
whose plane misses the part on either side. `auto_dimensions` adds each of the six views' overall width and height, and each
whole circle's diameter that isn't dimensioned already.

**Keeping part of the sheet free.** `keep_clear` is a list of boxes, each `[left, bottom, right, top]` in millimetres from the
sheet's bottom left, such as where an app puts a parts list. The layout then moves its views, all together, to the nearest place
to the middle where none of them, with its dimensions and labels, is on a box, and picks a smaller scale if there's no such place
at this one. Where the scale is given and there's none, the views stay in the middle and a note says so. A view with an `at`
goes there whatever is kept clear. Older readers ignore the field.

**Where the views went.** A laid out page says it for each view, in Rust as `Page::views` and in the MCP tools' answers as
`views`: its `id` and `type`; `at`, its middle on the sheet; `scale`, millimetres on the sheet to one in the model; `right`, `up`
and `toward`, the directions in the model that go right and up on the sheet and to the reader; `center`, the model point at its
middle, as deep as the part's middle, or on a section's plane; and `box`, its bottom left and top right corners without its
dimensions. So the model point p goes to `at + scale * ((p - center)·right, (p - center)·up)`, and the place s on the sheet is
the model point `center + ((s - at).x * right + (s - at).y * up) / scale`, or any other along `toward` from it. A detail has the
radius of its `circle` on the sheet too. A broken view has `across` and `upward`: where the view goes `from` and `to` along `right`
and `up`, and its `breaks`, each from and to, for which that formula doesn't hold: `PlacedView::to_sheet` and `to_model` do it.

The title block says `title`, `number`, `part`, `material`, `author`, `date`, `company` and `revision`, with the scale,
sheet and units, and the projection's symbol, as ISO 7200 lays them out.

## Rules a reader enforces

- A feature may only refer to features before it, including through `bodies`, and `sketch` must name a sketch.
- Parameters may refer to each other but not in a cycle.
- A version other than this reader's is refused with a message saying so.
- Everything an assembly refers to has to be there: its mates' connectors, its relations' mates, and its instances' tabs, as the right kind of tab. An id can't appear twice. A drawing's source has to be there too, as the right kind of tab, and a tab can't be deleted while a drawing shows it.

## Constrained sketches

A `constrained_sketch` feature holds a sketch drawn with constraints, which is solved at each rebuild:

```json
{"id": 1, "name": "Outline", "type": "constrained_sketch", "plane": {"origin": [0, 0, 0]},
 "sketch": {
   "format": "coreshape-sketch", "version": 1,
   "entities": [
     {"id": 1, "type": "line", "start": [0, 0], "end": [30, 1]},
     {"id": 2, "type": "line", "start": [30, 0], "end": [30, 20]},
     {"id": 3, "type": "arc", "center": [0, 0], "radius": 5, "start": [5, 0], "end": [0, 5]},
     {"id": 4, "type": "circle", "center": [10, 10], "radius": 3},
     {"id": 5, "type": "point", "at": [0, 0], "construction": true}
   ],
   "constraints": [
     {"id": 1, "type": "coincident", "a": "1.end", "b": "2.start"},
     {"id": 2, "type": "horizontal", "a": "1"},
     {"id": 3, "type": "distance", "a": "1", "value": "width / 2"}
   ]
 }}
```

A face swept from entity 7 of feature 3 is named `f3:side.7`, whatever order things were drawn in. Lines,
arcs and circles that aren't `construction` are cut at every crossing and T-junction, and each area they
enclose is a region with a permanent id. By default a sketch builds from every other level of nesting, so a
loop inside another is a hole, and a loop inside a hole starts a new region. Curves that enclose nothing
are left out without failing. A sketch with no closed region at all, such as a few points or one line to place a plane
by, or a sweep's path, still builds, so that planes, sweeps and constraints can name its points and lines. Only a feature
that needs a region from it fails: an extrude, revolve, loft, sweep, helix, fill or trim says that it needs one, and why
the sketch has none, such as a free end. To build from particular regions, list them in an optional top-level
`"picked_regions": ["r0123456789ab", {"inside": [12, 4]}]`, each by its id or [by a point in it](#a-region-by-a-point-in-it).
If one of them stops existing, the feature fails and says so. The
field is only written when something is picked, so sketches with no picks are saved as before. The geometry
is only a starting position: it needn't meet the constraints, and the nearer it is, the likelier it lands on
the solution you meant.

An arc runs counter-clockwise from `start` to `end`.

An `ellipse` has `center`, `major` (the point where its major axis ends) and `minor` (the other radius). An `elliptical_arc`
adds `start` and `end`, and runs counter-clockwise between them. `"7.major"` is the end of the major axis.

A `spline` has `points` (its control points), with optional `degree` (default 3), `knots` (default evenly spaced, and always clamped) and `weights`
(default all 1). By hand, `{"type": "spline", "through": [[0, 0], [5, 4], [10, 0]]}` makes the smooth curve through those points, and it's saved as
control points after that. `"7.p2"` is control point 2, and `"7.start"` and `"7.end"` are the first and last.

With `through_at`, a spline stays on the points it was drawn through. It's the list of their parameters, as many as control points, rising, from the first
knot to the last. The curve's places there are `"7.t0"`, `"7.t1"` and on, for constraints, dimensions and `sketch_drag`. When the sketch is solved, those that
nothing holds stay as near as they can to where they were, and the control points go where that takes them. The knots and the parameters stay as they are.
A list that doesn't settle the curve, as when they're crowded into one end of it, is refused.

An open spline of degree 2 or more may have one or two parameters fewer than control points, and then one end or both have room to turn: it can be tangent to
something while all of its points stay. The first and last parameters are still the first and last knots. With two fewer, through-point `k` between the ends
has to have a say in control point `k + 1`, and with one fewer all of them in `k + 1`, if the start has the room, or all of them in `k`, if the end does. Where one end only is tangent
to something, that's the one that turns. How far the control point beside such an end is from it stays in proportion to the way from the end to the next
through-point, so what's left is where it points. Without a tangent that's free, and told of as `"7.p1"` or the last control point but one.
Putting a knot into the first stretch, or the last, as Boehm's way does, gives an end room and leaves the curve as it is: `SplineShape::with_room`.

Without a list, it's the control points that stay put.

With `"closed": true`, a spline ends where it starts and goes on there without a corner: with the same direction and speed, and from degree 3 with the
same bend. The sketch holds it to that whenever it's solved. It needs degree 2 or more, at least three more control points than its degree, weights that
are all the same, and end knots that repeat once more than its degree and no more often. By hand,
`{"type": "spline", "through": [[30, 0], [0, 20], [-25, 0]], "closed": true}` makes the smooth closed curve through those points. Give the first one only
once. It has three control points more than points, and is kept on them: its `through_at` has each point once, `"7.t0"` being where it closes, and is the
first knot and the inner ones, each once. That's the only list a closed spline can have, and only one of degree 3 can have it. The field is only written
when it's true.

### Text

Text goes in an optional top-level list, `texts`, beside `entities`:

```json
"texts": [{"id": 9, "at": 7, "up": 8, "text": "M6 \u00d7 20\nSTEEL", "font": "sans"}]
```

Each is placed by two of the sketch's point entities, so constraints place it as they place anything: `at` is on its
baseline where its first character starts, and `up` is straight above `at`, by the height of a capital letter. A distance
between them sizes it, and making them vertical keeps it upright; turning `up` round `at` turns it. Its characters' outlines
are curves of the sketch, which make regions as any curves do: a letter is material and the inside of its loop, as in `o`, a
hole, by the usual every other level of nesting, and text inside a closed outline is a hole in it. The faces they sweep are
named by the text's id, `f3:side.9`, which is one of the sketch's entity ids. Lines after a `\n` are a line's spacing lower.
Removing either point removes the text, and removing the text removes its points.

The fonts are `sans`, the default, `sans_bold`, `sans_italic` and `sans_bold_italic`: 220 characters of Noto Sans each, printable
ASCII, Latin-1 and a few more, under the SIL Open Font License that `crates/sketch/fonts/OFL.txt` holds. A character it hasn't got is left out with a space's room,
and the sketch's feature notes it; `⌀`, which it hasn't got, is set as `Ø`. See
[KNOWN_LIMITS.md](KNOWN_LIMITS.md#text-in-sketches).

### Projected geometry

A `projected` entity is part geometry, or a curve of another sketch, seen along the sketch's normal, as Onshape's links to a part and its Use make: a point on a
part's corner, or a part's edge brought in as a curve. It's worked out again at every rebuild, from the model as it stands just
before the sketch, so whatever holds to it follows the part when the part changes.

```json
{"id": 9, "type": "projected", "from": {"vertex": {"faces": ["f2:end", "f2:side.0", "f2:side.1"], "near": [x, y, z]}}}
{"id": 10, "type": "projected", "from": {"edge": {"between": ["f2:end", "f2:side.0"]}}, "construction": false,
 "geometry": {"type": "line", "start": [0, 0], "end": [40, 0]}}
```

- **`from`** is a vertex, as `vertices_list` gives it and an extrude's `up_to_vertex` takes it, or an edge selection that picks
  one edge, as `edges_list` gives it in `select`, or all the pieces of one line, circle or ellipse, if they meet end to end.
  Or it's a curve or point of an earlier constrained sketch: `{"sketch": 1, "entity": 5}` for the whole entity, and
  `{"sketch": 1, "entity": "5.start"}` for one of its points, by the names constraints use. It follows that sketch as solved,
  whatever plane either is on, and construction geometry and projected entities can be used too. The outline of a text can't.
- **What it becomes:** a vertex is a `point`. An edge is whatever its projection is: a `line`, an `arc` or `circle`, an `ellipse`
  or `elliptical_arc`, or a `spline`. An edge seen end on is a `point`, and a round edge seen edge on is a `line` over as far as
  it reaches. The kernel splits a whole circle into halves, so one half of a hole's rim is an arc, and
  both picked together, as with `between` alone, are a `circle`. An intersection curve the kernel only holds as samples comes in as a spline within 2e-8 mm of it.
- **It's fixed.** It takes no freedom, nothing in the sketch moves it, and `sketch_drag` refuses to drag it. A constraint between
  two of them that doesn't already hold can't be met, and says so.
- **Constraints use it like anything else,** with its parts: `"10"`, `"10.start"`, `"10.end"`, `"10.center"`. So a point
  coincident with a corner or on an edge, tangent to a rim, and dimensions to a part all work. A point can be on an edge that
  comes in as a spline too. A tangency with one works only at its ends, and a distance to the whole of one is refused.
- **It's construction unless `"construction": false`.** Then it's one of the sketch's curves and can bound regions, as Onshape's
  Use does, and a face swept from it is named for it: `f5:side.10`.
- **`geometry`** is where it was when the sketch was drawn, so it belongs with the sketch's own curves, and a file keeps it as it
  is while the part changes. What the sketch is built from is where the parts put it now. One without it is given its place by
  the first rebuild that gets to it, and solving it alone says to give the sketch tools a `"context"`. The sketch these give back
  has everything where it is now: write its projected entities and its own curves back together, never one without the other.
- **Things stay on the side of it they were drawn on.** A line drawn 3 to the left of an edge stays 3 to its left wherever the
  edge goes, also past where the line was drawn, and a circle drawn round a rim stays round it. It goes for distances and
  tangencies to points, lines, circles and arcs, and for a line tangent to an ellipse. If that can't be, the sketch is refused.
- **If what it comes from has gone,** or an edge selection picks no edge or several, the sketch fails and says which entity, as a
  gone region does. Deleting the features it projects from is refused while the sketch is there.

**Reference dimensions.** Any dimension can carry `"reference": true`. It then reports what the geometry measures and takes no
part in solving. Solving writes the measured value into it, and a file may leave `value` out.

**References.** `"7"` is a whole entity. `"7.start"`, `"7.end"`, `"7.center"`, `"7.major"`, `"7.p2"` and `"7.t2"` are its parts. `"origin"`,
`"x_axis"` and `"y_axis"` are fixed reference geometry, and so is anything [projected](#projected-geometry) from a part.

| Constraint `type` | Fields | Meaning |
|---|---|---|
| `coincident` | `a`, `b` | Two points together, or a point on a line, circle, arc, ellipse or spline (`b` is the whole edge). A line counts as infinite, and an arc as its full circle. A spline, whether drawn or [projected](#projected-geometry), counts only between its ends, and doesn't take its own control points. |
| `horizontal`, `vertical` | `a`, optional `b` | A line, or two points level or upright with each other |
| `parallel`, `perpendicular` | `a`, `b` | Two lines |
| `tangent` | `a`, `b` | A line and a curve, or two curves. If they share an end through a coincident constraint, they are tangent there. |
| `equal` | `a`, `b` | Two lines of one length, or two curves of one radius |
| `midpoint` | `point`, `line` | A point at the middle of a line, or halfway along an arc, whose id goes in `line` too |
| `concentric` | `a`, `b` | Two curves with one center |
| `symmetric` | `a`, `b`, `about` | Two points mirrored about a whole line, or through a point |
| `normal` | `a`, `b` | A line through a curve's center, or two curves crossing at right angles |
| `fix` | `what`, `at` | Holds something at the values in `at`: x, y for a point; both ends for a line; x, y, radius for a circle; those then both ends for an arc |
| `distance` | `a`, optional `b`, `value` | A line's length (`b` absent), or between any two of a point, a line and a circle or arc. To a circle or arc, it's the gap to the curve, with an arc counting as its full circle. Between two lines, it's from the middle of `a` to `b`, so add `parallel` for the usual meaning. With a `b`, the value can be 0: two points in one place, a point on the line or curve, or a line or circle touching a circle. |
| `horizontal_distance`, `vertical_distance` | `a`, `b`, `value` | `b.x - a.x` or `b.y - a.y`, which may be negative |
| `major_radius`, `minor_radius` | `of`, `value` | An ellipse's or elliptical arc's radii |
| `radius`, `diameter` | `of`, `value` | A circle or arc. Positive. |
| `angle` | `a`, optional `b`, `value` | Degrees, counter-clockwise from line `a`'s direction to line `b`'s. With `a` alone: from +x to a line, or an arc's span. |

A `value` is a number or an expression over the document's parameters.

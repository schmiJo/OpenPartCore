# The MCP server

`crates/mcp` is an MCP server, so an AI agent can model with the kernel and see the result. It speaks JSON-RPC 2.0, one
message per line, on stdin and stdout.

```sh
cargo build --release -p coreshape-mcp
claude mcp add coreshape -- "$PWD/target/release/coreshape-mcp" --root /path/to/a/work/folder
```

For another MCP client, the command is `coreshape-mcp --root <folder>` with no other setup. Files are read and written only
under the root, which is the current folder unless given. A path that leaves it, directly or through a link, is refused.

## Tools

| Tool | What it does |
|---|---|
| `format_guide` | The fields of every feature, constraint and edge selection |
| `document_new`, `document_open`, `document_save`, `document_show` | The whole document. `document_show` with `omit_texts_over` gives a large text, such as an imported STEP file's, by its size and SHA-256, and `document_open` takes the text back in `blobs`: see [FILE_FORMAT.md](FILE_FORMAT.md#features). The text keeps its SHA-256, so it's worked out once. `document_open` keeps what the open document built for every feature the new one has with the same id and the same inputs, so opening a document again builds only what differs, and lets go of the rest before it builds anything |
| `parameter_set`, `parameter_remove` | Named values and expressions. `values` sets several at once, all or none |
| `feature_add`, `feature_edit`, `feature_rename`, `feature_suppress`, `feature_delete`, `feature_move`, `features_list` | The history. Each change rebuilds and reports what happened, with `upto` only [through some feature](#showing-a-change-while-a-value-is-dragged). `feature_add` with an `id` puts a deleted feature back under the id it had, as an undo does, refused if a feature has that id, and what it built when it was deleted comes back with it if nothing it depends on has changed. What the last eight deleted features built is kept for that |
| `document_edit` | Several changes at once, all or none, with one rebuild: see [below](#several-changes-at-once) |
| `rebuild` | Each feature's state, and the solid's volume, area, size and validity, or with `"mass": false` all but volume and area. `upto` shows an earlier state. A feature that built but has something to say, such as the parts of a STEP file it left out and why, has `notes`, and they're in the summary's `notes` too |
| `mass_properties` | The volumes and areas that a `rebuild`, `document_open` or change with `"mass": false` left out: the solid's, and with several bodies each one's. See [below](#leaving-out-volumes-and-areas) |
| `bodies_list` | With several bodies: each one's id, its `name` where it has one, such as a STEP part's, what made it, volume, area, faces and size |
| `faces_list` | Stable names, surface type, area, center, normal, radius, and a round face's axis. The area is exact where `surface` is `plane`, `cylinder`, `cone`, `sphere` or `torus`, and approximate for any other, from its facets and up to about 1% off. With several bodies, whose each is, and `body` keeps to one |
| `edges_list` | Stable names, curve type, length and ends, the length measured along the curve itself, a selection ready to use in a fillet or chamfer, and each end named as `up_to_vertex` takes it. `body` keeps to one |
| `find` | Edges or faces by what they are, for trying a [query](FILE_FORMAT.md#queries) out before a feature keeps it: `{"edges": Q}` or `{"faces": F}`, with `count`, and `before`, a feature's id, for the model as that feature finds it. Gives `[{"select", "name", "body", "midpoint"}]` for edges and `[{"key", "name", "body", "center"}]` for faces, each whole one once, in the order of `edges_list` and `faces_list`. `[]` if nothing fits, and an error if it isn't as many as `count` says |
| `chamfer_sides` | Which face each of a chamfer's [two distances](FILE_FORMAT.md#chamfers-with-two-distances), or a fillet's two radii, is along, edge by edge: takes `edges`, `flip`, `flipped` and `propagate` as the chamfer does, and `before`, a feature's id, for the model as that feature finds it |
| `export` | STEP, STL or the native format. Every body, or the one `body` names. STEP has each part's name, and its color if `part_colors` gives one |
| `render` | A PNG: iso, front, back, left, right, top, bottom, four views at once, or any angle. Optional face labels, one tint per face, a color for each part, and highlighted faces and edges |
| `sketch_solve`, `sketch_drag`, `sketch_regions`, `sketch_arrangement` | The sketch solver, without changing the document. `sketch_arrangement` lists every closed region with its id, and the curves that make none. With `"imprint": true` and a `context` on a face, the edges of that face close regions too, as it is at the sketch, or with `"edges_at": m` in the context, which goes only with `"imprint": true`, as the features before `m` leave it: see [FILE_FORMAT.md](FILE_FORMAT.md#regions-with-the-edges-of-a-face). With `"with": [19]` in the context, with or without `"imprint"`, the curves of those constrained sketches cut the regions too, wherever they are in the history, but before `m` if that's given: see [FILE_FORMAT.md](FILE_FORMAT.md#regions-cut-by-other-sketches). A sketch with [projected](FILE_FORMAT.md#projected-geometry) entities takes `"context": {"plane": placement, "position": n}`, `n` being where the sketch is or will go in the history, and they're put where the parts made by the features before `n` put them. `plane` defaults to XY and `position` to the end, and `plane` can be `{"on_plane": 4}`, a plane as a sketch's can |
| `flat_pattern` | A sheet metal part laid out flat: the `frame` it lies in, with z into the sheet, its `outline` and holes as lines and arcs in that frame's x and y, each of its `bends` with its name, middle `line`, `degrees`, inner `radius`, `direction` (`up` or `down`), the `width` of its strip and its `k_factor`, and its `size`, `area`, `thickness` and `k_factor`. `body` picks a part, and without it there has to be only one. `path` also writes it as a DXF, on the layers `OUTLINE`, `HOLES`, `BEND_UP` and `BEND_DOWN`. `upto` gives it as the history stood after that position. See [Sheet metal](FILE_FORMAT.md#sheet-metal) |
| `bends_list` | The table of a sheet metal part's bends: each one's name (`bend`, such as `f3:bend.0`), `degrees`, `radius`, `k_factor`, `direction`, `length`, the `width` of its strip, `pieces` if something is cut right across it, and in `own` which sizes it's been given for itself. `body` and `upto` as for `flat_pattern` |
| `bend_edit` | Gives one bend, by its name, a `bend_radius` or `k_factor` of its own, then rebuilds. Left out, one stays as it is, and `null` puts it back to its feature's or part's |
| `planes_list` | Top, Front and Right, then each plane feature and each sketch, in history order: its id, name, type, `plane_type`, position and state, and where it is, `origin`, `normal`, `x` and `y`, or why it didn't build. `upto` gives them as the history stood after that position, for rolling back past them. See [Planes](FILE_FORMAT.md#planes) |
| `gears_list` | Each gear and each copy of one, where it is now: `feature`, `key` (its tips'), `internal`, `teeth`, `module`, `pressure_angle`, `profile_shift`, `backlash`, `helix_angle`, `hand`, `width`, `center` where its teeth start, `axis` from start to end, `tooth`, the direction of tooth 1's middle or a ring's gap 1's, `phase` as the feature has it, `pitch_diameter`, `tip_diameter`, `root_diameter`, `base_diameter`, a ring's `outer_diameter`, `bore`, and `undercut` if it is. `pair`, two gears by their features' ids or keys, makes the answer `{"gears", "center_distance", "working_pressure_angle"}`, how far apart those two go, or says why they can't mesh. `upto` as for `planes_list`. See [Gears](FILE_FORMAT.md#gears) |
| `vertices_list` | Each corner: where it is, the edges that meet there, and the `vertex` that picks it, `{"faces": [...], "near": [x, y, z]}`, ready for a projected entity or `up_to_vertex`. `body` keeps to one |

| `tab_list`, `tab_new`, `tab_select`, `tab_rename`, `tab_delete`, `project_show` | Tabs of Part Studios and assemblies |
| `instance_add`, `instance_edit`, `instance_delete` | Parts and whole assemblies in the selected assembly |
| `connector_candidates`, `connector_add`, `connector_edit`, `connector_delete` | Mate connectors. Candidates are the places a face or edge offers, each ready to use |
| `mate_add`, `mate_edit`, `mate_delete`, `mate_set_value` | Mates, whose ends can be connectors or made on the spot, and taking one to a value |
| `group_add`, `group_delete`, `relation_add`, `relation_delete` | Instances that move as one, and gears, racks, screws and linear relations |
| `assembly_solve`, `assembly_drag` | Where every part is, what can still move, each mate's values, and which mates can't be met and why |
| `interference_check`, `distance_check`, `bom`, `assembly_import_step` | What overlaps and by how much, how near parts come to each other and where, how many of each part, and a STEP assembly as new tabs |
| `drawing_new`, `drawing_view_add`, `drawing_dimension_add`, `drawing_edit`, `drawing_export` | A drawing of a Part Studio, a part or an assembly: its views, dimensions, sheet and title block, and SVG, PDF, DXF or PNG. Each answer has a picture and says [where each view went](FILE_FORMAT.md#drawings). A view or dimension that can't be drawn is refused and not kept |

Each face in `faces_list` has a `key` as well as a `name`, since a name can cover several faces, and `highlight_faces` and edge selections take either. An edge's `select` uses keys when names alone
would fit several edges, and where even those fit several places, what's at its ends or its place among them: see
[FILE_FORMAT.md](FILE_FORMAT.md#face-keys) and [edge selections](FILE_FORMAT.md#edge-selections). A whole round face's two
halves share one key, so picking either picks the face.

## Several changes at once

`document_edit` takes a list of changes, makes them in order and rebuilds once at the end. Either all of them are kept or none.

```
document_edit { "steps": [
  { "tool": "parameter_set", "args": { "name": "w", "value": 12 } },
  { "tool": "feature_add", "args": { "feature": { "type": "solid", "shape": "box", "dx": "w", "dy": 5, "dz": 5, "mode": "new_body" } }, "as": "box" },
  { "tool": "feature_add", "args": { "feature": { "type": "fillet", "edges": { "between": ["f$box:end", "f$box:side.0"] }, "radius": 1 } } },
  { "tool": "feature_rename", "args": { "id": "$box", "name": "Base" } }
], "keep_failed": false }
```

**A step** is a tool and its arguments, and does what calling that tool does. The tools are `parameter_set`, `parameter_remove`, `feature_add`, `feature_edit`, `feature_rename`, `feature_suppress`, `feature_delete`, `feature_move`, `app_set` and `bend_edit`. Tools that only read, that write files, that open documents, or that change tabs, assemblies and drawings are refused.

**Naming a feature that an earlier step adds:** give the `feature_add` step a label in `as`, a letter and then letters, digits and `_`. In later steps `"$box"` is that feature's id, as a number, and within a longer text it's the id's digits: `"f$box:end"`, `"f$box.2"`. A label that no earlier step gives is refused. In the fields `name`, `text`, `font` and `app` a `$` is only a `$`. An `id` of your own in `feature_add` works as well, as it does alone.

**The answer** is what a single change gives, with `added` at its end: `[{"step": 1, "id": 7, "as": "box"}, {"step": 2, "id": 8}]`.

**A refusal** changes nothing: not the document, the ids it gives out next, what's built and kept, or the tab that's selected. Going on from there builds nothing again. The error is JSON, and steps are counted from 0, as positions are:

```json
{ "step": 3, "feature": 8, "error": "f8 (Boss): invalid profile: c25 (midpoint): 3 is not a point", "faults": [{ "sketch": 8, "constraint": 25, "entities": [3], "reason": "not_a_point" }] }
```

- **A step that's refused** gives its `step`, with the tool's own words as `error`, and `feature` if it named one there is. A misspelt field in a step counts as one. If `steps` itself is missing or empty, the error is plain text.
- **A feature that fails after the rebuild, and was built before or is new,** gives `feature`, and as `step` the one from which on it fails that way. With `"keep_failed": true` the changes are kept instead, as the single tools keep them. So a new feature that fails is refused here, while `feature_add` by itself keeps it, marked as failed. One that wasn't built before may fail without a refusal, be it for the old reason or another: it had failed itself, or came after one that had. A model can so be put right step by step, and the answer has the reason under `features`. If it fails over what a query finds, the error has that in `query_fault`, as the failed feature would.
- **`step` is left out** where it can't be told: where another feature failed first at some point between the steps. Where several steps could have done it, finding out which takes rebuilds up to that feature, so a refusal like this can take longer than the change.

**Rebuilds in between** are done in one case. A sketch with [projected](FILE_FORMAT.md#projected-geometry) entities is saved with them where its last good build put them. If such a sketch isn't built at the end, because it's suppressed or behind a failure, and more than one step changed something, the steps are made again with a rebuild after each, so that it's saved as the single tools would leave it.

## What's wrong with a sketch, as data

An error about a sketch says it in words, and in `faults` as data, for showing it at the constraint or entity. Each is `{"constraint": 25, "entities": [3], "reason": "not_a_point"}`:

- **`constraint`** is left out if it's about none. Where several can't all hold, there's a fault for each.
- **`entities`** are those it's about, which can be none. The origin and the axes aren't listed.
- **`pick`** is there for one of the `picked_regions`, counted from 0.
- **`sketch`** is the sketch feature's id, where a document is concerned. A feature can fail over the sketch it uses.
- **`reason`** is one of the words below. What a word means doesn't change, and there can be new ones.

| Where | `faults` is |
|---|---|
| `sketch_solve`, `sketch_drag`, `sketch_regions` that fail | In the error, beside `kind`, `message`, `constraints` and `entities` |
| A failed feature | In its entry in `features`, beside `error` |
| `document_edit` that's refused | In the error, beside `error` |
| Any other refusal, as of a sketch that can't be read | In the result's `structuredContent`, `{"faults": [...]}`, beside the text |

| `reason` | Means |
|---|---|
| `unknown_field` | A field that isn't known there |
| `missing_field` | A field that has to be there isn't |
| `unknown_type` | There's no entity or constraint of that type |
| `bad_value` | A value of the wrong kind, or an expression that can't be read or worked out |
| `bad_reference` | A reference that isn't written like `"7"`, `"7.start"` or `"origin"` |
| `not_whole` | A part of an entity where a whole one is needed |
| `id_twice` | Two entities, texts or constraints with one id |
| `no_value` | A reference dimension of a kind with no value |
| `bad_spline` | Points, knots, weights or a degree that don't go together |
| `bad_projection` | What a projected entity is from can't be read |
| `point_taken` | A text placed by one point twice, or by a point that places another |
| `unknown_font` | A text in a font there isn't |
| `no_such_entity` | It names an entity that doesn't exist |
| `no_such_parameter` | Its expression uses a parameter that doesn't exist |
| `not_a_point` | The entity, or the part of it named, isn't a point |
| `not_a_line` | It isn't a line, or where an axis is wanted, not round either |
| `not_a_circle` | It's neither a circle nor an arc |
| `not_an_ellipse` | It's neither an ellipse nor an elliptical arc |
| `not_a_curve` | It isn't a curve, or for a coincident constraint nothing a point can be on |
| `needs_a_point` | Neither of the two is a point, and one has to be |
| `not_alike` | Two that have to be of one kind, as for `equal` |
| `two_lines` | Two lines, where one has to be a curve |
| `not_joined` | Two that have to have a point in common first. Of a sweep's path, curves that don't meet the rest |
| `no_angle` | It has no angle of its own |
| `not_positive` | A size that has to be more than 0 |
| `bad_number` | A number that isn't finite, or is beyond all sense |
| `wrong_count` | A `fix` with another number of values than its entity takes |
| `not_supported` | The constraint doesn't take this kind of entity, or not yet |
| `not_placed` | A projected entity that nothing has placed: give the sketch tool a `context` |
| `projection_lost` | A projected entity whose edge or corner can't be found, or can't be projected |
| `cant_be_moved` | A drag of the origin, an axis or projected geometry |
| `conflict` | One of a smallest set of constraints that can't all hold |
| `no_solution` | One of those still unmet when no solution was found |
| `collapsed` | These entities shrink to nothing, by this constraint if one is named |
| `free_end` | A curve's end meets nothing, so no region is closed |
| `no_length` | A curve with no length |
| `no_area` | A loop round no area |
| `no_regions` | There are no curves to close a region |
| `no_such_region` | The region picked by its id isn't there |
| `on_a_boundary` | The point that picks a region is on the boundary of one, along these entities |
| `in_no_region` | The point that picks a region is in none |
| `picked_twice` | One region or curve is picked twice |
| `too_close` | The sketch's curves or a face's edges are too near each other to tell the regions |
| `branches` | Curves of a sweep's path that all meet at one point |
| `closed_by_itself` | A closed curve among several of a sweep's path |

What the kernel says of an outline as a whole, such as that it crosses itself, names no entity and has no faults.

## Progress

A long call, such as `feature_add` with a large STEP file, says how far it's got if its request asks, with a
`progressToken` in `params._meta` as MCP has it. Each `notifications/progress` has `progress` counting up and a `message`
such as `f3: solids 120 of 711`. The stages are `parsing`, counted in bytes, `solids`, `rebuild`, counted in features, and
`measuring`, the bodies the summary measures. Each is told at most once per whole percent, so there are a few hundred
messages however large the file. A call that doesn't ask hears nothing.

An app that uses `Session` directly, as SchmiShape's engine does, sets the kernel's hook on the thread that calls the
tools, and gets the same as JSON:

```rust
coreshape::progress::set_hook(|p| {
    let json = p.json(); // {"feature":3,"stage":"solids","done":120,"total":711}
    unsafe { sx_progress(json.as_ptr(), json.len()) }; // an import the browser provides
});
```

The kernel has no clock, as WebAssembly in a browser can't read one, so it doesn't throttle by time: whole percents keep it
to about a hundred calls a stage. `coreshape::progress::clear()` stops it.

## Keeping what's built between sessions

An app that uses `Session` directly can keep what took long to build as bytes, and give them back before the document is
opened again. The bytes are a cache and never needed for a right result: any that are damaged, cut off, or from another build
or kind of machine are refused or passed over, and the document is built as if they weren't there.

**Imports.** `Session::saved_import(feature, mesh_of)` gives a built STEP import as bytes, `offer_saved_import(&bytes)` takes
them before `document_open`, and `import_sources()` says where each import's parts came from.

**Steps.** Any other feature that makes or changes bodies can be kept the same way:

- `set_build(name)`, once at the start, names the program's build. It has to be another name whenever anything in the program
  is, so the SHA-256 of the `.wasm` is a good one. Without it no step can be saved or offered, and no time goes into working
  out what steps go by, which takes the SHA-256 of an import's text. What was built before can be saved after the next rebuild.
- `coreshape_mcp::set_clock(f)`, once on the thread that calls the tools, where `f: fn() -> f64` gives milliseconds from any
  start, as `performance.now()` does. Only WebAssembly in a browser needs it, and without it there `ms` is left out, and slow
  steps' earlier results aren't kept for [going back to](KNOWN_LIMITS.md#documents).
- `offer_saved_step(bytes: Vec<u8>) -> Result<StepHeader, SavedError>`, any number of times before `document_open`. It looks
  at the first bytes only, and gives the `feature`, `key` and `ms` they're for. A step whose key is the same is taken from them.
  They're for the document opened next, and stay with it: every Part Studio can take each of them once, when it's first built,
  when a rollback bar is moved down, or when a change makes a step what one is for. The Part Studios share the bytes, and what
  one has taken is let go of once the others have too.
- What isn't taken goes at the next `document_open` or `document_new`. `drop_saved_offers()` lets go of all of it sooner, which
  gives its memory back.
- If `document_open` fails, the document that was open stays, with the offers it had, and those made since are let go of, saved
  imports too: they were for the one that couldn't be opened. Offer them again before trying again.
- `step_sources() -> Vec<StepSource>` lists each built step of the Part Studio being worked on, sketches too. Each one's
  `json()` is one of these:

```json
{"feature": 4, "key": "9f2c…", "ms": 812.402, "bytes": 51234, "from": "built"}
{"feature": 1, "ms": 0.310, "from": "no", "why": "a sketch isn't saved, as it's quick to solve"}
```

- `from` is `saved` for a step taken from bytes, `built`, or `no` for one that can't be saved. `ms` is what it took to build,
  in whichever session that was. `bytes` is there once it has been written or read.
- `saved_step(feature: FeatureId) -> Result<Vec<u8>, SavedError>` writes one. It checks each body first, and reads what it
  wrote back to compare, so it takes longer than reading does.

A `key` is a SHA-256 of everything the result depends on, the build and the kind of machine included, so bytes can be kept
under it, and those whose key no Part Studio's `step_sources` has any more thrown away. In the opened document a step from bytes is
`reused`.

**Earlier results.** Slow steps keep the last results they had in memory, for [going back to](KNOWN_LIMITS.md#documents).
`set_earlier_limit(bytes: usize)` says how much each Part Studio may take for them beyond its present results: 200 MB
(`EARLIER_LIMIT`) until it's called, and 0 keeps none. What's over a lower limit is let go of at once. It holds for documents
and Part Studios opened later too.

**Answers.** Booleans keep where free-form surfaces meet, so a later edit is quicker than the first. Three calls keep that for the
next run of the same build:

- `saved_answers(most: usize) -> Result<Vec<u8>, SavedError>` gives it as bytes, no more than `most`. If not all of it fits, what
  took the longest for its size goes first, by `set_clock`'s time in a browser.
- `offer_saved_answers(bytes: &[u8]) -> Result<usize, SavedError>` takes them in, before or after `document_open`, and says how many
  answers there were. Damaged bytes, and those of another build or kind of machine, are refused as a whole. An answer is only used
  where exactly the same is asked, so what's built is the same with them and without.
- `answers_added() -> u64` counts what this run has worked out. While it's what it was at the last `saved_answers`, there's nothing new.

There's one store for everything a run has had open, and nothing in it says which document an answer is from. So the bytes hold
geometry of all of them: keep them in a cache of the app's own, and not in a file that's passed on.
[KNOWN_LIMITS.md](KNOWN_LIMITS.md#documents) says how much time they save.

## Breaking off a call that's no longer wanted

A change to a free-form part can take seconds to build, and by then it may have been changed again. `Session::set_break_off(Some(flag))`
takes an `Arc<AtomicBool>` that any thread can set to true while a tool runs. The call then stops, mostly within a few milliseconds,
and answers with an error whose `structuredContent` is `{"broken_off": true, "changed": true}`, which no other error has.

- **The change stays.** `changed` says whether it's in the document. It is for `feature_add`, `feature_edit`, `parameter_set` and the
  other single changes, and for `document_open`, with only their building left open. `document_edit` is all or nothing, and without its
  building there's no telling whether a feature would have failed, so nothing is changed there, unless it has `keep_failed`.
- **What's finished stays** for the next call: steps, their earlier results and the saved answers. Nothing half done is kept, and no
  feature counts as failed.
- **Nothing old is shown.** Whatever is called next builds what's missing first, tools that only read too, and can be broken off
  itself. In Rust, `outcome_or_broken_off` is `outcome` that can be.
- **Refusals.** What can be refused without building is refused whatever the flag says. A change that turns out not to build shows as a
  failed feature in the next rebuild.
- **The flag is the caller's to clear**, before the next call. If it's set just as a call ends, that call answers as usual, and the
  next is broken off unless it's cleared.
- Tools that change assemblies or drawings, or export or draw, aren't broken off.
- **It takes a program whose panics unwind**, which is what Rust does unless a profile says `panic = "abort"`. With that, as in
  WebAssembly, the flag isn't looked at and every call runs to its end.

A program that uses the kernel or a `Document` by itself has the same in `coreshape::breaking`: `watched(Some(&flag), || doc.rebuild(None))`
gives `Err(BrokenOff)` if it was broken off.

## Two ways of measuring

A part with moved free-form faces, such as a hollowed loft, or with fillets on free-form faces takes long to measure. `Session::set_measuring(way)` says how its
volume, area, meshes from `part_mesh` and the like, and STL file are worked out, and what an assembly's parts list says: `Measuring::Quick`, until it's called, or
`Measuring::AsBefore`, bit for bit as before there was a choice. Switching builds nothing again. What was measured or meshed
the other way is let go of, for the parts where it can differ, and worked out when it's next asked for.

Building a part always goes as before, so no feature, name, refusal, saved step or its key depends on the switch, and
`rebuild` can't be made to. Pictures and drawings do too, and so do the numbers in a saved import, which a session that
measures quickly works out again for the parts where they can differ. An app that calls the kernel itself chooses with
`coreshape::measured(way, || mass_properties(&body))`, and gets the way from before if it doesn't.
[How far the two are apart](KNOWN_LIMITS.md#two-ways-of-measuring).

## Showing a change while a value is dragged

A change to an early feature rebuilds everything after it, which a dialog that shows the part as it stood at that feature doesn't
need yet. `feature_add`, `feature_edit` and `feature_delete` take `upto` for that, the position of the last feature to build,
counted in the history with the change made:

```
feature_edit { "id": 3, "feature": { "type": "fillet", "edges": { "on_face": "f2:end" }, "radius": 1.4 }, "upto": 2, "mass": false }
```

- **The change is made as always,** and refused for the same reasons. The answer is the one `rebuild` gives with that `upto`: the
  features after it are `rolledback`, which says nothing about whether they'd build. A position past the end builds everything.
- **Whatever is called next without an `upto` builds the rest first,** `mass_properties` and the tools that only read too. That's
  where a later feature that no longer builds shows. For the volumes at that feature, leave out `"mass": false`.
- **Going back is quick.** What later features built stays, and so does the state that the features before had when everything was
  last built, however many values are tried in between, within what `set_earlier_limit` allows. So putting the old value back
  builds nothing again but steps quicker than 0.1 s. In a browser that takes `set_clock`, as without a clock no step counts as slow.
- **The final shape is the same to the last bit** as if everything had been built after each change.
- A step in `document_edit` takes no `upto`, as that rebuilds once anyway.

It has nothing to do with [breaking off a call](#breaking-off-a-call-thats-no-longer-wanted), and works in WebAssembly as well.

## Leaving out volumes and areas

Working out volumes and areas can take a good part of a rebuild's time on a part with many free-form faces, and an app often
wants to show the part first. `rebuild`, `document_open` and every tool that changes the document and rebuilds take `"mass": false`
for that: `parameter_set`, `feature_add`, `feature_edit`, `feature_suppress`, `feature_delete`, `feature_move`, `bend_edit` and
`document_edit`, where it goes beside `steps` and not in one. The answer is then
the same without the solid's `volume`, `area` and `volume_note`, without each body's `volume` and `area`, and without the note
about a volume that's only known roughly. None of it is worked out. The features' states and notes, sizes, face and edge counts
and whether the solid is valid are all there.

`mass_properties`, which takes nothing, then gives what was left out, for what was built last, with `upto` too:

```json
{ "volume": 5728, "area": 2728, "volume_note": "the bodies are separate, so ...", "bodies": [{ "body": "f1", "volume": 1200, "area": 680 }, ...] }
```

`volume_note` and `bodies` are there with several bodies, and `notes` if a volume is only known roughly. What's worked out is
kept for as long as the body stays the same, whichever tool asked. `bodies_list` still gives volumes and works out what's
missing. Another server that opened the same document's text gives the same numbers, if it measures the same way.

## Several bodies

A body is a part, as in Onshape: one connected solid. A feature acts on all of them unless it lists `"bodies": ["f3.2"]`, and leaves alone any it doesn't reach. `"mode": "new_body"` makes parts that stay separate, and `import_step` with that mode makes one for each solid in the file. `transform`, `delete_bodies` and `boolean` are features too. `bodies_list` gives the names, and `render` tints each body differently unless told otherwise with `colors`, and takes `body` to show just one. `app_set` keeps data for an app with a feature or the document, without touching the model. See the format guide for the details.

## Queries

A feature can keep a question in place of picks, "the rims of all M3 holes on top", and look it up again at every rebuild: see [Queries](FILE_FORMAT.md#queries). `find` tries one out.
With `before`, it looks where that feature would take edges or faces from, as the feature's own query would, or on everything there is if the feature takes none. If a feature
before that one fails, `find` says so.

`most` goes by an edge's lowest point along the direction, so the topmost edges are those that lie at the top, and an upright edge that only reaches it isn't among them. For faces
it goes by the center in `faces_list`, and `largest` and `smallest` by the area there, each part measured by itself, as with `body`.

A feature that fails because its query finds nothing, or not as many as `count` says, has a `query_fault` beside its `error` in what a rebuild reports:

```json
{"query": {"on": {"hole": "M3"}}, "found": 8, "expected": [4, 4], "which": [{"between": ["f2:end", "f3:bore.0"]}, "..."]}
```

## Extrude ends

`feature_add` takes an extrude's `regions` from `sketch_arrangement`, those with `"imprint": true` as `{"sketch": 4, "region": "r...", "imprint": true}`, or `"imprint": "here"` for the edges as this feature finds them, those cut by other sketches with the same `"with": [19]`, or by a point in each as `{"sketch": 4, "inside": [12, 4]}`, its `faces` of parts, its `end` and `opposite`, the `regions` of a revolve, sweep, helix, fill or sheet metal, a loft's sections as regions, each with a `start` where asked for, and a sweep's `path` along a sketch's curves, all of them or those in `curves`, or a part's edges, with a twist, a guide or a face to keep to: see [FILE_FORMAT.md](FILE_FORMAT.md#extrude-regions-and-ends). `edges_list` names each edge's ends as `start_vertex` and `end_vertex`, ready for `up_to_vertex`, and `faces_list` gives a cylinder, cone or torus its `axis`, with a `point` and a `direction`, and a cone its `half_angle` in degrees.

## Meshes for an app

An app that uses `Session` directly gets what to draw as flat arrays, in the same layout as a graphics card takes them: positions, normals, a face for each vertex, triangle indices, edge segments and an edge for each. They aren't tools, as JSON would be the wrong way to pass them.

- `Session::part_mesh(part, tab, draft)` gives one part's `FlatMesh`, in its own coordinates. Face and edge numbers are the ones `faces_list` and `edges_list` give with that `body`.
- `Session::instance_meshes(draft)` gives the selected assembly, solved, with an `InstanceMesh` for each instance: its path, name, part, `at`, `matrix` by columns for WebGL, and `mesh`.
- In a Part Studio, a body that's a rigid copy of another says so in its `NamedBody::copy_of`: that body, and `at`, where it's moved to. Every use of a part in an imported STEP file is one, and so is each of several parts that are the same in the file. Meshing the body it copies once and drawing it at each `at` saves meshing it for every copy: a 711-part assembly has 2,218 bodies and 270 different shapes. A body's `name` is its part's name from the file.

Every instance of a part shares one mesh, and a mesh is only worked out again when its part changes, so a drag costs a solve and no meshing. `FlatMesh::placed(&at)` gives a copy in the assembly's coordinates, for an app that would rather have it all in one space.

## Sheets

A sheet is an open surface that's a body of its own: `bodies_list` marks it `"sheet": true`, with how many `boundary_edges` it has, and its volume is 0. It's made by features: `fill`, `copy_faces`, or `extrude`, `revolve`, `sweep`, `loft` and `helix` with `"mode": "surface"`, a `loft` between open curves too, as two profiles along two rails. `extend`, `trim`, `mutual_trim`, `sew`, `boolean`, `offset`, `fillet`, `chamfer`, `draft`, `delete_face` and `thicken` take it on from there. In `edges_list` an edge with a face on one side only says `"boundary": true`, and its `select` goes by where it is. [FILE_FORMAT.md](FILE_FORMAT.md#sheets) has the fields.

```
feature_add { "feature": { "type": "sketch", "regions": [{ "outer": { "type": "open_path", "start": [0, 0], "moves": [{ "line_to": [10, 0] }, { "line_to": [10, 7] }] } }] } }
feature_add { "feature": { "type": "extrude", "sketch": 1, "length": 5, "mode": "surface" } }
feature_add { "feature": { "type": "trim", "point": [0, 0, 2], "normal": [0, 0, 1] } }
feature_add { "feature": { "type": "extend", "edges": { "near": [5, 0, 5] }, "distance": 3 } }
```

## Assemblies

The tools for features always work on a Part Studio: the last one selected, even with an assembly selected. `render` and `export` follow the selected tab, so with an assembly they draw it, with each instance its own colour, and write it as a STEP assembly, or an STL of it all. `body` still means a part of the Part Studio. `document_save`, `document_open` and `export` with `coreshape` take the whole project, which is a plain document if it's one Part Studio.

A new mate brings its first end to the second, and if that's the only mate on it and it leaves a turn free, it comes to rest with its connectors lined up, at an angle of zero. Every tool that changes how an assembly goes together solves it and answers with its state: `freedom`, each instance's pose in `at`, each mate's `values`, and a `failing` on any mate that can't be met. A mate that fails isn't an error, as in Onshape, and neither is a part that's gone from its Part Studio, which comes back under `problems`. `failing_relations` names any relation that can't be met, and `failing_in_sub_assemblies` any mate inside a sub-assembly. `connector_add` and `connector_delete` answer only for themselves, as a connector no mate uses changes nothing.

```
tab_new { "type": "assembly" }
instance_add { "part": "f1", "fixed": true, "name": "Plate" }     gives id 1
instance_add { "part": "f2", "name": "Pin" }                      gives id 2
mate_add { "type": "revolute", "flip": true,                      gives id 5, as its two connectors are 3 and 4
           "a": { "instance": 2, "on": { "face": "f2:start" } },
           "b": { "instance": 1, "on": { "face": "f1:end" } } }
mate_set_value { "id": 5, "dof": "angle", "value": 400 }
```

An app can get the same with `Session::solved`, which gives each part's `Body` and where it goes, `Session::active_tab`, and `Session::with_project` for anything else. A mate inside a sub-assembly moves when it's dragged from above, and `mate_set_value` and `mate_edit` are for the assembly that has the mate. See [FILE_FORMAT.md](FILE_FORMAT.md#projects-and-assemblies) for what each thing means, and [KNOWN_LIMITS.md](KNOWN_LIMITS.md#assemblies) for how far it goes.

## How a session goes

1. `parameter_set`, then `feature_add` a sketch and an extrude.
2. `render` with `labels: true` to see which face is which, and `edges_list` for names.
3. `feature_add` a fillet using an edge's `select`. It keeps working after dimensions change.
4. `parameter_set` to change a dimension, and read what the rebuild says.
5. `export`.

`scripts/mcp_session.py <folder>` runs such a session against the real binary and saves what it sees.

A failed feature comes back with its reason and leaves the last good solid in place. A cut in the wrong place isn't an error, so
the answer carries a note when a feature changed nothing, and says which copies of a cut are where there's nothing to remove. An unexpected kernel failure comes back as a failed
result and the server carries on.

## What's been checked

`crates/mcp/tests/protocol.rs` drives the real binary over its pipes: the handshake, schemas, protocol errors, a part built and
edited through names, images decoded, and files kept inside the root, and assemblies built, moved, saved and opened again through
every tool. A session's STEP export opens in OpenCASCADE as one valid solid with the same volume to six decimals.

**It has not yet been connected to a real MCP client.** It follows the specification, with protocol versions 2024-11-05 to
2025-11-25 accepted, but the only client so far is the test suite.

Rendering is software only, so it needs no GPU or display, and the same body gives the same bytes. The tests measure the
pictures: a sphere's coverage matches its circle within 3%, views look from where they say, near things hide far ones, and
labels land on their faces. The PNGs are also read back by zlib.

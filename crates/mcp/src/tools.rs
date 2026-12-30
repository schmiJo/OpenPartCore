//! The tools themselves, and the state they work on.

mod assembly;
mod drawing;
mod mesh;
mod edit;
mod sheet;

pub use mesh::{FlatMesh, InstanceMesh};

use coreshape::export::step::{write_step_parts, StepPart};
use coreshape::saved::{SavedError, SavedImport};
use coreshape::measuring::{depends_on_measuring, Measuring};
use coreshape::{mass_properties, measured, tessellate, validate, Body, Curve, Surface, TessParams};
use coreshape_assembly::{Project, TabContent, TabId};
use coreshape_document::json::{self, Value};
use coreshape_document::*;
use coreshape_render::{render, render_four, Colors, Options, View};
use coreshape_sketch as sk;
use std::path::{Component, Path, PathBuf};
use std::sync::{Arc, OnceLock};

const GUIDE: &str = include_str!("../../../docs/FILE_FORMAT.md");

type R<T> = Result<T, String>;

/// A project from a file that gives texts as `{"bytes": n, "sha256": "..."}`, each put back from `blobs` and checked to be
/// the one named. A file's text in a feature keeps the SHA-256 it's checked by, for showing the document without it later.
/// The feature whose view of the model is asked for, if there's one.
fn before_of(args: &Value) -> R<Option<FeatureId>> {
    match args.get("before") {
        None => Ok(None),
        Some(n) => Ok(Some(n.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < 4e9).map(|n| FeatureId(n as u32)).ok_or("\"before\" must be a feature id: the query is looked up in the model as that feature finds it")?)),
    }
}

fn with_blobs(contents: &str, blobs: &[(String, Value)]) -> R<Project> {
    fn fill<'b>(v: &mut Value, blobs: &'b [(String, Value)], used: &mut Vec<(&'b str, &'b str)>) -> R<()> {
        match v {
            Value::Obj(items) => {
                for (k, item) in items.iter_mut() {
                    let named = match &*item {
                        Value::Obj(_) if k == "text" => item.get("sha256").and_then(Value::as_str).map(str::to_string),
                        _ => None,
                    };
                    if let Some(hash) = named {
                        let found = blobs.iter().find(|(h, _)| *h == hash).ok_or_else(|| format!("the text with SHA-256 {hash} isn't among the blobs"))?;
                        let t = found.1.as_str().ok_or_else(|| format!("the blob {hash} must be text"))?;
                        used.push((&found.0, t));
                        *item = Value::str(t);
                    } else {
                        fill(item, blobs, used)?;
                    }
                }
                Ok(())
            }
            Value::Arr(list) => list.iter_mut().try_for_each(|x| fill(x, blobs, used)),
            _ => Ok(()),
        }
    }
    let mut v = json::parse(contents)?;
    let mut used = Vec::new();
    fill(&mut v, blobs, &mut used)?;
    let project = Project::from_json(&v).map_err(|x| x.to_string())?;
    drop(v);
    let texts: Vec<&coreshape_document::FileText> = project.tabs.iter().filter_map(|t| match &t.content { TabContent::PartStudio(doc) => Some(doc), _ => None }).flat_map(|d| d.file_texts()).collect();
    for (hash, t) in used {
        let kept = texts.iter().any(|x| x.len() == t.len() && x.sha256() == hash);
        if !kept && crate::sha256::hex(t.as_bytes()) != hash {
            return Err(format!("the blob given as {hash} has a different SHA-256, so it isn't the text the file names"));
        }
    }
    Ok(project)
}

/// Gives each text longer than `limit` bytes as `{"bytes": n, "sha256": "..."}`.
fn omit_texts(v: &mut Value, limit: usize) {
    match v {
        Value::Obj(items) => {
            for (k, item) in items.iter_mut() {
                match &*item {
                    Value::Str(t) if k == "text" && t.len() > limit => {
                        *item = Value::obj(vec![("bytes", Value::Num(t.len() as f64)), ("sha256", Value::str(crate::sha256::hex(t.as_bytes())))]);
                    }
                    _ => omit_texts(item, limit),
                }
            }
        }
        Value::Arr(list) => list.iter_mut().for_each(|x| omit_texts(x, limit)),
        _ => {}
    }
}

/// Every tool: name, description, and its arguments as a JSON Schema's properties.
const TOOLS: &[(&str, &str, &str, &str)] = &[
    ("format_guide", "The fields of every feature, constraint and edge selection. Read this once before adding features.", "{}", "[]"),
    ("document_new", "Starts an empty document, replacing the one open now.", "{}", "[]"),
    ("document_open", "Opens a .cshape file under the server's root folder, or from text. A feature's text left out by document_show comes back through blobs.", r#"{"path": {"type": "string"}, "text": {"type": "string", "description": "The file's contents, in place of a path."}, "blobs": {"type": "object", "description": "Texts the file gives as {\"bytes\": n, \"sha256\": \"...\"}, each under its SHA-256 in hex."}, "mass": {"type": "boolean", "description": "False leaves out every volume and area, and doesn't work them out: mass_properties gives them afterwards. True unless given."}}"#, "[]"),
    ("document_save", "Saves the document as a .cshape file under the server's root folder.", r#"{"path": {"type": "string"}}"#, r#"["path"]"#),
    ("document_show", "The whole document as JSON, in the file format. With omit_texts_over, a feature's text longer than that many bytes, such as an imported STEP file's, is given as {\"bytes\": n, \"sha256\": \"...\"}, for document_open to take back through blobs.", r#"{"omit_texts_over": {"type": "integer", "description": "Bytes."}}"#, "[]"),
    ("parameter_set", "Creates or changes a named parameter, then rebuilds. The value is a number or an expression over other parameters. Several go in values instead, all of them set or none, with one rebuild.", r#"{"name": {"type": "string"}, "value": {"type": ["number", "string"]}, "values": {"type": "object", "description": "Several, in place of name and value: {\"width\": 12, \"depth\": \"width * 2\"}. They can use each other, in any order."}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, "[]"),
    ("parameter_remove", "Removes a parameter nothing uses.", r#"{"name": {"type": "string"}}"#, r#"["name"]"#),
    ("feature_add", "Adds a feature, then rebuilds. Gives its permanent id and what the rebuild did. See format_guide for the fields. An extrude, revolve, sweep, helix, fill or sheet_metal can take single regions of sketches in \"regions\", by the ids sketch_arrangement gives, those it gives with \"imprint\" as {\"sketch\": 4, \"region\": \"r...\", \"imprint\": true}, those it gives with other sketches in the context's \"with\" with the same \"with\": [19], or by a point in each, {\"sketch\": 4, \"inside\": [12, 4]}, and a sweep's path some of a sketch's curves, {\"sketch\": 5, \"curves\": [3, 7]}. With several bodies it acts on all of them unless the feature lists \"bodies\", like [\"f3.2\"], and it leaves alone any it doesn't reach. The mode new_body makes bodies of their own, so that parts can touch or overlap. On sheets, open surfaces, extend moves boundary edges by a distance or up to a face or part, mutual_trim cuts two by each other and joins them, and delete_face takes leave_open.", r#"{"feature": {"type": "object", "description": "A feature, without id: {\"type\": \"extrude\", \"sketch\": 1, \"length\": 10}."}, "name": {"type": "string"}, "position": {"type": "integer", "description": "Where in the history. The end, if left out."}, "id": {"type": "integer", "description": "Puts a deleted feature back under the id it had, as an undo does, so that what names it still does. Refused if a feature has it. What the feature built comes back with it, if nothing it depends on has changed. A new id, if left out."}, "upto": {"type": "integer", "description": "Builds only through the feature at this position, counted with the change made, and answers as rebuild does with it: for showing a value while it's dragged. The change is made all the same. Later features aren't built and are \"rolledback\", and the next call that needs them builds them. All of them, if left out."}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, r#"["feature"]"#),
    ("feature_edit", "Replaces what a feature does, keeping its id, name and position, then rebuilds. It keeps the bodies it acts on unless the feature lists \"bodies\", and an empty list means all of them.", r#"{"id": {"type": "integer"}, "feature": {"type": "object"}, "upto": {"type": "integer", "description": "Builds only through the feature at this position, counted with the change made, and answers as rebuild does with it: for showing a value while it's dragged. The change is made all the same. Later features aren't built and are \"rolledback\", and the next call that needs them builds them. All of them, if left out."}, "mass": {"type": "boolean", "description": "False leaves out every volume and area, and doesn't work them out: mass_properties gives them afterwards. True unless given."}}"#, r#"["id", "feature"]"#),
    ("feature_rename", "Renames a feature.", r#"{"id": {"type": "integer"}, "name": {"type": "string"}}"#, r#"["id", "name"]"#),
    ("feature_suppress", "Turns a feature off or on, then rebuilds.", r#"{"id": {"type": "integer"}, "suppressed": {"type": "boolean"}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, r#"["id", "suppressed"]"#),
    ("feature_delete", "Deletes a feature nothing refers to, then rebuilds.", r#"{"id": {"type": "integer"}, "upto": {"type": "integer", "description": "Builds only through the feature at this position, counted with the change made, and answers as rebuild does with it: for showing a value while it's dragged. The change is made all the same. Later features aren't built and are \"rolledback\", and the next call that needs them builds them. All of them, if left out."}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, r#"["id"]"#),
    ("feature_move", "Moves a feature in the history, if that keeps every reference pointing backward, then rebuilds.", r#"{"id": {"type": "integer"}, "position": {"type": "integer"}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, r#"["id", "position"]"#),
    ("features_list", "The history: each feature's id, name, type, state and any error.", "{}", "[]"),
    ("rebuild", "Rebuilds, reusing whatever didn't change. Gives each feature's state and the solid's volume, area, size and validity.", r#"{"upto": {"type": "integer", "description": "Stop after the feature at this position, to see an earlier state."}, "mass": {"type": "boolean", "description": "False leaves out every volume and area, and doesn't work them out: mass_properties gives them afterwards. True unless given."}}"#, "[]"),
    ("bodies_list", "The document's bodies: each one's name, the feature that made it, volume, area, faces and size, and whether it's a sheet, an open surface with no volume. Separate bodies can touch or overlap, as an assembly's parts do.", "{}", "[]"),
    ("mass_properties", "The solid's volume and area and each body's, as rebuild gives them. For after a rebuild, a document_open or a change that left them out with \"mass\": false, and of the same state, so an earlier one if that was given upto. Nothing is built or measured twice.", "{}", "[]"),
    ("app_set", "Keeps data for an app with a feature, or with the document if no id is given. It's stored as it is and changes nothing in the model, so it's for things like where a dimension's label sits.", r#"{"id": {"type": "integer"}, "app": {"description": "Anything. Leave it out to clear what's there."}}"#, "[]"),
    ("faces_list", "The solid's faces with their stable names, surface type, area, center and outward normal, and the axis of a round one, a cylinder's with the direction holes on it count degrees from, zero. A cylinder, cone or sphere has a radius, a cone its half_angle in degrees too, and a torus has major, from its axis to the middle of the tube, and minor, the tube's own radius. One name can cover several faces, such as a pattern's copies. The area is exact for the surfaces plane, cylinder, cone, sphere and torus, and approximate, up to about 1% off, for any other. Each face's key is its own, and an edge selection takes a key wherever it takes a face name.", r#"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names. Leave it out for all of them."}}"#, "[]"),
    ("edges_list", "The solid's edges with their stable names, curve type, length and ends, a selection for each, ready to use in a fillet or chamfer, and each end named as an extrude's up_to_vertex takes it.", r#"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names. Leave it out for all of them."}}"#, "[]"),
    ("find", "Looks up edges or faces by what they are, to try out a query before a feature keeps it. A feature takes {\"query\": Q, \"count\": [least, most]} wherever it takes an edge selection, and {\"faces\": F, \"count\": ...} in place of its list of faces, and looks it up again at every rebuild. Examples: {\"edges\": {\"both\": [{\"on\": {\"hole\": \"M3\"}}, {\"on\": {\"face\": \"f6:end\"}}]}} for the rims M3 holes have on one face, {\"faces\": {\"most\": [0, 0, 1], \"of\": {\"facing\": [0, 0, 1]}}} for the topmost face that faces up. most goes by an edge's lowest point along the direction, so {\"most\": [0, 0, 1], \"of\": \"all\"} gives the edges that lie at the top, and an upright edge that only reaches the top isn't among them; for faces it goes by the center in faces_list. largest and smallest go by the area in faces_list. A round rim or face listed in two halves counts as one. Every word is in format_guide, under Queries. Gives a list, [] if nothing fits: each edge's select or face's key, its name, body, and midpoint or center.", r#"{"edges": {"description": "A query for edges."}, "faces": {"description": "A query for faces, in place of edges."}, "count": {"type": "array", "items": {"type": "integer"}, "description": "The fewest and the most it may find, as in [4, 4]. Another number is an error that says what was found."}, "before": {"type": "integer", "description": "A feature's id: looks at the model as that feature finds it. Leave it out for the model as it is now."}}"#, "[]"),
    ("chamfer_sides", "Which face each of a chamfer's two distances is along, edge by edge, for a chamfer there is or one still being set up. A fillet's radius and radius2 go the same way. Takes edges, flip, flipped and propagate as the chamfer does, and no distances. Gives a list of every edge it would be on, with what carries on from the picks: its select, name, body and midpoint, and distance and distance2, each with the key and name of the face it's measured along.", r#"{"edges": {"description": "An edge selection, as in a chamfer."}, "flip": {"type": "boolean"}, "flipped": {"description": "An edge selection: those that go the other way round from the rest."}, "propagate": {"type": "boolean", "description": "Follow tangent neighbours, as it does if left out."}, "before": {"type": "integer", "description": "A feature's id: looks at the model as that feature finds it, as for a chamfer that's there. Leave it out for the model as it is now."}}"#, r#"["edges"]"#),
    ("export", "Exports the solid. STEP and the native format can come back as text; STL needs a path. Paths are under the server's root folder.", r##"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names. Leave it out for all of them."}, "format": {"type": "string", "enum": ["step", "stl", "coreshape"]}, "part_colors": {"type": "object", "description": "A color for each part named, {\"f20\": \"#c04020\"}, by its body's name, or with an assembly selected its instance's name. For step."}, "path": {"type": "string"}}"##, r#"["format"]"#),
    ("render", "Draws the solid and returns a PNG. Views: iso, front, back, left, right, top, bottom or four (top, iso, front and right together), or an azimuth and elevation in degrees.", r##"{"explode": {"type": "object", "description": "With an assembly selected: an exploded view, {\"id\": n, \"amount\": 0 to 1}."}, "body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names. Leave it out for all of them."}, "view": {"type": "string"}, "azimuth": {"type": "number"}, "elevation": {"type": "number"}, "width": {"type": "integer"}, "height": {"type": "integer"}, "labels": {"type": "boolean", "description": "Write each visible face's name on it."}, "colors": {"type": "string", "enum": ["plain", "faces", "bodies"], "description": "faces gives each face its own tint, and bodies each part, as it is anyway when there are several."}, "part_colors": {"type": "object", "description": "A color for each part named, {\"f20\": \"#c04020\"}, by its body's name, or with an assembly selected its instance's name. The others keep their tints. Not together with colors."}, "highlight_faces": {"type": "array", "items": {"type": "string"}, "description": "Face names to pick out."}, "highlight_edges": {"description": "An edge selection to pick out, as in a fillet."}, "path": {"type": "string", "description": "Also save the PNG here, under the server's root folder."}}"##, "[]"),
    ("sketch_solve", "Solves a sketch without changing the document. Gives the solved sketch, remaining freedom, what's still free and what's redundant, or the constraints that can't all hold. With a context, projected entities are put where the parts put them first.", r#"{"sketch": {"type": "object", "description": "A sketch in the format in format_guide."}, "parameters": {"type": "object", "description": "Values for names used in its dimensions, besides the open document's parameters, or in place of those with the same name."}, "context": {"type": "object", "description": "Where the sketch is, for projected entities: {\"plane\": placement, \"position\": n}, n being where the sketch is or will go in the history. Their geometry is worked out from the parts the features before n make. plane defaults to XY and position to the end."}}"#, r#"["sketch"]"#),
    ("sketch_drag", "Moves a point or edge of a sketch toward a target, disturbing the rest as little as possible, and gives the new sketch.", r#"{"sketch": {"type": "object"}, "grab": {"description": "A point, such as \"7.end\", or an edge and where it was grabbed: {\"edge\": 7, \"at\": [x, y]}."}, "to": {"type": "array", "items": {"type": "number"}}, "parameters": {"type": "object"}, "context": {"type": "object", "description": "Where the sketch is, for projected entities: {\"plane\": placement, \"position\": n}, n being where the sketch is or will go in the history. Their geometry is worked out from the parts the features before n make. plane defaults to XY and position to the end."}}"#, r#"["sketch", "grab", "to"]"#),
    ("sketch_regions", "The closed regions a sketch would use: those picked, or by default every other level of nesting, so a loop in a loop is a hole. Says which entity leaves a gap if there aren't any.", r#"{"sketch": {"type": "object"}, "context": {"type": "object", "description": "Where the sketch is, for projected entities: {\"plane\": placement, \"position\": n}, n being where the sketch is or will go in the history. Their geometry is worked out from the parts the features before n make. plane defaults to XY and position to the end."}}"#, r#"["sketch"]"#),
    ("sketch_arrangement", "Every closed region a sketch's curves make, split at crossings and T-junctions, each with a stable id, plus the curves that make none and why. With \"imprint\", the edges of the face the sketch is on take part too, so that lines drawn from edge to edge cut it into regions: those come with \"imprint\": true, and are picked as {\"sketch\": 4, \"region\": \"r...\", \"imprint\": true}. That goes by the edges the face has at the sketch. For those it has at the feature that picks, after what features in between added or cut, give the context \"edges_at\", that feature's place in the history, and pick with \"imprint\": \"here\". The curves of other constrained sketches in the same plane cut the regions too if the context lists their ids in \"with\", with or without \"imprint\", and the same list goes in the pick: {\"sketch\": 4, \"region\": \"r...\", \"with\": [19]}.", r#"{"sketch": {"type": "object"}, "imprint": {"type": "boolean", "description": "Whether the edges of the face the sketch is on take part, as the features before the context's position leave it. It needs a context whose plane has on_face. A segment of such an edge has \"edge\", a selection that picks it, in place of \"entity\". Regions bounded by nothing else have \"face_only\", and those beside the face or in a hole of it \"off_face\"."}, "context": {"type": "object", "description": "Where the sketch is, for projected entities: {\"plane\": placement, \"position\": n}, n being where the sketch is or will go in the history. Their geometry is worked out from the parts the features before n make. plane defaults to XY and position to the end. With imprint it can have 'edges_at': m, and the face's edges are then those the features before m leave. It can also have 'with': [19], other constrained sketches whose curves cut the regions, on or off a face. They're taken as they are at their own places in the history, before or after n, but have to come before the feature that picks, so before m if that's given. A segment of one has 'sketch', its sketch's id, beside 'entity'. A region none of them touches keeps its id."}}"#, r#"["sketch"]"#),
    ("planes_list", "Where each plane is: Top, Front and Right, then each plane feature and each sketch, in history order, with its position, origin, normal, and x and y directions, or why it didn't build. With upto, as the history stood after that position, for rolling back past them.", r#"{"upto": {"type": "integer", "description": "As after the feature at this position."}}"#, "[]"),
    ("holes_list", "Each hole that hole features made, and each copy of one, where it is now and in history order: its feature and number, where it starts on its axis, the way it goes in, what a drawing would say (\"M6 clearance, ⌀6.6 through, counterbore ⌀11 6 deep\"), its bore face's key, as f9:bore.0, or f9:bore.0@f11.2 for a copy that f11 made, and for a tapped hole its thread, which isn't modelled: size, major diameter, pitch, whether it's tapered, and depth from the start, or through. With upto, as the history stood after that position.", r#"{"upto": {"type": "integer", "description": "As after the feature at this position."}}"#, "[]"),
    ("gears_list", "Each gear that gear features made, and each copy of one, where it is now and in history order: its feature, its tips' key, as f1:tip, or f1:tip@f5.2 for a copy that f5 made, its sizes in mm and degrees with what was left out filled in, its center where its teeth start, its axis from start to end, and tooth, the direction from its center to the middle of its tooth 1, or of a ring's gap 1. Diameters are across its axis. With pair, two gears from the list, the answer is {\"gears\", \"center_distance\", \"working_pressure_angle\"}: how far apart their axes go for them to mesh with only their backlashes between them, whatever their profile shifts, or why they can't. With upto, as the history stood after that position.", r#"{"pair": {"type": "array", "items": {"type": ["string", "integer"]}, "minItems": 2, "maxItems": 2, "description": "Two gears, each by its feature's id or its key."}, "upto": {"type": "integer", "description": "As after the feature at this position."}}"#, "[]"),
    ("flat_pattern", "A sheet metal part laid out flat, unfolded from its first wall's face on its sketch's side, which stays where it is: the frame it lies in (z into the sheet), its outline and holes as lines and arcs in that frame's x and y, each bend's middle line there with its name, angle, inner radius, whether what's beyond it goes up (toward +z), how wide its strip is and its k-factor, its size, thickness and k-factor. With path, it's also written as a DXF in millimetres, with the outline, the holes, and the lines of bends that go up and down on layers of their own: OUTLINE, HOLES, BEND_UP and BEND_DOWN. With body, that part, and without, the only sheet metal part. With upto, as the history stood after that position.", r#"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names."}, "upto": {"type": "integer", "description": "As after the feature at this position."}, "path": {"type": "string", "description": "A .dxf file to write it to, under the server's root folder."}}"#, "[]"),
    ("vertices_list", "The solid's corners: where each is, the edges that meet there, and the vertex that picks it, {\"faces\": [...], \"near\": [x, y, z]}, as an extrude's up_to_vertex and a sketch's projected vertex take it.", r#"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names. Leave it out for all of them."}}"#, "[]"),
];

pub fn exists(name: &str) -> bool {
    TOOLS.iter().chain(assembly::TOOLS).chain(drawing::TOOLS).chain(sheet::TOOLS).chain(edit::TOOLS).any(|t| t.0 == name)
}

pub fn list() -> Value {
    Value::Arr(
        TOOLS
            .iter()
            .chain(assembly::TOOLS)
            .chain(drawing::TOOLS)
            .chain(sheet::TOOLS).chain(edit::TOOLS)
            .map(|(name, description, properties, required)| {
                Value::obj(vec![
                    ("name", Value::str(*name)),
                    ("description", Value::str(*description)),
                    (
                        "inputSchema",
                        Value::obj(vec![
                            ("type", Value::str("object")),
                            ("properties", json::parse(properties).expect("tool schemas are written correctly")),
                            ("required", json::parse(required).expect("tool schemas are written correctly")),
                        ]),
                    ),
                ])
            })
            .collect(),
    )
}

const BASE64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn base64(data: &[u8]) -> String {
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let n = (chunk[0] as u32) << 16 | (*chunk.get(1).unwrap_or(&0) as u32) << 8 | *chunk.get(2).unwrap_or(&0) as u32;
        out.push(BASE64[(n >> 18) as usize & 63] as char);
        out.push(BASE64[(n >> 12) as usize & 63] as char);
        out.push(if chunk.len() > 1 { BASE64[(n >> 6) as usize & 63] as char } else { '=' });
        out.push(if chunk.len() > 2 { BASE64[n as usize & 63] as char } else { '=' });
    }
    out
}

fn text(t: impl Into<String>) -> Value {
    Value::obj(vec![("type", Value::str("text")), ("text", Value::str(t.into()))])
}

/// A size, place or direction, as it is. What's read here gets put back in, as where a mate goes, and parts placed a
/// nanometre off no longer touch where they should. Only what's within the last digits of a short number is given as that.
fn num(v: f64) -> Value {
    let short = (v * 1e6).round() / 1e6;
    Value::Num(if (short - v).abs() <= 1e-12 { short } else { v })
}

/// A volume, an area or a box, which is only for reading: to six places.
fn brief(v: f64) -> Value {
    Value::Num((v * 1e6).round() / 1e6)
}

fn brief3(p: coreshape::Vec3) -> Value {
    Value::Arr(vec![brief(p.x), brief(p.y), brief(p.z)])
}

fn point2(p: coreshape::Vec2) -> Value {
    Value::Arr(vec![Value::Num(p.x), Value::Num(p.y)])
}

/// Refuses a field the tool doesn't have, which would otherwise be left out without a word: a misspelt "view" drew the
/// usual one.
fn known_fields(name: &str, args: &Value) -> R<()> {
    let (Value::Obj(given), Some(tool)) = (args, TOOLS.iter().chain(assembly::TOOLS).chain(drawing::TOOLS).chain(sheet::TOOLS).chain(edit::TOOLS).find(|t| t.0 == name)) else {
        return Ok(());
    };
    let Ok(Value::Obj(fields)) = json::parse(tool.2) else { return Err(format!("the fields of {name} can't be read, which is a bug")) };
    match given.iter().find(|(k, _)| !fields.iter().any(|(f, _)| f == k)) {
        None => Ok(()),
        Some((k, _)) if fields.is_empty() => Err(format!("{name} has no field \"{k}\": it takes none")),
        Some((k, _)) => Err(format!("{name} has no field \"{k}\"; it takes {}", fields.iter().map(|f| f.0.as_str()).collect::<Vec<_>>().join(", "))),
    }
}

/// The colors asked for, by part.
fn part_colors(args: &Value) -> R<Vec<(String, [u8; 3])>> {
    let Some(v) = args.get("part_colors") else { return Ok(Vec::new()) };
    let form = "\"part_colors\" is an object of colors by part, like {\"f20\": \"#c04020\"}";
    let Value::Obj(items) = v else { return Err(form.to_string()) };
    let read = |t: &str| {
        let hex = t.strip_prefix('#').filter(|h| h.len() == 6 && h.bytes().all(|b| b.is_ascii_hexdigit()))?;
        let part = |k: usize| u8::from_str_radix(&hex[k..k + 2], 16).ok();
        Some([part(0)?, part(2)?, part(4)?])
    };
    items.iter().map(|(name, c)| c.as_str().and_then(read).map(|c| (name.clone(), c)).ok_or_else(|| format!("{form}, and the color for \"{name}\" isn't one"))).collect()
}

/// Refuses a color for a part there isn't.
fn colors_match(colors: &[(String, [u8; 3])], names: &[String]) -> R<()> {
    match colors.iter().find(|(c, _)| !names.contains(c)) {
        None => Ok(()),
        Some((c, _)) => {
            let mut there: Vec<&str> = names.iter().map(String::as_str).collect();
            there.dedup();
            Err(format!("\"part_colors\" names \"{c}\", and there is no such part: there's {}", there.join(", ")))
        }
    }
}

/// The holes a rebuild made, for `holes_list`.
fn holes_value(o: &Outcome) -> Value {
    Value::Arr(
        o.holes
            .iter()
            .zip(o.hole_keys())
            .map(|(h, bore)| {
                let mut items = vec![
                    ("feature", Value::Num(h.feature.0 as f64)),
                    ("number", Value::Num(h.number as f64)),
                    ("start", vec3(h.start)),
                    ("direction", vec3(h.direction)),
                    ("callout", Value::str(&h.text)),
                    ("bore", Value::str(bore.text())),
                ];
                if let Some(t) = &h.thread {
                    items.push((
                        "thread",
                        Value::obj(vec![
                            ("size", Value::str(&t.size)),
                            ("major", Value::Num(t.major)),
                            ("pitch", Value::Num(t.pitch)),
                            ("tapered", Value::Bool(t.tapered())),
                            ("depth", t.depth.map_or(Value::str("through"), Value::Num)),
                        ]),
                    ));
                }
                Value::obj(items)
            })
            .collect(),
    )
}

/// The gears a rebuild made, for `gears_list`, and with a pair of them, how those two mesh.
fn gears_value(o: &Outcome, pair: Option<&Value>) -> Result<Value, String> {
    let keys: Vec<String> = o.gear_keys().iter().map(FaceKey::text).collect();
    let row = |(g, key): (&GearCallout, &String)| {
        let (s, z) = (&g.shape, &g.sizes);
        let mut items = vec![
            ("feature", Value::Num(g.feature.0 as f64)),
            ("key", Value::str(key)),
            ("internal", Value::Bool(g.internal())),
            ("teeth", Value::Num(s.teeth as f64)),
            ("module", Value::Num(s.module)),
            ("pressure_angle", Value::Num(tidy(s.pressure_angle.to_degrees()))),
            ("profile_shift", Value::Num(s.profile_shift)),
            ("backlash", Value::Num(s.backlash)),
            ("helix_angle", Value::Num(tidy(s.helix_angle.abs().to_degrees()))),
            ("hand", Value::str(if g.hand() == Hand::Left { "left" } else { "right" })),
            ("width", Value::Num(s.width)),
            ("center", vec3(g.center)),
            ("axis", vec3(g.axis)),
            ("tooth", vec3(g.tooth)),
            ("phase", Value::Num(g.phase)),
            ("pitch_diameter", Value::Num(z.pitch_diameter)),
            ("tip_diameter", Value::Num(z.tip_diameter)),
            ("root_diameter", Value::Num(z.root_diameter)),
            ("base_diameter", Value::Num(z.base_diameter)),
        ];
        items.extend(z.outer_diameter.map(|d| ("outer_diameter", Value::Num(d))));
        if let GearBody::Outside { bore: Some(d) } = s.body {
            items.push(("bore", Value::Num(d)));
        }
        if z.undercut.is_some() {
            items.push(("undercut", Value::Bool(true)));
        }
        Value::obj(items)
    };
    let list = Value::Arr(o.gears.iter().zip(&keys).map(row).collect());
    let Some(pair) = pair else { return Ok(list) };
    let find = |v: &Value| -> Result<&GearCallout, String> {
        let name = v.as_str().map_or_else(|| v.to_text(), str::to_string);
        let id = name.strip_prefix('f').unwrap_or(&name).parse::<u32>().ok();
        // By a feature's number, the gear it made itself, which comes before its copies.
        let at = keys.iter().position(|k| *k == name).or_else(|| o.gears.iter().position(|g| Some(g.feature.0) == id));
        at.map(|i| &o.gears[i]).ok_or_else(|| if keys.is_empty() { "there are no gears here".into() } else { format!("there's no gear \"{name}\": there's {}", keys.join(", ")) })
    };
    let Some([a, b]) = pair.as_array() else { return Err("\"pair\" is two gears, each by its feature's id or its key".into()) };
    let (far, angle) = find(a)?.meshing(find(b)?).map_err(|e| e.to_string())?;
    Ok(Value::obj(vec![("gears", list), ("center_distance", Value::Num(far)), ("working_pressure_angle", Value::Num(tidy(angle)))]))
}

/// An angle in degrees without what turning it to radians and back leaves in its last places.
fn tidy(degrees: f64) -> f64 {
    (degrees * 1e12).round() / 1e12
}

/// A flat pattern as the MCP gives it.
fn flat_value(flat: &FlatPattern) -> Value {
    let outline: Vec<Value> = flat
        .outline
        .iter()
        .map(|e| match e {
            FlatEdge::Line { a, b } => Value::obj(vec![("line", Value::Arr(vec![point2(*a), point2(*b)]))]),
            FlatEdge::Arc { center, radius, a, b, ccw } => Value::obj(vec![
                ("arc", Value::Arr(vec![point2(*a), point2(*b)])),
                ("center", point2(*center)),
                ("radius", Value::Num(*radius)),
                ("ccw", Value::Bool(*ccw)),
            ]),
            FlatEdge::Points(points) => Value::obj(vec![("points", Value::Arr(points.iter().map(|p| point2(*p)).collect()))]),
        })
        .collect();
    let bends: Vec<Value> = flat
        .bends
        .iter()
        .map(|b| {
            Value::obj(vec![
                ("bend", Value::str(b.name.as_str())),
                ("line", Value::Arr(vec![point2(b.a), point2(b.b)])),
                ("degrees", Value::Num(b.degrees)),
                ("radius", Value::Num(b.radius)),
                ("direction", Value::str(if b.up { "up" } else { "down" })),
                ("width", Value::Num(b.width)),
                ("k_factor", Value::Num(b.k_factor)),
            ])
        })
        .collect();
    let f = &flat.frame;
    let mut lo = coreshape::v2(f64::MAX, f64::MAX);
    let mut hi = coreshape::v2(f64::MIN, f64::MIN);
    for e in &flat.outline {
        let points = match e {
            FlatEdge::Line { a, b } | FlatEdge::Arc { a, b, .. } => vec![*a, *b],
            FlatEdge::Points(p) => p.clone(),
        };
        for p in points {
            lo = coreshape::v2(lo.x.min(p.x), lo.y.min(p.y));
            hi = coreshape::v2(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    Value::obj(vec![
        ("frame", Value::obj(vec![("origin", vec3(f.origin)), ("x", vec3(f.x)), ("y", vec3(f.y)), ("z", vec3(f.z))])),
        ("thickness", Value::Num(flat.thickness)),
        ("k_factor", Value::Num(flat.k_factor)),
        ("size", Value::Arr(vec![Value::Num(hi.x - lo.x), Value::Num(hi.y - lo.y)])),
        ("area", Value::Num(mass_properties(&flat.body).volume / flat.thickness)),
        ("outline", Value::Arr(outline)),
        ("bends", Value::Arr(bends)),
    ])
}

fn vec3(p: coreshape::Vec3) -> Value {
    Value::Arr(vec![num(p.x), num(p.y), num(p.z)])
}

fn string_arg<'a>(args: &'a Value, key: &str) -> R<&'a str> {
    args.get(key).and_then(Value::as_str).ok_or_else(|| format!("\"{key}\" must be text"))
}

fn id_arg(args: &Value) -> R<FeatureId> {
    args.get("id")
        .and_then(Value::as_f64)
        .filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < 4e9)
        .map(|n| FeatureId(n as u32))
        .ok_or_else(|| "\"id\" must be a feature id".to_string())
}

fn position_arg(args: &Value, key: &str) -> R<Option<usize>> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < 1e9)
            .map(|n| Some(n as usize))
            .ok_or_else(|| format!("\"{key}\" must be a position, from 0")),
    }
}

/// The document being worked on, and the result of its last rebuild.
pub struct Session {
    /// The Part Studio being worked on, kept here rather than among the tabs while it is.
    doc: Document,
    outcome: Option<Outcome>,
    root: PathBuf,
    /// All the tabs, with an empty stand-in for `doc`.
    project: Project,
    /// Which tab `doc` belongs to.
    studio: TabId,
    /// The tab that's selected, which can be an assembly.
    active: TabId,
    /// Meshes worked out already, by body and whether they're draft.
    meshes: Vec<(Arc<Body>, bool, Arc<FlatMesh>)>,
    /// What a summary says of each body, by where the body is in memory, holding the body so that place stays its own.
    /// A body that hasn't changed is the same one, so with hundreds of parts only those that changed get measured again.
    facts: std::cell::RefCell<std::collections::HashMap<usize, (Arc<Body>, Arc<Facts>)>>,
    /// Each body's bounds, the same way. A copy's are its part's mesh moved, which is worth doing once.
    bounds: std::cell::RefCell<std::collections::HashMap<usize, (Arc<Body>, coreshape::Aabb)>>,
    /// Where the bodies are that the last summary of a whole history was of: their facts and bounds stay while less is built.
    whole: std::cell::RefCell<std::collections::HashSet<usize>>,
    /// Saved imports for the next document that's opened.
    offers: Vec<Arc<SavedImport>>,
    /// The program's build, which saved steps go by: see `set_build`.
    build: Option<String>,
    /// Saved steps for the next document that's opened. Those of the open one are with its Part Studios.
    step_offers: Vec<Arc<SavedStep>>,
    /// See `set_earlier_limit`.
    earlier_limit: usize,
    /// See `set_measuring`.
    measuring: Measuring,
    /// See `set_break_off`.
    break_off: Option<coreshape::breaking::Flag>,
    /// Whether the call that's running has changed the document already.
    changed: bool,
}

/// Saved imports and steps, for one document to take in place of building.
#[derive(Default)]
struct Offers {
    imports: Vec<Arc<SavedImport>>,
    steps: Vec<Arc<SavedStep>>,
}

/// What a saved import holds for showing it, as soon as it's read. Each body is the very one the document opened next will
/// have as what its bodies are copies of.
pub struct Offered {
    pub header: coreshape::saved::Header,
    /// Each distinct part, with the chord it was meshed to and the mesh, if it was saved with one.
    pub parts: Vec<(Arc<Body>, Option<(f64, Arc<coreshape::Mesh>)>)>,
}

/// A body's check, and points on it reaching as far as a mesh of it, worked out once. Its volume waits until it's asked for.
fn measure(body: &Body) -> Facts {
    let points = coreshape::reach_points(body, &TessParams::for_size(body.aabb().diagonal()));
    Facts { props: OnceLock::new(), check: validate(body), points }
}

/// What a summary says of one body.
struct Facts {
    /// Its volume and area, once something has asked. See `Facts::props`.
    props: OnceLock<coreshape::MassProps>,
    check: Result<coreshape::Report, Vec<String>>,
    /// Points on it reaching as far as its mesh, for its bounds wherever a copy of it is: the B-rep's box is a safe
    /// overestimate around curves. See `reach_points`.
    points: Vec<coreshape::Vec3>,
}

impl Facts {
    /// The volume and area of the body these are of, worked out the first time. It's always measured the same way, as facts
    /// that depend on the way are let go of when that changes.
    fn props(&self, body: &Body, way: Measuring) -> coreshape::MassProps {
        *self.props.get_or_init(|| coreshape::breaking::allowed(|| measured(way, || mass_properties(body))))
    }
}

/// Tools that can be broken off while they build or measure: those that change a Part Studio, whose change is all made by
/// then, and those that only read one.
fn can_be_broken_off(name: &str) -> bool {
    const READING: &[&str] = &[
        "document_open", "rebuild", "features_list", "bodies_list", "mass_properties", "faces_list", "edges_list", "vertices_list", "find", "chamfer_sides", "planes_list", "holes_list",
        "gears_list", "flat_pattern", "sketch_solve", "sketch_drag", "sketch_regions", "sketch_arrangement",
    ];
    READING.contains(&name) || edit::changes_the_document(name)
}

impl Session {
    pub fn new(root: PathBuf) -> Session {
        let project = Project::new();
        let studio = project.tabs[0].id;
        Session { doc: Document::new(), outcome: None, root, project, studio, active: studio, meshes: Vec::new(), facts: Default::default(), bounds: Default::default(), whole: Default::default(), offers: Vec::new(), build: None, step_offers: Vec::new(), earlier_limit: EARLIER_LIMIT, measuring: Measuring::Quick, break_off: None, changed: false }
    }

    /// A built import as bytes, for `offer_saved_import` when the document is opened again. It's of the Part Studio being
    /// worked on. `mesh_of` gives a part's mesh and the chord it was made to, or nothing to save it without. It's asked
    /// once for each distinct part, in the order `Offered::parts` has them, which an app can keep things of its own by. A part that
    /// doesn't check out as valid isn't saved, since nothing checks it when it's read.
    pub fn saved_import(&self, feature: FeatureId, mesh_of: &dyn Fn(&Arc<Body>) -> Option<(f64, Arc<coreshape::Mesh>)>) -> Result<Vec<u8>, SavedError> {
        let saved = self.doc.import_to_save(feature, &|body| {
            // Saved numbers are always the ones from before, whoever reads them.
            let facts = if self.measuring != Measuring::AsBefore && depends_on_measuring(body) { Arc::new(measure(body)) } else { self.facts_of(body) };
            let report = facts.check.clone().map_err(|why| SavedError::NotSaveable(format!("a part of it isn't valid: {}", why.join("; "))))?;
            Ok(coreshape::saved::Part { body: body.clone(), facts: coreshape::saved::Facts { props: facts.props(body, Measuring::AsBefore), report, points: facts.points.clone() }, mesh: mesh_of(body) })
        })?;
        coreshape::saved::write(&saved)
    }

    /// Reads a saved import, for the next document that's opened to take in place of the file's text, if it has an import
    /// with the same text under the same id. Nothing refers to the bytes afterwards. After that rebuild it's let go of, used
    /// or not: `import_sources` says which. It's let go of too if that document can't be opened, or is a new one.
    pub fn offer_saved_import(&mut self, bytes: &[u8]) -> Result<Offered, SavedError> {
        let saved = Arc::new(coreshape::saved::read(bytes)?);
        let parts = saved.parts.iter().map(|p| (p.body.clone(), p.mesh.clone())).collect();
        self.offers.push(saved.clone());
        Ok(Offered { header: saved.header.clone(), parts })
    }

    /// Each STEP import in the Part Studio being worked on that's built, and where its parts came from.
    pub fn import_sources(&self) -> Vec<(FeatureId, ImportSource)> {
        self.doc.import_sources()
    }

    /// Names the program's build, which saved steps go by, so that what one build saved another never takes: the SHA-256 of
    /// the `.wasm` it's in, say. It has to be another whenever anything in the program is. Until it's set, no step can be
    /// saved or offered. Another name lets go of what was offered under the last. What was built before the first name was set
    /// can be saved after the next rebuild, as what a step goes by isn't worked out before it's needed.
    pub fn set_build(&mut self, name: &str) {
        if self.build.as_deref() != Some(name) {
            self.drop_saved_offers();
            self.build = Some(name.to_string());
            self.settle();
        }
    }

    /// Holds a saved step for the document that `document_open` opens next, to take in place of building a step that depends
    /// on exactly the same. Any number can be offered. Only the first bytes are looked at here, and they're refused if they're
    /// from another build or kind of machine. Whatever turns out damaged later is built as if it hadn't been offered.
    ///
    /// Every Part Studio of that document can take each of them once, whenever it gets to a step it's for, and they share the
    /// bytes. What isn't taken is let go of at the next `document_open` or `document_new`, or by `drop_saved_offers`. If the
    /// document can't be opened, what was offered for it is let go of, and the one that stays open keeps what it had.
    pub fn offer_saved_step(&mut self, bytes: Vec<u8>) -> Result<StepHeader, SavedError> {
        let saved = SavedStep::new(bytes, self.named_build()?)?;
        let header = saved.header.clone();
        self.step_offers.push(Arc::new(saved));
        Ok(header)
    }

    /// Lets go of every saved step that was offered and not taken yet, for the open document and for the next.
    pub fn drop_saved_offers(&mut self) {
        self.step_offers = Vec::new();
        self.each_studio(Document::drop_step_offers);
    }

    /// How many bytes each Part Studio may take for the results its slow steps had before, which are kept for going back to:
    /// `EARLIER_LIMIT`, 200 MB, until it's set, and none are kept at 0. It's beyond what the present results take. What's over
    /// a lower limit is let go of at once. It holds for whatever is opened or added later too.
    pub fn set_earlier_limit(&mut self, bytes: usize) {
        self.earlier_limit = bytes;
        self.settle();
    }

    /// How volumes, areas, meshes to show and STL files are worked out for parts with moved free-form faces, such as hollowed
    /// lofts: `Quick` until it's set, or `AsBefore`. See `coreshape::measuring`. Nothing is built again for it, and no saved
    /// step depends on it, as building a part never does. What was measured and meshed the other way is let go of, and worked
    /// out when it's next asked for. An app that measures or meshes parts itself does it inside `coreshape::measured`.
    pub fn set_measuring(&mut self, way: Measuring) {
        if self.measuring != way {
            self.measuring = way;
            self.facts.get_mut().retain(|_, (b, _)| !depends_on_measuring(b));
            self.meshes.retain(|(b, _, _)| !depends_on_measuring(b));
        }
    }

    pub fn measuring(&self) -> Measuring {
        self.measuring
    }

    /// Passes what's been set for all Part Studios on to each, for those that are new.
    fn settle(&mut self) {
        let (limit, named) = (self.earlier_limit, self.build.is_some());
        self.each_studio(|doc| {
            doc.set_earlier_limit(limit);
            doc.keep_step_keys(named);
        });
    }

    /// Each step in the Part Studio being worked on that's built: what it goes by, what it took to build, and where it came
    /// from, or why it can't be saved. `StepSource::json` gives one as JSON. Empty until a build is named.
    pub fn step_sources(&self) -> Vec<StepSource> {
        self.build.as_ref().map_or_else(Vec::new, |b| self.doc.step_sources(b))
    }

    /// A built step as bytes, for `offer_saved_step` before the document is opened again, or why there can't be any.
    pub fn saved_step(&self, feature: FeatureId) -> Result<Vec<u8>, SavedError> {
        self.doc.saved_step(feature, self.named_build()?)
    }

    /// What Booleans found out about free-form surfaces, as bytes, for `offer_saved_answers` in another run of the same build:
    /// it's what makes a later edit quicker than the first. At most `most` bytes, and what took the longest for its size goes
    /// first. It's one store for everything that was open in this run, so it holds geometry of other documents too, and
    /// belongs in a cache and not in a file that's passed on.
    pub fn saved_answers(&self, most: usize) -> Result<Vec<u8>, SavedError> {
        Ok(coreshape::boolean::again::take(self.named_build()?, most))
    }

    /// Takes in what `saved_answers` gave, before or after a document is opened, and says how many answers that was. Bytes
    /// that are damaged, or from another build or kind of machine, are refused as a whole. An answer is only ever used where
    /// exactly the same is asked, so whatever is built is the same with them and without.
    pub fn offer_saved_answers(&mut self, bytes: &[u8]) -> Result<usize, SavedError> {
        coreshape::boolean::again::offer(bytes, self.named_build()?)
    }

    /// How many answers this run has worked out so far. While it's what it was at the last `saved_answers`, another would
    /// bring nothing new. Those that were offered don't count.
    pub fn answers_added(&self) -> u64 {
        coreshape::boolean::again::added()
    }

    fn named_build(&self) -> Result<&str, SavedError> {
        self.build.as_deref().ok_or_else(|| SavedError::NotSaveable("no build has been named yet: see set_build".into()))
    }

    /// The document being worked on.
    pub fn document(&self) -> &Document {
        &self.doc
    }

    /// The result of the last rebuild, rebuilding if there hasn't been one. For showing what the tools have made, without
    /// keeping a second copy of the document. Nothing that's unchanged gets rebuilt.
    pub fn outcome(&mut self) -> &Outcome {
        self.outcome.get_or_insert_with(|| self.doc.rebuild(None))
    }

    /// The document as it was up to a feature, for rolling back a view. That's only for looking, and tools still see all of it.
    pub fn outcome_upto(&mut self, upto: Option<usize>) -> Outcome {
        self.doc.rebuild(upto)
    }

    /// Sets a flag by which a call can be broken off, or none. Any thread can set it to true while a tool runs, and the call
    /// then stops within about a tenth of a second, as soon as it's building or measuring. It answers with an error whose
    /// `structuredContent` is `{"broken_off": true, "changed": ...}`, which no other error has.
    ///
    /// `changed` says whether the change the tool makes is in the document. It is, for all that change it, with only its
    /// building left open. `document_edit` is all or nothing, so there it's only with `keep_failed`. Everything built by then
    /// is kept, no feature counts as failed, and whatever is called next builds what's missing first, tools that only read
    /// too, so none of them gives an old shape.
    ///
    /// A change that's refused without building is refused whatever the flag says. Nothing here clears the flag: do that
    /// before the next call. Tools that change assemblies or drawings aren't broken off, and nothing is in a program built
    /// with `panic = "abort"`.
    pub fn set_break_off(&mut self, flag: Option<coreshape::breaking::Flag>) {
        self.break_off = flag;
    }

    /// `outcome`, but it can be broken off too.
    pub fn outcome_or_broken_off(&mut self) -> Result<&Outcome, coreshape::breaking::BrokenOff> {
        if self.outcome.is_none() {
            let flag = self.break_off.clone();
            self.outcome = Some(coreshape::breaking::watched(flag.as_ref(), || self.doc.rebuild(None))?);
        }
        Ok(self.outcome())
    }

    /// Calls a tool. Whatever happens, the server carries on: a refusal or even a kernel bug comes
    /// back as a failed result, not a dead connection.
    pub fn call_safely(&mut self, name: &str, args: &Value) -> Value {
        coreshape_document::faults::forget_faults();
        self.changed = false;
        let flag = self.break_off.clone().filter(|_| can_be_broken_off(name));
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| coreshape::breaking::watched(flag.as_ref(), || self.call(name, args))));
        let mut faults = Vec::new();
        let (content, failed) = match result {
            Ok(Err(coreshape::breaking::BrokenOff)) => {
                // What was built before isn't what the document is now.
                self.outcome = None;
                let what = if self.changed { "broken off: the change is made, and what it changes is built with the next call" } else { "broken off: nothing is changed" };
                return Value::obj(vec![
                    ("content", Value::Arr(vec![text(what)])),
                    ("isError", Value::Bool(true)),
                    ("structuredContent", Value::obj(vec![("broken_off", Value::Bool(true)), ("changed", Value::Bool(self.changed))])),
                ]);
            }
            Ok(Ok(Ok(content))) => (content, false),
            Ok(Ok(Err(why))) => {
                faults = coreshape_document::faults::faults_behind(&why);
                (vec![text(why)], true)
            }
            Err(cause) => {
                let what = cause.downcast_ref::<String>().cloned().or_else(|| cause.downcast_ref::<&str>().map(|s| s.to_string()));
                (vec![text(format!("the kernel hit an internal error, which is a bug: {}", what.unwrap_or_default()))], true)
            }
        };
        let mut items = vec![("content", Value::Arr(content)), ("isError", Value::Bool(failed))];
        // What's wrong in a sketch, as data beside the words.
        if !faults.is_empty() {
            items.push(("structuredContent", Value::obj(vec![("faults", edit::faults_value(&faults))])));
        }
        Value::obj(items)
    }

    fn call(&mut self, name: &str, args: &Value) -> R<Vec<Value>> {
        // What's offered is for one document. If that one can't be opened, it mustn't wait here for another.
        let offers = match name {
            "document_open" | "document_new" => Offers { imports: std::mem::take(&mut self.offers), steps: std::mem::take(&mut self.step_offers) },
            _ => Offers::default(),
        };
        known_fields(name, args)?;
        let e = |x: coreshape::Error| x.to_string();
        match name {
            "format_guide" => Ok(vec![text(GUIDE)]),
            "document_new" => {
                self.replace_project(Project::new(), Offers::default());
                Ok(vec![text("A new, empty document is open.")])
            }
            "document_open" => {
                let mass = mass_arg(args)?;
                let contents = match (args.get("path"), args.get("text")) {
                    (Some(_), Some(_)) => return Err("give a path or text, not both".to_string()),
                    (Some(p), None) => {
                        let path = self.inside_root(p.as_str().ok_or("\"path\" must be text")?)?;
                        std::fs::read_to_string(&path).map_err(|why| format!("can't read {}: {why}", path.display()))?
                    }
                    (None, Some(t)) => t.as_str().ok_or("\"text\" must be text")?.to_string(),
                    (None, None) => return Err("give a path or text".to_string()),
                };
                let project = match args.get("blobs") {
                    None | Some(Value::Null) => Project::load_text(&contents).map_err(e)?,
                    Some(Value::Obj(blobs)) => with_blobs(&contents, blobs)?,
                    Some(_) => return Err("\"blobs\" must be an object of texts by their SHA-256".to_string()),
                };
                drop(contents);
                self.replace_project(project, offers);
                self.changed = true;
                self.rebuilt(None, mass)
            }
            "document_save" => {
                let path = self.writable(string_arg(args, "path")?, &["coreshape", "json"])?;
                let contents = self.with_project(|p| p.save_text());
                std::fs::write(&path, &contents).map_err(|why| format!("can't write {}: {why}", path.display()))?;
                Ok(vec![text(format!("Saved {} bytes to {}.", contents.len(), path.display()))])
            }
            "document_show" => match args.get("omit_texts_over") {
                None | Some(Value::Null) => Ok(vec![text(self.doc.save_text())]),
                Some(Value::Num(n)) if *n >= 0.0 => {
                    let mut v = self.doc.to_json_omitting(*n as usize);
                    omit_texts(&mut v, *n as usize);
                    Ok(vec![text(v.to_pretty())])
                }
                Some(_) => Err("\"omit_texts_over\" must be a number of bytes".to_string()),
            },
            "features_list" => {
                if self.outcome.is_none() {
                    self.outcome = Some(self.doc.rebuild(None));
                }
                Ok(vec![text(self.steps_value().to_pretty())])
            }
            "rebuild" => self.rebuilt(position_arg(args, "upto")?, mass_arg(args)?),
            "bodies_list" => {
                self.body()?;
                Ok(vec![text(self.bodies_value(true).to_pretty())])
            }
            "mass_properties" => {
                self.body()?;
                Ok(vec![text(self.mass_value().to_pretty())])
            }
            "faces_list" => {
                let scope = self.scope(args)?;
                Ok(vec![text(faces_value(&scope.body, &scope.of_face)?.to_pretty())])
            }
            "edges_list" => {
                let scope = self.scope(args)?;
                Ok(vec![text(edges_value(&scope.body, &scope.of_edge)?.to_pretty())])
            }
            "find" => self.find(args),
            "chamfer_sides" => self.chamfer_sides(args),
            "planes_list" => {
                let upto = position_arg(args, "upto")?;
                let o = self.doc.rebuild(upto);
                Ok(vec![text(self.planes_value(&o).to_pretty())])
            }
            "holes_list" => {
                let upto = position_arg(args, "upto")?;
                let o = self.doc.rebuild(upto);
                Ok(vec![text(holes_value(&o).to_pretty())])
            }
            "gears_list" => {
                let upto = position_arg(args, "upto")?;
                let o = self.doc.rebuild(upto);
                Ok(vec![text(gears_value(&o, args.get("pair"))?.to_pretty())])
            }
            "flat_pattern" => {
                let upto = position_arg(args, "upto")?;
                let body = match args.get("body").and_then(Value::as_str) {
                    Some(text) => Some(BodyId::parse(text).map_err(|e| e.to_string())?),
                    None => None,
                };
                let o = self.doc.rebuild(upto);
                let flat = self.doc.flat_pattern(&o, body).map_err(|e| e.to_string())?;
                if let Some(path) = args.get("path").and_then(Value::as_str) {
                    let target = self.writable(path, &["dxf"])?;
                    let dxf = coreshape_drawing::flat_dxf::flat_dxf(&flat);
                    std::fs::write(&target, &dxf).map_err(|why| format!("can't write {}: {why}", target.display()))?;
                    return Ok(vec![text(format!("Wrote {} bytes to {}.", dxf.len(), target.display())), text(flat_value(&flat).to_pretty())]);
                }
                Ok(vec![text(flat_value(&flat).to_pretty())])
            }
            "vertices_list" => {
                let scope = self.scope(args)?;
                Ok(vec![text(corners_value(&scope.body, &scope.of_edge).to_pretty())])
            }
            "export" => self.export(args),
            "render" => self.render(args),
            "sketch_solve" => {
                let sketch = self.sketch_arg(args)?;
                let env = self.sketch_env(args)?;
                match sketch.solve_with(&env) {
                    Ok(solved) => Ok(vec![text(solved.to_json().to_text())]),
                    Err(why) => Err(why.to_json().to_text()),
                }
            }
            "sketch_drag" => {
                let sketch = self.sketch_arg(args)?;
                let env = self.sketch_env(args)?;
                let grab = read_grab(args.get("grab").ok_or("\"grab\" is needed")?)?;
                let to = read_point(args.get("to").ok_or("\"to\" is needed")?)?;
                match sketch.drag_with(grab, to, &env) {
                    Ok((after, report)) => Ok(vec![text(
                        Value::obj(vec![
                            ("sketch", after.to_json()),
                            ("reached", Value::Bool(report.reached)),
                            ("distance_from_target", Value::Num(report.distance)),
                        ])
                        .to_text(),
                    )]),
                    Err(why) => Err(why.to_json().to_text()),
                }
            }
            "sketch_regions" => match self.sketch_arg(args)?.regions() {
                Ok(regions) => Ok(vec![text(Value::Arr(regions.iter().map(sk::Region::to_json).collect()).to_text())]),
                Err(why) => Err(why.to_json().to_text()),
            },
            "sketch_arrangement" => {
                let imprint = match args.get("imprint") {
                    None => false,
                    Some(b) => b.as_bool().ok_or("\"imprint\" is true or false")?,
                };
                // Which other sketches cut it, and where the edges are taken, is for this tool alone, so the rest of the context is
                // read without those.
                let with = match args.get("context").and_then(|c| c.get("with")) {
                    Some(list) => coreshape_document::read_with(list).map_err(|x| x.to_string())?,
                    None => Vec::new(),
                };
                let found = if imprint || args.get("context").is_some_and(|c| c.get("with").is_some()) {
                    let sketch = read_sketch(args)?;
                    let context = args.get("context").ok_or("\"imprint\" needs \"context\", with the sketch's plane on a face: {\"plane\": {..., \"on_face\": \"f2:end\"}, \"position\": n}")?;
                    let rest = match context {
                        Value::Obj(items) => Value::Obj(items.iter().filter(|(k, _)| k != "edges_at" && k != "with").cloned().collect()),
                        other => other.clone(),
                    };
                    let (plane, position) = self.sketch_context(&rest)?;
                    let edges_at = position_arg(context, "edges_at")?.map(|n| n.min(self.doc.features().len()));
                    if edges_at.is_some_and(|n| n < position) {
                        return Err("\"edges_at\" is where the feature that picks the regions is or will go, which isn't before the sketch".to_string());
                    }
                    self.doc.sketch_regions_with(&sketch, &plane, position, edges_at, imprint, &with).map_err(|x| x.to_string())?
                } else {
                    self.sketch_arg(args)?.arrangement()
                };
                Ok(vec![text(found.to_json().to_text())])
            }
            other => self.call_edit(other, args).or_else(|| self.call_assembly(other, args)).or_else(|| self.call_drawing(other, args)).or_else(|| self.call_sheet(other, args)).unwrap_or_else(|| Err(format!("there is no tool named \"{other}\""))),
        }
    }

    /// What names in a sketch's dimensions stand for: the open document's parameters, and over them the call's own.
    fn sketch_env(&self, args: &Value) -> R<Env> {
        read_env(args, self.doc.environment().map_err(|x| x.to_string())?)
    }

    /// The sketch a sketch tool is given, with its projected entities placed if there's a context.
    fn sketch_arg(&mut self, args: &Value) -> R<sk::Sketch> {
        let sketch = read_sketch(args)?;
        let Some(context) = args.get("context") else { return Ok(sketch) };
        let (plane, position) = self.sketch_context(context)?;
        self.doc.sketch_in_context(&sketch, &plane, position).map_err(|x| x.to_string())
    }

    /// Where a sketch is, for a sketch tool: its plane, and its place in the history.
    fn sketch_context(&self, context: &Value) -> R<(Placement, usize)> {
        let Value::Obj(fields) = context else { return Err("\"context\" is {\"plane\": placement, \"position\": n}".into()) };
        for (key, _) in fields {
            if key != "plane" && key != "position" {
                return Err(format!("\"context\" has \"{key}\", and takes only \"plane\" and \"position\""));
            }
        }
        let plane = match context.get("plane") {
            Some(p) => coreshape_document::read_placement(p).map_err(|x| x.to_string())?,
            None => Placement::xy(0.0),
        };
        let end = self.doc.features().len();
        Ok((plane, position_arg(context, "position")?.unwrap_or(end).min(end)))
    }

    /// The current body, rebuilding if nothing has yet.
    fn body(&mut self) -> R<Arc<Body>> {
        if self.outcome.is_none() {
            self.outcome = Some(self.doc.rebuild(None));
        }
        self.outcome.as_ref().and_then(|o| o.body.clone()).ok_or_else(|| "there is no solid yet: add a feature that makes one".to_string())
    }

    /// What a tool that looks at the solid is looking at: everything, or the one body it asked for. With several bodies,
    /// whose each face and edge is.
    fn scope(&mut self, args: &Value) -> R<Scope> {
        let whole = self.body()?;
        let o = self.outcome.as_ref().ok_or("nothing has been built")?;
        if let Some(asked) = args.get("body") {
            let name = asked.as_str().ok_or("\"body\" must be the name of a body, like f3 or f3.2")?;
            let id = BodyId::parse(name).map_err(|x| x.to_string())?;
            let Some(part) = o.find_body(id) else {
                let there: Vec<String> = o.bodies.iter().map(|b| b.id.text()).collect();
                return Err(format!("there is no body {name}: there's {}", there.join(", ")));
            };
            return Ok(Scope { body: part.body.clone(), of_face: vec![name.to_string(); part.body.faces.len()], of_edge: vec![name.to_string(); part.body.edges.len()], called: vec![(name.to_string(), name.to_string())] });
        }
        if o.bodies.len() < 2 {
            let called = o.bodies.iter().map(|b| (String::new(), b.id.text())).collect();
            return Ok(Scope { body: whole, of_face: Vec::new(), of_edge: Vec::new(), called });
        }
        let (mut of_face, mut of_edge) = (Vec::with_capacity(whole.faces.len()), Vec::with_capacity(whole.edges.len()));
        for b in &o.bodies {
            let name = b.id.text();
            of_face.extend(std::iter::repeat_n(name.clone(), b.body.faces.len()));
            of_edge.extend(std::iter::repeat_n(name, b.body.edges.len()));
        }
        let called = o.bodies.iter().map(|b| (b.id.text(), b.id.text())).collect();
        Ok(Scope { body: whole, of_face, of_edge, called })
    }

    /// What a query finds, for trying one out before a feature keeps it.
    fn find(&mut self, args: &Value) -> R<Vec<Value>> {
        let e = |x: coreshape::Error| x.to_string();
        let before = before_of(args)?;
        let with_count = |word: &str, query: &Value| {
            let mut items = vec![(word, query.clone())];
            items.extend(args.get("count").map(|c| ("count", c.clone())));
            Value::obj(items)
        };
        let (word, found) = match (args.get("edges"), args.get("faces")) {
            (Some(q), None) => {
                let EdgeSelect::Query(ask) = read_edge_select(&with_count("query", q)).map_err(e)? else { return Err("that isn't a query".to_string()) };
                ("select", self.doc.find_edges(&ask, before))
            }
            (None, Some(q)) => ("key", self.doc.find_faces(&read_face_ask(&with_count("faces", q)).map_err(e)?, before)),
            _ => return Err("find takes \"edges\" or \"faces\", one of the two: a query as format_guide describes them".to_string()),
        };
        let place = if word == "key" { "center" } else { "midpoint" };
        let list = found.map_err(e)?.into_iter().map(|m| Value::obj(vec![(word, m.pick), ("name", Value::str(m.name)), ("body", Value::str(m.body.text())), (place, vec3(m.at))]));
        Ok(vec![text(Value::Arr(list.collect()).to_pretty())])
    }

    fn chamfer_sides(&mut self, args: &Value) -> R<Vec<Value>> {
        let e = |x: coreshape::Error| x.to_string();
        let yes = |key: &str, or: bool| args.get(key).map_or(Ok(or), |v| v.as_bool().ok_or(format!("\"{key}\" must be true or false")));
        let edges = read_edge_select(args.get("edges").ok_or("chamfer_sides takes \"edges\", an edge selection")?).map_err(e)?;
        let flipped = args.get("flipped").map(read_edge_select).transpose().map_err(e)?;
        let found = self.doc.chamfer_sides(&edges, yes("flip", false)?, flipped.as_ref(), yes("propagate", true)?, before_of(args)?).map_err(e)?;
        let list = found.into_iter().map(|s| {
            let face = |k: usize| Value::obj(vec![("key", Value::str(s.faces[k].0.text())), ("name", Value::str(&s.faces[k].1))]);
            let (first, second) = (face(0), face(1));
            Value::obj(vec![("select", s.pick), ("name", Value::str(s.name)), ("body", Value::str(s.body.text())), ("midpoint", vec3(s.at)), ("distance", first), ("distance2", second)])
        });
        Ok(vec![text(Value::Arr(list.collect()).to_pretty())])
    }

    /// Where each plane is, and each sketch's plane, as a rebuild left them.
    fn planes_value(&self, o: &Outcome) -> Value {
        let placed = |f: &coreshape::Frame| vec![("origin", vec3(f.origin)), ("normal", vec3(f.z)), ("x", vec3(f.x)), ("y", vec3(f.y))];
        let mut list = Vec::new();
        for (name, plane) in [("Top", PlaneRef::Top), ("Front", PlaneRef::Front), ("Right", PlaneRef::Right)] {
            let mut items = vec![("plane", plane_ref_value(&plane)), ("name", Value::str(name))];
            items.extend(placed(&plane.standard_frame().expect("a standard plane")));
            list.push(Value::obj(items));
        }
        for (position, step) in o.steps.iter().enumerate() {
            let Some(feature) = self.doc.feature(step.id) else { continue };
            let plane_type = match &feature.op {
                Op::Plane { def, .. } => Some(def.kind()),
                Op::Sketch { .. } | Op::ConstrainedSketch { .. } => None,
                _ => continue,
            };
            let mut items = vec![("id", Value::Num(step.id.0 as f64)), ("name", Value::str(&step.name)), ("type", Value::str(step.kind)), ("position", Value::Num(position as f64))];
            if let Some(kind) = plane_type {
                items.push(("plane_type", Value::str(kind)));
            }
            items.push(("state", Value::str(step.state.word())));
            match &step.state {
                StepState::Rebuilt | StepState::Reused => {
                    if let Some(frame) = self.doc.frame_of(step.id) {
                        items.extend(placed(&frame));
                    }
                }
                StepState::Failed(why) => items.push(("error", Value::str(why))),
                _ => {}
            }
            list.push(Value::obj(items));
        }
        Value::Arr(list)
    }

    /// A body's check and reach, worked out once for as long as it stays the same body, as its volume is when it's asked for.
    fn facts_of(&self, body: &Arc<Body>) -> Arc<Facts> {
        let key = Arc::as_ptr(body) as usize;
        if let Some((_, f)) = self.facts.borrow().get(&key) {
            return f.clone();
        }
        let facts = Arc::new(measure(body));
        self.facts.borrow_mut().insert(key, (body.clone(), facts.clone()));
        facts
    }

    /// Measures every shape among these bodies that isn't measured yet, on every core at once, saying how far it's got. Without
    /// `mass`, volumes and areas are left for later.
    fn measure_new(&self, bodies: &[NamedBody], mass: bool) {
        let way = self.measuring;
        for (body, facts) in self.doc.saved_facts() {
            if way != Measuring::AsBefore && depends_on_measuring(body) {
                continue;
            }
            let known = || Arc::new(Facts { props: OnceLock::from(facts.props), check: Ok(facts.report.clone()), points: facts.points.clone() });
            self.facts.borrow_mut().entry(Arc::as_ptr(body) as usize).or_insert_with(|| (body.clone(), known()));
        }
        // Each with what's known of it, if that's all but its volume.
        type Todo = (Arc<Body>, Option<Arc<Facts>>);
        let mut todo: Vec<Todo> = Vec::new();
        {
            let known = self.facts.borrow();
            let mut seen = std::collections::HashSet::new();
            for b in bodies {
                let shape = b.copy_of.as_ref().map_or(&b.body, |c| &c.body);
                let key = Arc::as_ptr(shape) as usize;
                let had = known.get(&key).map(|(_, f)| f);
                if had.is_none_or(|f| mass && f.props.get().is_none()) && seen.insert(key) {
                    todo.push((shape.clone(), had.cloned()));
                }
            }
        }
        // A body with many traced edges or free-form faces takes long enough that it's measured on its own, sharing its
        // faces among the cores, before the rest are shared out a body to a core.
        let heavy = |b: &Body| {
            let traced = b.edges.iter().filter(|e| matches!(e.curve, Curve::Sampled(_))).count();
            let free = b.faces.iter().filter(|f| matches!(f.surface, Surface::Free { .. })).count();
            traced >= 32 || free >= 32 || b.faces.len() >= 500
        };
        let look = |(b, had): &Todo| {
            let facts = had.clone().unwrap_or_else(|| Arc::new(measure(b)));
            if mass {
                facts.props(b, way);
            }
            facts
        };
        let (big, small): (Vec<Todo>, Vec<Todo>) = todo.into_iter().partition(|(b, _)| heavy(b));
        let n = big.len() + small.len();
        let made = coreshape::breaking::allowed(|| {
            let mut done = 0;
            let mut made: Vec<(Arc<Body>, Arc<Facts>)> = Vec::with_capacity(n);
            for b in big {
                let facts = look(&b);
                made.push((b.0, facts));
                done += 1;
                coreshape::progress::report("measuring", done, n);
            }
            let rest = coreshape::par::map(&small, look, |k| coreshape::progress::report("measuring", done + k, n));
            made.extend(small.into_iter().map(|b| b.0).zip(rest));
            made
        });
        let mut known = self.facts.borrow_mut();
        for (body, facts) in made {
            known.insert(Arc::as_ptr(&body) as usize, (body, facts));
        }
    }

    /// One of the bodies' facts and bounds. A copy of another body is measured as that one, once for all its copies, and
    /// its bounds are that one's moved.
    fn measured(&self, b: &NamedBody) -> (Arc<Facts>, coreshape::Aabb) {
        let (facts, at) = match &b.copy_of {
            Some(c) => (self.facts_of(&c.body), Some(c.at)),
            None => (self.facts_of(&b.body), None),
        };
        let key = Arc::as_ptr(&b.body) as usize;
        if let Some((_, bounds)) = self.bounds.borrow().get(&key) {
            return (facts, *bounds);
        }
        let (mut lo, mut hi) = (coreshape::Vec3::splat(f64::INFINITY), coreshape::Vec3::splat(f64::NEG_INFINITY));
        for &p in &facts.points {
            let q = at.map_or(p, |f| f.to_world(p));
            lo = lo.min(q);
            hi = hi.max(q);
        }
        let bounds = coreshape::Aabb { min: lo, max: hi };
        self.bounds.borrow_mut().insert(key, (b.body.clone(), bounds));
        (facts, bounds)
    }

    /// Forgets what isn't among an outcome's bodies any more. What the last whole history had stays while only a part of it is
    /// built, as it's often gone back to.
    fn keep_facts_of(&self, o: &Outcome) {
        let mut live: std::collections::HashSet<usize> = o.bodies.iter().flat_map(|b| [&b.body, b.copy_of.as_ref().map_or(&b.body, |c| &c.body)]).map(|b| Arc::as_ptr(b) as usize).collect();
        if edit::rolled_back(o) {
            live.extend(self.whole.borrow().iter());
        } else {
            self.whole.replace(live.clone());
        }
        self.facts.borrow_mut().retain(|k, _| live.contains(k));
        self.bounds.borrow_mut().retain(|k, _| live.contains(k));
    }

    /// The volume and area of one of the bodies: a copy's are those of what it's a copy of.
    fn props_of(&self, b: &NamedBody) -> coreshape::MassProps {
        let shape = b.copy_of.as_ref().map_or(&b.body, |c| &c.body);
        self.facts_of(shape).props(shape, self.measuring)
    }

    /// Each body: its name, what made it, and how big it is, without its volume and area unless `mass`.
    fn bodies_value(&self, mass: bool) -> Value {
        let Some(o) = &self.outcome else { return Value::Arr(Vec::new()) };
        Value::Arr(
            o.bodies
                .iter()
                .map(|b| {
                    // The same bounds the summary gives, by the mesh, kept for as long as the body stays the same.
                    let (_, bounds) = self.measured(b);
                    let maker = self.doc.feature(b.id.feature).map_or(String::new(), |f| f.name.clone());
                    let mut items = vec![("body", Value::str(b.id.text()))];
                    if let Some(name) = &b.name {
                        items.push(("name", Value::str(name)));
                    }
                    items.push(("made_by", Value::str(maker)));
                    if mass {
                        let props = self.props_of(b);
                        items.extend([("volume", brief(props.volume)), ("area", brief(props.area))]);
                    }
                    items.extend([
                        ("faces", Value::Num(b.body.faces.len() as f64)),
                        ("box_min", brief3(bounds.min)),
                        ("box_max", brief3(bounds.max)),
                    ]);
                    if b.body.sheet {
                        items.push(("sheet", Value::Bool(true)));
                        items.push(("boundary_edges", Value::Num(b.body.boundary_edges().len() as f64)));
                    }
                    Value::obj(items)
                })
                .collect(),
        )
    }

    /// The volumes and areas a summary without them leaves out, and what it would say of them.
    fn mass_value(&self) -> Value {
        let Some(o) = &self.outcome else { return Value::Null };
        self.measure_new(&o.bodies, true);
        let (volume, area, note) = self.mass_of(&o.bodies);
        let mut items = vec![("volume", brief(volume)), ("area", brief(area))];
        if o.bodies.len() > 1 {
            items.push(("volume_note", Value::str(COUNTS_TWICE)));
        }
        if let Some(note) = note {
            items.push(("notes", Value::Arr(vec![Value::str(note)])));
        }
        if o.bodies.len() > 1 {
            let each = o.bodies.iter().map(|b| {
                let props = self.props_of(b);
                Value::obj(vec![("body", Value::str(b.id.text())), ("volume", brief(props.volume)), ("area", brief(props.area))])
            });
            items.push(("bodies", Value::Arr(each.collect())));
        }
        Value::obj(items)
    }

    /// The bodies' volume and area together. A volume that can't be worked out closely says so, with how far out it can be: as
    /// where an edge is traced between faces that come near tangent along it, and what's integrated along it is thrown out.
    fn mass_of(&self, bodies: &[NamedBody]) -> (f64, f64, Option<String>) {
        let (mut volume, mut area, mut error) = (0.0, 0.0, 0.0);
        for props in bodies.iter().map(|b| self.props_of(b)) {
            volume += props.volume;
            area += props.area;
            error += props.volume_error;
        }
        (volume, area, loosely_measured(volume, error))
    }

    fn rebuilt(&mut self, upto: Option<usize>, mass: bool) -> R<Vec<Value>> {
        self.outcome = Some(self.doc.rebuild(upto));
        Ok(vec![text(self.summary(mass).to_pretty())])
    }

    fn steps_value(&self) -> Value {
        let Some(o) = &self.outcome else { return Value::Arr(Vec::new()) };
        Value::Arr(
            o.steps
                .iter()
                .map(|s| {
                    let mut items = vec![
                        ("id", Value::Num(s.id.0 as f64)),
                        ("name", Value::str(&s.name)),
                        ("type", Value::str(s.kind)),
                        ("state", Value::str(s.state.word())),
                    ];
                    if let StepState::Failed(why) = &s.state {
                        items.push(("error", Value::str(why)));
                    }
                    if !s.faults.is_empty() {
                        items.push(("faults", edit::faults_value(&s.faults)));
                    }
                    if let Some(fault) = &s.query_fault {
                        items.push(("query_fault", fault.to_json()));
                    }
                    if !s.notes.is_empty() {
                        items.push(("notes", Value::Arr(s.notes.iter().map(Value::str).collect())));
                    }
                    Value::obj(items)
                })
                .collect(),
        )
    }

    /// What a rebuild did, and what the solid is now. Without `mass`, no volume or area is in it or worked out for it.
    fn summary(&self, mass: bool) -> Value {
        let Some(o) = &self.outcome else { return Value::Null };
        let mut items = vec![("features", self.steps_value())];
        if let Some(i) = o.failed {
            let s = &o.steps[i];
            let why = match &s.state {
                StepState::Failed(w) => w.as_str(),
                _ => "",
            };
            items.push(("failed", Value::str(format!("f{} ({}): {why}. The solid shown is from before it.", s.id.0, s.name))));
        }
        match &o.body {
            Some(body) => {
                let mut notes = Vec::new();
                // What features said about what they did, such as the parts of a file they left out, or that a cut met nothing.
                for s in o.steps.iter().filter(|s| matches!(s.state, StepState::Rebuilt | StepState::Reused)) {
                    for n in &s.notes {
                        notes.push(Value::str(format!("f{} ({}): {n}", s.id.0, s.name)));
                    }
                }
                // A curve that closes nothing no longer stops a sketch, so say which ones those were.
                // Unless they're there to be used open, as a rib's line is.
                for s in o.steps.iter().filter(|s| s.kind == "constrained_sketch" && !self.doc.open_curves_used(s.id)) {
                    if let Ok(found) = self.doc.sketch_arrangement(s.id) {
                        // A text's missing characters are the sketch step's own note.
                        let mut who: Vec<u32> = found.ignored.iter().filter(|i| !matches!(i.why, sk::WhyIgnored::NotInFont { .. } | sk::WhyIgnored::UnknownFont)).map(|i| i.entity.0).collect();
                        who.sort_unstable();
                        who.dedup();
                        if !who.is_empty() {
                            let list = who.iter().map(u32::to_string).collect::<Vec<_>>().join(", ");
                            notes.push(Value::str(format!("f{} ({}): the curves of entities {list}, or parts of them, close no outline, so they add no material. The outlines that do close were used", s.id.0, s.name)));
                        }
                    }
                }
                if !notes.is_empty() {
                    items.push(("notes", Value::Arr(notes)));
                }
                // Body by body, as the outcome's body is them all side by side, and one that hasn't changed needn't be
                // measured again. One body is the whole.
                // Hundreds of parts can take a while the first time, so it says how far it's got.
                self.measure_new(&o.bodies, mass);
                let measured: Vec<(Arc<Facts>, coreshape::Aabb)> = o.bodies.iter().map(|b| self.measured(b)).collect();
                self.keep_facts_of(o);
                let mut bounds: Option<coreshape::Aabb> = None;
                for (_, b) in &measured {
                    bounds = Some(match bounds {
                        None => *b,
                        Some(a) => coreshape::Aabb { min: a.min.min(b.min), max: a.max.max(b.max) },
                    });
                }
                let facts: Vec<Arc<Facts>> = measured.into_iter().map(|m| m.0).collect();
                let bounds = bounds.unwrap_or_else(|| body.aabb());
                let whole = mass.then(|| self.mass_of(&o.bodies));
                if let Some(note) = whole.as_ref().and_then(|w| w.2.as_ref()).map(Value::str) {
                    match items.iter_mut().find(|(k, _)| *k == "notes") {
                        Some((_, Value::Arr(list))) => list.push(note),
                        _ => items.push(("notes", Value::Arr(vec![note]))),
                    }
                }
                let mut solid: Vec<(&str, Value)> = whole.iter().flat_map(|(volume, area, _)| [("volume", brief(*volume)), ("area", brief(*area))]).collect();
                solid.extend([
                    ("bounds_min", brief3(bounds.min)),
                    ("bounds_max", brief3(bounds.max)),
                    ("faces", Value::Num(body.faces.len() as f64)),
                    ("edges", Value::Num(body.edges.len() as f64)),
                ]);
                let defects: Vec<Value> = if o.bodies.len() == 1 {
                    facts[0].check.as_ref().err().map_or(Vec::new(), |d| d.iter().map(Value::str).collect())
                } else {
                    o.bodies
                        .iter()
                        .zip(&facts)
                        .flat_map(|(b, f)| f.check.as_ref().err().map_or(Vec::new(), |d| d.iter().map(|x| Value::str(format!("body {}: {x}", b.id.text()))).collect()))
                        .collect()
                };
                if defects.is_empty() {
                    solid.push(("valid", Value::Bool(true)));
                    let shells: usize = facts.iter().filter_map(|f| f.check.as_ref().ok()).map(|r| r.shells).sum();
                    let genus: Vec<Value> = facts.iter().filter_map(|f| f.check.as_ref().ok()).flat_map(|r| r.genus.iter().map(|g| Value::Num(*g as f64))).collect();
                    solid.push(("shells", Value::Num(shells as f64)));
                    solid.push(("holes_through", Value::Arr(genus)));
                } else {
                    solid.push(("valid", Value::Bool(false)));
                    solid.push(("defects", Value::Arr(defects)));
                }
                let touching = body.contact_vertices();
                if touching > 0 {
                    solid.push(("touching_points", Value::Num(touching as f64)));
                }
                if o.bodies.iter().any(|b| b.body.sheet) {
                    solid.push(("sheets", Value::Num(o.bodies.iter().filter(|b| b.body.sheet).count() as f64)));
                    solid.push(("sheet_note", Value::str("a sheet is an open surface: it has area, and no volume unless it closes")));
                }
                if o.bodies.len() > 1 {
                    if mass {
                        solid.push(("volume_note", Value::str(COUNTS_TWICE)));
                    }
                    items.push(("bodies", self.bodies_value(mass)));
                }
                items.push(("solid", Value::obj(solid)));
            }
            None => items.push(("solid", Value::Null)),
        }
        Value::obj(items)
    }

    /// Resolves a path under the root, refusing anything that would leave it.
    fn inside_root(&self, path: &str) -> R<PathBuf> {
        let refuse = || format!("\"{path}\" is outside the folder this server may use, {}", self.root.display());
        let p = Path::new(path);
        let root = self.root.canonicalize().map_err(|why| format!("the root folder can't be used: {why}"))?;
        let joined = if p.is_absolute() { p.to_path_buf() } else { root.join(p) };
        if joined.components().any(|c| matches!(c, Component::ParentDir)) {
            return Err(refuse());
        }
        // A link inside the root can still point out of it, so what counts is where it really leads.
        let check = if joined.exists() { joined.clone() } else { joined.parent().map(Path::to_path_buf).ok_or_else(refuse)? };
        let real = check.canonicalize().map_err(|why| format!("can't use {}: {why}", check.display()))?;
        if !real.starts_with(&root) {
            return Err(refuse());
        }
        Ok(joined)
    }

    fn writable(&self, path: &str, kinds: &[&str]) -> R<PathBuf> {
        let resolved = self.inside_root(path)?;
        let extension = resolved.extension().and_then(|x| x.to_str()).unwrap_or("").to_lowercase();
        if !kinds.contains(&extension.as_str()) {
            return Err(format!("\"{path}\" should end in .{}", kinds.join(" or .")));
        }
        Ok(resolved)
    }

    fn export(&mut self, args: &Value) -> R<Vec<Value>> {
        let format = string_arg(args, "format")?;
        let path = args.get("path").and_then(Value::as_str);
        let colors = part_colors(args)?;
        if !colors.is_empty() && format != "step" {
            return Err(format!("\"part_colors\" is for step: {format} has no colors"));
        }
        let color_of = |name: &str| colors.iter().find(|c| c.0 == name).map(|c| c.1);
        let (bytes, kinds): (Vec<u8>, &[&str]) = match format {
            "coreshape" => (self.with_project(|p| p.save_text()).into_bytes(), &["coreshape", "json"]),
            "step" if args.get("body").is_none() && self.active_assembly().is_some() => {
                let tab = self.active;
                let label = self.project.tab(tab).map_or_else(|_| "model".to_string(), |t| t.name.clone());
                if !colors.is_empty() {
                    colors_match(&colors, &self.solved()?.placed.iter().map(|p| p.name.clone()).collect::<Vec<_>>())?;
                }
                let text = self.with_project(|p| p.step_text_colored(tab, &label, &color_of)).map_err(|x| x.to_string())?;
                (text.into_bytes(), &["step", "stp"])
            }
            "step" => {
                let scope = self.scope(args)?;
                // Each body as its own solids, unless one was asked for.
                colors_match(&colors, &scope.called.iter().map(|c| c.1.clone()).collect::<Vec<_>>())?;
                let asked = args.get("body").and_then(Value::as_str);
                let bodies = self.outcome.as_ref().map_or(&[][..], |o| &o.bodies);
                // Each with its own name, or the name of the feature that made it.
                let named: Vec<(String, String, Arc<Body>)> = bodies
                    .iter()
                    .filter(|b| asked.is_none_or(|a| a == b.id.text()))
                    .map(|b| {
                        let made_by = || match self.doc.feature(b.id.feature) {
                            Some(f) if b.id.index == 0 => f.name.clone(),
                            Some(f) => format!("{} ({})", f.name, b.id.index + 1),
                            None => b.id.text(),
                        };
                        (b.id.text(), b.name.clone().unwrap_or_else(made_by), b.body.clone())
                    })
                    .collect();
                let parts: Vec<StepPart> = named.iter().map(|(id, name, body)| StepPart { name, body, color: color_of(id) }).collect();
                let text = write_step_parts(&parts, "model");
                (text.into_bytes(), &["step", "stp"])
            }
            "stl" => {
                let body = self.view_scope(args)?.body;
                let mesh = measured(self.measuring, || tessellate(&body, &TessParams::for_size(body.aabb().diagonal()))).map_err(|x| x.to_string())?;
                (coreshape::export::stl::write_binary(&mesh, "model"), &["stl"])
            }
            other => return Err(format!("unknown format \"{other}\"; expected step, stl or coreshape")),
        };
        match path {
            Some(p) => {
                let target = self.writable(p, kinds)?;
                std::fs::write(&target, &bytes).map_err(|why| format!("can't write {}: {why}", target.display()))?;
                Ok(vec![text(format!("Wrote {} bytes to {}.", bytes.len(), target.display()))])
            }
            None if format == "stl" => Err("an STL is binary, so it needs a \"path\" to go to".to_string()),
            None => Ok(vec![text(String::from_utf8(bytes).map_err(|_| "the export isn't text".to_string())?)]),
        }
    }

    /// What render and STL look at: the selected assembly, with each instance as a body of its own, or the Part Studio.
    fn view_scope(&mut self, args: &Value) -> R<Scope> {
        if args.get("body").is_some() || self.active_assembly().is_none() {
            return self.scope(args);
        }
        let solved = match args.get("explode") {
            // An exploded view, as far through its steps as asked.
            Some(x) => {
                let tab = self.active_assembly().ok_or("no assembly is selected")?;
                let id = x.get("id").and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && *n >= 0.0).ok_or("\"explode\" is {\"id\": n, \"amount\": 0 to 1}")? as u32;
                let amount = x.get("amount").and_then(Value::as_f64).unwrap_or(1.0);
                self.with_project(|p| p.exploded(tab, id, amount)).map_err(|why| why.to_string())?
            }
            None => self.solved()?,
        };
        let whole = solved.whole().ok_or("there are no parts in this assembly yet: instance_add puts some in")?;
        let (mut of_face, mut of_edge) = (Vec::new(), Vec::new());
        for p in &solved.placed {
            let name = format!("{:?}", p.path);
            of_face.extend(std::iter::repeat_n(name.clone(), p.body.faces.len()));
            of_edge.extend(std::iter::repeat_n(name, p.body.edges.len()));
        }
        let called = solved.placed.iter().map(|p| (format!("{:?}", p.path), p.name.clone())).collect();
        Ok(Scope { body: Arc::new(whole), of_face, of_edge, called })
    }

    fn render(&mut self, args: &Value) -> R<Vec<Value>> {
        let scope = self.view_scope(args)?;
        let body = scope.body.clone();
        let size = |key: &str, default: u32| -> R<u32> {
            match args.get(key).and_then(Value::as_f64) {
                None => Ok(default),
                Some(n) if (16.0..=3000.0).contains(&n) => Ok(n as u32),
                Some(n) => Err(format!("\"{key}\" of {n} is out of range: it must be from 16 to 3000")),
            }
        };
        let (width, height) = (size("width", 800)?, size("height", 600)?);
        let names: Vec<String> = body.faces.iter().map(|f| FaceRef::from_tag(f.tag).name()).collect();
        let view_name = args.get("view").and_then(Value::as_str).unwrap_or("iso");
        let four = view_name == "four";
        let view = match (args.get("azimuth").and_then(Value::as_f64), args.get("elevation").and_then(Value::as_f64)) {
            (None, None) => {
                if four {
                    View::Iso
                } else {
                    View::parse(view_name).ok_or_else(|| format!("unknown view \"{view_name}\"; expected iso, front, back, left, right, top, bottom or four"))?
                }
            }
            (a, e) => View::Orbit { azimuth: a.unwrap_or(0.0), elevation: e.unwrap_or(0.0) },
        };
        let mut highlight_faces = Vec::new();
        if let Some(list) = args.get("highlight_faces") {
            for item in list.as_array().ok_or("\"highlight_faces\" must be a list of face names")? {
                let name = item.as_str().ok_or("\"highlight_faces\" must be a list of face names")?;
                let key = FaceKey::parse(name).map_err(|x| x.to_string())?;
                let before = highlight_faces.len();
                highlight_faces.extend(find_faces(body.as_ref(), &key));
                if highlight_faces.len() == before {
                    return Err(format!("no face is named {name}. faces_list gives the names there are."));
                }
            }
        }
        let mut highlight_edges = Vec::new();
        if let Some(selection) = args.get("highlight_edges") {
            let query = read_edge_select(selection).map_err(|x| x.to_string())?;
            let env = self.doc.environment().map_err(|x| x.to_string())?;
            let bodies: Vec<NamedBody> = match &self.outcome {
                Some(o) if query.is_asking() && (args.get("body").is_some() || self.active_assembly().is_none()) => {
                    let only = args.get("body").and_then(Value::as_str);
                    o.bodies.iter().filter(|b| only.is_none_or(|name| b.id.text() == name)).cloned().collect()
                }
                _ => Vec::new(),
            };
            // Which body is which, and what made it, is for a query to ask of the document.
            highlight_edges = match bodies.is_empty() {
                true => select_edges(&query, &body, &env),
                false => self.doc.select_edges_on(&query, &bodies),
            }
            .map_err(|x| x.to_string())?;
        }
        let labelled = args.get("labels").and_then(Value::as_bool).unwrap_or(false);
        // Separate bodies are hard to tell apart in one colour, so that's how they're shown unless asked otherwise.
        let groups: Vec<u32> = {
            let mut seen: Vec<&String> = Vec::new();
            scope
                .of_face
                .iter()
                .map(|name| match seen.iter().position(|n| *n == name) {
                    Some(g) => g as u32,
                    None => {
                        seen.push(name);
                        seen.len() as u32 - 1
                    }
                })
                .collect()
        };
        let several = groups.iter().any(|g| *g > 0);
        let asked = part_colors(args)?;
        if !asked.is_empty() && args.get("colors").is_some() {
            return Err("give colors or part_colors, not both".to_string());
        }
        colors_match(&asked, &scope.called.iter().map(|c| c.1.clone()).collect::<Vec<_>>())?;
        // In the order of the groups, which is that of the first face of each part.
        let mut group_colors: Vec<Option<[u8; 3]>> = Vec::new();
        for (f, g) in groups.iter().enumerate() {
            if *g as usize == group_colors.len() {
                let called = scope.called.iter().find(|c| c.0 == scope.of_face[f]);
                group_colors.push(called.and_then(|c| asked.iter().find(|a| a.0 == c.1)).map(|a| a.1));
            }
        }
        if groups.is_empty() {
            group_colors.extend(asked.first().map(|a| Some(a.1)));
        }
        let colors = match args.get("colors").and_then(Value::as_str) {
            None if several || !asked.is_empty() => Colors::ByGroup,
            None | Some("plain") => Colors::Plain,
            Some("faces") => Colors::ByFace,
            Some("bodies") => Colors::ByGroup,
            Some(other) => return Err(format!("unknown colors \"{other}\"; expected plain, faces or bodies")),
        };
        let options = Options {
            width,
            height,
            view,
            colors,
            highlight_faces,
            highlight_edges,
            face_names: if labelled { names.clone() } else { Vec::new() },
            face_groups: groups,
            group_colors,
        };
        let image = if four { render_four(&body, &options) } else { render(&body, &options) }.map_err(|x| x.to_string())?;
        let png = image.to_png();
        if let Some(p) = args.get("path").and_then(Value::as_str) {
            let target = self.writable(p, &["png"])?;
            std::fs::write(&target, &png).map_err(|why| format!("can't write {}: {why}", target.display()))?;
        }
        let mut seen: Vec<(String, usize)> = Vec::new();
        for &(f, count) in &image.visible_faces {
            match seen.iter_mut().find(|s| s.0 == names[f]) {
                Some(s) => s.1 += count,
                None => seen.push((names[f].clone(), count)),
            }
        }
        seen.sort_by_key(|s| std::cmp::Reverse(s.1));
        let mut info = vec![
            ("mm_per_pixel", Value::Num(image.mm_per_pixel)),
            ("visible_faces", Value::Arr(seen.iter().map(|s| Value::str(&s.0)).collect())),
        ];
        if let Some(o) = &self.outcome {
            if let Some(i) = o.failed {
                info.push(("note", Value::str(format!("f{} failed, so this shows the solid from before it", o.steps[i].id.0))));
            }
        }
        Ok(vec![
            Value::obj(vec![("type", Value::str("image")), ("data", Value::str(base64(&png))), ("mimeType", Value::str("image/png"))]),
            text(Value::obj(info).to_text()),
        ])
    }
}

/// What a tool is looking at. The names of the bodies are empty when there's only one to speak of.
struct Scope {
    body: Arc<Body>,
    of_face: Vec<String>,
    of_edge: Vec<String>,
    /// What each part is called, for each name in `of_face`: an instance's name, where `of_face` has its path.
    called: Vec<(String, String)>,
}

/// A round face's axis: a point on it, which is where its radius is measured, and which way it goes.
fn axis_value(frame: &coreshape::Frame) -> Value {
    Value::obj(vec![("point", vec3(frame.origin)), ("direction", vec3(frame.z))])
}

/// Each vertex as an extrude's end names it: by the keys of the faces it's on, with a place if those fit several vertices.
fn vertices_value(body: &Body, keys: &[FaceKey]) -> Vec<Value> {
    vertex_picks(body, keys).iter().map(vertex_ref_value).collect()
}

/// Each corner: where it is, the edges that meet there, and the vertex that picks it.
fn corners_value(body: &Body, of_edge: &[String]) -> Value {
    let keys = face_keys(body);
    let vertices = vertices_value(body, &keys);
    let uses = body.edge_uses();
    let mut meeting: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (e, edge) in body.edges.iter().enumerate() {
        meeting[edge.v0].push(e);
        if edge.v1 != edge.v0 {
            meeting[edge.v1].push(e);
        }
    }
    let list = (0..body.vertices.len())
        .filter(|&v| !meeting[v].is_empty())
        .map(|v| {
            let mut items = vec![
                ("vertex", vertices[v].clone()),
                ("at", vec3(body.vertices[v])),
                ("edges", Value::Arr(meeting[v].iter().map(|&e| Value::str(edge_name(body, e, &uses))).collect())),
            ];
            if let Some(owner) = of_edge.get(meeting[v][0]) {
                items.push(("body", Value::str(owner)));
            }
            Value::obj(items)
        })
        .collect();
    Value::Arr(list)
}

fn faces_value(body: &Body, of_face: &[String]) -> R<Value> {
    let n = body.faces.len();
    // The facets give the middle of a face, and the area only of one that's slow to measure: they fall short of a round edge.
    let facets = Facets::of(body).map_err(|x| x.to_string())?;
    let all: Vec<usize> = (0..n).collect();
    let shown = shown_areas(body, &all, || Ok(&facets)).map_err(|x| x.to_string())?;
    let mut out = Vec::with_capacity(n);
    let keys = face_keys(body);
    for (i, face) in body.faces.iter().enumerate() {
        let name = FaceRef::from_tag(face.tag).name();
        let on = facets.center[i];
        let normal = face.surface.normal(on) * if face.flipped { -1.0 } else { 1.0 };
        let mut items = vec![
            ("name", Value::str(name)),
            ("key", Value::str(keys[i].text())),
            ("surface", Value::str(surface_word(&face.surface))),
            ("area", brief(shown[i])),
            ("center", vec3(on)),
            ("normal", vec3(normal)),
        ];
        if let Some(owner) = of_face.get(i) {
            items.push(("body", Value::str(owner)));
        }
        match face.surface {
            Surface::Cylinder { radius, frame } => {
                items.push(("radius", num(radius)));
                // Its zero is where a hole placed on it counts degrees from.
                items.push(("axis", Value::obj(vec![("point", vec3(frame.origin)), ("direction", vec3(frame.z)), ("zero", vec3(frame.x))])));
            }
            Surface::Sphere { radius, .. } => items.push(("radius", num(radius))),
            Surface::Cone { radius, frame, half_angle } => {
                items.push(("radius", num(radius)));
                items.push(("half_angle", num(half_angle.to_degrees())));
                items.push(("axis", axis_value(&frame)));
            }
            Surface::Torus { major, minor, frame } => {
                items.push(("major", num(major)));
                items.push(("minor", num(minor)));
                items.push(("axis", axis_value(&frame)));
            }
            Surface::Plane(_) | Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Free { .. } => {}
        }
        out.push(Value::obj(items));
    }
    Ok(Value::Arr(out))
}

fn edges_value(body: &Body, of_edge: &[String]) -> R<Value> {
    let uses = body.edge_uses();
    let mut out = Vec::with_capacity(body.edges.len());
    let names: Vec<String> = (0..body.edges.len()).map(|e| edge_name(body, e, &uses)).collect();
    let keys = face_keys(body);
    let vertices = vertices_value(body, &keys);
    let picks = edge_picks(body, &keys);
    for (e, edge) in body.edges.iter().enumerate() {
        let midpoint = body.edge_midpoint(e);
        let length = edge_length(body, e);
        let select = edge_select_value(&picks[e]);
        let mut items = vec![
            ("name", Value::str(&names[e])),
            ("select", select),
            ("length", num(length)),
            ("midpoint", vec3(midpoint)),
            ("start", vec3(body.vertices[edge.v0])),
            ("end", vec3(body.vertices[edge.v1])),
            ("start_vertex", vertices[edge.v0].clone()),
            ("end_vertex", vertices[edge.v1].clone()),
        ];
        if let Some(owner) = of_edge.get(e) {
            items.push(("body", Value::str(owner)));
        }
        if uses[e].len() < 2 {
            items.push(("boundary", Value::Bool(true)));
        }
        items.push(("curve", Value::str(curve_word(&edge.curve))));
        match &edge.curve {
            Curve::Line { dir, .. } => {
                items.push(("direction", vec3(*dir)));
            }
            Curve::Circle { frame, radius } => {
                items.push(("radius", num(*radius)));
                items.push(("center", vec3(frame.origin)));
            }
            Curve::Ellipse { .. } | Curve::Sampled(_) | Curve::Spline(_) => {}
        }
        out.push(Value::obj(items));
    }
    Ok(Value::Arr(out))
}

fn read_sketch(args: &Value) -> R<sk::Sketch> {
    let v = args.get("sketch").ok_or("\"sketch\" is needed")?;
    // Agents shouldn't have to repeat the header, so it is added when left out.
    let with_header = match v {
        Value::Obj(items) if v.get("format").is_none() => {
            let mut all = vec![("format".to_string(), Value::str(sk::SKETCH_FORMAT)), ("version".to_string(), Value::Num(sk::SKETCH_VERSION))];
            all.extend(items.iter().cloned());
            Value::Obj(all)
        }
        other => other.clone(),
    };
    sk::Sketch::from_json(&with_header).map_err(|x| {
        coreshape_document::faults::note_faults(&x.message, None, &x.faults);
        x.message
    })
}

/// Adds a call's own parameters to these.
fn read_env(args: &Value, mut env: Env) -> R<Env> {
    if let Some(Value::Obj(items)) = args.get("parameters") {
        for (k, v) in items {
            env.insert(k.clone(), v.as_f64().ok_or_else(|| format!("parameter \"{k}\" must be a number"))?);
        }
    }
    Ok(env)
}

fn read_point(v: &Value) -> R<[f64; 2]> {
    match v.as_array() {
        Some([a, b]) => match (a.as_f64(), b.as_f64()) {
            (Some(a), Some(b)) => Ok([a, b]),
            _ => Err("a point is written [x, y]".to_string()),
        },
        _ => Err("a point is written [x, y]".to_string()),
    }
}

fn read_grab(v: &Value) -> R<sk::Grab> {
    if let Some(s) = v.as_str() {
        return Ok(sk::Grab::Point(sk::Ref::parse(s)?));
    }
    let edge = v.get("edge").and_then(Value::as_f64).ok_or("\"grab\" is a point such as \"7.end\", or {\"edge\": 7, \"at\": [x, y]}")?;
    let at = read_point(v.get("at").ok_or("grabbing an edge needs \"at\", where it was grabbed")?)?;
    Ok(sk::Grab::Edge { entity: sk::EntityId(edge as u32), at })
}

/// What's said beside several bodies' volume.
const COUNTS_TWICE: &str = "the bodies are separate, so this counts twice wherever they overlap";

/// Whether volumes and areas are wanted in the answer, as they are unless it's said they aren't.
fn mass_arg(args: &Value) -> R<bool> {
    match args.get("mass") {
        None | Some(Value::Null) => Ok(true),
        Some(b) => b.as_bool().ok_or_else(|| "\"mass\" is true or false".to_string()),
    }
}

/// What to say of a volume that's only known to within `error`, if that's worth saying.
fn loosely_measured(volume: f64, error: f64) -> Option<String> {
    (error > 1e-6 * volume.abs().max(1.0)).then(|| format!("the volume is only good to within {error:.3}: an edge on the part can't be traced closely enough to measure it, as where faces meet nearly tangent"))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// With `"mass": false`, nothing is measured at all, not just left out of the answer, until something asks.
    #[test]
    fn volumes_left_out_are_not_worked_out() {
        let mut s = Session::new(PathBuf::from("."));
        let mut call = |name: &str, args: &str| {
            let done = s.call(name, &json::parse(args).unwrap()).unwrap();
            assert!(!done.is_empty());
            let facts = s.facts.borrow();
            (facts.len(), facts.values().filter(|(_, f)| f.props.get().is_some()).count())
        };
        let file = |w: f64| format!(r#"{{"type":"sketch","regions":[{{"outer":{{"type":"rect","w":{w},"h":10}}}}]}}"#);
        call("feature_add", &format!(r#"{{"feature":{}}}"#, file(20.0)));
        assert_eq!(call("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"length":5}}"#), (1, 1));
        assert_eq!(call("feature_edit", &format!(r#"{{"id":1,"feature":{},"mass":false}}"#, file(30.0))), (1, 0));
        assert_eq!(call("rebuild", r#"{"mass":false}"#), (1, 0));
        assert_eq!(call("mass_properties", "{}"), (1, 1));
        // Every tool that changes the document and rebuilds takes it.
        let mut before = 1;
        for (name, args) in [
            ("parameter_set", r#"{"name":"w","value":3,"mass":false}"#),
            ("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":4,"dy":4,"dz":4,"at":{"origin":[90,0,0]},"mode":"new_body"},"mass":false}"#),
            ("feature_move", r#"{"id":3,"position":0,"mass":false}"#),
            ("feature_suppress", r#"{"id":3,"suppressed":true,"mass":false}"#),
            ("feature_delete", r#"{"id":3,"mass":false}"#),
            ("document_edit", r#"{"steps":[{"tool":"feature_edit","args":{"id":2,"feature":{"type":"extrude","sketch":1,"length":7}}}],"mass":false}"#),
        ] {
            let (all, measured) = call(name, args);
            // What was measured can go with its body, and nothing more is.
            assert!(all >= 1 && measured <= before, "{name}: {measured} of {all}");
            before = measured;
        }
        assert_eq!(before, 0);
        assert_eq!(call("mass_properties", "{}").1, 1);
        // What's known already isn't let go of.
        assert_eq!(call("rebuild", r#"{"mass":false}"#), (1, 1));
        let saved = s.doc.save_text();
        let mut s = Session::new(PathBuf::from("."));
        s.call("document_open", &Value::obj(vec![("text", Value::str(saved)), ("mass", Value::Bool(false))])).unwrap();
        assert!(s.facts.borrow().len() == 1 && s.facts.borrow().values().all(|(_, f)| f.props.get().is_none()));
        s.call("bodies_list", &Value::obj(vec![])).unwrap();
        assert!(s.facts.borrow().values().all(|(_, f)| f.props.get().is_some()));
    }

    #[test]
    fn a_volume_that_cant_be_measured_closely_says_so() {
        assert!(loosely_measured(84101.7, 5.25).unwrap().contains("only good to within 5.250"));
        assert!(loosely_measured(83201.5, 0.08).is_none());
        // A part with next to no volume is held to a millionth, and not to a part of nothing.
        assert!(loosely_measured(0.0, 1e-7).is_none() && loosely_measured(0.0, 1e-3).is_some());
    }
}

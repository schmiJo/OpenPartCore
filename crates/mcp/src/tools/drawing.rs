//! The tools for drawings: a drawing tab of a part or an assembly, its views and dimensions, and writing it out. Every tool
//! that changes a drawing answers with a picture of it, so the change can be seen.

use super::*;
use coreshape_assembly::DrawingSource;
use coreshape_drawing::{known_fields, out, read_breaks, read_dim_kind, read_keep_clear, read_view_kind, read_whole, Drawing, Language, Page, Projection, Title, View, ViewKind};

pub(super) const TOOLS: &[(&str, &str, &str, &str)] = &[
    ("drawing_new", "Adds a drawing tab, an engineering drawing of the Part Studio being worked on, one of its parts, or an assembly, and selects it. By default the front, top and right views and an iso one, laid out by first-angle projection as in Europe, on an A3 sheet at the largest standard scale that fits, with overall sizes and hole diameters dimensioned and tapped holes' threads drawn. Answers with a picture of it. It follows the model: change the part and draw it again.", r#"{"name": {"type": "string"}, "part": {"type": "string", "description": "One part, like f3, from bodies_list. Leave out for all of the Part Studio's parts."}, "assembly": {"type": "integer", "description": "An assembly tab to draw, instead."}, "sheet": {"type": "string", "enum": ["A4", "A3", "A2", "A1", "A0", "ANSI A", "ANSI B", "ANSI C", "ANSI D", "ANSI E"]}, "projection": {"type": "string", "enum": ["first_angle", "third_angle"]}, "scale": {"type": "number", "description": "0.5 for 1:2. Leave out to fit."}, "views": {"type": "array", "description": "Each {type: front, back, top, bottom, left, right, iso, section, detail, auxiliary or flat}, with the arguments drawing_view_add takes. Views are numbered from 1 in this order, for a detail's or auxiliary view's of."}, "auto_dimensions": {"type": "boolean"}, "language": {"type": "string", "enum": ["en", "de"], "description": "What SECTION and the title block's fields are written in: English by default, or German."}, "keep_clear": {"type": "array", "description": "Boxes on the sheet that the layout keeps its views off, each [left, bottom, right, top] in mm from the bottom left."}, "title": {"type": "object", "description": "title, number, part, material, author, date, company, revision."}}"#, "[]"),
    ("drawing_view_add", "Adds a view to the selected drawing: front, back, top, bottom, left, right, iso, or a section, cut by the plane through point square to normal with the half normal points to taken away, seen from that side, with an assembly's instances in whole left uncut, as shafts, bolts and pins are drawn, hatched where it's cut and labelled with its letter, with its cutting line drawn on a view that sees the plane edge on. detail: what's within a circle of radius, in the model's units, about the model point center on the view of, drawn larger. auxiliary: the part seen from normal, such as a slanted face's, which the view of must see across the sheet, so that the face shows its true shape. flat: a sheet metal part laid out flat, with each bend's line, way, angle and inner radius; dimensions on it are between points, not names. breaks leaves stretches out of a long part's view, whose dimensions still say the true length. One that can't be drawn, such as a section that misses the part, is refused. Answers with a picture, and where each view went: at, its middle on the sheet; scale, sheet millimetres to a model one; center, the model point there; and right, up and toward, its directions in the model.", r#"{"tab": {"type": "integer"}, "type": {"type": "string", "enum": ["front", "back", "top", "bottom", "left", "right", "iso", "section", "detail", "auxiliary", "flat"]}, "point": {"type": "array"}, "normal": {"type": "array"}, "of": {"type": "integer", "description": "The view a detail or auxiliary view is taken from."}, "center": {"type": "array"}, "radius": {"type": "number"}, "letter": {"type": "string", "description": "The next free one by default."}, "whole": {"type": "array", "description": "For a section of an assembly: the instances it leaves uncut, each an id, or a list of ids down into a sub-assembly, as in [3, [4, 1]]."}, "breaks": {"type": "array", "description": "Each {along: horizontal or vertical, from: [x, y, z], to: [x, y, z]}: what's between those two model points, as the view shows them, is left out."}, "at": {"type": "array", "description": "Its middle on the sheet, [x, y] in millimetres from the bottom left. Leave out for the layout."}, "scale": {"type": "number", "description": "Times the sheet's scale. A detail is twice the view it's of by default."}, "hidden": {"type": "boolean", "description": "Hidden lines, dashed: on for the six views by default."}}"#, r#"["type"]"#),
    ("drawing_dimension_add", "Adds a dimension to a view of the selected drawing. distance: between points a and b, horizontal, vertical or aligned on the sheet, as the view shows them. diameter or radius: of near, best a round face, {\"face\": \"f7:side.1\"} with its key from faces_list, which works in every view, sections too. As a point, it's the circle seen face on that the point is on, and refused with the choices if it could be several. angle: between a and b, each a flat face or a straight edge, or between the lines from vertex to a and to b, or between the line through a and a2 and the one through b and b2, the offset being how far out its arc is. chamfer: a chamfer seen side on from a to b, like 2 × 45°, measured along the edge that runs into a, which edge, another point on it, says if it isn't horizontal or vertical. ordinate: how far each of points is from origin, horizontal or vertical, in one row. The answer's values has what each dimension measures as numbers. Where it takes a point, a name follows the model and is better than numbers: a face {\"face\": key} from faces_list, which is its plane seen edge on, or a round one's axis; an edge {\"edge\": select} from edges_list; a corner {\"faces\": [...], \"near\": [...]} from vertices_list; or a sketch's point {\"sketch\": 4, \"point\": \"7\"}. In a drawing of an assembly each also has the instance it's on: {\"face\": key, \"instance\": 3}, or a list of ids into a sub-assembly. Or [x, y, z], which doesn't follow, and gets a note once there's nothing there. A chamfer takes only points. Answers with a picture.", r#"{"tab": {"type": "integer"}, "view": {"type": "integer"}, "type": {"type": "string", "enum": ["distance", "diameter", "radius", "angle", "chamfer", "ordinate"]}, "a": {}, "b": {}, "near": {}, "vertex": {}, "a2": {}, "b2": {}, "edge": {}, "origin": {}, "points": {"type": "array"}, "along": {"type": "string", "enum": ["horizontal", "vertical", "aligned"]}, "offset": {"type": "number", "description": "Millimetres on the sheet from what it measures to its line, 10 by default. A diameter seen side on goes past the face's end above or to the right, or with a negative offset, below or to the left."}, "text": {"type": "string", "description": "Text in place of the value; <> in it stands for the value."}}"#, r#"["view", "type"]"#),
    ("drawing_edit", "Changes the selected drawing: its sheet, projection, scale (null to fit), automatic dimensions, language, title block, views or dimensions to take out by id, and where a view goes, its scale, hidden lines and breaks. A view taken out takes its dimensions, details and auxiliary views with it. Answers with a picture.", r#"{"tab": {"type": "integer"}, "sheet": {"type": "string"}, "projection": {"type": "string", "enum": ["first_angle", "third_angle"]}, "scale": {}, "auto_dimensions": {"type": "boolean"}, "language": {"type": "string", "enum": ["en", "de"], "description": "What SECTION and the title block's fields are written in: English by default, or German."}, "keep_clear": {"type": "array", "description": "Boxes on the sheet that the layout keeps its views off, each [left, bottom, right, top] in mm from the bottom left."}, "title": {"type": "object"}, "remove": {"type": "array", "description": "Ids of views or dimensions."}, "views": {"type": "array", "description": "Each {id, and any of at: [x, y] or null for the layout, scale, hidden, breaks, a section's whole}: views to change."}}"#, "[]"),
    ("drawing_export", "Writes the selected drawing as svg, pdf or dxf, or draws it as png. With a path, to that file; without, the SVG or DXF text, or the PNG as a picture.", r#"{"tab": {"type": "integer"}, "format": {"type": "string", "enum": ["svg", "pdf", "dxf", "png"]}, "path": {"type": "string"}, "dpi": {"type": "number", "description": "For a PNG: dots per inch, 100 by default."}}"#, r#"["format"]"#),
];

/// What's wrong, in the words that say it, without what sort of error it is.
fn e(x: coreshape::Error) -> String {
    match x {
        coreshape::Error::InvalidInput(why) => why,
        other => other.to_string(),
    }
}

fn read_title(v: &Value, into: &mut Title) -> R<()> {
    known_fields(v, &["title", "number", "part", "material", "author", "date", "company", "revision"], "\"title\"").map_err(e)?;
    let set = |key: &str, slot: &mut String| -> R<()> {
        if let Some(x) = v.get(key) {
            *slot = x.as_str().ok_or_else(|| format!("the title's \"{key}\" must be text"))?.to_string();
        }
        Ok(())
    };
    set("title", &mut into.title)?;
    set("number", &mut into.number)?;
    set("part", &mut into.part)?;
    set("material", &mut into.material)?;
    set("author", &mut into.author)?;
    set("date", &mut into.date)?;
    set("company", &mut into.company)?;
    set("revision", &mut into.revision)?;
    Ok(())
}

/// A view's place, scale, hidden lines and breaks, where they're given; null puts one back to its default.
fn read_view_settings(v: &Value, view: &mut View) -> R<()> {
    match v.get("at") {
        None => {}
        Some(Value::Null) => view.at = None,
        Some(at) => match at.as_array() {
            Some([x, y]) => view.at = Some([x.as_f64().ok_or("\"at\" is [x, y]")?, y.as_f64().ok_or("\"at\" is [x, y]")?]),
            _ => return Err("\"at\" is [x, y]".to_string()),
        },
    }
    match v.get("scale") {
        None => {}
        Some(Value::Null) => view.scale = None,
        Some(s) => view.scale = Some(s.as_f64().filter(|s| s.is_finite() && *s > 0.0).ok_or("a view's \"scale\" must be a number above 0")?),
    }
    match v.get("hidden") {
        None => {}
        Some(Value::Null) => view.hidden = None,
        Some(h) => view.hidden = Some(h.as_bool().ok_or("\"hidden\" is true or false")?),
    }
    if let Some(b) = v.get("breaks") {
        view.breaks = if *b == Value::Null { Vec::new() } else { read_breaks(b).map_err(e)? };
    }
    if let Some(w) = v.get("whole") {
        if !matches!(view.kind, ViewKind::Section { .. }) {
            return Err(format!("\"whole\" is for a section, and view {} is a {} view", view.id, view.kind.name()));
        }
        view.whole = if *w == Value::Null { Vec::new() } else { read_whole(w).map_err(e)? };
    }
    Ok(())
}

fn read_language(v: &Value) -> R<Language> {
    Language::parse(v.as_str().ok_or_else(|| format!("\"language\" is en or de, not {}", v.to_text()))?).map_err(e)
}

/// A field that has to be a number, if it's there.
fn number(args: &Value, key: &str) -> R<Option<f64>> {
    args.get(key).map(|v| v.as_f64().filter(|n| n.is_finite()).ok_or_else(|| format!("\"{key}\" must be a number, not {}", v.to_text()))).transpose()
}

/// A field that has to be text, if it's there.
fn words<'a>(args: &'a Value, key: &str) -> R<Option<&'a str>> {
    args.get(key).map(|v| v.as_str().ok_or_else(|| format!("\"{key}\" must be text, not {}", v.to_text()))).transpose()
}

/// Adds a view as a tool gives it, with the next free letter if it has none.
fn add_view(d: &mut Drawing, v: &Value) -> R<u32> {
    let mut kind = read_view_kind(v).map_err(e)?;
    if v.get("letter").is_none() {
        if let ViewKind::Section { letter, .. } | ViewKind::Detail { letter, .. } | ViewKind::Auxiliary { letter, .. } = &mut kind {
            *letter = d.next_letter();
        }
    }
    let id = d.add_view(kind, None);
    let view = d.views.last_mut().expect("it was just added");
    read_view_settings(v, view)?;
    Ok(id)
}

/// Why a view or dimension couldn't be drawn, if it couldn't, or why it isn't clear what a dimension is of.
fn why_not(page: &Page, what: &str, id: u32) -> Option<String> {
    page.notes.iter().find(|n| n.starts_with(&format!("{what} {id}:"))).cloned().or_else(|| page.warnings.iter().find(|w| what == "dimension" && w.dimension == id && w.unclear).map(|w| w.text.clone()))
}

fn read_projection(v: &Value) -> R<Projection> {
    match v.as_str() {
        Some("first_angle" | "first") => Ok(Projection::FirstAngle),
        Some("third_angle" | "third") => Ok(Projection::ThirdAngle),
        _ => Err("\"projection\" is first_angle or third_angle".to_string()),
    }
}

impl Session {
    pub(super) fn call_drawing(&mut self, name: &str, args: &Value) -> Option<R<Vec<Value>>> {
        if !TOOLS.iter().any(|t| t.0 == name) {
            return None;
        }
        Some(self.drawing_tool(name, args))
    }

    /// The drawing a tool works on: the one given, or the one selected.
    fn drawing_tab(&self, args: &Value) -> R<TabId> {
        let tab = match args.get("tab") {
            Some(v) => TabId(v.as_f64().filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < 4e9).ok_or("\"tab\" must be a tab's id")? as u32),
            None => self.active_tab(),
        };
        self.project.drawing(tab).map_err(|_| format!("tab {} isn't a drawing: drawing_new makes one, or give a drawing's \"tab\"", tab.0))?;
        Ok(tab)
    }

    fn drawing_page(&mut self, tab: TabId) -> R<Page> {
        self.with_project(|p| p.drawing_page(tab)).map_err(e)
    }

    /// The drawing as it is now: a picture, and what's worth saying about it.
    fn drawing_answer(&mut self, tab: TabId, lead: Vec<(&str, Value)>) -> R<Vec<Value>> {
        let page = self.drawing_page(tab)?;
        let mut items = lead;
        items.push(("tab", Value::Num(tab.0 as f64)));
        items.push(("scale", Value::str(coreshape_drawing::format_scale(page.scale))));
        items.push(("views", page.views_json()));
        if !page.values.is_empty() {
            let one = |v: &coreshape_drawing::DimensionValue| Value::obj(vec![("dimension", Value::Num(v.dimension as f64)), ("values", Value::Arr(v.values.iter().map(|x| num(*x)).collect()))]);
            items.push(("values", Value::Arr(page.values.iter().map(one).collect())));
        }
        let said = page.said();
        if !said.is_empty() {
            items.push(("notes", Value::Arr(said.iter().map(Value::str).collect())));
        }
        // A page's width at 100 dots per inch is under 1700 pixels even for A3.
        let png = out::png(&page, 100.0 / 25.4);
        Ok(vec![text(Value::obj(items).to_pretty()), Value::obj(vec![("type", Value::str("image")), ("data", Value::str(base64(&png))), ("mimeType", Value::str("image/png"))])])
    }

    fn drawing_tool(&mut self, name: &str, args: &Value) -> R<Vec<Value>> {
        match name {
            "drawing_new" => {
                let source = match (args.get("assembly"), args.get("part")) {
                    (Some(a), None) => DrawingSource::Assembly { tab: TabId(a.as_f64().filter(|n| n.fract() == 0.0 && *n >= 0.0).ok_or("\"assembly\" must be a tab's id")? as u32) },
                    (None, part) => {
                        let body = part.map(|p| p.as_str().ok_or("\"part\" must be a part's name, like f3").and_then(|s| BodyId::parse(s).map_err(|_| "\"part\" must be a part's name, like f3"))).transpose()?;
                        DrawingSource::Part { studio: self.studio, body }
                    }
                    (Some(_), Some(_)) => return Err("a drawing is of a \"part\" or of an \"assembly\", not both".to_string()),
                };
                let mut drawing = if args.get("views").is_some() { Drawing::default() } else { Drawing::standard() };
                if let Some(list) = args.get("views") {
                    for v in list.as_array().ok_or("\"views\" must be a list")? {
                        add_view(&mut drawing, v)?;
                    }
                }
                if let Some(s) = args.get("sheet") {
                    drawing.sheet = s.as_str().ok_or("\"sheet\" must be text")?.to_string();
                    drawing.size().map_err(e)?;
                }
                if let Some(p) = args.get("projection") {
                    drawing.projection = read_projection(p)?;
                }
                if let Some(s) = args.get("scale") {
                    drawing.scale = Some(s.as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or("\"scale\" must be a number above 0")?);
                }
                if let Some(a) = args.get("auto_dimensions") {
                    drawing.auto_dimensions = a.as_bool().ok_or("\"auto_dimensions\" is true or false")?;
                }
                if let Some(l) = args.get("language") {
                    drawing.language = read_language(l)?;
                }
                if let Some(k) = args.get("keep_clear") {
                    drawing.keep_clear = read_keep_clear(k).map_err(e)?;
                }
                if let Some(t) = args.get("title") {
                    read_title(t, &mut drawing.title)?;
                }
                if drawing.title.part.is_empty() {
                    drawing.title.part = match &source {
                        DrawingSource::Part { body: Some(b), .. } => b.text(),
                        DrawingSource::Part { studio, .. } | DrawingSource::Assembly { tab: studio } => self.project.tab(*studio).map(|t| t.name.clone()).unwrap_or_default(),
                    };
                }
                let count = self.project.tabs.len() + 1;
                let given = words(args, "name")?.map(str::to_string).unwrap_or_else(|| format!("Drawing {count}"));
                let tab = self.project.add_drawing(&given, source, drawing).map_err(e)?;
                self.active = tab;
                match self.drawing_answer(tab, Vec::new()) {
                    Ok(answer) => Ok(answer),
                    Err(why) => {
                        // A drawing that can't be made isn't kept.
                        let _ = self.project.delete_tab(tab);
                        self.active = self.studio;
                        Err(why)
                    }
                }
            }
            "drawing_view_add" => {
                let tab = self.drawing_tab(args)?;
                let before = self.project.drawing(tab).map_err(e)?.drawing.clone();
                let mut d = before.clone();
                let id = add_view(&mut d, args)?;
                self.project.drawing_mut(tab).map_err(e)?.drawing = d;
                // A view that can't be drawn says why, and isn't kept.
                let why = match self.drawing_page(tab) {
                    Ok(page) => why_not(&page, "view", id),
                    Err(why) => Some(why),
                };
                if let Some(why) = why {
                    self.project.drawing_mut(tab).map_err(e)?.drawing = before;
                    return Err(why);
                }
                self.drawing_answer(tab, vec![("id", Value::Num(id as f64))])
            }
            "drawing_dimension_add" => {
                let tab = self.drawing_tab(args)?;
                let view = args.get("view").and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < 4e9).ok_or("\"view\" must be a view's id")? as u32;
                let kind = read_dim_kind(args).map_err(e)?;
                let offset = number(args, "offset")?.unwrap_or(10.0);
                let label = words(args, "text")?.map(str::to_string);
                let id = self.project.drawing_mut(tab).map_err(e)?.drawing.add_dimension(view, kind, offset, label).map_err(e)?;
                // A dimension that can't be drawn, or could be of several things, says why, and isn't kept.
                let why = match self.drawing_page(tab) {
                    Ok(page) => why_not(&page, "dimension", id),
                    Err(why) => Some(why),
                };
                if let Some(why) = why {
                    self.project.drawing_mut(tab).map_err(e)?.drawing.dimensions.retain(|d| d.id != id);
                    return Err(why);
                }
                self.drawing_answer(tab, vec![("id", Value::Num(id as f64))])
            }
            "drawing_edit" => {
                let tab = self.drawing_tab(args)?;
                let mut d = self.project.drawing(tab).map_err(e)?.drawing.clone();
                if let Some(s) = args.get("sheet") {
                    d.sheet = s.as_str().ok_or("\"sheet\" must be text")?.to_string();
                    d.size().map_err(e)?;
                }
                if let Some(p) = args.get("projection") {
                    d.projection = read_projection(p)?;
                }
                match args.get("scale") {
                    None => {}
                    Some(Value::Null) => d.scale = None,
                    Some(s) => d.scale = Some(s.as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or("\"scale\" must be a number above 0, or null to fit")?),
                }
                if let Some(a) = args.get("auto_dimensions") {
                    d.auto_dimensions = a.as_bool().ok_or("\"auto_dimensions\" is true or false")?;
                }
                if let Some(l) = args.get("language") {
                    d.language = read_language(l)?;
                }
                if let Some(k) = args.get("keep_clear") {
                    d.keep_clear = read_keep_clear(k).map_err(e)?;
                }
                if let Some(t) = args.get("title") {
                    read_title(t, &mut d.title)?;
                }
                for v in args.get("views").map(|l| l.as_array().ok_or("\"views\" must be a list")).transpose()?.unwrap_or(&[]) {
                    known_fields(v, &["id", "at", "scale", "hidden", "breaks", "whole"], "a view to change").map_err(e)?;
                    let id = v.get("id").and_then(Value::as_f64).ok_or("each of \"views\" needs a view's \"id\"")?;
                    let view = d.views.iter_mut().find(|x| x.id as f64 == id).ok_or_else(|| format!("this drawing has no view {id}"))?;
                    read_view_settings(v, view)?;
                }
                if let Some(list) = args.get("remove") {
                    for id in list.as_array().ok_or("\"remove\" must be a list of ids")? {
                        let id = id.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0).ok_or("\"remove\" must be a list of ids")? as u32;
                        if !d.remove(id) {
                            return Err(format!("this drawing has no view or dimension {id}"));
                        }
                    }
                    if d.views.is_empty() {
                        return Err("a drawing needs at least one view".to_string());
                    }
                }
                self.project.drawing_mut(tab).map_err(e)?.drawing = d;
                self.drawing_answer(tab, Vec::new())
            }
            "drawing_export" => {
                let tab = self.drawing_tab(args)?;
                let format = string_arg(args, "format")?;
                let page = self.drawing_page(tab)?;
                let dpi = number(args, "dpi")?.unwrap_or(100.0);
                if !(10.0..=1200.0).contains(&dpi) {
                    return Err(format!("\"dpi\" is from 10 to 1200, not {dpi}"));
                }
                let (bytes, kinds): (Vec<u8>, &[&str]) = match format {
                    "svg" => (out::svg(&page).into_bytes(), &["svg"]),
                    "pdf" => (out::pdf(&page), &["pdf"]),
                    "dxf" => (out::dxf(&page).into_bytes(), &["dxf"]),
                    "png" => (out::png(&page, dpi / 25.4), &["png"]),
                    other => return Err(format!("unknown format \"{other}\"; expected svg, pdf, dxf or png")),
                };
                match words(args, "path")? {
                    Some(p) => {
                        let target = self.writable(p, kinds)?;
                        std::fs::write(&target, &bytes).map_err(|why| format!("can't write {}: {why}", target.display()))?;
                        Ok(vec![text(format!("Wrote {} bytes to {}.", bytes.len(), target.display()))])
                    }
                    None if format == "png" => Ok(vec![Value::obj(vec![("type", Value::str("image")), ("data", Value::str(base64(&bytes))), ("mimeType", Value::str("image/png"))])]),
                    None if format == "pdf" => Err("a PDF needs a \"path\" to go to".to_string()),
                    None => Ok(vec![text(String::from_utf8(bytes).map_err(|_| "the export isn't text".to_string())?)]),
                }
            }
            other => Err(format!("there is no tool named \"{other}\"")),
        }
    }
}

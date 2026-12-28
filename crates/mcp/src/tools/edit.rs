//! Changing the document. Each tool that does is a change and then a rebuild, and `document_edit` is several of those changes
//! with one rebuild, so that a series does what the tools one after another do.
//!
//! No change needs what was built before it: features get their ids by counting, holes keep their numbers by the points they
//! were and are at, and picks and followed faces are looked up by a rebuild and kept nowhere else. One thing in a document is
//! left by a rebuild: where a sketch's projected entities were when it was first built, if it came without. With several
//! changes the rebuild after the one that adds such a sketch puts them, and only then, and with others after it that can move
//! what it's from, `document_edit` does the rebuilds in between.

use super::*;
use coreshape::breaking::BrokenOff;
use coreshape_document::faults::{faults_are_in, faults_behind, forget_faults};
use coreshape_document::SketchFault;

pub(super) const TOOLS: &[(&str, &str, &str, &str)] = &[(
    "document_edit",
    "Makes several changes to the document in order, then rebuilds once: all of them or none. Each step is a tool that changes the document and its arguments, as for calling it: parameter_set, parameter_remove, feature_add, feature_edit, feature_rename, feature_suppress, feature_delete, feature_move, app_set or bend_edit. Steps are counted from 0. A feature_add step can have \"as\", a label, and later steps then name the feature by it: \"$box\" is its id, and \"f$box:end\" and \"f$box.2\" its face and body. If a step is refused, or a feature fails that was built before or is new, nothing is changed: a new feature that fails is refused here, where feature_add keeps it. One that wasn't built before, as it failed or came after one that did, may fail still, and the answer says why. The error is {\"step\": 3, \"feature\": 8, \"error\": \"...\"}, without \"step\" where it can't be told which one did it, with \"faults\" for what's wrong in a sketch and \"query_fault\" for what a query found. On success it gives what one change gives, and \"added\", the id of each feature added and its step.",
    r#"{"steps": {"type": "array", "minItems": 1, "items": {"type": "object", "properties": {"tool": {"type": "string"}, "args": {"type": "object"}, "as": {"type": "string", "description": "For feature_add: a label for the new feature, a letter and then letters, digits and _."}}, "required": ["tool"]}, "description": "Like [{\"tool\": \"parameter_set\", \"args\": {\"name\": \"w\", \"value\": 12}}, {\"tool\": \"feature_add\", \"args\": {\"feature\": {...}}, \"as\": \"box\"}, {\"tool\": \"feature_rename\", \"args\": {\"id\": \"$box\", \"name\": \"Base\"}}]."}, "keep_failed": {"type": "boolean", "description": "Keep the changes even if a feature fails that was built before or is new. A refused step still undoes them all."}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#,
    r#"["steps"]"#,
)];

/// The tools that change the document, which are the steps `document_edit` takes.
const CHANGES: &[&str] = &["parameter_set", "parameter_remove", "feature_add", "feature_edit", "feature_rename", "feature_suppress", "feature_delete", "feature_move", "app_set", "bend_edit"];

/// Whether a tool is one of those that change the document, or several of them at once.
pub(super) fn changes_the_document(name: &str) -> bool {
    name == "document_edit" || CHANGES.contains(&name)
}

/// Fields holding words of the user's own, or a file's, where a "$" is only that.
const FREE_TEXT: &[&str] = &["text", "name", "app", "font"];

/// What a tool does once its change is made.
#[derive(Clone, Copy, PartialEq)]
enum Then {
    Rebuild,
    /// Nothing that's built is touched, but the last outcome has the feature's old name in it.
    Forget,
    Nothing,
}

struct Change {
    /// What the tool says by itself, before what the rebuild did.
    said: Option<String>,
    added: Option<FeatureId>,
    then: Then,
}

/// A step, with the labels in its arguments put in.
struct Edit {
    tool: String,
    args: Value,
}

/// Why a series is refused.
struct Refused {
    step: Option<usize>,
    feature: Option<FeatureId>,
    error: String,
    faults: Vec<SketchFault>,
    /// What a query found, if that's why a feature fails.
    query_fault: Option<Value>,
}

impl Refused {
    fn at(step: usize, error: String) -> Refused {
        Refused { step: Some(step), feature: None, error, faults: Vec::new(), query_fault: None }
    }

    fn to_json(&self) -> Value {
        let mut items: Vec<(&str, Value)> = Vec::new();
        items.extend(self.step.map(|k| ("step", Value::Num(k as f64))));
        items.extend(self.feature.map(|f| ("feature", Value::Num(f.0 as f64))));
        items.push(("error", Value::str(&self.error)));
        if !self.faults.is_empty() {
            items.push(("faults", faults_value(&self.faults)));
        }
        items.extend(self.query_fault.clone().map(|q| ("query_fault", q)));
        Value::obj(items)
    }
}

pub(super) fn faults_value(faults: &[SketchFault]) -> Value {
    Value::Arr(faults.iter().map(SketchFault::to_json).collect())
}

/// A feature's state, with why it failed if it did.
enum Stand {
    Failed(String),
    /// Behind a failure, so there's no telling.
    Blocked,
    Fine,
}

/// Whether it's of the history up to some feature only.
pub(super) fn rolled_back(o: &Outcome) -> bool {
    o.steps.iter().any(|s| s.state == StepState::RolledBack)
}

fn stand(o: &Outcome, id: FeatureId) -> Stand {
    match o.steps.iter().find(|s| s.id == id).map(|s| &s.state) {
        Some(StepState::Failed(why)) => Stand::Failed(why.clone()),
        Some(StepState::Blocked) => Stand::Blocked,
        _ => Stand::Fine,
    }
}

impl Session {
    /// A tool that changes the document, or `document_edit`.
    pub(super) fn call_edit(&mut self, name: &str, args: &Value) -> Option<R<Vec<Value>>> {
        if name == "document_edit" {
            return Some(self.document_edit(args));
        }
        // Looked at first, as nothing is to be changed if it's wrong. A tool that doesn't take it never gets this far with it.
        let mass = match mass_arg(args) {
            Ok(mass) => mass,
            Err(why) => return Some(Err(why)).filter(|_| CHANGES.contains(&name)),
        };
        let upto = match position_arg(args, "upto") {
            Ok(upto) => upto,
            Err(why) => return Some(Err(why)).filter(|_| CHANGES.contains(&name)),
        };
        Some(self.change(name, args)?.and_then(|done| {
            self.changed = true;
            let mut out: Vec<Value> = done.said.map(text).into_iter().collect();
            match done.then {
                Then::Rebuild => {
                    out.extend(self.rebuilt(upto, mass)?);
                    // The next call is about the whole document, and builds the rest of it first.
                    if self.outcome.as_ref().is_some_and(rolled_back) {
                        self.outcome = None;
                    }
                }
                Then::Forget => self.outcome = None,
                Then::Nothing => {}
            }
            Ok(out)
        }))
    }

    /// Makes a tool's change to the document and nothing else, or gives `None` if it isn't one that changes it.
    fn change(&mut self, name: &str, args: &Value) -> Option<R<Change>> {
        let rebuild = |()| Change { said: None, added: None, then: Then::Rebuild };
        Some(match name {
            "parameter_set" => self.set_parameters(args).map(rebuild),
            "parameter_remove" => self.remove_parameter(args).map(|()| Change { said: Some("Removed.".into()), added: None, then: Then::Nothing }),
            "feature_add" => self.add_feature(args).map(|id| Change { said: Some(format!("Added feature f{} (id {}).", id.0, id.0)), added: Some(id), then: Then::Rebuild }),
            "feature_edit" => self.edit_feature(args).map(rebuild),
            "feature_rename" => self.rename_feature(args).map(|()| Change { said: Some("Renamed.".into()), added: None, then: Then::Forget }),
            "feature_suppress" => self.suppress_feature(args).map(rebuild),
            "feature_delete" => self.delete_feature(args).map(rebuild),
            "feature_move" => self.move_feature(args).map(rebuild),
            "app_set" => self.keep_app(args).map(|()| Change { said: Some("Kept.".into()), added: None, then: Then::Nothing }),
            "bend_edit" => self.bend_edit(args).map(rebuild),
            _ => return None,
        })
    }

    fn set_parameters(&mut self, args: &Value) -> R<()> {
        let read = |v: Option<&Value>, what: &str| match v {
            Some(Value::Num(n)) => Ok(Expr::number(*n)),
            Some(Value::Str(s)) => Expr::parse(s).map_err(|why| format!("{what}: {why}")),
            _ => Err(format!("{what} must be a number or an expression")),
        };
        match args.get("values") {
            None => self.doc.set_parameter(string_arg(args, "name")?, read(args.get("value"), "\"value\"")?).map_err(said),
            Some(_) if args.get("name").is_some() || args.get("value").is_some() => Err("give name and value, or values, not both".to_string()),
            Some(Value::Obj(items)) if !items.is_empty() => {
                let list = items.iter().map(|(k, v)| Ok((k.clone(), read(Some(v), &format!("parameter \"{k}\""))?))).collect::<R<Vec<_>>>()?;
                self.doc.set_parameters(list).map_err(said)
            }
            Some(_) => Err("\"values\" is an object of parameters, like {\"width\": 12, \"depth\": \"width * 2\"}".to_string()),
        }
    }

    fn remove_parameter(&mut self, args: &Value) -> R<()> {
        self.doc.remove_parameter(string_arg(args, "name")?).map_err(said)
    }

    fn add_feature(&mut self, args: &Value) -> R<FeatureId> {
        let spec = args.get("feature").ok_or("\"feature\" is needed")?;
        let op = read_op(spec, &["bodies", "app"]).map_err(said)?;
        let scope = read_body_list(spec, "bodies").map_err(said)?;
        let at = position_arg(args, "position")?.unwrap_or(self.doc.features().len());
        let name = args.get("name").and_then(Value::as_str).map(str::to_string);
        let id = match args.get("id") {
            None | Some(Value::Null) => None,
            Some(_) => Some(id_arg(args)?),
        };
        let id = self.doc.insert_as(op, name, at, id).map_err(said)?;
        // It's no use with a body it can't have.
        if let Err(why) = self.doc.set_scope(id, scope) {
            self.doc.delete(id).map_err(said)?;
            return Err(why.to_string());
        }
        if let Some(app) = spec.get("app") {
            self.doc.set_app(Some(id), Some(app.clone())).map_err(said)?;
        }
        Ok(id)
    }

    fn edit_feature(&mut self, args: &Value) -> R<()> {
        let spec = args.get("feature").ok_or("\"feature\" is needed")?;
        let op = read_op(spec, &["bodies", "app"]).map_err(|why| {
            id_arg(args).into_iter().for_each(faults_are_in);
            said(why)
        })?;
        let id = id_arg(args)?;
        let before = self.doc.feature(id).cloned();
        self.doc.edit(id, op).map_err(said)?;
        // What it says about its bodies and its app data changes; what it doesn't say stays.
        if spec.get("bodies").is_some() {
            let scope = read_body_list(spec, "bodies").map_err(said);
            if let Err(why) = scope.and_then(|list| self.doc.set_scope(id, list).map_err(said)) {
                // All of it or none of it.
                if let Some(mut old) = before {
                    if let coreshape_document::Op::Hole { numbers, .. } = &mut old.op {
                        *numbers = std::mem::take(numbers).as_given();
                    }
                    self.doc.edit(id, old.op).map_err(said)?;
                }
                return Err(why);
            }
        }
        if let Some(app) = spec.get("app") {
            self.doc.set_app(Some(id), Some(app.clone())).map_err(said)?;
        }
        Ok(())
    }

    fn rename_feature(&mut self, args: &Value) -> R<()> {
        self.doc.rename(id_arg(args)?, string_arg(args, "name")?).map_err(said)
    }

    fn suppress_feature(&mut self, args: &Value) -> R<()> {
        let on = args.get("suppressed").and_then(Value::as_bool).ok_or("\"suppressed\" must be true or false")?;
        self.doc.suppress(id_arg(args)?, on).map_err(said)
    }

    fn delete_feature(&mut self, args: &Value) -> R<()> {
        self.doc.delete(id_arg(args)?).map_err(said)
    }

    fn move_feature(&mut self, args: &Value) -> R<()> {
        let to = position_arg(args, "position")?.ok_or("\"position\" is needed")?;
        self.doc.reorder(id_arg(args)?, to).map_err(said)
    }

    fn keep_app(&mut self, args: &Value) -> R<()> {
        let id = if args.get("id").is_some() { Some(id_arg(args)?) } else { None };
        self.doc.set_app(id, args.get("app").cloned()).map_err(said)
    }

    // ----- Several at once -----

    fn document_edit(&mut self, args: &Value) -> R<Vec<Value>> {
        let keep_failed = match args.get("keep_failed") {
            None => false,
            Some(b) => b.as_bool().ok_or("\"keep_failed\" is true or false")?,
        };
        let mass = mass_arg(args)?;
        let steps = args.get("steps").and_then(Value::as_array).filter(|s| !s.is_empty()).ok_or("\"steps\" is a list of changes, each {\"tool\": \"feature_edit\", \"args\": {...}}")?;
        // Everything is worked out in the document's place and only its results are kept, so that a refusal has nothing to undo:
        // the document as it was still has all that was built for it.
        let before = self.doc.clone();
        let mut edits: Vec<Edit> = Vec::with_capacity(steps.len());
        let ran = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.make_all(steps, keep_failed, &before, &mut edits)));
        let refused = match ran {
            Ok(Ok((outcome, added))) => {
                self.outcome = Some(outcome);
                let Value::Obj(mut items) = self.summary(mass) else { return Err("a rebuild gave no summary, which is a bug".into()) };
                items.push(("added".into(), Value::Arr(added)));
                return Ok(vec![text(Value::Obj(items).to_pretty())]);
            }
            Ok(Err(refused)) => refused,
            // There's no telling whether a feature would have failed, so all of it is kept only where that wouldn't matter. It
            // can have been in the middle of making the changes again, so they're made once more. What was built is kept anyway.
            Err(cause) if cause.is::<BrokenOff>() => {
                let built = std::mem::replace(&mut self.doc, before.clone());
                self.changed = keep_failed && edits.iter().all(|edit| self.again(edit).is_ok());
                if !self.changed {
                    self.doc = before;
                }
                self.doc.keep_results_of(built, self.changed);
                std::panic::resume_unwind(cause);
            }
            Err(cause) => {
                self.doc = before;
                std::panic::resume_unwind(cause);
            }
        };
        self.doc = before;
        // They're in the answer.
        forget_faults();
        Err(refused.to_json().to_text())
    }

    /// Makes the changes and rebuilds, leaving the document changed whether or not that's refused. Gives the outcome, and the
    /// features added.
    fn make_all(&mut self, steps: &[Value], keep_failed: bool, before: &Document, edits: &mut Vec<Edit>) -> Result<(Outcome, Vec<Value>), Refused> {
        let mut labels: Vec<(String, FeatureId)> = Vec::new();
        let mut added = Vec::new();
        // Those that something built could depend on.
        let mut telling: Vec<usize> = Vec::new();
        for (k, step) in steps.iter().enumerate() {
            let (edit, label) = read_step(step, &labels).map_err(|why| Refused::at(k, why))?;
            forget_faults();
            if edit.args.get("mass").is_some() {
                return Err(Refused::at(k, "\"mass\" goes beside \"steps\", for all of them together, and not in a step".into()));
            }
            if edit.args.get("upto").is_some() {
                return Err(Refused::at(k, "a step has no \"upto\": document_edit rebuilds the whole history once, after all of them".into()));
            }
            let done = known_fields(&edit.tool, &edit.args).and_then(|()| self.change(&edit.tool, &edit.args).unwrap_or_else(|| Err(not_a_change(&edit.tool))));
            let done = done.map_err(|error| {
                // A new feature's id isn't the id of what's wrong, and may be another's.
                let feature = if edit.tool == "feature_add" { None } else { id_arg(&edit.args).ok().filter(|id| self.doc.feature(*id).is_some()) };
                Refused { feature, faults: faults_behind(&error), ..Refused::at(k, error) }
            })?;
            if let Some(id) = done.added {
                let mut items = vec![("step", Value::Num(k as f64)), ("id", Value::Num(id.0 as f64))];
                items.extend(label.as_ref().map(|l| ("as", Value::str(l))));
                added.push(Value::obj(items));
                labels.extend(label.map(|l| (l, id)));
            }
            if done.then == Then::Rebuild {
                telling.push(k);
            }
            edits.push(edit);
        }
        // A new feature at the end moves nothing that's there.
        let moves = |k: &usize| edits[*k].tool != "feature_add" || edits[*k].args.get("position").is_some();
        let in_between = self.doc.has_unplaced() && telling.iter().skip(1).any(moves);
        let mut outcome = self.doc.rebuild(None);
        if !keep_failed {
            if let Some(refused) = self.newly_failed(&outcome, before, edits, &telling) {
                return Err(refused);
            }
        }
        // See the top of this file.
        if in_between {
            self.doc = before.clone();
            for (k, edit) in edits.iter().enumerate() {
                self.again(edit).map_err(|why| Refused::at(k, why))?;
                if telling.contains(&k) {
                    outcome = self.doc.rebuild(None);
                }
            }
            // A name can have changed since.
            if telling.last() != Some(&(edits.len() - 1)) {
                outcome = self.doc.rebuild(None);
            }
        }
        Ok((outcome, added))
    }

    /// Makes a change that's been made before, from the same state.
    fn again(&mut self, edit: &Edit) -> R<()> {
        self.change(&edit.tool, &edit.args).unwrap_or_else(|| Err(not_a_change(&edit.tool))).map(|_| ())
    }

    /// Why the changes are refused, if a feature fails now that was built before, or that's new. One that was behind a failure
    /// wasn't built either, so if it fails now that its turn has come, nothing is worse than it was.
    fn newly_failed(&mut self, now: &Outcome, before: &Document, edits: &[Edit], telling: &[usize]) -> Option<Refused> {
        let step = &now.steps[now.failed?];
        let StepState::Failed(why) = &step.state else { return None };
        // How it stood, which the last outcome says if it's of the whole history.
        let was = match &self.outcome {
            Some(o) if !rolled_back(o) => stand(o, step.id),
            _ => stand(&before.clone().rebuild(None), step.id),
        };
        if !matches!(was, Stand::Fine) {
            return None;
        }
        let error = format!("f{} ({}): {why}", step.id.0, step.name);
        Some(Refused { step: self.step_behind(step.id, why, before, edits, telling), feature: Some(step.id), error, faults: step.faults.clone(), query_fault: step.query_fault.as_ref().map(|q| q.to_json()) })
    }

    /// The step from which on a feature fails like this: with only those before it made, it doesn't. `None` if that can't be
    /// told, as another feature fails first there. With several steps it takes rebuilds, up to that feature.
    fn step_behind(&mut self, id: FeatureId, why: &str, before: &Document, edits: &[Edit], telling: &[usize]) -> Option<usize> {
        if let [only] = telling {
            return Some(*only);
        }
        for (n, &k) in telling.iter().enumerate().rev() {
            // The first of them has only what was there before it.
            let last = std::mem::replace(&mut self.doc, before.clone());
            if edits[..k].iter().any(|edit| self.again(edit).is_err()) {
                return None;
            }
            let Some(at) = self.doc.features().iter().position(|f| f.id == id) else { return Some(k) };
            if n > 0 {
                self.doc.keep_built_from(last);
            }
            let o = self.doc.rebuild(Some(at));
            match stand(&o, id) {
                Stand::Failed(then) if then == why => {}
                Stand::Blocked => return None,
                _ => return Some(k),
            }
        }
        None
    }
}

fn said(e: coreshape::Error) -> String {
    e.to_string()
}

fn not_a_change(tool: &str) -> String {
    if !exists(tool) {
        return format!("there is no tool named \"{tool}\"");
    }
    let (last, rest) = CHANGES.split_last().expect("there are some");
    format!("{tool} can't be a step: those are the tools that change this document's parameters and features, {} and {last}", rest.join(", "))
}

/// A step's tool and arguments, with labels put in, and its own label.
fn read_step(step: &Value, labels: &[(String, FeatureId)]) -> R<(Edit, Option<String>)> {
    let Value::Obj(fields) = step else { return Err("a step is {\"tool\": \"feature_edit\", \"args\": {...}}".into()) };
    if let Some((k, _)) = fields.iter().find(|(k, _)| !["tool", "args", "as"].contains(&k.as_str())) {
        return Err(format!("a step has no field \"{k}\"; it takes tool, args, as"));
    }
    let tool = string_arg(step, "tool")?;
    if !CHANGES.contains(&tool) {
        return Err(not_a_change(tool));
    }
    let args = match step.get("args") {
        None => Value::Obj(Vec::new()),
        Some(v @ Value::Obj(_)) => with_labels(v, labels)?,
        Some(_) => return Err("a step's \"args\" is an object, the tool's arguments".into()),
    };
    let label = match step.get("as") {
        None => None,
        Some(_) if tool != "feature_add" => return Err(format!("only a feature_add step has \"as\", which labels the new feature, and this is {tool}")),
        Some(l) => {
            let l = l.as_str().filter(|l| label_length(l) == l.len() && !l.is_empty()).ok_or("\"as\" is a label: a letter, and then letters, digits and _")?;
            if labels.iter().any(|(known, _)| known == l) {
                return Err(format!("the label \"{l}\" is another feature's already"));
            }
            Some(l.to_string())
        }
    };
    Ok((Edit { tool: tool.to_string(), args }, label))
}

/// How much of the start of a text is a label.
fn label_length(t: &str) -> usize {
    if !t.starts_with(|c: char| c.is_ascii_alphabetic()) {
        return 0;
    }
    t.find(|c: char| !c.is_ascii_alphanumeric() && c != '_').unwrap_or(t.len())
}

/// Arguments with each `$label` in a text replaced by that feature's id. A text that's only that becomes the number.
fn with_labels(v: &Value, labels: &[(String, FeatureId)]) -> R<Value> {
    let id_of = |label: &str| {
        labels.iter().find(|(known, _)| known == label).map(|(_, id)| id.0).ok_or_else(|| format!("\"${label}\" names no feature: no step before this one adds one with \"as\": \"{label}\""))
    };
    Ok(match v {
        Value::Str(t) if t.contains('$') => {
            if t.len() > 1 && t.starts_with('$') && label_length(&t[1..]) == t.len() - 1 {
                return Ok(Value::Num(id_of(&t[1..])? as f64));
            }
            let (mut out, mut rest) = (String::with_capacity(t.len()), t.as_str());
            while let Some(at) = rest.find('$') {
                out.push_str(&rest[..at]);
                rest = &rest[at + 1..];
                match label_length(rest) {
                    0 => out.push('$'),
                    n => {
                        out.push_str(&id_of(&rest[..n])?.to_string());
                        rest = &rest[n..];
                    }
                }
            }
            Value::str(out + rest)
        }
        Value::Arr(list) => Value::Arr(list.iter().map(|x| with_labels(x, labels)).collect::<R<_>>()?),
        Value::Obj(items) => Value::Obj(items.iter().map(|(k, x)| Ok((k.clone(), if FREE_TEXT.contains(&k.as_str()) { x.clone() } else { with_labels(x, labels)? }))).collect::<R<_>>()?),
        other => other.clone(),
    })
}

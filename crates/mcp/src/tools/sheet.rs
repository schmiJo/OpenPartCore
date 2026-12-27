//! The table of a sheet metal part's bends, and giving one bend a radius or a k-factor of its own.

use super::*;

pub(super) const TOOLS: &[(&str, &str, &str, &str)] = &[
    ("bends_list", "The table of a sheet metal part's bends: each one's name, which stays the same when dimensions change, its angle in degrees, inner radius, k-factor, direction (up or down, as flat_pattern has it), length along its line, the width of its strip in the flat, and which sizes it's been given for itself rather than by its feature or part. With body, that part, and without, the only sheet metal part. With upto, as the history stood after that position.", r#"{"body": {"type": "string", "description": "One body, like f3 or f3.2. bodies_list gives the names."}, "upto": {"type": "integer", "description": "As after the feature at this position."}}"#, "[]"),
    ("bend_edit", "Gives one bend of a sheet metal part its own inner radius or k-factor, by its name in bends_list, then rebuilds. A field left out stays as it is, and null puts it back to what the bend's feature or part says.", r#"{"bend": {"type": "string", "description": "A name from bends_list, like f3:bend.0."}, "bend_radius": {"description": "A number, an expression in quotes, or null."}, "k_factor": {"description": "From 0 to 1: a number, an expression in quotes, or null."}, "mass": {"type": "boolean", "description": "False leaves volumes and areas out and doesn't work them out: see mass_properties."}}"#, r#"["bend"]"#),
];

impl Session {
    pub(super) fn call_sheet(&mut self, name: &str, args: &Value) -> Option<R<Vec<Value>>> {
        match name {
            "bends_list" => Some(self.bends_list(args)),
            _ => None,
        }
    }

    fn bends_list(&mut self, args: &Value) -> R<Vec<Value>> {
        let upto = position_arg(args, "upto")?;
        let body = args.get("body").and_then(Value::as_str).map(|b| BodyId::parse(b).map_err(|e| e.to_string())).transpose()?;
        let o = self.doc.rebuild(upto);
        let rows = self.doc.bend_table(&o, body).map_err(|e| e.to_string())?;
        let list = rows.iter().map(|b| {
            let mut items = vec![
                ("bend", Value::str(b.name.as_str())),
                ("degrees", Value::Num(b.degrees)),
                ("radius", Value::Num(b.radius)),
                ("k_factor", Value::Num(b.k_factor)),
                ("direction", Value::str(if b.up { "up" } else { "down" })),
                ("length", Value::Num(b.length)),
                ("width", Value::Num(b.width)),
            ];
            if b.pieces > 1 {
                items.push(("pieces", Value::Num(b.pieces as f64)));
            }
            let own: Vec<Value> =
                [("bend_radius", &b.own.bend_radius), ("k_factor", &b.own.k_factor)].iter().filter(|(_, e)| e.is_some()).map(|(k, _)| Value::str(*k)).collect();
            if !own.is_empty() {
                items.push(("own", Value::Arr(own)));
            }
            Value::obj(items)
        });
        Ok(vec![text(Value::Arr(list.collect()).to_pretty())])
    }

    /// The change `bend_edit` makes: see `edit`.
    pub(super) fn bend_edit(&mut self, args: &Value) -> R<()> {
        let get = |key: &str| -> R<Option<Option<Expr>>> {
            match args.get(key) {
                None => Ok(None),
                Some(Value::Null) => Ok(Some(None)),
                Some(Value::Num(n)) => Ok(Some(Some(Expr::number(*n)))),
                Some(Value::Str(s)) => Expr::parse(s).map(|e| Some(Some(e))),
                Some(_) => Err(format!("\"{key}\" is a number, an expression in quotes, or null")),
            }
        };
        let (radius, k) = (get("bend_radius")?, get("k_factor")?);
        if radius.is_none() && k.is_none() {
            return Err("give a \"bend_radius\" or a \"k_factor\" to change".into());
        }
        self.doc.edit_bend(string_arg(args, "bend")?, radius, k).map_err(|e| e.to_string())
    }
}

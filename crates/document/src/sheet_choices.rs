//! The choices a sheet metal feature can make beyond its plain sizes: how much of an edge a flange takes, the reliefs
//! beside its bends, how each corner is made, and a radius and a k-factor for each bend on its own.
//!
//! They're held beside the plain feature in `Op::SheetWith`, and in a file they're fields of the feature itself, so a
//! feature that makes none of them reads and writes as it did before there were any.

use crate::sheet_metal::{Corner, CornerRelief, CornerRule, Relief, ReliefKind, ReliefShape, Span};
use crate::{expr_value, num, read_expr, Env, Expr, FeatureId, Value};
use coreshape::error::{Error, Result};
use coreshape::math::*;

/// Which bend: bend `index` of a feature, or of the feature that names it if `feature` is None. Written `f3:bend.1`, or
/// just `1` for one of the feature's own.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BendRef {
    pub feature: Option<FeatureId>,
    pub index: u32,
}

impl BendRef {
    pub fn own(index: u32) -> BendRef {
        BendRef { feature: None, index }
    }

    pub fn of(feature: FeatureId, index: u32) -> BendRef {
        BendRef { feature: Some(feature), index }
    }

    pub fn name(self) -> String {
        match self.feature {
            Some(f) => format!("f{}:bend.{}", f.0, self.index),
            None => format!("bend.{}", self.index),
        }
    }

    /// Reads `f3:bend.1`.
    pub fn parse(text: &str) -> Result<BendRef> {
        let read = || {
            let (feature, rest) = text.strip_prefix('f')?.split_once(":bend.")?;
            Some(BendRef::of(FeatureId(feature.parse().ok()?), rest.parse().ok()?))
        };
        read().ok_or_else(|| Error::InvalidInput(format!("\"{text}\" isn't a bend's name, like f3:bend.0")))
    }

    fn value(self) -> Value {
        match self.feature {
            Some(_) => Value::str(self.name()),
            None => Value::Num(self.index as f64),
        }
    }

    fn read(v: &Value) -> Result<BendRef> {
        match v {
            Value::Str(s) => BendRef::parse(s),
            other => read_index(other).map(BendRef::own),
        }
    }
}

fn read_index(v: &Value) -> Result<u32> {
    v.as_f64()
        .filter(|n| n.fract() == 0.0 && (0.0..1e6).contains(n))
        .map(|n| n as u32)
        .ok_or_else(|| Error::InvalidInput("a bend is its number in the feature, from 0, or a name like \"f3:bend.0\" for another feature's".into()))
}

/// How much of an edge a flange or hem takes: how far it stays from each end, or how wide it is. Left and right are as
/// seen from outside the part, looking at the edge with the side it bends toward up. With a width and neither end, it's
/// centred.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpanChoice {
    pub left: Option<Expr>,
    pub right: Option<Expr>,
    pub width: Option<Expr>,
}

/// The relief cut beside a bend that ends partway along a wall. Its width and depth default to the thickness.
#[derive(Clone, Debug, PartialEq)]
pub struct ReliefChoice {
    pub kind: ReliefKind,
    pub width: Option<Expr>,
    pub depth: Option<Expr>,
}

/// The relief cut at a corner, centred where the two bends would start to meet. `size` is a square's side or a round one's
/// diameter, and defaults to one and a half times the bend's outside radius.
#[derive(Clone, Debug, PartialEq)]
pub struct CornerReliefChoice {
    pub kind: CornerRelief,
    pub size: Option<Expr>,
}

/// How the corner between two bends is made, where that's not as the rest of the feature's are.
#[derive(Clone, Debug, PartialEq)]
pub struct CornerChoice {
    pub between: (BendRef, BendRef),
    pub corner: Option<Corner>,
    pub gap: Option<Expr>,
    /// Which of the two flanges runs over the other's end, at a closed corner.
    pub over: Option<BendRef>,
    pub relief: Option<CornerReliefChoice>,
}

/// What one bend of a feature has for itself.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BendChoice {
    pub bend: u32,
    pub bend_radius: Option<Expr>,
    pub k_factor: Option<Expr>,
    pub span: Option<SpanChoice>,
    pub relief: Option<ReliefChoice>,
}

/// The choices a sheet metal feature makes beyond its plain fields.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SheetChoices {
    pub span: Option<SpanChoice>,
    pub relief: Option<ReliefChoice>,
    pub corner_relief: Option<CornerReliefChoice>,
    pub corners: Vec<CornerChoice>,
    pub bends: Vec<BendChoice>,
}

/// The choices of a feature that makes none.
pub(crate) static NO_CHOICES: SheetChoices = SheetChoices { span: None, relief: None, corner_relief: None, corners: Vec::new(), bends: Vec::new() };

/// The fields of each kind of feature that are choices.
pub(crate) fn fields_of(kind: &str) -> &'static [&'static str] {
    match kind {
        "sheet_metal" => &["relief", "corner_relief", "bends"],
        "flange" | "hem" => &["span", "relief", "corner_relief", "corners", "bends"],
        "tab" => &["relief"],
        "bend" | "join" => &["bends"],
        "convert" => &["relief", "corner_relief", "bends"],
        _ => &[],
    }
}

fn known(v: &Value, allowed: &[&str], what: &str) -> Result<()> {
    let Value::Obj(items) = v else { return Err(Error::InvalidInput(format!("{what} is an object with: {}", allowed.join(", ")))) };
    match items.iter().find(|(k, _)| !allowed.contains(&k.as_str())) {
        Some((k, _)) => Err(Error::InvalidInput(format!("{what} has no \"{k}\"; it takes: {}", allowed.join(", ")))),
        None => Ok(()),
    }
}

fn some_expr(v: &Value, key: &str) -> Result<Option<Expr>> {
    v.get(key).map(read_expr).transpose()
}

fn put(items: &mut Vec<(&'static str, Value)>, key: &'static str, e: &Option<Expr>) {
    if let Some(e) = e {
        items.push((key, expr_value(e)));
    }
}

impl SpanChoice {
    fn read(v: &Value) -> Result<SpanChoice> {
        known(v, &["left", "right", "width"], "a \"span\"")?;
        let span = SpanChoice { left: some_expr(v, "left")?, right: some_expr(v, "right")?, width: some_expr(v, "width")? };
        if span.left.is_some() && span.right.is_some() && span.width.is_some() {
            return Err(Error::InvalidInput("a \"span\" takes two of \"left\", \"right\" and \"width\", not all three".into()));
        }
        Ok(span)
    }

    fn value(&self) -> Value {
        let mut items = Vec::new();
        put(&mut items, "left", &self.left);
        put(&mut items, "right", &self.right);
        put(&mut items, "width", &self.width);
        Value::obj(items)
    }

    fn exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        out.extend(self.left.iter().chain(&self.right).chain(&self.width));
    }

    pub(crate) fn sizes(&self, env: &Env) -> Result<Span> {
        let get = |e: &Option<Expr>| e.as_ref().map(|e| num(e, env)).transpose();
        Ok(Span { left: get(&self.left)?, right: get(&self.right)?, width: get(&self.width)? })
    }
}

impl ReliefChoice {
    fn read(v: &Value) -> Result<ReliefChoice> {
        let kind = |v: &Value| {
            v.as_str().and_then(ReliefKind::from_word).ok_or_else(|| Error::InvalidInput("a bend's relief is \"rectangle\", \"obround\" or \"tear\"".into()))
        };
        if let Value::Str(_) = v {
            return Ok(ReliefChoice { kind: kind(v)?, width: None, depth: None });
        }
        known(v, &["type", "width", "depth"], "a \"relief\"")?;
        let kind = kind(v.get("type").ok_or_else(|| Error::InvalidInput("a \"relief\" needs a \"type\"".into()))?)?;
        let relief = ReliefChoice { kind, width: some_expr(v, "width")?, depth: some_expr(v, "depth")? };
        if kind == ReliefKind::Tear && (relief.width.is_some() || relief.depth.is_some()) {
            return Err(Error::InvalidInput("a tear has no \"width\" or \"depth\": it's a slit the part's minimal gap wide, as deep as the bend starts".into()));
        }
        Ok(relief)
    }

    fn value(&self) -> Value {
        if self.width.is_none() && self.depth.is_none() {
            return Value::str(self.kind.word());
        }
        let mut items = vec![("type", Value::str(self.kind.word()))];
        put(&mut items, "width", &self.width);
        put(&mut items, "depth", &self.depth);
        Value::obj(items)
    }

    /// Its size, on a sheet `t` thick with a minimal gap of `gap`.
    pub(crate) fn sizes(&self, t: f64, gap: f64, env: &Env) -> Result<Relief> {
        if self.kind == ReliefKind::Tear {
            return Ok(Relief { kind: self.kind, width: gap, depth: 0.0 });
        }
        let width = self.width.as_ref().map_or(Ok(t), |e| num(e, env))?;
        let depth = self.depth.as_ref().map_or(Ok(t), |e| num(e, env))?;
        if !(width >= MIN_FEATURE) || !(depth >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("a bend relief's width and depth have to be more than 0, not {width} and {depth}")));
        }
        if self.kind == ReliefKind::Obround && depth < width / 2.0 - 1e-9 {
            return Err(Error::InvalidInput(format!(
                "an obround relief {width} wide has a round end {} deep, so it has to be at least that deep, not {depth}",
                width / 2.0
            )));
        }
        Ok(Relief { kind: self.kind, width, depth })
    }
}

impl CornerReliefChoice {
    fn read(v: &Value) -> Result<CornerReliefChoice> {
        let kind = |v: &Value| {
            v.as_str().and_then(CornerRelief::from_word).ok_or_else(|| Error::InvalidInput("a corner's relief is \"simple\", \"square\" or \"round\"".into()))
        };
        if let Value::Str(_) = v {
            return Ok(CornerReliefChoice { kind: kind(v)?, size: None });
        }
        known(v, &["type", "size"], "a corner's relief")?;
        let kind = kind(v.get("type").ok_or_else(|| Error::InvalidInput("a corner's relief needs a \"type\"".into()))?)?;
        let size = some_expr(v, "size")?;
        if kind == CornerRelief::Simple && size.is_some() {
            return Err(Error::InvalidInput("a \"simple\" corner relief is as big as the bends leave it, so it has no \"size\"".into()));
        }
        Ok(CornerReliefChoice { kind, size })
    }

    fn value(&self) -> Value {
        match &self.size {
            None => Value::str(self.kind.word()),
            Some(size) => Value::obj(vec![("type", Value::str(self.kind.word())), ("size", expr_value(size))]),
        }
    }

    /// Its shape at a corner whose bends' outside radius is `outside` at most.
    fn shape(&self, outside: f64, env: &Env) -> Result<ReliefShape> {
        let size = self.size.as_ref().map_or(Ok(1.5 * outside), |e| num(e, env))?;
        if self.kind != CornerRelief::Simple && !(size >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("a corner relief's size has to be more than 0, not {size}")));
        }
        Ok(match self.kind {
            CornerRelief::Simple => ReliefShape::Simple,
            CornerRelief::Square => ReliefShape::Square(size),
            CornerRelief::Round => ReliefShape::Round(size / 2.0),
        })
    }
}

fn read_list<'a>(v: &'a Value, key: &str) -> Result<&'a [Value]> {
    match v.get(key) {
        None => Ok(&[]),
        Some(list) => list.as_array().map(|l| &l[..]).ok_or_else(|| Error::InvalidInput(format!("\"{key}\" is a list"))),
    }
}

impl SheetChoices {
    pub fn is_empty(&self) -> bool {
        *self == NO_CHOICES
    }

    /// Reads a feature's choices from its fields.
    pub(crate) fn read(v: &Value) -> Result<SheetChoices> {
        let mut out = SheetChoices {
            span: v.get("span").map(SpanChoice::read).transpose()?,
            relief: v.get("relief").map(ReliefChoice::read).transpose()?,
            corner_relief: v.get("corner_relief").map(CornerReliefChoice::read).transpose()?,
            ..SheetChoices::default()
        };
        for item in read_list(v, "corners")? {
            known(item, &["between", "corner", "gap", "over", "relief"], "a corner")?;
            let between = match item.get("between").and_then(Value::as_array).map(|l| &l[..]) {
                Some([a, b]) => (BendRef::read(a)?, BendRef::read(b)?),
                _ => return Err(Error::InvalidInput("a corner is \"between\" two bends: [0, 1]".into())),
            };
            if between.0 == between.1 {
                return Err(Error::InvalidInput(format!("a corner is between two bends, not {} and itself", between.0.name())));
            }
            let corner = item
                .get("corner")
                .map(|c| c.as_str().and_then(Corner::from_word).ok_or_else(|| Error::InvalidInput("a corner's \"corner\" is \"open\" or \"closed\"".into())))
                .transpose()?;
            let over = item.get("over").map(BendRef::read).transpose()?;
            if over.is_some_and(|o| o != between.0 && o != between.1) {
                return Err(Error::InvalidInput("the flange that runs \"over\" at a corner is one of the two it's between".into()));
            }
            let relief = item.get("relief").map(CornerReliefChoice::read).transpose()?;
            out.corners.push(CornerChoice { between, corner, gap: some_expr(item, "gap")?, over, relief });
        }
        for item in read_list(v, "bends")? {
            known(item, &["bend", "bend_radius", "k_factor", "span", "relief"], "a bend's own sizes")?;
            let bend = read_index(item.get("bend").ok_or_else(|| Error::InvalidInput("a bend's own sizes need the \"bend\" they're for".into()))?)?;
            if out.bends.iter().any(|b| b.bend == bend) {
                return Err(Error::InvalidInput(format!("bend {bend} is in \"bends\" twice")));
            }
            out.bends.push(BendChoice {
                bend,
                bend_radius: some_expr(item, "bend_radius")?,
                k_factor: some_expr(item, "k_factor")?,
                span: item.get("span").map(SpanChoice::read).transpose()?,
                relief: item.get("relief").map(ReliefChoice::read).transpose()?,
            });
        }
        Ok(out)
    }

    /// The fields that write them, after the feature's own.
    pub(crate) fn values(&self) -> Vec<(&'static str, Value)> {
        let mut out = Vec::new();
        if let Some(s) = &self.span {
            out.push(("span", s.value()));
        }
        if let Some(r) = &self.relief {
            out.push(("relief", r.value()));
        }
        if let Some(r) = &self.corner_relief {
            out.push(("corner_relief", r.value()));
        }
        if !self.corners.is_empty() {
            let list = self.corners.iter().map(|c| {
                let mut items = vec![("between", Value::Arr(vec![c.between.0.value(), c.between.1.value()]))];
                if let Some(k) = c.corner {
                    items.push(("corner", Value::str(k.word())));
                }
                put(&mut items, "gap", &c.gap);
                if let Some(o) = c.over {
                    items.push(("over", o.value()));
                }
                if let Some(r) = &c.relief {
                    items.push(("relief", r.value()));
                }
                Value::obj(items)
            });
            out.push(("corners", Value::Arr(list.collect())));
        }
        if !self.bends.is_empty() {
            let list = self.bends.iter().map(|b| {
                let mut items = vec![("bend", Value::Num(b.bend as f64))];
                put(&mut items, "bend_radius", &b.bend_radius);
                put(&mut items, "k_factor", &b.k_factor);
                if let Some(s) = &b.span {
                    items.push(("span", s.value()));
                }
                if let Some(r) = &b.relief {
                    items.push(("relief", r.value()));
                }
                Value::obj(items)
            });
            out.push(("bends", Value::Arr(list.collect())));
        }
        out
    }

    /// The features they name bends of.
    pub(crate) fn references(&self, out: &mut Vec<FeatureId>) {
        for c in &self.corners {
            out.extend(c.between.0.feature);
            out.extend(c.between.1.feature);
        }
    }

    pub(crate) fn exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        let relief = |r: &'a ReliefChoice, out: &mut Vec<&'a Expr>| out.extend(r.width.iter().chain(&r.depth));
        if let Some(s) = &self.span {
            s.exprs(out);
        }
        if let Some(r) = &self.relief {
            relief(r, out);
        }
        if let Some(r) = &self.corner_relief {
            out.extend(&r.size);
        }
        for c in &self.corners {
            out.extend(&c.gap);
            if let Some(r) = &c.relief {
                out.extend(&r.size);
            }
        }
        for b in &self.bends {
            out.extend(b.bend_radius.iter().chain(&b.k_factor));
            if let Some(s) = &b.span {
                s.exprs(out);
            }
            if let Some(r) = &b.relief {
                relief(r, out);
            }
        }
    }

    pub fn bend(&self, index: u32) -> Option<&BendChoice> {
        self.bends.iter().find(|b| b.bend == index)
    }

    /// Bend `index`'s inner radius, or `default`.
    pub(crate) fn radius(&self, index: u32, default: f64, env: &Env) -> Result<f64> {
        self.bend(index).and_then(|b| b.bend_radius.as_ref()).map_or(Ok(default), |e| num(e, env))
    }

    /// Bend `index`'s k-factor, or `default`.
    pub(crate) fn k_factor(&self, index: u32, default: f64, env: &Env) -> Result<f64> {
        let k = self.bend(index).and_then(|b| b.k_factor.as_ref()).map_or(Ok(default), |e| num(e, env))?;
        if !(0.0..=1.0).contains(&k) {
            return Err(Error::InvalidInput(format!("a k-factor is from 0 to 1, not {k}")));
        }
        Ok(k)
    }

    /// Refuses sizes for bends the feature doesn't have, which has bends 0 to `count` - 1.
    pub(crate) fn check_bends(&self, count: u32) -> Result<()> {
        match self.bends.iter().find(|b| b.bend >= count) {
            Some(b) => Err(Error::InvalidInput(format!("it has sizes for its bend {}, and it has {count} bend{}, counted from 0", b.bend, if count == 1 { "" } else { "s" }))),
            None => Ok(()),
        }
    }

    /// How the corner between two bends is made: as it says for that one, or as `kind` and `gap` say for all.
    pub(crate) fn corner(&self, a: BendRef, b: BendRef, kind: Corner, gap: f64, outside: f64, part: &SheetChoices, env: &Env) -> Result<CornerRule> {
        let own = self.corners.iter().find(|c| c.between == (a, b) || c.between == (b, a));
        let relief = own.and_then(|c| c.relief.as_ref()).or(self.corner_relief.as_ref()).or(part.corner_relief.as_ref());
        Ok(CornerRule {
            kind: own.and_then(|c| c.corner).unwrap_or(kind),
            gap: own.and_then(|c| c.gap.as_ref()).map_or(Ok(gap), |e| num(e, env))?,
            first_over: own.and_then(|c| c.over).map(|o| o == a),
            relief: relief.map_or(Ok(ReliefShape::Simple), |r| r.shape(outside, env))?,
        })
    }
}

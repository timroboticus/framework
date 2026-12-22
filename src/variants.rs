//! A family of designs: a robot file and its body, with fields changed by path, as options or within ranges.
//!
//! A path names fields from the top of the robot file, such as `base.wheel_radius_m` or
//! `joints.knee.torque_limit_nm`, or from the top of its body after `body.`, such as
//! `body.links.shin.position_m.y`. In a list, a step is a number or the `name` (else `part`) of an element, or
//! the kind of one, such as `Caster`. `links.NAME` finds a link anywhere in a body. In a tuple, a step is a
//! number or `x`, `y`, `z`, `w`. A step with the kind of an enum, such as `Box`, goes into it.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use serde::Deserialize;

/// What may change. The original is always one of the options of a choice.
#[derive(Clone, Debug, Deserialize)]
pub struct Variants {
    pub choices: Vec<Choice>,
    /// How many variants [`Variants::draw`] makes.
    #[serde(default = "sixteen")]
    pub count: usize,
    #[serde(default)]
    pub seed: u64,
}

fn sixteen() -> usize {
    16
}

#[derive(Clone, Debug, Deserialize)]
pub struct Choice {
    pub name: String,
    /// Named sets of fields that change together.
    #[serde(default)]
    pub options: Vec<Pick>,
    #[serde(default)]
    pub range: Option<Range>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Pick {
    pub name: String,
    /// Values by path.
    pub set: BTreeMap<String, Value>,
}

/// A number from `low` to `high`, drawn evenly, for every field of `paths`. With `scale`, a field is multiplied
/// by it; a tuple, such as a size, in all of its numbers.
#[derive(Clone, Debug, Deserialize)]
pub struct Range {
    pub paths: Vec<String>,
    pub low: f64,
    pub high: f64,
    #[serde(default)]
    pub scale: bool,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum Value {
    Number(f64),
    Text(String),
    Numbers(Vec<f64>),
}

/// One design of the family: what it changes, by path.
#[derive(Clone, Debug, PartialEq)]
pub struct Variant {
    /// Names of the options and the numbers drawn, or `original`.
    pub label: String,
    pub edits: Vec<(String, Edit)>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Edit {
    Set(Value),
    Scale(f64),
}

impl Variants {
    pub fn from_ron(text: &str) -> Result<Self, String> {
        let options = ron::Options::default()
            .with_default_extension(ron::extensions::Extensions::IMPLICIT_SOME);
        let variants: Self = options.from_str(text).map_err(|e| e.to_string())?;
        for choice in &variants.choices {
            if choice.options.is_empty() == choice.range.is_none() {
                return Err(format!(
                    "choice `{}` needs either `options` or a `range`",
                    choice.name
                ));
            }
        }
        Ok(variants)
    }

    pub fn read(file: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
        Self::from_ron(&text).map_err(|e| format!("{}: {e}", file.display()))
    }

    /// `count` variants drawn with `seed`: for each choice the original or one of its options, or a number of its
    /// range. The same file gives the same variants.
    pub fn draw(&self) -> Vec<Variant> {
        (0..self.count as u64)
            .map(|i| {
                let mut state = self.seed ^ i.wrapping_mul(0x9e37_79b9_7f4a_7c15);
                let picks = self.choices.iter().map(|choice| match &choice.range {
                    Some(range) => {
                        let u = (mix(&mut state) >> 11) as f64 / (1u64 << 53) as f64;
                        Err(range.low + u * (range.high - range.low))
                    }
                    None => Ok((mix(&mut state) % (choice.options.len() as u64 + 1)) as usize),
                });
                self.variant(picks.collect())
            })
            .collect()
    }

    /// Of each choice, the original (0) or an option (from 1). A range has three: the original, `low` and
    /// `high`. For a search over designs.
    pub fn pick(&self, picks: &[usize]) -> Result<Variant, String> {
        if picks.len() != self.choices.len() {
            return Err(format!(
                "{} choices, not {}",
                self.choices.len(),
                picks.len()
            ));
        }
        let picks =
            self.choices
                .iter()
                .zip(picks)
                .map(|(choice, &pick)| match (&choice.range, pick) {
                    (_, 0) => Ok(Ok(0)),
                    (Some(range), 1) => Ok(Err(range.low)),
                    (Some(range), 2) => Ok(Err(range.high)),
                    (None, i) if i <= choice.options.len() => Ok(Ok(i)),
                    _ => Err(format!("choice `{}` has no option {pick}", choice.name)),
                });
        Ok(self.variant(picks.collect::<Result<_, _>>()?))
    }

    /// Names of the options of each choice, the original first.
    pub fn options(&self) -> Vec<(String, Vec<String>)> {
        let names = |choice: &Choice| match &choice.range {
            Some(range) => vec![
                "original".to_string(),
                format!("{} {}", choice.name, range.low),
                format!("{} {}", choice.name, range.high),
            ],
            None => std::iter::once("original".to_string())
                .chain(choice.options.iter().map(|o| o.name.clone()))
                .collect(),
        };
        let all = self.choices.iter().map(|c| (c.name.clone(), names(c)));
        all.collect()
    }

    /// `Ok` is an option (0 for the original), `Err` a number of a range.
    fn variant(&self, picks: Vec<Result<usize, f64>>) -> Variant {
        let (mut label, mut edits) = (Vec::new(), Vec::new());
        for (choice, pick) in self.choices.iter().zip(picks) {
            match (pick, &choice.range) {
                (Ok(0), _) => {}
                (Ok(i), _) => {
                    let option = &choice.options[i - 1];
                    label.push(option.name.clone());
                    let set = option.set.iter();
                    edits.extend(set.map(|(path, value)| (path.clone(), Edit::Set(value.clone()))));
                }
                (Err(x), Some(range)) => {
                    // As few digits as tell the variants apart.
                    let x = (x * 1e4).round() / 1e4;
                    label.push(format!("{} {x}", choice.name));
                    let edit = if range.scale {
                        Edit::Scale(x)
                    } else {
                        Edit::Set(Value::Number(x))
                    };
                    let paths = range.paths.iter();
                    edits.extend(paths.map(|path| (path.clone(), edit.clone())));
                }
                (Err(_), None) => unreachable!("only ranges draw numbers"),
            }
        }
        let label = if label.is_empty() {
            "original".to_string()
        } else {
            label.join(", ")
        };
        Variant { label, edits }
    }
}

/// SplitMix64.
fn mix(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl Variant {
    /// The robot file and its body with the edits made. A text that changes loses its comments.
    pub fn apply(
        &self,
        design: &str,
        body: Option<&str>,
    ) -> Result<(String, Option<String>), String> {
        let mut design_tree = parse(design).map_err(|e| format!("the robot file: {e}"))?;
        let mut body_tree = match body {
            Some(text) => Some(parse(text).map_err(|e| format!("the body: {e}"))?),
            None => None,
        };
        let (mut design_changed, mut body_changed) = (false, false);
        for (path, edit) in &self.edits {
            let (tree, rest) = match path.strip_prefix("body.") {
                Some(rest) => {
                    body_changed = true;
                    let tree = body_tree.as_mut();
                    (
                        tree.ok_or(format!("`{path}`: this robot has no body"))?,
                        rest,
                    )
                }
                None => {
                    design_changed = true;
                    (&mut design_tree, path.as_str())
                }
            };
            let node = find(tree, rest).ok_or(format!("`{path}`: no such field"))?;
            change(node, edit).map_err(|e| format!("`{path}`: {e}"))?;
        }
        let design = if design_changed {
            print(&design_tree)
        } else {
            design.to_string()
        };
        let body = match (body, &body_tree) {
            (Some(_), Some(tree)) if body_changed => Some(print(tree)),
            (body, _) => body.map(str::to_string),
        };
        Ok((design, body))
    }
}

/// RON as written, with the names of structs and enums.
#[derive(Clone, Debug, PartialEq)]
enum Node {
    /// A number, string, char, bool or a name alone.
    Atom(String),
    /// `(a, b)` or `Name(a, b)`.
    Tuple(Option<String>, Vec<Node>),
    /// `(k: v)` or `Name(k: v)`.
    Struct(Option<String>, Vec<(String, Node)>),
    List(Vec<Node>),
    Map(Vec<(Node, Node)>),
}

fn find<'a>(node: &'a mut Node, path: &str) -> Option<&'a mut Node> {
    let mut steps = path.split('.').peekable();
    let mut node = node;
    while let Some(step) = steps.next() {
        if step == "links" {
            let name = steps.next()?;
            node = link(node, name)?;
            continue;
        }
        node = enter(node, step)?;
    }
    Some(node)
}

fn field<'a>(fields: &'a [(String, Node)], key: &str) -> Option<&'a Node> {
    fields.iter().find(|(k, _)| k == key).map(|(_, v)| v)
}

fn quoted(text: &str) -> String {
    format!("{text:?}")
}

/// A link of a body anywhere under `node`, by name.
fn link<'a>(node: &'a mut Node, name: &str) -> Option<&'a mut Node> {
    let Node::Struct(_, fields) = node else {
        return None;
    };
    if field(fields, "name") == Some(&Node::Atom(quoted(name))) {
        return Some(node);
    }
    let Node::Struct(_, fields) = node else {
        unreachable!()
    };
    let children = fields.iter_mut().find(|(k, _)| k == "children");
    let Some((_, Node::List(children))) = children else {
        return None;
    };
    children.iter_mut().find_map(|c| link(c, name))
}

fn enter<'a>(node: &'a mut Node, step: &str) -> Option<&'a mut Node> {
    let index = step.parse::<usize>().ok().or(match step {
        "x" => Some(0),
        "y" => Some(1),
        "z" => Some(2),
        "w" => Some(3),
        _ => None,
    });
    let (kind, single) = match &*node {
        Node::Tuple(Some(kind), items) => (kind == step, items.len() == 1),
        Node::Struct(Some(kind), _) => (kind == step, false),
        _ => (false, false),
    };
    if kind && !single {
        return Some(node);
    }
    if kind && let Node::Tuple(_, items) = node {
        return items.first_mut();
    }
    match node {
        Node::Tuple(_, items) => items.get_mut(index?),
        Node::Struct(_, fields) => fields.iter_mut().find(|(k, _)| k == step).map(|(_, v)| v),
        Node::List(items) => {
            if let Ok(i) = step.parse::<usize>() {
                return items.get_mut(i);
            }
            let named = |item: &Node, key: &str| match item {
                Node::Struct(_, fields) => field(fields, key) == Some(&Node::Atom(quoted(step))),
                _ => false,
            };
            let at = items.iter().position(|i| named(i, "name"));
            let at = at.or_else(|| items.iter().position(|i| named(i, "part")));
            let at = at.or_else(|| {
                items.iter().position(|i| {
                    matches!(i, Node::Tuple(Some(k), _) | Node::Struct(Some(k), _) if k == step)
                })
            });
            items.get_mut(at?)
        }
        Node::Map(entries) => {
            let key = |k: &Node| *k == Node::Atom(quoted(step)) || *k == Node::Atom(step.into());
            entries.iter_mut().find(|(k, _)| key(k)).map(|(_, v)| v)
        }
        Node::Atom(_) => None,
    }
}

fn change(node: &mut Node, edit: &Edit) -> Result<(), String> {
    match edit {
        Edit::Set(value) => {
            *node = match value {
                Value::Number(x) => Node::Atom(number(*x)),
                Value::Text(text) => Node::Atom(quoted(text)),
                Value::Numbers(xs) => {
                    Node::Tuple(None, xs.iter().map(|x| Node::Atom(number(*x))).collect())
                }
            };
            Ok(())
        }
        Edit::Scale(factor) => scale(node, *factor),
    }
}

fn scale(node: &mut Node, factor: f64) -> Result<(), String> {
    match node {
        Node::Atom(text) => {
            let x: f64 = text
                .parse()
                .map_err(|_| format!("`{text}` is not a number"))?;
            *text = number(x * factor);
            Ok(())
        }
        Node::Tuple(None, items) => items.iter_mut().try_for_each(|i| scale(i, factor)),
        _ => Err("only numbers and tuples of them scale".into()),
    }
}

fn number(x: f64) -> String {
    let text = format!("{}", x as f32);
    if text.contains(['.', 'e', 'i', 'N']) {
        text
    } else {
        format!("{text}.0")
    }
}

fn print(node: &Node) -> String {
    let mut out = String::new();
    write_node(node, &mut out);
    out
}

fn write_node(node: &Node, out: &mut String) {
    match node {
        Node::Atom(text) => out.push_str(text),
        Node::Tuple(kind, items) => {
            out.push_str(kind.as_deref().unwrap_or(""));
            out.push('(');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_node(item, out);
            }
            out.push(')');
        }
        Node::Struct(kind, fields) => {
            out.push_str(kind.as_deref().unwrap_or(""));
            out.push('(');
            for (i, (key, value)) in fields.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                let _ = write!(out, "{key}: ");
                write_node(value, out);
            }
            out.push(')');
        }
        Node::List(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_node(item, out);
            }
            out.push(']');
        }
        Node::Map(entries) => {
            out.push('{');
            for (i, (key, value)) in entries.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_node(key, out);
                out.push_str(": ");
                write_node(value, out);
            }
            out.push('}');
        }
    }
}

fn parse(text: &str) -> Result<Node, String> {
    let mut parser = Parser {
        chars: text.chars().collect(),
        at: 0,
    };
    parser.space();
    // Such as `#![enable(implicit_some)]`.
    while parser.peek() == Some('#') {
        while parser.next().is_some_and(|c| c != ']') {}
        parser.space();
    }
    let node = parser.node()?;
    parser.space();
    match parser.peek() {
        None => Ok(node),
        Some(c) => Err(parser.wrong(&format!("`{c}` after the end"))),
    }
}

struct Parser {
    chars: Vec<char>,
    at: usize,
}

impl Parser {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.at).copied()
    }

    fn next(&mut self) -> Option<char> {
        let c = self.peek();
        self.at += 1;
        c
    }

    fn wrong(&self, what: &str) -> String {
        let line = self.chars[..self.at.min(self.chars.len())]
            .iter()
            .filter(|&&c| c == '\n')
            .count();
        format!("line {}: {what}", line + 1)
    }

    /// Past white space and comments.
    fn space(&mut self) {
        loop {
            match (self.peek(), self.chars.get(self.at + 1)) {
                (Some(c), _) if c.is_whitespace() => self.at += 1,
                (Some('/'), Some('/')) => while self.next().is_some_and(|c| c != '\n') {},
                (Some('/'), Some('*')) => {
                    self.at += 2;
                    while !(self.peek() == Some('*') && self.chars.get(self.at + 1) == Some(&'/')) {
                        if self.next().is_none() {
                            return;
                        }
                    }
                    self.at += 2;
                }
                _ => return,
            }
        }
    }

    fn expect(&mut self, want: char) -> Result<(), String> {
        self.space();
        match self.next() {
            Some(c) if c == want => Ok(()),
            other => Err(self.wrong(&format!("expected `{want}`, found {other:?}"))),
        }
    }

    fn node(&mut self) -> Result<Node, String> {
        self.space();
        match self.peek() {
            Some('(') => self.group(None),
            Some('[') => {
                self.at += 1;
                let mut items = Vec::new();
                while !self.end(']')? {
                    items.push(self.node()?);
                }
                Ok(Node::List(items))
            }
            Some('{') => {
                self.at += 1;
                let mut entries = Vec::new();
                while !self.end('}')? {
                    let key = self.node()?;
                    self.expect(':')?;
                    entries.push((key, self.node()?));
                }
                Ok(Node::Map(entries))
            }
            Some('"') => self.string(),
            Some('\'') => {
                let start = self.at;
                self.at += 1;
                while let Some(c) = self.next() {
                    match c {
                        '\\' => self.at += 1,
                        '\'' => break,
                        _ => {}
                    }
                }
                Ok(Node::Atom(self.chars[start..self.at].iter().collect()))
            }
            Some(_) => {
                let word = self.word();
                if word.is_empty() {
                    return Err(self.wrong("expected a value"));
                }
                self.space();
                if self.peek() == Some('(') && word.starts_with(|c: char| c.is_alphabetic()) {
                    return self.group(Some(word));
                }
                Ok(Node::Atom(word))
            }
            None => Err(self.wrong("the text ends early")),
        }
    }

    fn word(&mut self) -> String {
        let start = self.at;
        while self
            .peek()
            .is_some_and(|c| c.is_alphanumeric() || "_.+-".contains(c))
        {
            self.at += 1;
        }
        self.chars[start..self.at].iter().collect()
    }

    fn string(&mut self) -> Result<Node, String> {
        let start = self.at;
        self.at += 1;
        loop {
            match self.next() {
                Some('\\') => self.at += 1,
                Some('"') => break,
                Some(_) => {}
                None => return Err(self.wrong("a string doesn't end")),
            }
        }
        Ok(Node::Atom(self.chars[start..self.at].iter().collect()))
    }

    /// Past a comma, and whether the group ends here.
    fn end(&mut self, close: char) -> Result<bool, String> {
        self.space();
        if self.peek() == Some(',') {
            self.at += 1;
            self.space();
        }
        if self.peek() == Some(close) {
            self.at += 1;
            return Ok(true);
        }
        if self.peek().is_none() {
            return Err(self.wrong(&format!("expected `{close}`")));
        }
        Ok(false)
    }

    /// `(...)`, a struct if it starts with `name:`.
    fn group(&mut self, kind: Option<String>) -> Result<Node, String> {
        self.expect('(')?;
        self.space();
        let back = self.at;
        let first = self.word();
        self.space();
        let is_struct = !first.is_empty()
            && first.starts_with(|c: char| c.is_alphabetic() || c == '_')
            && self.peek() == Some(':');
        self.at = back;
        if is_struct {
            let mut fields = Vec::new();
            while !self.end(')')? {
                let key = self.word();
                self.expect(':')?;
                fields.push((key, self.node()?));
            }
            return Ok(Node::Struct(kind, fields));
        }
        let mut items = Vec::new();
        while !self.end(')')? {
            items.push(self.node()?);
        }
        Ok(Node::Tuple(kind, items))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn printing_keeps_what_ron_reads() {
        let text = r#"// a comment
        (name: "r", shape: Box((0.1, 0.2, 0.3)), wires: [("a.X", "b.Y")], none: None, some: Some(2),
         map: {"k": (x: 1)}, axis: (0, 1, 0), c: Cylinder(radius_m: 0.1, length_m: 2e-3), unit: ())"#;
        let printed = print(&parse(text).unwrap());
        let a: ron::Value = ron::from_str(text).unwrap();
        let b: ron::Value = ron::from_str(&printed).unwrap();
        assert_eq!(a, b, "{printed}");
        assert!(printed.contains("Box((0.1, 0.2, 0.3))"), "{printed}");
    }

    #[test]
    fn paths_find_fields() {
        let body = r#"(name: "trunk", shapes: [(shape: Box((1, 2, 3)))], children: [(name: "shin", position_m: (0, -0.2, 0), children: [])])"#;
        let design = r#"(joints: [(name: "knee", torque_limit_nm: 4.0)], mounts: [Chassis(part: "a"), Caster(part: "c", position_m: (0.0, -0.075))])"#;
        let variant = Variant {
            label: String::new(),
            edits: vec![
                ("joints.knee.torque_limit_nm".into(), Edit::Scale(1.5)),
                (
                    "mounts.Caster.position_m.1".into(),
                    Edit::Set(Value::Number(-0.08)),
                ),
                (
                    "body.links.shin.position_m.y".into(),
                    Edit::Set(Value::Number(-0.25)),
                ),
                ("body.shapes.0.shape.Box.z".into(), Edit::Scale(2.0)),
            ],
        };
        let (design, body) = variant.apply(design, Some(body)).unwrap();
        assert!(design.contains("torque_limit_nm: 6.0"), "{design}");
        assert!(design.contains("position_m: (0.0, -0.08)"), "{design}");
        let body = body.unwrap();
        assert!(body.contains("position_m: (0, -0.25, 0)"), "{body}");
        assert!(body.contains("Box((1, 2, 6.0))"), "{body}");
        let missing = Variant {
            label: String::new(),
            edits: vec![("joints.hip.torque_limit_nm".into(), Edit::Scale(1.0))],
        };
        assert!(missing.apply(&design, None).is_err());
    }

    #[test]
    fn the_same_file_draws_the_same_variants() {
        let variants = Variants::from_ron(
            r#"(count: 20, choices: [
                (name: "plate", options: [(name: "pla", set: {"base.chassis_material": "pla"})]),
                (name: "knee", range: (paths: ["joints.knee.torque_limit_nm"], low: 0.8, high: 1.2, scale: true)),
            ])"#,
        )
        .unwrap();
        let drawn = variants.draw();
        assert_eq!(drawn, variants.draw());
        assert_eq!(drawn.len(), 20);
        assert!(drawn.iter().any(|v| v.label.starts_with("pla")));
        assert!(drawn.iter().any(|v| v.label.starts_with("knee")));
        assert_eq!(variants.pick(&[0, 0]).unwrap().label, "original");
        assert_eq!(variants.pick(&[1, 2]).unwrap().label, "pla, knee 1.2");
    }
}

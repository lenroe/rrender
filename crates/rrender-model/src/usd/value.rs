use std::fmt::Write;
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Blocked,
    Bool(bool),
    Int(i64),
    Float(f64),
    Token(String),
    String(String),
    Asset(String),
    Vector(Vec<f64>),
    Quat([f64; 4]),
    Matrix(Vec<f64>),
    Bools(Vec<bool>),
    Ints(Vec<i64>),
    Floats(Vec<f32>),
    Vectors { width: usize, data: Vec<f32> },
    Quats(Vec<[f32; 4]>),
    Matrices { size: usize, data: Vec<f64> },
    Tokens(Vec<String>),
    Strings(Vec<String>),
    Assets(Vec<String>),
    Paths(Vec<String>),
    Floats64(Vec<f64>),
    Dictionary(Vec<(String, Value)>),
    TokenList(Box<ListOp<String>>),
    StringList(Box<ListOp<String>>),
    PathList(Box<ListOp<String>>),
    IntList(Box<ListOp<i64>>),
    References(Box<ListOp<Reference>>),
    Payloads(Box<ListOp<Reference>>),
    VariantSelection(Vec<(String, String)>),
    TimeSamples(Arc<Vec<(f64, Value)>>),
    LayerOffsets(Vec<LayerOffset>),
    Specifier(Specifier),
    Unsupported(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Specifier {
    Def,
    Over,
    Class,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayerOffset {
    pub offset: f64,
    pub scale: f64,
}

impl Default for LayerOffset {
    fn default() -> Self {
        Self { offset: 0.0, scale: 1.0 }
    }
}

impl LayerOffset {
    pub fn apply(&self, time: f64) -> f64 {
        time * self.scale + self.offset
    }

    pub fn then(&self, outer: LayerOffset) -> LayerOffset {
        LayerOffset { offset: outer.apply(self.offset), scale: self.scale * outer.scale }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Reference {
    pub asset: String,
    pub prim: String,
    pub offset: LayerOffset,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ListOp<T> {
    pub explicit: Option<Vec<T>>,
    pub added: Vec<T>,
    pub prepended: Vec<T>,
    pub appended: Vec<T>,
    pub deleted: Vec<T>,
    pub ordered: Vec<T>,
}

impl<T> Default for ListOp<T> {
    fn default() -> Self {
        Self { explicit: None, added: Vec::new(), prepended: Vec::new(), appended: Vec::new(), deleted: Vec::new(), ordered: Vec::new() }
    }
}

impl<T: Clone + PartialEq> ListOp<T> {
    pub fn explicit(items: Vec<T>) -> Self {
        Self { explicit: Some(items), ..Self::default() }
    }

    pub fn apply(&self, weaker: &[T]) -> Vec<T> {
        if let Some(items) = &self.explicit {
            return items.clone();
        }
        let mut out: Vec<T> = weaker.iter().filter(|v| !self.deleted.contains(v)).cloned().collect();
        for v in &self.added {
            if !out.contains(v) {
                out.push(v.clone());
            }
        }
        out.retain(|v| !self.prepended.contains(v) && !self.appended.contains(v));
        let mut result = self.prepended.clone();
        result.extend(out);
        result.extend(self.appended.iter().cloned());
        result
    }

    pub fn items(&self) -> Vec<T> {
        self.apply(&[])
    }

    pub fn filter_map(&self, f: impl Fn(&T) -> Option<T>) -> Self {
        let each = |items: &[T]| items.iter().filter_map(&f).collect::<Vec<T>>();
        Self {
            explicit: self.explicit.as_deref().map(each),
            added: each(&self.added),
            prepended: each(&self.prepended),
            appended: each(&self.appended),
            deleted: each(&self.deleted),
            ordered: each(&self.ordered),
        }
    }
}

impl Value {
    pub fn as_f64(&self) -> Option<f64> {
        match *self {
            Value::Float(v) => Some(v),
            Value::Int(v) => Some(v as f64),
            Value::Bool(v) => Some(v as u8 as f64),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Token(s) | Value::String(s) | Value::Asset(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match *self {
            Value::Bool(v) => Some(v),
            Value::Int(v) => Some(v != 0),
            _ => None,
        }
    }

    pub fn canonical(&self) -> String {
        let mut s = String::new();
        self.write_canonical(&mut s);
        s
    }

    fn write_canonical(&self, s: &mut String) {
        let num = |s: &mut String, v: f64| s.push_str(&canonical_number(v));
        let list = |s: &mut String, items: &mut dyn Iterator<Item = String>| {
            s.push('[');
            for (i, item) in items.enumerate() {
                if i > 0 {
                    s.push_str(", ");
                }
                s.push_str(&item);
            }
            s.push(']');
        };
        match self {
            Value::Blocked => s.push_str("None"),
            Value::Bool(v) => s.push_str(if *v { "true" } else { "false" }),
            Value::Int(v) => write!(s, "{v}").unwrap(),
            Value::Float(v) => num(s, *v),
            Value::Token(v) => write!(s, "token {}", quoted(v)).unwrap(),
            Value::String(v) => write!(s, "string {}", quoted(v)).unwrap(),
            Value::Asset(v) => write!(s, "asset {}", quoted(v)).unwrap(),
            Value::Vector(v) | Value::Matrix(v) => list(s, &mut v.iter().map(|&x| canonical_number(x))),
            Value::Quat(q) => list(s, &mut q.iter().map(|&x| canonical_number(x))),
            Value::Bools(v) => list(s, &mut v.iter().map(|b| b.to_string())),
            Value::Ints(v) => list(s, &mut v.iter().map(|i| i.to_string())),
            Value::Floats(v) => list(s, &mut v.iter().map(|&x| canonical_number(x as f64))),
            Value::Floats64(v) => list(s, &mut v.iter().map(|&x| canonical_number(x))),
            Value::Vectors { width, data } => list(
                s,
                &mut data.chunks((*width).max(1)).map(|c| {
                    let mut t = String::new();
                    list(&mut t, &mut c.iter().map(|&x| canonical_number(x as f64)));
                    t
                }),
            ),
            Value::Quats(v) => list(
                s,
                &mut v.iter().map(|c| {
                    let mut t = String::new();
                    list(&mut t, &mut c.iter().map(|&x| canonical_number(x as f64)));
                    t
                }),
            ),
            Value::Matrices { size, data } => list(
                s,
                &mut data.chunks((size * size).max(1)).map(|c| {
                    let mut t = String::new();
                    list(&mut t, &mut c.iter().map(|&x| canonical_number(x)));
                    t
                }),
            ),
            Value::Tokens(v) | Value::Strings(v) | Value::Assets(v) | Value::Paths(v) => list(s, &mut v.iter().map(|x| quoted(x))),
            Value::Dictionary(entries) => {
                let mut sorted: Vec<&(String, Value)> = entries.iter().collect();
                sorted.sort_by(|a, b| a.0.cmp(&b.0));
                s.push('{');
                for (i, (k, v)) in sorted.into_iter().enumerate() {
                    if i > 0 {
                        s.push_str(", ");
                    }
                    write!(s, "{}: ", quoted(k)).unwrap();
                    v.write_canonical(s);
                }
                s.push('}');
            }
            Value::TokenList(op) | Value::StringList(op) | Value::PathList(op) => write_list_op(s, op, |x| quoted(x)),
            Value::IntList(op) => write_list_op(s, op, |x| x.to_string()),
            Value::References(op) | Value::Payloads(op) => write_list_op(s, op, |r| {
                format!("@{}@<{}> ({}, {})", r.asset, r.prim, canonical_number(r.offset.offset), canonical_number(r.offset.scale))
            }),
            Value::VariantSelection(v) => {
                let mut sorted = v.clone();
                sorted.sort();
                list(s, &mut sorted.iter().map(|(k, v)| format!("{}={}", quoted(k), quoted(v))));
            }
            Value::TimeSamples(samples) => {
                s.push('{');
                for (i, (t, v)) in samples.iter().enumerate() {
                    if i > 0 {
                        s.push_str(", ");
                    }
                    write!(s, "{}: ", canonical_number(*t)).unwrap();
                    v.write_canonical(s);
                }
                s.push('}');
            }
            Value::LayerOffsets(v) => {
                list(s, &mut v.iter().map(|o| format!("({}, {})", canonical_number(o.offset), canonical_number(o.scale))))
            }
            Value::Specifier(v) => write!(s, "{v:?}").unwrap(),
            Value::Unsupported(t) => write!(s, "unsupported {t}").unwrap(),
        }
    }
}

fn write_list_op<T>(s: &mut String, op: &ListOp<T>, item: impl Fn(&T) -> String) {
    let part = |name: &str, items: &[T]| format!("{name} [{}]", items.iter().map(&item).collect::<Vec<_>>().join(", "));
    let mut parts = Vec::new();
    if let Some(e) = &op.explicit {
        parts.push(part("explicit", e));
    }
    for (name, items) in
        [("added", &op.added), ("prepended", &op.prepended), ("appended", &op.appended), ("deleted", &op.deleted), ("ordered", &op.ordered)]
    {
        if !items.is_empty() {
            parts.push(part(name, items));
        }
    }
    write!(s, "listop({})", parts.join("; ")).unwrap();
}

pub fn canonical_number(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    format!("{v:.5e}")
}

fn quoted(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn list_ops_compose_like_sdf() {
        let op = ListOp { prepended: vec!["a"], appended: vec!["z"], deleted: vec!["b"], ..ListOp::default() };
        assert_eq!(op.apply(&["b", "c", "a"]), vec!["a", "c", "z"]);
        assert_eq!(ListOp::explicit(vec!["x"]).apply(&["y"]), vec!["x"]);
    }

    #[test]
    fn values_stay_small() {
        assert!(size_of::<Value>() <= 40, "{}", size_of::<Value>());
    }

    #[test]
    fn numbers_print_in_a_shared_form() {
        assert_eq!(canonical_number(1.0), "1.00000e0");
        assert_eq!(canonical_number(-0.00123456), "-1.23456e-3");
        assert_eq!(canonical_number(0.0), "0");
    }
}

use std::collections::HashMap;
use std::fmt::Write;

use super::Value;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpecKind {
    Unknown,
    Attribute,
    Connection,
    Expression,
    Mapper,
    MapperArg,
    Prim,
    PseudoRoot,
    Relationship,
    RelationshipTarget,
    Variant,
    VariantSet,
}

impl SpecKind {
    pub fn from_sdf(n: u32) -> SpecKind {
        use SpecKind::*;
        [
            Unknown,
            Attribute,
            Connection,
            Expression,
            Mapper,
            MapperArg,
            Prim,
            PseudoRoot,
            Relationship,
            RelationshipTarget,
            Variant,
            VariantSet,
        ]
        .get(n as usize)
        .copied()
        .unwrap_or(Unknown)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Spec {
    pub kind: SpecKind,
    pub fields: Vec<(String, Value)>,
}

impl Spec {
    pub fn new(kind: SpecKind) -> Self {
        Self { kind, fields: Vec::new() }
    }

    pub fn field(&self, name: &str) -> Option<&Value> {
        self.fields.iter().find(|(n, _)| n == name).map(|(_, v)| v)
    }

    pub fn set(&mut self, name: &str, value: Value) {
        match self.fields.iter_mut().find(|(n, _)| n == name) {
            Some(slot) => slot.1 = value,
            None => self.fields.push((name.to_string(), value)),
        }
    }

    pub fn names(&self, field: &str) -> &[String] {
        match self.field(field) {
            Some(Value::Tokens(v)) => v,
            _ => &[],
        }
    }
}

pub const CHILD_FIELDS: [&str; 6] =
    ["primChildren", "properties", "variantChildren", "variantSetChildren", "targetChildren", "connectionChildren"];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layer {
    pub specs: HashMap<String, Spec>,
}

impl Layer {
    pub fn spec(&self, path: &str) -> Option<&Spec> {
        self.specs.get(path)
    }

    pub fn root(&self) -> Option<&Spec> {
        self.specs.get("/")
    }

    pub fn metadata(&self, name: &str) -> Option<&Value> {
        self.root()?.field(name)
    }

    pub fn dump(&self) -> String {
        let mut paths: Vec<&String> = self.specs.keys().collect();
        paths.sort();
        let mut out = String::new();
        for path in paths {
            let spec = &self.specs[path];
            writeln!(out, "{path} {:?}", spec.kind).unwrap();
            let mut fields: Vec<&(String, Value)> = spec.fields.iter().filter(|(n, _)| !CHILD_FIELDS.contains(&n.as_str())).collect();
            fields.sort_by(|a, b| a.0.cmp(&b.0));
            for (name, value) in fields {
                writeln!(out, "  {name} = {}", value.canonical()).unwrap();
            }
        }
        out
    }
}

pub fn child(parent: &str, name: &str) -> String {
    match parent {
        "/" => format!("/{name}"),
        p if p.ends_with('}') => format!("{p}{name}"),
        p => format!("{p}/{name}"),
    }
}

pub fn variant(prim: &str, set: &str, selection: &str) -> String {
    format!("{prim}{{{set}={selection}}}")
}

pub fn property(prim: &str, name: &str) -> String {
    format!("{prim}.{name}")
}

use super::layer::{child, property, variant};
use super::{Layer, LayerOffset, ListOp, Reference, Spec, SpecKind, Specifier, Value};
use crate::{Error, Result};

const MAX_NESTING: usize = 256;

#[derive(Clone, Debug, PartialEq)]
enum Token {
    Ident(String),
    Str(String),
    Asset(String),
    Path(String),
    Num(String),
    Punct(char),
}

struct Lexer<'a> {
    src: &'a [u8],
    at: usize,
    line: usize,
}

impl<'a> Lexer<'a> {
    fn tokens(src: &'a str) -> Result<Vec<(Token, usize)>> {
        let mut lexer = Lexer { src: src.as_bytes(), at: 0, line: 1 };
        if src.starts_with("#usda") {
            lexer.skip_line();
        } else if !src.trim_start().is_empty() {
            return Err(Error::Usd("not a usda layer: missing the #usda header".into()));
        }
        let mut out = Vec::new();
        while let Some(t) = lexer.next()? {
            out.push((t, lexer.line));
        }
        Ok(out)
    }

    fn fail<T>(&self, what: &str) -> Result<T> {
        Err(Error::Usd(format!("usda line {}: {what}", self.line)))
    }

    fn peek(&self, k: usize) -> u8 {
        self.src.get(self.at + k).copied().unwrap_or(0)
    }

    fn skip_line(&mut self) {
        while self.at < self.src.len() && self.src[self.at] != b'\n' {
            self.at += 1;
        }
    }

    fn next(&mut self) -> Result<Option<Token>> {
        loop {
            match self.peek(0) {
                0 if self.at >= self.src.len() => return Ok(None),
                b'\n' => {
                    self.line += 1;
                    self.at += 1;
                }
                c if c.is_ascii_whitespace() => self.at += 1,
                b'#' => self.skip_line(),
                _ => break,
            }
        }
        let c = self.peek(0);
        let start = self.at;
        let token = match c {
            b'"' | b'\'' => Token::Str(self.string(c)?),
            b'@' => Token::Asset(self.asset()?),
            b'<' => {
                let end = self.find(b'>')?;
                let path = self.text(start + 1, end)?;
                self.at = end + 1;
                Token::Path(path)
            }
            b'-' | b'+' | b'.' | b'0'..=b'9' if self.number_follows() => Token::Num(self.number()?),
            c if c.is_ascii_alphabetic() || c == b'_' => {
                while matches!(self.peek(0), b'a'..=b'z' | b'A'..=b'Z' | b'0'..=b'9' | b'_' | b':' | b'.') {
                    self.at += 1;
                }
                let word = self.text(start, self.at)?;
                if matches!(word.as_str(), "inf" | "nan") { Token::Num(word) } else { Token::Ident(word) }
            }
            b'(' | b')' | b'[' | b']' | b'{' | b'}' | b'=' | b',' | b';' | b':' | b'&' => {
                self.at += 1;
                Token::Punct(c as char)
            }
            _ => return self.fail(&format!("unexpected character {:?}", c as char)),
        };
        Ok(Some(token))
    }

    fn text(&self, from: usize, to: usize) -> Result<String> {
        match std::str::from_utf8(&self.src[from..to]) {
            Ok(s) => Ok(s.to_string()),
            Err(_) => self.fail("invalid UTF-8"),
        }
    }

    fn find(&self, c: u8) -> Result<usize> {
        match self.src[self.at..].iter().position(|&b| b == c) {
            Some(i) => Ok(self.at + i),
            None => self.fail(&format!("missing {:?}", c as char)),
        }
    }

    fn number_follows(&self) -> bool {
        let digit_at = |k: usize| self.peek(k).is_ascii_digit();
        match self.peek(0) {
            b'-' | b'+' => digit_at(1) || (self.peek(1) == b'.' && digit_at(2)) || self.src[self.at + 1..].starts_with(b"inf"),
            b'.' => digit_at(1),
            _ => true,
        }
    }

    fn number(&mut self) -> Result<String> {
        let start = self.at;
        if matches!(self.peek(0), b'-' | b'+') {
            self.at += 1;
        }
        if self.src[self.at..].starts_with(b"inf") {
            self.at += 3;
            return self.text(start, self.at);
        }
        while matches!(self.peek(0), b'0'..=b'9' | b'.') {
            self.at += 1;
        }
        if matches!(self.peek(0), b'e' | b'E') {
            self.at += 1;
            if matches!(self.peek(0), b'-' | b'+') {
                self.at += 1;
            }
            while self.peek(0).is_ascii_digit() {
                self.at += 1;
            }
        }
        self.text(start, self.at)
    }

    fn string(&mut self, quote: u8) -> Result<String> {
        let triple = self.peek(1) == quote && self.peek(2) == quote;
        self.at += if triple { 3 } else { 1 };
        let mut out = Vec::new();
        loop {
            let c = self.peek(0);
            if self.at >= self.src.len() {
                return self.fail("unterminated string");
            }
            if c == quote && (!triple || (self.peek(1) == quote && self.peek(2) == quote)) {
                self.at += if triple { 3 } else { 1 };
                break;
            }
            if c == b'\n' {
                if !triple {
                    return self.fail("newline in string");
                }
                self.line += 1;
            }
            self.at += 1;
            if c != b'\\' {
                out.push(c);
                continue;
            }
            let e = self.peek(0);
            self.at += 1;
            match e {
                b'n' => out.push(b'\n'),
                b't' => out.push(b'\t'),
                b'r' => out.push(b'\r'),
                b'0' => out.push(0),
                b'x' => {
                    let hex = self.text(self.at, (self.at + 2).min(self.src.len()))?;
                    out.push(u8::from_str_radix(&hex, 16).or_else(|_| self.fail("bad \\x escape"))?);
                    self.at += 2;
                }
                other => out.push(other),
            }
        }
        String::from_utf8(out).or_else(|_| self.fail("invalid UTF-8 in string"))
    }

    fn asset(&mut self) -> Result<String> {
        if self.src[self.at..].starts_with(b"@@@") {
            self.at += 3;
            let start = self.at;
            while !self.src[self.at..].starts_with(b"@@@") || self.src[..self.at].ends_with(b"\\") {
                if self.at >= self.src.len() {
                    return self.fail("unterminated asset path");
                }
                self.at += 1;
            }
            let text = self.text(start, self.at)?.replace("\\@@@", "@@@");
            self.at += 3;
            return Ok(text);
        }
        self.at += 1;
        let end = self.find(b'@')?;
        let text = self.text(self.at, end)?;
        self.at = end + 1;
        Ok(text)
    }
}

#[derive(Clone, Debug)]
enum Raw {
    Num(String),
    Str(String),
    Asset(String),
    Path(String),
    Ident(String),
    List(Vec<Raw>),
    Tuple(Vec<Raw>),
    Dict(Vec<(String, String, Raw)>),
    Reference(Reference),
}

struct Parser {
    tokens: Vec<(Token, usize)>,
    at: usize,
    depth: usize,
    layer: Layer,
}

pub fn read_text(src: &str) -> Result<Layer> {
    let mut p = Parser { tokens: Lexer::tokens(src)?, at: 0, depth: 0, layer: Layer::default() };
    p.layer.specs.insert("/".into(), Spec::new(SpecKind::PseudoRoot));
    if p.eat('(') {
        let fields = p.metadata(Context::Layer)?;
        let root = p.layer.specs.get_mut("/").unwrap();
        for (k, v) in fields {
            root.set(&k, v);
        }
    }
    p.body("/", true)?;
    if p.at < p.tokens.len() {
        return p.fail("unexpected input");
    }
    Ok(p.layer)
}

#[derive(Clone, Copy, PartialEq)]
enum Context {
    Layer,
    Prim,
    Property,
    Variant,
}

impl Parser {
    fn fail<T>(&self, what: &str) -> Result<T> {
        let line = self.tokens.get(self.at).or(self.tokens.last()).map_or(0, |t| t.1);
        let near = self.tokens.get(self.at).map(|t| format!(" near {:?}", t.0)).unwrap_or_default();
        Err(Error::Usd(format!("usda line {line}: {what}{near}")))
    }

    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.at).map(|t| &t.0)
    }

    fn peek_at(&self, k: usize) -> Option<&Token> {
        self.tokens.get(self.at + k).map(|t| &t.0)
    }

    fn bump(&mut self) -> Result<Token> {
        match self.tokens.get(self.at) {
            Some(t) => {
                self.at += 1;
                Ok(t.0.clone())
            }
            None => self.fail("unexpected end of file"),
        }
    }

    fn is(&self, c: char) -> bool {
        self.peek() == Some(&Token::Punct(c))
    }

    fn is_word(&self, w: &str) -> bool {
        matches!(self.peek(), Some(Token::Ident(s)) if s == w)
    }

    fn eat(&mut self, c: char) -> bool {
        let found = self.is(c);
        if found {
            self.at += 1;
        }
        found
    }

    fn expect(&mut self, c: char) -> Result<()> {
        if self.eat(c) { Ok(()) } else { self.fail(&format!("expected {c:?}")) }
    }

    fn ident(&mut self) -> Result<String> {
        match self.bump()? {
            Token::Ident(s) => Ok(s),
            _ => {
                self.at -= 1;
                self.fail("expected a name")
            }
        }
    }

    fn string(&mut self) -> Result<String> {
        match self.bump()? {
            Token::Str(s) => Ok(s),
            _ => {
                self.at -= 1;
                self.fail("expected a string")
            }
        }
    }

    fn spec_mut(&mut self, path: &str) -> &mut Spec {
        self.layer.specs.get_mut(path).expect("spec created before use")
    }

    fn push_new_name(&mut self, owner: &str, field: &str, name: &str) {
        let spec = self.spec_mut(owner);
        match spec.fields.iter_mut().find(|(n, _)| n == field) {
            Some((_, Value::Tokens(names))) => names.push(name.to_string()),
            _ => spec.fields.push((field.into(), Value::Tokens(vec![name.into()]))),
        }
    }

    fn nested<T>(&mut self, parse: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        if self.depth >= MAX_NESTING {
            return self.fail("nested too deeply");
        }
        self.depth += 1;
        let parsed = parse(self);
        self.depth -= 1;
        parsed
    }

    fn body(&mut self, owner: &str, top: bool) -> Result<()> {
        loop {
            match self.peek() {
                None if top => return Ok(()),
                Some(Token::Punct('}')) if !top => return Ok(()),
                None => return self.fail("missing '}'"),
                Some(Token::Ident(w)) if matches!(w.as_str(), "def" | "over" | "class") => self.prim(owner)?,
                Some(Token::Ident(w))
                    if w == "reorder"
                        && matches!(self.peek_at(1), Some(Token::Ident(n)) if n == "nameChildren" || n == "rootPrims" || n == "properties") =>
                {
                    self.at += 1;
                    let what = self.ident()?;
                    self.expect('=')?;
                    let names = self.raw()?;
                    let field = if what == "properties" { "propertyOrder" } else { "primOrder" };
                    let value = Value::Tokens(strings(&names));
                    self.spec_mut(owner).set(field, value);
                }
                Some(Token::Ident(w)) if w == "variantSet" && !top => self.variant_set(owner)?,
                Some(Token::Punct(';')) => self.at += 1,
                _ if !top => self.property(owner)?,
                _ => return self.fail("expected a prim"),
            }
        }
    }

    fn prim(&mut self, parent: &str) -> Result<()> {
        let specifier = match self.ident()?.as_str() {
            "def" => Specifier::Def,
            "over" => Specifier::Over,
            _ => Specifier::Class,
        };
        let type_name = match self.peek() {
            Some(Token::Ident(_)) => Some(self.ident()?),
            _ => None,
        };
        let name = self.string()?;
        let path = child(parent, &name);
        let mut spec = Spec::new(SpecKind::Prim);
        spec.set("specifier", Value::Specifier(specifier));
        if let Some(t) = type_name {
            spec.set("typeName", Value::Token(t));
        }
        if self.eat('(') {
            for (k, v) in self.metadata(Context::Prim)? {
                spec.set(&k, v);
            }
        }
        if self.layer.specs.insert(path.clone(), spec).is_none() {
            self.push_new_name(parent, "primChildren", &name);
        }
        self.expect('{')?;
        self.nested(|p| p.body(&path, false))?;
        self.expect('}')
    }

    fn variant_set(&mut self, prim: &str) -> Result<()> {
        self.at += 1;
        let set = self.string()?;
        self.expect('=')?;
        self.expect('{')?;
        let set_path = variant(prim, &set, "");
        if !self.layer.specs.contains_key(&set_path) {
            self.layer.specs.insert(set_path.clone(), Spec::new(SpecKind::VariantSet));
            self.push_new_name(prim, "variantSetChildren", &set);
        }
        while !self.eat('}') {
            let selection = self.string()?;
            let path = variant(prim, &set, &selection);
            let mut spec = Spec::new(SpecKind::Variant);
            if self.eat('(') {
                for (k, v) in self.metadata(Context::Variant)? {
                    spec.set(&k, v);
                }
            }
            if self.layer.specs.insert(path.clone(), spec).is_none() {
                self.push_new_name(&set_path, "variantChildren", &selection);
            }
            self.expect('{')?;
            self.nested(|p| p.body(&path, false))?;
            self.expect('}')?;
        }
        Ok(())
    }

    fn list_op_word(&mut self) -> Option<&'static str> {
        let word = match self.peek() {
            Some(Token::Ident(w)) => match w.as_str() {
                "prepend" => "prepend",
                "append" => "append",
                "delete" => "delete",
                "add" => "add",
                "reorder" => "reorder",
                _ => return None,
            },
            _ => return None,
        };
        self.at += 1;
        Some(word)
    }

    fn property(&mut self, prim: &str) -> Result<()> {
        let op = self.list_op_word();
        let custom = self.is_word("custom");
        if custom {
            self.at += 1;
        }
        let variability = match self.peek() {
            Some(Token::Ident(w)) if w == "uniform" || w == "config" || w == "varying" => {
                let w = w.clone();
                self.at += 1;
                Some(w)
            }
            _ => None,
        };
        if self.is_word("rel") {
            self.at += 1;
            return self.relationship(prim, op, custom);
        }
        let mut type_name = self.ident()?;
        if self.is('[') && self.peek_at(1) == Some(&Token::Punct(']')) {
            self.at += 2;
            type_name.push_str("[]");
        }
        let full = self.ident()?;
        let (name, suffix) = match full.rsplit_once('.') {
            Some((n, s)) if matches!(s, "connect" | "timeSamples" | "spline" | "default") => (n.to_string(), Some(s.to_string())),
            _ => (full, None),
        };
        let path = property(prim, &name);
        if !self.layer.specs.contains_key(&path) {
            let mut spec = Spec::new(SpecKind::Attribute);
            spec.set("custom", Value::Bool(custom));
            spec.set("typeName", Value::Token(type_name.clone()));
            spec.set("variability", Value::Token(if variability.as_deref() == Some("uniform") { "uniform" } else { "varying" }.into()));
            self.layer.specs.insert(path.clone(), spec);
            self.push_new_name(prim, "properties", &name);
        }
        match suffix.as_deref() {
            Some("connect") => {
                self.expect('=')?;
                let targets = self.path_targets()?;
                self.merge_list(&path, "connectionPaths", op, targets);
            }
            Some("timeSamples") => {
                self.expect('=')?;
                let samples = self.time_samples(&type_name)?;
                self.spec_mut(&path).set("timeSamples", Value::TimeSamples(std::sync::Arc::new(samples)));
            }
            Some("spline") => {
                self.expect('=')?;
                self.skip_balanced()?;
                self.spec_mut(&path).set("spline", Value::Unsupported("spline".into()));
            }
            _ => {
                if self.eat('=') {
                    let raw = self.raw()?;
                    let value = typed(&type_name, &raw).or_else(|e| self.fail(&e))?;
                    self.spec_mut(&path).set("default", value);
                }
            }
        }
        if self.eat('(') {
            for (k, v) in self.metadata(Context::Property)? {
                self.spec_mut(&path).set(&k, v);
            }
        }
        Ok(())
    }

    fn relationship(&mut self, prim: &str, op: Option<&str>, custom: bool) -> Result<()> {
        let full = self.ident()?;
        let name = full.strip_suffix(".default").unwrap_or(&full).to_string();
        let path = property(prim, &name);
        if !self.layer.specs.contains_key(&path) {
            let mut spec = Spec::new(SpecKind::Relationship);
            spec.set("custom", Value::Bool(custom));
            spec.set("variability", Value::Token("uniform".into()));
            self.layer.specs.insert(path.clone(), spec);
            self.push_new_name(prim, "properties", &name);
        }
        if self.eat('=') {
            let targets = self.path_targets()?;
            self.merge_list(&path, "targetPaths", op, targets);
        }
        if self.eat('(') {
            for (k, v) in self.metadata(Context::Property)? {
                self.spec_mut(&path).set(&k, v);
            }
        }
        Ok(())
    }

    fn path_targets(&mut self) -> Result<Vec<String>> {
        match self.raw()? {
            Raw::Ident(w) if w == "None" => Ok(Vec::new()),
            Raw::Path(p) => Ok(vec![p]),
            Raw::List(items) => items
                .into_iter()
                .map(|i| match i {
                    Raw::Path(p) => Ok(p),
                    _ => self.fail("expected a path"),
                })
                .collect(),
            _ => self.fail("expected a path or a list of paths"),
        }
    }

    fn merge_list(&mut self, path: &str, field: &str, op: Option<&str>, items: Vec<String>) {
        let spec = self.spec_mut(path);
        let mut list = match spec.field(field) {
            Some(Value::PathList(l)) => (**l).clone(),
            _ => ListOp::default(),
        };
        apply_op(&mut list, op, items);
        spec.set(field, Value::PathList(Box::new(list)));
    }

    fn time_samples(&mut self, type_name: &str) -> Result<Vec<(f64, Value)>> {
        self.expect('{')?;
        let mut samples = Vec::new();
        while !self.eat('}') {
            let time = match self.bump()? {
                Token::Num(n) => parse_f64(&n).or_else(|e| self.fail(&e))?,
                _ => return self.fail("expected a time"),
            };
            if !time.is_finite() {
                self.at -= 1;
                return self.fail("time samples need finite times");
            }
            self.expect(':')?;
            let raw = self.raw()?;
            let value = typed(type_name, &raw).or_else(|e| self.fail(&e))?;
            samples.push((time, value));
            self.eat(',');
        }
        samples.sort_by(|a, b| a.0.total_cmp(&b.0));
        samples.dedup_by(|b, a| {
            let same = a.0 == b.0;
            if same {
                a.1 = b.1.clone();
            }
            same
        });
        Ok(samples)
    }

    fn skip_balanced(&mut self) -> Result<()> {
        let mut depth = 0i32;
        loop {
            match self.bump()? {
                Token::Punct('{' | '(' | '[') => depth += 1,
                Token::Punct('}' | ')' | ']') => depth -= 1,
                _ => {}
            }
            if depth <= 0 {
                return Ok(());
            }
        }
    }

    fn raw(&mut self) -> Result<Raw> {
        self.nested(Self::raw_value)
    }

    fn raw_value(&mut self) -> Result<Raw> {
        Ok(match self.bump()? {
            Token::Num(n) => Raw::Num(n),
            Token::Str(s) => Raw::Str(s),
            Token::Path(p) => Raw::Path(p),
            Token::Ident(w) => Raw::Ident(w),
            Token::Asset(a) => match self.peek() {
                Some(Token::Path(_)) => {
                    let Token::Path(p) = self.bump()? else { unreachable!() };
                    Raw::Reference(Reference { asset: a, prim: p, offset: LayerOffset::default() })
                }
                _ => Raw::Asset(a),
            },
            Token::Punct('[') => {
                let mut items = Vec::new();
                while !self.eat(']') {
                    items.push(self.raw()?);
                    if !self.eat(',') && !self.is(']') {
                        return self.fail("expected ',' or ']'");
                    }
                }
                Raw::List(items)
            }
            Token::Punct('(') => {
                let mut items = Vec::new();
                while !self.eat(')') {
                    items.push(self.raw()?);
                    if !self.eat(',') && !self.is(')') {
                        return self.fail("expected ',' or ')'");
                    }
                }
                Raw::Tuple(items)
            }
            Token::Punct('{') => Raw::Dict(self.dictionary()?),
            _ => {
                self.at -= 1;
                return self.fail("expected a value");
            }
        })
    }

    fn dictionary(&mut self) -> Result<Vec<(String, String, Raw)>> {
        let mut entries = Vec::new();
        while !self.eat('}') {
            if self.eat(';') || self.eat(',') {
                continue;
            }
            let mut type_name = self.ident()?;
            if self.is('[') && self.peek_at(1) == Some(&Token::Punct(']')) {
                self.at += 2;
                type_name.push_str("[]");
            }
            let key = match self.bump()? {
                Token::Ident(k) | Token::Str(k) => k,
                _ => return self.fail("expected a dictionary key"),
            };
            self.expect('=')?;
            let value = self.raw()?;
            entries.push((type_name, key, value));
        }
        Ok(entries)
    }

    fn reference_items(&mut self) -> Result<Vec<Reference>> {
        let mut items = Vec::new();
        let list = self.eat('[');
        loop {
            if list && self.eat(']') {
                break;
            }
            let reference = match self.bump()? {
                Token::Asset(asset) => {
                    let prim = match self.peek() {
                        Some(Token::Path(_)) => match self.bump()? {
                            Token::Path(p) => p,
                            _ => unreachable!(),
                        },
                        _ => String::new(),
                    };
                    Reference { asset, prim, offset: LayerOffset::default() }
                }
                Token::Path(prim) => Reference { asset: String::new(), prim, offset: LayerOffset::default() },
                Token::Ident(w) if w == "None" && !list => return Ok(items),
                _ => return self.fail("expected a reference"),
            };
            let mut reference = reference;
            if self.eat('(') {
                reference.offset = self.offset_block()?;
            }
            items.push(reference);
            if !list {
                break;
            }
            if !self.eat(',') && !self.is(']') {
                return self.fail("expected ',' or ']'");
            }
        }
        Ok(items)
    }

    fn offset_block(&mut self) -> Result<LayerOffset> {
        let mut offset = LayerOffset::default();
        while !self.eat(')') {
            if self.eat(';') || self.eat(',') {
                continue;
            }
            let key = self.ident()?;
            self.expect('=')?;
            let raw = self.raw()?;
            match (key.as_str(), &raw) {
                ("offset", Raw::Num(n)) => offset.offset = parse_f64(n).or_else(|e| self.fail(&e))?,
                ("scale", Raw::Num(n)) => offset.scale = parse_f64(n).or_else(|e| self.fail(&e))?,
                _ => {}
            }
        }
        Ok(offset)
    }

    fn metadata(&mut self, context: Context) -> Result<Vec<(String, Value)>> {
        let mut fields: Vec<(String, Value)> = Vec::new();
        let set = |fields: &mut Vec<(String, Value)>, k: &str, v: Value| match fields.iter_mut().find(|(n, _)| n == k) {
            Some(slot) => slot.1 = v,
            None => fields.push((k.to_string(), v)),
        };
        while !self.eat(')') {
            if self.eat(';') {
                continue;
            }
            if let Some(Token::Str(_)) = self.peek() {
                let doc = self.string()?;
                let key = if context == Context::Layer { "comment" } else { "documentation" };
                set(&mut fields, key, Value::String(doc));
                continue;
            }
            let op = self.list_op_word();
            let key = self.ident()?;
            self.expect('=')?;
            let value = match key.as_str() {
                "references" | "payload" => {
                    let items = self.reference_items()?;
                    let mut list = match fields.iter().find(|(n, _)| n == &key).map(|f| &f.1) {
                        Some(Value::References(l) | Value::Payloads(l)) => (**l).clone(),
                        _ => ListOp::default(),
                    };
                    apply_op(&mut list, op, items);
                    if key == "references" { Value::References(Box::new(list)) } else { Value::Payloads(Box::new(list)) }
                }
                "subLayers" => {
                    let items = self.reference_items()?;
                    let offsets = items.iter().map(|r| r.offset).collect();
                    set(&mut fields, "subLayerOffsets", Value::LayerOffsets(offsets));
                    Value::Strings(items.into_iter().map(|r| r.asset).collect())
                }
                _ => {
                    let raw = self.raw()?;
                    let value = self.metadata_value(&key, op, &raw, &fields)?;
                    if self.eat('(') {
                        self.skip_balanced_from_open()?;
                    }
                    value
                }
            };
            let key = match key.as_str() {
                "inherits" => "inheritPaths",
                "specializes" => "specializes",
                "variants" => "variantSelection",
                "variantSets" => "variantSetNames",
                "doc" => "documentation",
                k => k,
            }
            .to_string();
            set(&mut fields, &key, value);
        }
        Ok(fields)
    }

    fn skip_balanced_from_open(&mut self) -> Result<()> {
        let mut depth = 1;
        while depth > 0 {
            match self.bump()? {
                Token::Punct('(') => depth += 1,
                Token::Punct(')') => depth -= 1,
                _ => {}
            }
        }
        Ok(())
    }

    fn metadata_value(&self, key: &str, op: Option<&str>, raw: &Raw, fields: &[(String, Value)]) -> Result<Value> {
        let existing = |name: &str| fields.iter().find(|(n, _)| n == name).map(|f| f.1.clone());
        let fail = |e: String| self.fail::<Value>(&e);
        Ok(match key {
            "inherits" | "specializes" => {
                let mut list = match existing(if key == "inherits" { "inheritPaths" } else { "specializes" }) {
                    Some(Value::PathList(l)) => *l,
                    _ => ListOp::default(),
                };
                let items = match raw {
                    Raw::Ident(w) if w == "None" => Vec::new(),
                    Raw::Path(p) => vec![p.clone()],
                    Raw::List(items) => items.iter().filter_map(|i| if let Raw::Path(p) = i { Some(p.clone()) } else { None }).collect(),
                    _ => return fail(format!("{key} needs paths")),
                };
                apply_op(&mut list, op, items);
                Value::PathList(Box::new(list))
            }
            "apiSchemas" => {
                let mut list = match existing("apiSchemas") {
                    Some(Value::TokenList(l)) => *l,
                    _ => ListOp::default(),
                };
                apply_op(&mut list, op, strings(raw));
                Value::TokenList(Box::new(list))
            }
            "variantSets" => {
                let mut list = match existing("variantSetNames") {
                    Some(Value::StringList(l)) => *l,
                    _ => ListOp::default(),
                };
                apply_op(&mut list, op, strings(raw));
                Value::StringList(Box::new(list))
            }
            "variants" => match raw {
                Raw::Dict(entries) => Value::VariantSelection(
                    entries
                        .iter()
                        .map(|(_, k, v)| {
                            (
                                k.clone(),
                                match v {
                                    Raw::Str(s) => s.clone(),
                                    _ => String::new(),
                                },
                            )
                        })
                        .collect(),
                ),
                _ => return fail("variants needs a dictionary".into()),
            },
            "customData" | "assetInfo" | "clips" | "customLayerData" | "expressionVariables" => match raw {
                Raw::Dict(entries) => dictionary(entries).or_else(fail)?,
                _ => return fail(format!("{key} needs a dictionary")),
            },
            "kind"
            | "upAxis"
            | "defaultPrim"
            | "interpolation"
            | "permission"
            | "colorSpace"
            | "renderSettingsPrimPath"
            | "colorManagementSystem" => Value::Token(strings(raw).into_iter().next().unwrap_or_default()),
            "active" | "instanceable" | "hidden" => {
                Value::Bool(matches!(raw, Raw::Ident(w) if w == "true") || matches!(raw, Raw::Num(n) if n != "0"))
            }
            "elementSize" | "framePrecision" => match raw {
                Raw::Num(n) => Value::Int(n.parse().map_err(|_| Error::Usd(format!("{key} needs an integer")))?),
                _ => return fail(format!("{key} needs an integer")),
            },
            "metersPerUnit" | "timeCodesPerSecond" | "framesPerSecond" | "startTimeCode" | "endTimeCode" | "startFrame" | "endFrame"
            | "kilogramsPerUnit" => match raw {
                Raw::Num(n) => Value::Float(parse_f64(n).map_err(Error::Usd)?),
                _ => return fail(format!("{key} needs a number")),
            },
            "documentation" | "doc" | "comment" | "displayName" | "displayGroup" | "prefix" | "suffix" => match raw {
                Raw::Str(s) => Value::String(s.clone()),
                _ => return fail(format!("{key} needs a string")),
            },
            _ => untyped(raw),
        })
    }
}

fn apply_op<T>(list: &mut ListOp<T>, op: Option<&str>, items: Vec<T>) {
    match op {
        None => *list = ListOp { explicit: Some(items), ..ListOp::default() },
        Some("prepend") => list.prepended = items,
        Some("append") => list.appended = items,
        Some("delete") => list.deleted = items,
        Some("add") => list.added = items,
        _ => list.ordered = items,
    }
}

fn strings(raw: &Raw) -> Vec<String> {
    match raw {
        Raw::Str(s) | Raw::Ident(s) => vec![s.clone()],
        Raw::List(items) => items.iter().flat_map(strings).collect(),
        _ => Vec::new(),
    }
}

fn parse_f64(n: &str) -> std::result::Result<f64, String> {
    match n {
        "inf" | "+inf" => Ok(f64::INFINITY),
        "-inf" => Ok(f64::NEG_INFINITY),
        "nan" => Ok(f64::NAN),
        _ => n.parse().map_err(|_| format!("bad number {n:?}")),
    }
}

fn untyped(raw: &Raw) -> Value {
    match raw {
        Raw::Num(n) => match n.parse::<i64>() {
            Ok(i) => Value::Int(i),
            Err(_) => parse_f64(n).map_or(Value::Unsupported(n.clone()), Value::Float),
        },
        Raw::Str(s) => Value::String(s.clone()),
        Raw::Asset(a) => Value::Asset(a.clone()),
        Raw::Path(p) => Value::Paths(vec![p.clone()]),
        Raw::Ident(w) if w == "true" => Value::Bool(true),
        Raw::Ident(w) if w == "false" => Value::Bool(false),
        Raw::Ident(w) if w == "None" => Value::Blocked,
        Raw::Ident(w) => Value::Token(w.clone()),
        Raw::Dict(entries) => dictionary(entries).unwrap_or(Value::Unsupported("dictionary".into())),
        Raw::List(items) if items.iter().all(|i| matches!(i, Raw::Str(_))) => Value::Strings(strings(raw)),
        Raw::List(_) | Raw::Tuple(_) => Value::Unsupported("list".into()),
        Raw::Reference(r) => Value::References(Box::new(ListOp::explicit(vec![r.clone()]))),
    }
}

fn dictionary(entries: &[(String, String, Raw)]) -> std::result::Result<Value, String> {
    entries
        .iter()
        .map(|(type_name, key, raw)| {
            let value = match (type_name.as_str(), raw) {
                ("dictionary", Raw::Dict(inner)) => dictionary(inner)?,
                _ => typed(type_name, raw)?,
            };
            Ok((key.clone(), value))
        })
        .collect::<std::result::Result<Vec<_>, String>>()
        .map(Value::Dictionary)
}

#[derive(Clone, Copy, PartialEq)]
enum Element {
    Bool,
    Int,
    Float,
    Double,
    Token,
    String,
    Asset,
    Vector(usize),
    Quat,
    Matrix(usize),
    Path,
    Opaque,
}

fn element(scalar: &str) -> Element {
    let digits: String = scalar.chars().filter(|c| c.is_ascii_digit()).collect();
    let width = digits.parse::<usize>().ok().filter(|w| (2..=4).contains(w));
    let vector = width.map_or(Element::Opaque, Element::Vector);
    match scalar {
        "bool" => Element::Bool,
        "uchar" | "int" | "uint" | "int64" | "uint64" => Element::Int,
        "half" | "float" | "timecode" => Element::Float,
        "double" => Element::Double,
        "token" => Element::Token,
        "string" => Element::String,
        "asset" => Element::Asset,
        "quath" | "quatf" | "quatd" => Element::Quat,
        "matrix2d" | "matrix3d" | "matrix4d" | "frame4d" => Element::Matrix(width.unwrap_or(4)),
        "path" => Element::Path,
        s if s.starts_with("int") || s.starts_with("half") || s.starts_with("float") || s.starts_with("double") => vector,
        s if ["point3", "normal3", "vector3", "color3", "color4", "texCoord2", "texCoord3"].iter().any(|p| s.starts_with(p)) => vector,
        _ => Element::Opaque,
    }
}

fn typed(type_name: &str, raw: &Raw) -> std::result::Result<Value, String> {
    if matches!(raw, Raw::Ident(w) if w == "None") {
        return Ok(Value::Blocked);
    }
    let (scalar, array) = match type_name.strip_suffix("[]") {
        Some(s) => (s, true),
        None => (type_name, false),
    };
    let value = typed_full(scalar, array, type_name, raw)?;
    let half = scalar.starts_with("half")
        || (scalar.ends_with('h') && scalar.chars().rev().nth(1).is_some_and(|c| c.is_ascii_digit()))
        || scalar == "quath";
    Ok(if half { to_half(value) } else { value })
}

fn half_round(v: f64) -> f64 {
    let x = v as f32;
    if !x.is_finite() || x == 0.0 {
        return x as f64;
    }
    let exponent = x.abs().log2().floor().clamp(-14.0, 15.0);
    let step = 2f32.powf(exponent - 10.0);
    let rounded = (x / step).round_ties_even() * step;
    (if rounded.abs() > 65504.0 { f32::INFINITY.copysign(x) } else { rounded }) as f64
}

fn to_half(value: Value) -> Value {
    match value {
        Value::Float(v) => Value::Float(half_round(v)),
        Value::Vector(v) => Value::Vector(v.into_iter().map(half_round).collect()),
        Value::Quat(q) => Value::Quat(q.map(half_round)),
        Value::Floats(v) => Value::Floats(v.into_iter().map(|x| half_round(x as f64) as f32).collect()),
        Value::Vectors { width, data } => Value::Vectors { width, data: data.into_iter().map(|x| half_round(x as f64) as f32).collect() },
        Value::Quats(q) => Value::Quats(q.into_iter().map(|q| q.map(|x| half_round(x as f64) as f32)).collect()),
        other => other,
    }
}

fn typed_full(scalar: &str, array: bool, type_name: &str, raw: &Raw) -> std::result::Result<Value, String> {
    let kind = element(scalar);
    if kind == Element::Opaque {
        return Ok(Value::Unsupported(type_name.to_string()));
    }
    if !array {
        return scalar_value(kind, raw);
    }
    let Raw::List(items) = raw else { return Err(format!("{type_name} needs a list")) };
    let numbers = |item: &Raw| flat_numbers(item);
    Ok(match kind {
        Element::Bool => Value::Bools(
            items.iter().map(|i| scalar_value(kind, i).map(|v| v.as_bool().unwrap_or(false))).collect::<std::result::Result<_, _>>()?,
        ),
        Element::Int => Value::Ints(items.iter().map(int).collect::<std::result::Result<_, _>>()?),
        Element::Float => Value::Floats(items.iter().map(|i| number(i).map(|v| v as f32)).collect::<std::result::Result<_, _>>()?),
        Element::Double => Value::Floats64(items.iter().map(number).collect::<std::result::Result<_, _>>()?),
        Element::Token => Value::Tokens(items.iter().flat_map(strings).collect()),
        Element::String => Value::Strings(items.iter().flat_map(strings).collect()),
        Element::Asset => Value::Assets(items.iter().filter_map(|i| if let Raw::Asset(a) = i { Some(a.clone()) } else { None }).collect()),
        Element::Path => Value::Paths(items.iter().filter_map(|i| if let Raw::Path(p) = i { Some(p.clone()) } else { None }).collect()),
        Element::Vector(width) => {
            let mut data = Vec::with_capacity(items.len() * width);
            for item in items {
                let n = numbers(item)?;
                if n.len() != width {
                    return Err(format!("{type_name} needs {width} components"));
                }
                data.extend(n.iter().map(|&v| v as f32));
            }
            Value::Vectors { width, data }
        }
        Element::Quat => Value::Quats(
            items
                .iter()
                .map(|i| {
                    let n = numbers(i)?;
                    match n[..] {
                        [w, x, y, z] => Ok([x as f32, y as f32, z as f32, w as f32]),
                        _ => Err(format!("{type_name} needs 4 components")),
                    }
                })
                .collect::<std::result::Result<_, String>>()?,
        ),
        Element::Matrix(size) => {
            let mut data = Vec::new();
            for item in items {
                let n = numbers(item)?;
                if n.len() != size * size {
                    return Err(format!("{type_name} needs {size}x{size} values"));
                }
                data.extend(n);
            }
            Value::Matrices { size, data }
        }
        Element::Opaque => unreachable!(),
    })
}

fn scalar_value(kind: Element, raw: &Raw) -> std::result::Result<Value, String> {
    Ok(match kind {
        Element::Bool => match raw {
            Raw::Ident(w) if w == "true" => Value::Bool(true),
            Raw::Ident(w) if w == "false" => Value::Bool(false),
            Raw::Num(_) => Value::Bool(number(raw)? != 0.0),
            _ => return Err("expected a bool".into()),
        },
        Element::Int => Value::Int(int(raw)?),
        Element::Float | Element::Double => Value::Float(number(raw)?),
        Element::Token => Value::Token(strings(raw).into_iter().next().ok_or("expected a token")?),
        Element::String => match raw {
            Raw::Str(s) => Value::String(s.clone()),
            _ => return Err("expected a string".into()),
        },
        Element::Asset => match raw {
            Raw::Asset(a) => Value::Asset(a.clone()),
            _ => return Err("expected an asset path".into()),
        },
        Element::Path => match raw {
            Raw::Path(p) => Value::Paths(vec![p.clone()]),
            _ => return Err("expected a path".into()),
        },
        Element::Vector(width) => {
            let n = flat_numbers(raw)?;
            if n.len() != width {
                return Err(format!("expected {width} components"));
            }
            Value::Vector(n)
        }
        Element::Quat => match flat_numbers(raw)?[..] {
            [w, x, y, z] => Value::Quat([x, y, z, w]),
            _ => return Err("expected 4 quaternion components".into()),
        },
        Element::Matrix(size) => {
            let n = flat_numbers(raw)?;
            if n.len() != size * size {
                return Err(format!("expected a {size}x{size} matrix"));
            }
            Value::Matrix(n)
        }
        Element::Opaque => Value::Unsupported("opaque".into()),
    })
}

fn number(raw: &Raw) -> std::result::Result<f64, String> {
    match raw {
        Raw::Num(n) => parse_f64(n),
        _ => Err("expected a number".into()),
    }
}

fn int(raw: &Raw) -> std::result::Result<i64, String> {
    match raw {
        Raw::Num(n) => n.parse::<i64>().or_else(|_| parse_f64(n).map(|v| v as i64)),
        _ => Err("expected an integer".into()),
    }
}

fn flat_numbers(raw: &Raw) -> std::result::Result<Vec<f64>, String> {
    match raw {
        Raw::Num(_) => Ok(vec![number(raw)?]),
        Raw::Tuple(items) | Raw::List(items) => {
            let mut out = Vec::new();
            for i in items {
                out.extend(flat_numbers(i)?);
            }
            Ok(out)
        }
        _ => Err("expected numbers".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"#usda 1.0
(
    defaultPrim = "root"
    upAxis = "Z"
    metersPerUnit = 0.01
    timeCodesPerSecond = 24
)

def Xform "root" (
    kind = "component"
)
{
    double3 xformOp:translate.timeSamples = {
        0: (0, 0, 0),
        10: (1, 2, 3),
    }
    quatf xformOp:orient = (1, 0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]

    def Mesh "mesh" (
        prepend apiSchemas = ["MaterialBindingAPI"]
        prepend references = @other.usda@</thing> (offset = 2; scale = 0.5)
    )
    {
        int[] faceVertexCounts = [3]
        int[] faceVertexIndices = [0, 1, 2]
        point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
        texCoord2f[] primvars:st = [(0, 0), (1, 0), (0, 1)] (
            interpolation = "faceVarying"
        )
        rel material:binding = </root/Mat>
    }

    def Shader "s"
    {
        token outputs:surface
        color3f inputs:diffuseColor.connect = </root/t.outputs:rgb>
    }

    variantSet "look" = {
        "red" {
            def Sphere "ball" {
                double radius = 2
            }
        }
    }
}
"#;

    #[test]
    fn parses_prims_properties_and_metadata() {
        let layer = read_text(SAMPLE).unwrap();
        assert_eq!(layer.metadata("upAxis"), Some(&Value::Token("Z".into())));
        assert_eq!(layer.metadata("timeCodesPerSecond"), Some(&Value::Float(24.0)));
        let translate = layer.spec("/root.xformOp:translate").unwrap();
        let Some(Value::TimeSamples(s)) = translate.field("timeSamples") else { panic!() };
        assert_eq!(s[1], (10.0, Value::Vector(vec![1.0, 2.0, 3.0])));
        assert_eq!(layer.spec("/root.xformOp:orient").unwrap().field("default"), Some(&Value::Quat([0.0, 0.0, 0.0, 1.0])));
        let mesh = layer.spec("/root/mesh").unwrap();
        let Some(Value::References(r)) = mesh.field("references") else { panic!() };
        assert_eq!(r.prepended[0].offset, LayerOffset { offset: 2.0, scale: 0.5 });
        assert_eq!(layer.spec("/root/mesh.primvars:st").unwrap().field("interpolation"), Some(&Value::Token("faceVarying".into())));
        let Some(Value::PathList(targets)) = layer.spec("/root/mesh.material:binding").unwrap().field("targetPaths") else { panic!() };
        assert_eq!(targets.items(), vec!["/root/Mat".to_string()]);
        assert!(layer.spec("/root/s.inputs:diffuseColor").unwrap().field("connectionPaths").is_some());
        assert_eq!(layer.spec("/root{look=red}ball.radius").unwrap().field("default"), Some(&Value::Float(2.0)));
        assert_eq!(layer.spec("/root").unwrap().names("primChildren"), ["mesh", "s"]);
    }

    #[test]
    fn rejects_broken_input_without_panicking() {
        for end in 0..SAMPLE.len() {
            if SAMPLE.is_char_boundary(end) {
                let _ = read_text(&SAMPLE[..end]);
            }
        }
        assert!(read_text("#usda 1.0\ndef Xform \"a\" {").is_err());
    }

    #[test]
    fn deep_nesting_is_an_error() {
        let nested_value = format!("#usda 1.0\n(\n    x = {}\n)\n", "[".repeat(100_000));
        let nested_dictionary = format!("#usda 1.0\n(\n    customLayerData = {}\n)\n", "{ dictionary d = ".repeat(100_000));
        let nested_prims = format!("#usda 1.0\n{}", "def \"a\" {\n".repeat(100_000));
        for text in [nested_value, nested_dictionary, nested_prims] {
            let error = read_text(&text).unwrap_err().to_string();
            assert!(error.contains("nested too deeply"), "{error}");
        }
        let fits = format!("#usda 1.0\n{}{}", "def \"a\" {\n".repeat(200), "}\n".repeat(200));
        assert!(read_text(&fits).unwrap().spec(&"/a".repeat(200)).is_some());
    }

    #[test]
    fn type_names_cannot_size_values() {
        let layer = read_text(
            "#usda 1.0\ndef \"a\" {\n    float18446744073709551615[] huge = [0]\n    float0 none = 0\n    float3 three = (1, 2, 3)\n}\n",
        )
        .unwrap();
        assert_eq!(layer.spec("/a.three").unwrap().field("default"), Some(&Value::Vector(vec![1.0, 2.0, 3.0])));
        assert!(!layer.dump().is_empty());
    }

    #[test]
    fn time_samples_need_finite_times() {
        for time in ["nan", "inf", "-inf"] {
            let text = format!("#usda 1.0\ndef \"a\" {{\n    double x.timeSamples = {{ 0: 1, {time} : 2 }}\n}}\n");
            let error = read_text(&text).unwrap_err().to_string();
            assert!(error.contains("finite times"), "{time}: {error}");
        }
    }
}

use std::cell::Cell;
use std::collections::HashMap;

use super::layer::child;
use super::lz4;
use super::{Layer, LayerOffset, ListOp, Reference, Spec, SpecKind, Specifier, Value};
use crate::{Error, Result};

const BOOTSTRAP_SIZE: usize = 88;
const OLDEST_VERSION: Version = (0, 4, 0);
const NEWEST_VERSION: Version = (0, 16, 0);
const MIN_COMPRESSED_ARRAY: usize = 16;
const MAX_NESTING: u32 = 64;
const DECODE_BUDGET_PER_FILE_BYTE: u64 = 64;
const MIN_DECODE_BUDGET: u64 = 512 << 20;
const VALUE_COST: usize = size_of::<Value>();
const STRING_COST: usize = size_of::<String>();

const IS_ARRAY: u64 = 1 << 63;
const IS_INLINED: u64 = 1 << 62;
const IS_COMPRESSED: u64 = 1 << 61;
const IS_ARRAY_EDIT: u64 = 1 << 60;
const PAYLOAD_MASK: u64 = (1 << 48) - 1;

type Version = (u8, u8, u8);

fn corrupt(what: impl std::fmt::Display) -> Error {
    Error::Usd(format!("corrupt usdc file: {what}"))
}

pub fn read_crate(bytes: &[u8]) -> Result<Layer> {
    read_within(bytes, DECODE_BUDGET_PER_FILE_BYTE * bytes.len() as u64 + MIN_DECODE_BUDGET)
}

fn read_within(bytes: &[u8], decode_budget: u64) -> Result<Layer> {
    CrateFile::open(bytes, Budget(Cell::new(decode_budget)))?.layer()
}

struct Budget(Cell<u64>);

impl Budget {
    fn charge(&self, bytes: usize) -> Result<()> {
        let left = self.0.get().checked_sub(bytes as u64).ok_or_else(|| corrupt("the decoded data exceeds the size limit"))?;
        self.0.set(left);
        Ok(())
    }

    fn charge_items(&self, count: usize, item_size: usize) -> Result<()> {
        self.charge(count.checked_mul(item_size).ok_or_else(|| corrupt("the decoded data exceeds the size limit"))?)
    }
}

#[derive(Clone)]
struct Cursor<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn at(bytes: &'a [u8], pos: u64) -> Result<Self> {
        let pos =
            usize::try_from(pos).ok().filter(|&p| p <= bytes.len()).ok_or_else(|| corrupt(format!("offset {pos} is past the end")))?;
        Ok(Self { bytes, pos })
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).filter(|&e| e <= self.bytes.len()).ok_or_else(|| corrupt("unexpected end of data"))?;
        let slice = &self.bytes[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        Ok(self.take(N)?.try_into().unwrap())
    }

    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    fn i64(&mut self) -> Result<i64> {
        Ok(i64::from_le_bytes(self.array()?))
    }

    fn f64(&mut self) -> Result<f64> {
        Ok(f64::from_le_bytes(self.array()?))
    }

    fn remaining(&self) -> usize {
        self.bytes.len() - self.pos
    }

    fn count(&mut self, element_size: usize) -> Result<usize> {
        let n = self.u64()?;
        self.check_count(n, element_size)
    }

    fn check_count(&self, n: u64, element_size: usize) -> Result<usize> {
        usize::try_from(n)
            .ok()
            .filter(|&n| n.checked_mul(element_size.max(1)).is_some_and(|size| size <= self.remaining()))
            .ok_or_else(|| corrupt(format!("count {n} exceeds the data")))
    }

    fn jump(&mut self) -> Result<()> {
        let start = self.pos;
        let offset = self.i64()?;
        if offset < 8 {
            return Err(corrupt("invalid forward offset"));
        }
        *self = Cursor::at(self.bytes, start as u64 + offset as u64)?;
        Ok(())
    }
}

fn half_to_f32(h: u16) -> f32 {
    let sign = ((h >> 15) as u32) << 31;
    let exponent = ((h >> 10) & 0x1f) as u32;
    let mantissa = (h & 0x3ff) as u32;
    let bits = match exponent {
        0 if mantissa == 0 => sign,
        0 => {
            let mut e = 127 - 15 + 1;
            let mut m = mantissa;
            while m & 0x400 == 0 {
                m <<= 1;
                e -= 1;
            }
            sign | (e << 23) | ((m & 0x3ff) << 13)
        }
        31 => sign | 0x7f80_0000 | (mantissa << 13),
        _ => sign | ((exponent + 127 - 15) << 23) | (mantissa << 13),
    };
    f32::from_bits(bits)
}

#[derive(Clone, Copy, PartialEq)]
enum Scalar {
    Half,
    Float,
    Double,
    Int,
}

impl Scalar {
    fn size(self) -> usize {
        match self {
            Scalar::Half => 2,
            Scalar::Float | Scalar::Int => 4,
            Scalar::Double => 8,
        }
    }

    fn read(self, bytes: &[u8]) -> f64 {
        match self {
            Scalar::Half => half_to_f32(u16::from_le_bytes([bytes[0], bytes[1]])) as f64,
            Scalar::Float => f32::from_le_bytes(bytes[..4].try_into().unwrap()) as f64,
            Scalar::Double => f64::from_le_bytes(bytes[..8].try_into().unwrap()),
            Scalar::Int => i32::from_le_bytes(bytes[..4].try_into().unwrap()) as f64,
        }
    }

    fn read_all(self, bytes: &[u8]) -> Vec<f64> {
        bytes.chunks_exact(self.size()).map(|c| self.read(c)).collect()
    }
}

#[derive(Clone, Copy)]
enum Shape {
    Vec(usize),
    Quat,
    Matrix(usize),
}

fn gf_type(type_id: u64) -> Option<(Shape, Scalar)> {
    use Scalar::*;
    Some(match type_id {
        13 => (Shape::Matrix(2), Double),
        14 => (Shape::Matrix(3), Double),
        15 => (Shape::Matrix(4), Double),
        16 => (Shape::Quat, Double),
        17 => (Shape::Quat, Float),
        18 => (Shape::Quat, Half),
        19..=30 => {
            let width = 2 + ((type_id - 19) / 4) as usize;
            let scalar = [Double, Float, Half, Int][((type_id - 19) % 4) as usize];
            (Shape::Vec(width), scalar)
        }
        _ => return None,
    })
}

impl Shape {
    fn len(self) -> usize {
        match self {
            Shape::Vec(n) => n,
            Shape::Quat => 4,
            Shape::Matrix(n) => n * n,
        }
    }
}

fn type_name(type_id: u64) -> &'static str {
    const NAMES: [&str; 62] = [
        "Invalid",
        "Bool",
        "UChar",
        "Int",
        "UInt",
        "Int64",
        "UInt64",
        "Half",
        "Float",
        "Double",
        "String",
        "Token",
        "AssetPath",
        "Matrix2d",
        "Matrix3d",
        "Matrix4d",
        "Quatd",
        "Quatf",
        "Quath",
        "Vec2d",
        "Vec2f",
        "Vec2h",
        "Vec2i",
        "Vec3d",
        "Vec3f",
        "Vec3h",
        "Vec3i",
        "Vec4d",
        "Vec4f",
        "Vec4h",
        "Vec4i",
        "Dictionary",
        "TokenListOp",
        "StringListOp",
        "PathListOp",
        "ReferenceListOp",
        "IntListOp",
        "Int64ListOp",
        "UIntListOp",
        "UInt64ListOp",
        "PathVector",
        "TokenVector",
        "Specifier",
        "Permission",
        "Variability",
        "VariantSelectionMap",
        "TimeSamples",
        "Payload",
        "DoubleVector",
        "LayerOffsetVector",
        "StringVector",
        "ValueBlock",
        "Value",
        "UnregisteredValue",
        "UnregisteredValueListOp",
        "PayloadListOp",
        "TimeCode",
        "PathExpression",
        "Relocates",
        "Spline",
        "AnimationBlock",
        "Duration",
    ];
    NAMES.get(type_id as usize).copied().unwrap_or("Unknown")
}

fn supports_arrays(type_id: u64) -> bool {
    (1..=30).contains(&type_id) || matches!(type_id, 56 | 57 | 61)
}

struct CrateFile<'a> {
    bytes: &'a [u8],
    version: Version,
    tokens: Vec<String>,
    strings: Vec<u32>,
    fields: Vec<(u32, u64)>,
    field_sets: Vec<u32>,
    paths: Vec<String>,
    specs: Vec<(u32, u32, u32)>,
    budget: Budget,
}

struct Sections {
    entries: Vec<(String, u64)>,
}

impl Sections {
    fn get(&self, name: &str) -> Option<u64> {
        self.entries.iter().find(|(n, _)| n == name).map(|&(_, start)| start)
    }
}

impl<'a> CrateFile<'a> {
    fn open(bytes: &'a [u8], budget: Budget) -> Result<Self> {
        if bytes.len() < BOOTSTRAP_SIZE || &bytes[..8] != b"PXR-USDC" {
            return Err(Error::Usd("not a usdc file".into()));
        }
        let version = (bytes[8], bytes[9], bytes[10]);
        if version < OLDEST_VERSION || version > NEWEST_VERSION {
            return Err(Error::Usd(format!("unsupported usdc version {}.{}.{}", version.0, version.1, version.2)));
        }
        let toc_offset = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
        let mut toc = Cursor::at(bytes, toc_offset)?;
        let section_count = toc.count(32)?;
        let mut entries = Vec::with_capacity(section_count);
        for _ in 0..section_count {
            let name = toc.take(16)?;
            let name = &name[..name.iter().position(|&b| b == 0).unwrap_or(16)];
            let start = toc.u64()?;
            toc.u64()?;
            entries.push((String::from_utf8_lossy(name).into_owned(), start));
        }
        let sections = Sections { entries };
        let mut file = CrateFile {
            bytes,
            version,
            tokens: Vec::new(),
            strings: Vec::new(),
            fields: Vec::new(),
            field_sets: Vec::new(),
            paths: Vec::new(),
            specs: Vec::new(),
            budget,
        };
        if let Some(start) = sections.get("TOKENS") {
            file.read_tokens(start)?;
        }
        if let Some(start) = sections.get("STRINGS") {
            file.read_strings(start)?;
        }
        if let Some(start) = sections.get("FIELDS") {
            file.read_fields(start)?;
        }
        if let Some(start) = sections.get("FIELDSETS") {
            file.read_field_sets(start)?;
        }
        if let Some(start) = sections.get("PATHS") {
            file.read_paths(start)?;
        }
        if let Some(start) = sections.get("SPECS") {
            file.read_specs(start)?;
        }
        Ok(file)
    }

    fn cursor(&self, pos: u64) -> Result<Cursor<'a>> {
        Cursor::at(self.bytes, pos)
    }

    fn read_tokens(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let count = c.u64()?;
        let size = c.u64()?;
        let compressed_size = c.u64()?;
        let compressed_size = c.check_count(compressed_size, 1)?;
        let size = usize::try_from(size).map_err(|_| corrupt("token data too large"))?;
        self.budget.charge(size)?;
        let data = lz4::decompress(c.take(compressed_size)?, size)?;
        if data.len() != size {
            return Err(corrupt("token data has the wrong size"));
        }
        let count = usize::try_from(count).ok().filter(|&n| n <= data.len()).ok_or_else(|| corrupt("token count exceeds the data"))?;
        self.budget.charge_items(count, STRING_COST)?;
        let mut tokens = Vec::with_capacity(count);
        let mut rest = &data[..];
        while tokens.len() < count && !rest.is_empty() {
            let end = rest.iter().position(|&b| b == 0).unwrap_or(rest.len());
            tokens.push(String::from_utf8_lossy(&rest[..end]).into_owned());
            rest = rest.get(end + 1..).unwrap_or(&[]);
        }
        if tokens.len() != count {
            return Err(corrupt(format!("expected {count} tokens, found {}", tokens.len())));
        }
        self.tokens = tokens;
        Ok(())
    }

    fn read_strings(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let count = c.count(4)?;
        self.strings = (0..count).map(|_| c.u32()).collect::<Result<_>>()?;
        Ok(())
    }

    fn read_fields(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let count = c.u64()?;
        let tokens = read_compressed_ints(&mut c, count, false, &self.budget)?;
        let reps_size = c.u64()?;
        let reps_size = c.check_count(reps_size, 1)?;
        let expected = tokens.len() * 8;
        self.budget.charge(expected)?;
        let reps = lz4::decompress(c.take(reps_size)?, expected)?;
        if reps.len() != expected {
            return Err(corrupt("field value data has the wrong size"));
        }
        self.fields = tokens.iter().zip(reps.as_chunks::<8>().0).map(|(&t, &rep)| (t as u32, u64::from_le_bytes(rep))).collect();
        Ok(())
    }

    fn read_field_sets(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let count = c.u64()?;
        self.field_sets = read_compressed_ints(&mut c, count, false, &self.budget)?.into_iter().map(|v| v as u32).collect();
        if let Some(last) = self.field_sets.last_mut() {
            *last = u32::MAX;
        }
        Ok(())
    }

    fn read_paths(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let path_count = c.u64()?;
        let encoded_count = c.u64()?;
        let indexes = read_compressed_ints(&mut c, encoded_count, false, &self.budget)?;
        let element_tokens = read_compressed_ints(&mut c, encoded_count, false, &self.budget)?;
        let jumps = read_compressed_ints(&mut c, encoded_count, false, &self.budget)?;
        let path_count = usize::try_from(path_count)
            .ok()
            .filter(|&n| n <= 2 * indexes.len() + 16)
            .ok_or_else(|| corrupt("path count exceeds the encoded paths"))?;
        let mut paths: Vec<Option<String>> = vec![None; path_count];
        let n = indexes.len();
        let mut stack: Vec<(usize, Option<String>)> = vec![(0, None)];
        let mut visited = 0usize;
        while let Some((mut current, mut parent)) = stack.pop() {
            loop {
                let this = current;
                current += 1;
                visited += 1;
                if this >= n || visited > n {
                    return Err(corrupt("path tree is malformed"));
                }
                let path = match &parent {
                    None => "/".to_string(),
                    Some(parent) => {
                        let token_index = element_tokens[this] as i32;
                        let token = self.token(token_index.unsigned_abs())?;
                        if token_index < 0 {
                            format!("{parent}.{token}")
                        } else if token.starts_with(['{', '[', '.']) {
                            format!("{parent}{token}")
                        } else {
                            child(parent, token)
                        }
                    }
                };
                self.budget.charge(path.len() + STRING_COST)?;
                let slot = paths.get_mut(indexes[this] as u32 as usize).ok_or_else(|| corrupt("path index out of range"))?;
                if slot.is_some() {
                    return Err(corrupt("path index repeated"));
                }
                *slot = Some(path.clone());
                let jump = jumps[this] as i32;
                let has_child = jump > 0 || jump == -1;
                let has_sibling = jump >= 0;
                if has_child {
                    if has_sibling {
                        stack.push((this + jump as usize, parent.clone()));
                    }
                    parent = Some(path);
                }
                if !has_child && !has_sibling {
                    break;
                }
            }
        }
        self.paths = paths.into_iter().map(Option::unwrap_or_default).collect();
        Ok(())
    }

    fn read_specs(&mut self, start: u64) -> Result<()> {
        let mut c = self.cursor(start)?;
        let count = c.u64()?;
        let paths = read_compressed_ints(&mut c, count, false, &self.budget)?;
        let field_sets = read_compressed_ints(&mut c, count, false, &self.budget)?;
        let types = read_compressed_ints(&mut c, count, false, &self.budget)?;
        self.specs = paths.iter().zip(&field_sets).zip(&types).map(|((&p, &f), &t)| (p as u32, f as u32, t as u32)).collect();
        Ok(())
    }

    fn token(&self, index: u32) -> Result<&str> {
        self.tokens.get(index as usize).map(String::as_str).ok_or_else(|| corrupt(format!("token index {index} out of range")))
    }

    fn string(&self, index: u32) -> Result<&str> {
        let token = *self.strings.get(index as usize).ok_or_else(|| corrupt(format!("string index {index} out of range")))?;
        self.token(token)
    }

    fn path(&self, index: u32) -> Result<&str> {
        self.paths.get(index as usize).map(String::as_str).ok_or_else(|| corrupt(format!("path index {index} out of range")))
    }

    fn owned(&self, text: &str) -> Result<String> {
        self.budget.charge(text.len() + STRING_COST)?;
        Ok(text.to_string())
    }

    fn owned_token(&self, index: u32) -> Result<String> {
        self.owned(self.token(index)?)
    }

    fn owned_string(&self, index: u32) -> Result<String> {
        self.owned(self.string(index)?)
    }

    fn owned_path(&self, index: u32) -> Result<String> {
        self.owned(self.path(index)?)
    }

    fn layer(&self) -> Result<Layer> {
        let mut specs = HashMap::with_capacity(self.specs.len());
        for &(path_index, field_set, spec_type) in &self.specs {
            let path = self.path(path_index)?;
            let kind = SpecKind::from_sdf(spec_type);
            if path.is_empty() || kind == SpecKind::Unknown || specs.contains_key(path) {
                continue;
            }
            let start = field_set as usize;
            if start >= self.field_sets.len() || (start > 0 && self.field_sets[start - 1] != u32::MAX) {
                return Err(corrupt("field set index out of range"));
            }
            let mut spec = Spec::new(kind);
            for &field_index in self.field_sets[start..].iter().take_while(|&&f| f != u32::MAX) {
                let &(name, rep) = self.fields.get(field_index as usize).ok_or_else(|| corrupt("field index out of range"))?;
                let name = self.owned_token(name)?;
                let value = self.unpack(rep, 0)?;
                spec.fields.push((name, value));
            }
            specs.insert(self.owned(path)?, spec);
        }
        Ok(Layer { specs })
    }

    fn unpack(&self, rep: u64, depth: u32) -> Result<Value> {
        if depth > MAX_NESTING {
            return Err(corrupt("values nest too deeply"));
        }
        self.budget.charge(VALUE_COST)?;
        let type_id = (rep >> 48) & 0xff;
        let payload = rep & PAYLOAD_MASK;
        let inline = (payload & 0xffff_ffff) as u32;
        if supports_arrays(type_id) {
            if rep & IS_ARRAY != 0 {
                return self.unpack_array(type_id, rep, payload);
            }
            if rep & IS_ARRAY_EDIT != 0 {
                return Ok(Value::Unsupported(format!("{}ArrayEdit", type_name(type_id))));
            }
        }
        let inlined = rep & IS_INLINED != 0;
        let at = || self.cursor(payload);
        Ok(match type_id {
            1 => Value::Bool(inline & 0xff != 0),
            2 => Value::Int((inline & 0xff) as i64),
            3 => Value::Int(inline as i32 as i64),
            4 => Value::Int(inline as i64),
            5 if inlined => Value::Int(inline as i32 as i64),
            5 => Value::Int(at()?.i64()?),
            6 if inlined => Value::Int(inline as i64),
            6 => Value::Int(at()?.u64()? as i64),
            7 => Value::Float(half_to_f32(inline as u16) as f64),
            8 => Value::Float(f32::from_bits(inline) as f64),
            9 | 56 | 61 if inlined => Value::Float(f32::from_bits(inline) as f64),
            9 | 56 | 61 => Value::Float(at()?.f64()?),
            10 => Value::String(self.owned_string(inline)?),
            11 => Value::Token(self.owned_token(inline)?),
            12 => Value::Asset(self.owned_token(inline)?),
            13..=30 => {
                let (shape, scalar) = gf_type(type_id).unwrap();
                let components = if type_id == 21 {
                    vec![half_to_f32(inline as u16) as f64, half_to_f32((inline >> 16) as u16) as f64]
                } else if inlined {
                    inline_components(shape, inline)
                } else {
                    scalar.read_all(at()?.take(shape.len() * scalar.size())?)
                };
                match shape {
                    Shape::Vec(_) => Value::Vector(components),
                    Shape::Matrix(_) => Value::Matrix(components),
                    Shape::Quat => Value::Quat(components.try_into().unwrap()),
                }
            }
            31 if inlined => Value::Dictionary(Vec::new()),
            31 => Value::Dictionary(self.read_dictionary(&mut at()?, depth)?),
            32 => Value::TokenList(Box::new(self.read_list_op(&mut at()?, 4, |c| self.owned_token(c.u32()?))?)),
            33 => Value::StringList(Box::new(self.read_list_op(&mut at()?, 4, |c| self.owned_string(c.u32()?))?)),
            34 => Value::PathList(Box::new(self.read_list_op(&mut at()?, 4, |c| self.owned_path(c.u32()?))?)),
            35 => Value::References(Box::new(self.read_list_op(&mut at()?, 28, |c| self.read_reference(c, depth))?)),
            36 => Value::IntList(Box::new(self.read_list_op(&mut at()?, 4, |c| Ok(c.u32()? as i32 as i64))?)),
            37 => Value::IntList(Box::new(self.read_list_op(&mut at()?, 8, |c| c.i64())?)),
            38 => Value::IntList(Box::new(self.read_list_op(&mut at()?, 4, |c| Ok(c.u32()? as i64))?)),
            39 => Value::IntList(Box::new(self.read_list_op(&mut at()?, 8, |c| Ok(c.u64()? as i64))?)),
            55 => Value::Payloads(Box::new(self.read_list_op(&mut at()?, 8, |c| self.read_payload(c))?)),
            47 => Value::Payloads(Box::new(ListOp::explicit(vec![self.read_payload(&mut at()?)?]))),
            40 => Value::Paths(self.read_vector(&mut at()?, 4, |c| self.owned_path(c.u32()?))?),
            41 => Value::Tokens(self.read_vector(&mut at()?, 4, |c| self.owned_token(c.u32()?))?),
            48 => Value::Floats64(self.read_vector(&mut at()?, 8, |c| c.f64())?),
            49 => Value::LayerOffsets(self.read_vector(&mut at()?, 16, |c| Ok(LayerOffset { offset: c.f64()?, scale: c.f64()? }))?),
            50 => Value::Strings(self.read_vector(&mut at()?, 4, |c| self.owned_string(c.u32()?))?),
            42 => Value::Specifier(match inline {
                0 => Specifier::Def,
                1 => Specifier::Over,
                2 => Specifier::Class,
                _ => return Err(corrupt("invalid specifier")),
            }),
            43 => Value::Token(
                match inline {
                    0 => "public",
                    1 => "private",
                    _ => return Err(corrupt("invalid permission")),
                }
                .into(),
            ),
            44 => Value::Token(
                match inline {
                    0 => "varying",
                    1 | 2 => "uniform",
                    _ => return Err(corrupt("invalid variability")),
                }
                .into(),
            ),
            45 => {
                let mut c = at()?;
                let pairs = self.read_vector(&mut c, 8, |c| Ok((self.owned_string(c.u32()?)?, self.owned_string(c.u32()?)?)))?;
                Value::VariantSelection(pairs)
            }
            46 => self.read_time_samples(payload, depth)?,
            51 => Value::Blocked,
            52 => {
                let mut c = at()?;
                c.jump()?;
                self.unpack(c.u64()?, depth + 1)?
            }
            _ => Value::Unsupported(type_name(type_id).to_string()),
        })
    }

    fn read_vector<T>(
        &self,
        c: &mut Cursor<'a>,
        element_size: usize,
        mut read: impl FnMut(&mut Cursor<'a>) -> Result<T>,
    ) -> Result<Vec<T>> {
        let count = c.count(element_size)?;
        self.budget.charge_items(count, size_of::<T>())?;
        let mut items = Vec::with_capacity(count);
        for _ in 0..count {
            items.push(read(c)?);
        }
        Ok(items)
    }

    fn read_list_op<T>(
        &self,
        c: &mut Cursor<'a>,
        element_size: usize,
        mut read: impl FnMut(&mut Cursor<'a>) -> Result<T>,
    ) -> Result<ListOp<T>> {
        let header = c.u8()?;
        let mut op = ListOp::default();
        if header & 1 != 0 {
            op.explicit = Some(Vec::new());
        }
        if header & (1 << 1) != 0 {
            op.explicit = Some(self.read_vector(c, element_size, &mut read)?);
        }
        if header & (1 << 2) != 0 {
            op.added = self.read_vector(c, element_size, &mut read)?;
        }
        if header & (1 << 5) != 0 {
            op.prepended = self.read_vector(c, element_size, &mut read)?;
        }
        if header & (1 << 6) != 0 {
            op.appended = self.read_vector(c, element_size, &mut read)?;
        }
        if header & (1 << 3) != 0 {
            op.deleted = self.read_vector(c, element_size, &mut read)?;
        }
        if header & (1 << 4) != 0 {
            op.ordered = self.read_vector(c, element_size, &mut read)?;
        }
        Ok(op)
    }

    fn read_reference(&self, c: &mut Cursor<'a>, depth: u32) -> Result<Reference> {
        let asset = self.owned_string(c.u32()?)?;
        let prim = self.owned_path(c.u32()?)?;
        let offset = LayerOffset { offset: c.f64()?, scale: c.f64()? };
        self.read_dictionary(c, depth)?;
        Ok(Reference { asset, prim, offset })
    }

    fn read_payload(&self, c: &mut Cursor<'a>) -> Result<Reference> {
        let asset = self.owned_string(c.u32()?)?;
        let prim = self.owned_path(c.u32()?)?;
        let offset = if self.version >= (0, 8, 0) { LayerOffset { offset: c.f64()?, scale: c.f64()? } } else { LayerOffset::default() };
        Ok(Reference { asset, prim, offset })
    }

    fn read_dictionary(&self, c: &mut Cursor<'a>, depth: u32) -> Result<Vec<(String, Value)>> {
        let count = c.count(20)?;
        self.budget.charge_items(count, size_of::<(String, Value)>())?;
        let mut entries = Vec::with_capacity(count);
        for _ in 0..count {
            let key = self.owned_string(c.u32()?)?;
            c.jump()?;
            let value = self.unpack(c.u64()?, depth + 1)?;
            entries.push((key, value));
        }
        Ok(entries)
    }

    fn read_time_samples(&self, payload: u64, depth: u32) -> Result<Value> {
        let mut c = self.cursor(payload)?;
        c.jump()?;
        let times = match self.unpack(c.u64()?, depth + 1)? {
            Value::Floats64(t) => t,
            Value::Floats(t) => t.into_iter().map(f64::from).collect(),
            _ => return Err(corrupt("time sample times have the wrong type")),
        };
        c.jump()?;
        let count = c.count(8)?;
        if count != times.len() {
            return Err(corrupt("time sample count mismatch"));
        }
        if times.iter().any(|t| !t.is_finite()) {
            return Err(corrupt("time samples need finite times"));
        }
        self.budget.charge_items(count, size_of::<(f64, Value)>())?;
        let mut samples = Vec::with_capacity(count);
        for time in times {
            samples.push((time, self.unpack(c.u64()?, depth + 1)?));
        }
        samples.sort_by(|a, b| a.0.total_cmp(&b.0));
        Ok(Value::TimeSamples(std::sync::Arc::new(samples)))
    }

    fn unpack_array(&self, type_id: u64, rep: u64, payload: u64) -> Result<Value> {
        let mut c = self.cursor(payload)?;
        if payload != 0 && self.version < (0, 5, 0) {
            c.u32()?;
        }
        let compressed = rep & IS_COMPRESSED != 0;
        let count = |c: &mut Cursor<'a>, element_size: usize, decoded_size: usize| -> Result<usize> {
            if payload == 0 {
                return Ok(0);
            }
            let n = if self.version < (0, 7, 0) { c.u32()? as u64 } else { c.u64()? };
            let n = c.check_count(n, element_size)?;
            self.budget.charge_items(n, decoded_size)?;
            Ok(n)
        };
        Ok(match type_id {
            1 => {
                let n = count(&mut c, 1, 1)?;
                Value::Bools(c.take(n)?.iter().map(|&b| b != 0).collect())
            }
            2 => {
                let n = count(&mut c, 1, 8)?;
                Value::Ints(c.take(n)?.iter().map(|&b| b as i64).collect())
            }
            3..=6 => {
                let wide = type_id >= 5;
                let signed = type_id % 2 == 1;
                let size = if wide { 8 } else { 4 };
                let n = if payload == 0 {
                    0
                } else {
                    let n = if self.version < (0, 7, 0) { c.u32()? as u64 } else { c.u64()? };
                    if compressed && self.version >= (0, 5, 0) {
                        usize::try_from(n).map_err(|_| corrupt("array too large"))?
                    } else {
                        c.check_count(n, size)?
                    }
                };
                let ints: Vec<i64> = if compressed && self.version >= (0, 5, 0) && n >= MIN_COMPRESSED_ARRAY {
                    read_compressed_ints(&mut c, n as u64, wide, &self.budget)?
                } else {
                    let bytes = c.take(c.check_count(n as u64, size)? * size)?;
                    self.budget.charge_items(n, 8)?;
                    if wide {
                        bytes.as_chunks::<8>().0.iter().map(|&b| i64::from_le_bytes(b)).collect()
                    } else {
                        bytes.as_chunks::<4>().0.iter().map(|&b| i32::from_le_bytes(b) as i64).collect()
                    }
                };
                if signed || wide { Value::Ints(ints) } else { Value::Ints(ints.into_iter().map(|v| v as i32 as u32 as i64).collect()) }
            }
            7..=9 => {
                let scalar = [Scalar::Half, Scalar::Float, Scalar::Double][(type_id - 7) as usize];
                let values = self.read_float_array(&mut c, payload, scalar, compressed)?;
                if scalar == Scalar::Double {
                    Value::Floats64(values)
                } else {
                    Value::Floats(values.into_iter().map(|v| v as f32).collect())
                }
            }
            10 => {
                let n = count(&mut c, 4, 0)?;
                Value::Strings((0..n).map(|_| c.u32().and_then(|i| self.owned_string(i))).collect::<Result<_>>()?)
            }
            11 => {
                let n = count(&mut c, 4, 0)?;
                Value::Tokens((0..n).map(|_| c.u32().and_then(|i| self.owned_token(i))).collect::<Result<_>>()?)
            }
            12 => {
                let n = count(&mut c, 4, 0)?;
                Value::Assets((0..n).map(|_| c.u32().and_then(|i| self.owned_string(i))).collect::<Result<_>>()?)
            }
            13..=30 => {
                let (shape, scalar) = gf_type(type_id).unwrap();
                let element_size = shape.len() * scalar.size();
                let n = count(&mut c, element_size, shape.len() * 8)?;
                let values = scalar.read_all(c.take(n * element_size)?);
                match shape {
                    Shape::Vec(width) => Value::Vectors { width, data: values.into_iter().map(|v| v as f32).collect() },
                    Shape::Quat => Value::Quats(values.as_chunks::<4>().0.iter().map(|q| q.map(|v| v as f32)).collect()),
                    Shape::Matrix(size) => Value::Matrices { size, data: values },
                }
            }
            56 | 61 => {
                let n = count(&mut c, 8, 8)?;
                Value::Floats64(Scalar::Double.read_all(c.take(n * 8)?))
            }
            _ => Value::Unsupported(format!("{}[]", type_name(type_id))),
        })
    }

    fn read_float_array(&self, c: &mut Cursor<'a>, payload: u64, scalar: Scalar, compressed: bool) -> Result<Vec<f64>> {
        if payload == 0 {
            return Ok(Vec::new());
        }
        let n = if self.version < (0, 7, 0) { c.u32()? as u64 } else { c.u64()? };
        if !compressed || self.version < (0, 6, 0) || n < MIN_COMPRESSED_ARRAY as u64 {
            let n = c.check_count(n, scalar.size())?;
            self.budget.charge_items(n, 8)?;
            return Ok(scalar.read_all(c.take(n * scalar.size())?));
        }
        let n = usize::try_from(n).map_err(|_| corrupt("array too large"))?;
        self.budget.charge_items(n, 8)?;
        match c.u8()? {
            b'i' => Ok(read_compressed_ints(c, n as u64, false, &self.budget)?.into_iter().map(|v| v as i32 as f64).collect()),
            b't' => {
                let lut_size = c.u32()? as u64;
                let lut_size = c.check_count(lut_size, scalar.size())?;
                let lut = scalar.read_all(c.take(lut_size * scalar.size())?);
                read_compressed_ints(c, n as u64, false, &self.budget)?
                    .into_iter()
                    .map(|i| lut.get(i as u32 as usize).copied().ok_or_else(|| corrupt("lookup table index out of range")))
                    .collect()
            }
            _ => Err(corrupt("unknown float array compression")),
        }
    }
}

fn inline_components(shape: Shape, inline: u32) -> Vec<f64> {
    let bytes = inline.to_le_bytes();
    match shape {
        Shape::Matrix(n) => {
            let mut m = vec![0.0; n * n];
            for i in 0..n {
                m[i * n + i] = bytes[i] as i8 as f64;
            }
            m
        }
        _ => bytes[..shape.len().min(4)].iter().map(|&b| b as i8 as f64).collect(),
    }
}

fn read_compressed_ints(c: &mut Cursor, count: u64, wide: bool, budget: &Budget) -> Result<Vec<i64>> {
    let size = c.u64()?;
    let size = c.check_count(size, 1)?;
    let compressed = c.take(size)?;
    let n = usize::try_from(count).map_err(|_| corrupt("integer count too large"))?;
    if n == 0 {
        return Ok(Vec::new());
    }
    budget.charge_items(n, 8)?;
    let int_size = if wide { 8 } else { 4 };
    let codes_size = n.checked_add(3).ok_or_else(|| corrupt("integer count too large"))? / 4;
    let encoded_max =
        n.checked_mul(int_size).and_then(|v| v.checked_add(int_size + codes_size)).ok_or_else(|| corrupt("integer count too large"))?;
    let data = lz4::decompress(compressed, encoded_max)?;
    decode_integers(&data, n, wide)
}

fn decode_integers(data: &[u8], n: usize, wide: bool) -> Result<Vec<i64>> {
    let int_size = if wide { 8 } else { 4 };
    let codes_size = n.div_ceil(4);
    if data.len() < int_size + codes_size {
        return Err(corrupt("integer data truncated"));
    }
    let (common, rest) = data.split_at(int_size);
    let (codes, mut values) = rest.split_at(codes_size);
    let common = if wide { i64::from_le_bytes(common.try_into().unwrap()) } else { i32::from_le_bytes(common.try_into().unwrap()) as i64 };
    let mut take = |len: usize| -> Result<&[u8]> {
        if values.len() < len {
            return Err(corrupt("integer data truncated"));
        }
        let (head, tail) = values.split_at(len);
        values = tail;
        Ok(head)
    };
    let mut out = Vec::with_capacity(n);
    let mut previous: i64 = 0;
    for i in 0..n {
        let code = (codes[i / 4] >> (2 * (i % 4))) & 3;
        let delta = match (code, wide) {
            (0, _) => common,
            (1, false) => take(1)?[0] as i8 as i64,
            (2, false) => i16::from_le_bytes(take(2)?.try_into().unwrap()) as i64,
            (3, false) => i32::from_le_bytes(take(4)?.try_into().unwrap()) as i64,
            (1, true) => i16::from_le_bytes(take(2)?.try_into().unwrap()) as i64,
            (2, true) => i32::from_le_bytes(take(4)?.try_into().unwrap()) as i64,
            _ => i64::from_le_bytes(take(8)?.try_into().unwrap()),
        };
        previous = if wide { previous.wrapping_add(delta) } else { (previous as i32).wrapping_add(delta as i32) as i64 };
        out.push(previous);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_the_integer_coding_example() {
        let mut data = 1i32.to_le_bytes().to_vec();
        data.extend([0b1100_0001u8, 0b0001_0001]);
        data.push(123);
        data.extend(100000i32.to_le_bytes());
        data.extend([0, 0]);
        assert_eq!(decode_integers(&data, 7, false).unwrap(), vec![123, 124, 125, 100125, 100125, 100126, 100126]);
        assert!(decode_integers(&data[..data.len() - 1], 7, false).is_err());
    }

    #[test]
    fn converts_halves() {
        assert_eq!(half_to_f32(0x3c00), 1.0);
        assert_eq!(half_to_f32(0xc000), -2.0);
        assert_eq!(half_to_f32(0x0001), 2f32.powi(-24));
        assert!(half_to_f32(0x7c00).is_infinite());
    }

    #[test]
    fn decoding_stops_at_the_budget() {
        let bytes = include_bytes!("../../tests/fixtures/usd/features_0.16.0.usdc");
        assert!(read_within(bytes, 1 << 20).is_ok());
        let error = read_within(bytes, 4096).unwrap_err().to_string();
        assert!(error.contains("size limit"), "{error}");
    }
}

use std::ops::Range;

use crate::{Error, Result};

const END_OF_DIRECTORY: u32 = 0x0605_4b50;
const ZIP64_LOCATOR: u32 = 0x0706_4b50;
const ZIP64_END_OF_DIRECTORY: u32 = 0x0606_4b50;
const DIRECTORY_ENTRY: u32 = 0x0201_4b50;
const LOCAL_HEADER: u32 = 0x0403_4b50;

#[derive(Clone)]
pub struct Package {
    bytes: Vec<u8>,
    entries: Vec<(String, Range<usize>)>,
}

impl std::fmt::Debug for Package {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Package").field("bytes", &self.bytes.len()).field("entries", &self.entries).finish()
    }
}

fn corrupt(what: impl std::fmt::Display) -> Error {
    Error::Usd(format!("corrupt usdz package: {what}"))
}

fn u16_at(bytes: &[u8], pos: usize) -> Result<u16> {
    bytes.get(pos..pos.wrapping_add(2)).map(|b| u16::from_le_bytes([b[0], b[1]])).ok_or_else(|| corrupt("truncated"))
}

fn u32_at(bytes: &[u8], pos: usize) -> Result<u32> {
    bytes.get(pos..pos.wrapping_add(4)).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or_else(|| corrupt("truncated"))
}

fn u64_at(bytes: &[u8], pos: usize) -> Result<u64> {
    bytes.get(pos..pos.wrapping_add(8)).map(|b| u64::from_le_bytes(b.try_into().unwrap())).ok_or_else(|| corrupt("truncated"))
}

fn to_usize(v: u64) -> Result<usize> {
    usize::try_from(v).map_err(|_| corrupt("offset too large"))
}

impl Package {
    pub fn open(bytes: Vec<u8>) -> Result<Package> {
        let entries = read_directory(&bytes)?;
        Ok(Package { bytes, entries })
    }

    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.entries.iter().map(|(name, _)| name.as_str())
    }

    pub fn first_layer(&self) -> Option<&str> {
        self.names().find(|name| {
            let lower = name.to_ascii_lowercase();
            lower.ends_with(".usd") || lower.ends_with(".usda") || lower.ends_with(".usdc")
        })
    }

    pub fn get(&self, name: &str) -> Option<&[u8]> {
        self.entries.iter().find(|(n, _)| n == name).map(|(_, range)| &self.bytes[range.clone()])
    }
}

fn find_end_of_directory(bytes: &[u8]) -> Result<usize> {
    if bytes.len() < 22 {
        return Err(Error::Usd("not a usdz package".into()));
    }
    let lowest = bytes.len().saturating_sub(22 + 0xffff);
    (lowest..=bytes.len() - 22)
        .rev()
        .find(|&pos| u32_at(bytes, pos).ok() == Some(END_OF_DIRECTORY))
        .ok_or_else(|| Error::Usd("not a usdz package: no zip directory".into()))
}

fn read_directory(bytes: &[u8]) -> Result<Vec<(String, Range<usize>)>> {
    let end = find_end_of_directory(bytes)?;
    let mut count = u16_at(bytes, end + 10)? as u64;
    let mut offset = u32_at(bytes, end + 16)? as u64;
    if (count == 0xffff || offset == 0xffff_ffff) && end >= 20 && u32_at(bytes, end - 20)? == ZIP64_LOCATOR {
        let record = to_usize(u64_at(bytes, end - 12)?)?;
        if u32_at(bytes, record)? != ZIP64_END_OF_DIRECTORY {
            return Err(corrupt("bad zip64 directory record"));
        }
        count = u64_at(bytes, record + 32)?;
        offset = u64_at(bytes, record + 48)?;
    }
    let mut pos = to_usize(offset)?;
    let mut entries = Vec::new();
    for _ in 0..count {
        if u32_at(bytes, pos)? != DIRECTORY_ENTRY {
            return Err(corrupt("bad directory entry"));
        }
        let flags = u16_at(bytes, pos + 8)?;
        let method = u16_at(bytes, pos + 10)?;
        let mut compressed_size = u32_at(bytes, pos + 20)? as u64;
        let mut size = u32_at(bytes, pos + 24)? as u64;
        let name_len = u16_at(bytes, pos + 28)? as usize;
        let extra_len = u16_at(bytes, pos + 30)? as usize;
        let comment_len = u16_at(bytes, pos + 32)? as usize;
        let mut local = u32_at(bytes, pos + 42)? as u64;
        let name_bytes = bytes.get(pos + 46..pos + 46 + name_len).ok_or_else(|| corrupt("truncated name"))?;
        let name = String::from_utf8_lossy(name_bytes).into_owned();
        let extra = bytes.get(pos + 46 + name_len..pos + 46 + name_len + extra_len).ok_or_else(|| corrupt("truncated extra field"))?;
        let mut e = 0;
        while e + 4 <= extra.len() {
            let id = u16_at(extra, e)?;
            let len = u16_at(extra, e + 2)? as usize;
            if id == 1 {
                let mut field = e + 4;
                for value in [&mut size, &mut compressed_size, &mut local] {
                    if *value == 0xffff_ffff {
                        *value = u64_at(extra, field)?;
                        field += 8;
                    }
                }
            }
            e += 4 + len;
        }
        pos += 46 + name_len + extra_len + comment_len;
        if name.ends_with('/') {
            continue;
        }
        if method != 0 || compressed_size != size {
            return Err(Error::Usd(format!("usdz entry {name} is compressed; usdz packages must store files uncompressed")));
        }
        if flags & 1 != 0 {
            return Err(Error::Usd(format!("usdz entry {name} is encrypted")));
        }
        let local = to_usize(local)?;
        if u32_at(bytes, local)? != LOCAL_HEADER {
            return Err(corrupt("bad local header"));
        }
        let start = local + 30 + u16_at(bytes, local + 26)? as usize + u16_at(bytes, local + 28)? as usize;
        let end = start
            .checked_add(to_usize(size)?)
            .filter(|&e| e <= bytes.len())
            .ok_or_else(|| corrupt(format!("entry {name} is truncated")))?;
        entries.push((name, start..end));
    }
    Ok(entries)
}

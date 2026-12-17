use crate::{Error, Result};

const MAX_BLOCK_OUTPUT: usize = 0x7E00_0000;
const MAX_EXPANSION: usize = 255;

fn corrupt(what: &str) -> Error {
    Error::Usd(format!("corrupt LZ4 data: {what}"))
}

pub fn decompress_block(input: &[u8], out: &mut Vec<u8>, max_output: usize) -> Result<()> {
    let limit = out.len().checked_add(max_output).ok_or_else(|| corrupt("output size overflows"))?;
    let mut pos = 0;
    let read_length = |pos: &mut usize, mut length: usize| -> Result<usize> {
        loop {
            let byte = *input.get(*pos).ok_or_else(|| corrupt("truncated length"))?;
            *pos += 1;
            length = length.checked_add(byte as usize).ok_or_else(|| corrupt("length overflows"))?;
            if byte != 255 {
                return Ok(length);
            }
        }
    };
    loop {
        let token = *input.get(pos).ok_or_else(|| corrupt("truncated sequence"))?;
        pos += 1;
        let mut literals = (token >> 4) as usize;
        if literals == 15 {
            literals = read_length(&mut pos, literals)?;
        }
        let literal_end = pos.checked_add(literals).filter(|&end| end <= input.len()).ok_or_else(|| corrupt("truncated literals"))?;
        if out.len() + literals > limit {
            return Err(corrupt("output exceeds the expected size"));
        }
        out.extend_from_slice(&input[pos..literal_end]);
        pos = literal_end;
        if pos == input.len() {
            return Ok(());
        }
        let offset_bytes = input.get(pos..pos + 2).ok_or_else(|| corrupt("truncated match offset"))?;
        let offset = u16::from_le_bytes([offset_bytes[0], offset_bytes[1]]) as usize;
        pos += 2;
        if offset == 0 || offset > out.len() {
            return Err(corrupt("match offset out of range"));
        }
        let mut length = (token & 15) as usize;
        if length == 15 {
            length = read_length(&mut pos, length)?;
        }
        length += 4;
        if out.len() + length > limit {
            return Err(corrupt("output exceeds the expected size"));
        }
        let start = out.len() - offset;
        if offset >= length {
            out.extend_from_within(start..start + length);
        } else {
            for i in 0..length {
                let byte = out[start + i];
                out.push(byte);
            }
        }
    }
}

pub fn decompress(input: &[u8], max_output: usize) -> Result<Vec<u8>> {
    let (&chunks, mut rest) = input.split_first().ok_or_else(|| corrupt("empty buffer"))?;
    let capacity = max_output.min(input.len().saturating_mul(MAX_EXPANSION).saturating_add(64));
    let mut out = Vec::with_capacity(capacity);
    if chunks == 0 {
        decompress_block(rest, &mut out, max_output)?;
        return Ok(out);
    }
    if chunks > 127 {
        return Err(corrupt("invalid chunk count"));
    }
    for _ in 0..chunks {
        let size_bytes = rest.get(..4).ok_or_else(|| corrupt("truncated chunk size"))?;
        let size = i32::from_le_bytes(size_bytes.try_into().unwrap());
        let size = usize::try_from(size).map_err(|_| corrupt("negative chunk size"))?;
        let chunk = rest.get(4..4 + size).ok_or_else(|| corrupt("truncated chunk"))?;
        let remaining = max_output - out.len();
        decompress_block(chunk, &mut out, remaining.min(MAX_BLOCK_OUTPUT))?;
        rest = &rest[4 + size..];
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_literals_and_overlapping_matches() {
        let block = [0x15, b'a', 0x01, 0x00, 0x30, b'x', b'y', b'z'];
        let mut out = Vec::new();
        decompress_block(&block, &mut out, 100).unwrap();
        assert_eq!(out, b"aaaaaaaaaaxyz");
        assert_eq!(decompress(&[&[0u8][..], &block].concat(), 100).unwrap(), b"aaaaaaaaaaxyz");
    }

    #[test]
    fn rejects_bad_input() {
        let mut out = Vec::new();
        assert!(decompress_block(&[0x10, b'a', 0x05, 0x00], &mut out, 100).is_err());
        assert!(decompress_block(&[0xf0], &mut Vec::new(), 100).is_err());
        assert!(decompress_block(&[0x15, b'a', 0x01, 0x00, 0x30, b'x', b'y', b'z'], &mut Vec::new(), 5).is_err());
        assert!(decompress(&[], 10).is_err());
        assert!(decompress(&[2, 1, 0, 0, 0, 0x10], 10).is_err());
    }
}

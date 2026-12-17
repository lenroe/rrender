pub fn rle(mask: &[bool], w: u32, h: u32) -> String {
    let columns = mask
        .chunks(w as usize)
        .filter_map(|row| Some((row.iter().position(|&m| m)?, row.iter().rposition(|&m| m)?)))
        .reduce(|(a, b), (c, d)| (a.min(c), b.max(d)));
    rle_in(mask, w, h, columns)
}

pub(super) fn rle_in(mask: &[bool], w: u32, h: u32, columns: Option<(usize, usize)>) -> String {
    let (w, h) = (w as usize, h as usize);
    let (mut runs, mut current, mut start): (Vec<i64>, bool, usize) = (Vec::new(), false, 0);
    if let Some((x0, x1)) = columns {
        for x in x0..=x1 {
            for y in 0..h {
                if mask[y * w + x] != current {
                    runs.push((x * h + y - start) as i64);
                    (current, start) = (!current, x * h + y);
                }
            }
        }
        if current {
            runs.push(((x1 + 1) * h - start) as i64);
            start = (x1 + 1) * h;
        }
    }
    if start < w * h || runs.is_empty() {
        runs.push((w * h - start) as i64);
    }
    let mut out = String::new();
    for (i, &count) in runs.iter().enumerate() {
        let mut x = if i > 2 { count - runs[i - 2] } else { count };
        loop {
            let mut c = (x & 0x1f) as u8;
            x >>= 5;
            let more = if c & 0x10 != 0 { x != -1 } else { x != 0 };
            if more {
                c |= 0x20;
            }
            out.push((c + 48) as char);
            if !more {
                break;
            }
        }
    }
    out
}

pub fn decode_rle(counts: &str, w: u32, h: u32) -> Vec<bool> {
    let (w, h) = (w as usize, h as usize);
    let bytes = counts.as_bytes();
    let (mut runs, mut p): (Vec<i64>, usize) = (Vec::new(), 0);
    while p < bytes.len() {
        let (mut x, mut k) = (0i64, 0);
        loop {
            let c = (bytes[p] - 48) as i64;
            x |= (c & 0x1f) << (5 * k);
            p += 1;
            k += 1;
            if c & 0x20 == 0 {
                if c & 0x10 != 0 {
                    x |= -1i64 << (5 * k);
                }
                break;
            }
        }
        if runs.len() > 2 {
            x += runs[runs.len() - 2];
        }
        runs.push(x);
    }
    let mut mask = vec![false; w * h];
    let (mut at, mut set) = (0, false);
    for run in runs {
        for i in at..at + run as usize {
            mask[(i % h) * w + i / h] = set;
        }
        (at, set) = (at + run as usize, !set);
    }
    mask
}

// SPDX-License-Identifier: Apache-2.0
//! Unpacks deflate data. Each function gives `None` for data that is malformed or cut short.

/// The longest code, in bits.
const LONGEST: usize = 15;

/// Bits, from the lowest of each byte.
struct Bits<'d> {
    data: &'d [u8],
    at: usize,
    held: u32,
    count: u32,
}

impl Bits<'_> {
    fn take(&mut self, count: u32) -> Option<u32> {
        while self.count < count {
            self.held |= u32::from(*self.data.get(self.at)?) << self.count;
            self.at += 1;
            self.count += 8;
        }
        let bits = self.held & ((1 << count) - 1);
        self.held >>= count;
        self.count -= count;
        Some(bits)
    }

    /// Leaves the rest of the byte that is begun.
    fn to_byte(&mut self) {
        self.held = 0;
        self.count = 0;
    }
}

/// A canonical Huffman code: how many codes have each length, and their symbols in order.
struct Code {
    counts: [u16; LONGEST + 1],
    symbols: Vec<u16>,
}

impl Code {
    /// The code in which each symbol has the length given for it, 0 for none.
    fn new(lengths: &[u8]) -> Option<Code> {
        let mut counts = [0u16; LONGEST + 1];
        for length in lengths {
            *counts.get_mut(usize::from(*length))? += 1;
        }
        counts[0] = 0;
        let mut symbols = Vec::new();
        for length in 1..=LONGEST {
            for (symbol, own) in (0u16..).zip(lengths) {
                if usize::from(*own) == length {
                    symbols.push(symbol);
                }
            }
        }
        // More codes than their lengths leave room for would be ambiguous.
        let mut room = 1i32;
        for count in &counts[1..] {
            room = room * 2 - i32::from(*count);
            if room < 0 {
                return None;
            }
        }
        Some(Code { counts, symbols })
    }

    fn read(&self, bits: &mut Bits) -> Option<u16> {
        let (mut code, mut first, mut index) = (0u32, 0u32, 0u32);
        for count in &self.counts[1..] {
            code |= bits.take(1)?;
            let count = u32::from(*count);
            if code < first + count {
                return self.symbols.get((index + code - first) as usize).copied();
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        None
    }
}

const LENGTHS: [(u16, u8); 29] = [
    (3, 0), (4, 0), (5, 0), (6, 0), (7, 0), (8, 0), (9, 0), (10, 0), (11, 1), (13, 1), (15, 1), (17, 1),
    (19, 2), (23, 2), (27, 2), (31, 2), (35, 3), (43, 3), (51, 3), (59, 3), (67, 4), (83, 4), (99, 4),
    (115, 4), (131, 5), (163, 5), (195, 5), (227, 5), (258, 0),
];

const DISTANCES: [(u16, u8); 30] = [
    (1, 0), (2, 0), (3, 0), (4, 0), (5, 1), (7, 1), (9, 2), (13, 2), (17, 3), (25, 3), (33, 4), (49, 4),
    (65, 5), (97, 5), (129, 6), (193, 6), (257, 7), (385, 7), (513, 8), (769, 8), (1025, 9), (1537, 9),
    (2049, 10), (3073, 10), (4097, 11), (6145, 11), (8193, 12), (12289, 12), (16385, 13), (24577, 13),
];

/// The order in which a block gives the lengths of the code for its lengths.
const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];

fn fixed() -> Option<(Code, Code)> {
    let mut lengths = [8u8; 288];
    lengths[144..256].fill(9);
    lengths[256..280].fill(7);
    Some((Code::new(&lengths)?, Code::new(&[5; 30])?))
}

/// The two codes that a block starts with.
fn dynamic(bits: &mut Bits) -> Option<(Code, Code)> {
    let literals = bits.take(5)? as usize + 257;
    let distances = bits.take(5)? as usize + 1;
    let given = bits.take(4)? as usize + 4;
    let mut lengths = [0u8; 19];
    for place in ORDER.iter().take(given) {
        *lengths.get_mut(*place)? = bits.take(3)? as u8;
    }
    let code = Code::new(&lengths)?;
    let mut lengths: Vec<u8> = Vec::new();
    while lengths.len() < literals + distances {
        let (length, times) = match code.read(bits)? {
            16 => (*lengths.last()?, 3 + bits.take(2)?),
            17 => (0, 3 + bits.take(3)?),
            18 => (0, 11 + bits.take(7)?),
            length => (length as u8, 1),
        };
        lengths.extend((0..times).map(|_| length));
    }
    if lengths.len() > literals + distances {
        return None;
    }
    let (first, second) = lengths.split_at(literals);
    Some((Code::new(first)?, Code::new(second)?))
}

/// Unpacks blocks up to the last one, and gives how many bytes of `data` they took.
fn inflate(data: &[u8], out: &mut Vec<u8>) -> Option<usize> {
    let mut bits = Bits { data, at: 0, held: 0, count: 0 };
    loop {
        let is_last = bits.take(1)? == 1;
        let (literals, distances) = match bits.take(2)? {
            0 => {
                bits.to_byte();
                let length = bits.take(16)?;
                if bits.take(16)? != length ^ 0xffff {
                    return None;
                }
                let stored = data.get(bits.at..bits.at + length as usize)?;
                out.extend_from_slice(stored);
                bits.at += length as usize;
                if is_last {
                    return Some(bits.at);
                }
                continue;
            }
            1 => fixed()?,
            2 => dynamic(&mut bits)?,
            _ => return None,
        };
        loop {
            match literals.read(&mut bits)? {
                256 => break,
                symbol @ 0..=255 => out.push(symbol as u8),
                symbol => {
                    let (length, more) = LENGTHS.get(usize::from(symbol) - 257)?;
                    let length = u32::from(*length) + bits.take(u32::from(*more))?;
                    let (distance, more) = DISTANCES.get(usize::from(distances.read(&mut bits)?))?;
                    let distance = u32::from(*distance) + bits.take(u32::from(*more))?;
                    let start = out.len().checked_sub(distance as usize)?;
                    // The two can overlap, so what this writes is read again.
                    for at in start..start + length as usize {
                        out.push(*out.get(at)?);
                    }
                }
            }
        }
        if is_last {
            return Some(bits.at);
        }
    }
}

fn checksum(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (index, entry) in (0u32..).zip(table.iter_mut()) {
        *entry = (0..8).fold(index, |crc, _| if crc & 1 == 1 { 0xedb8_8320 ^ (crc >> 1) } else { crc >> 1 });
    }
    !data.iter().fold(!0u32, |crc, byte| table[((crc ^ u32::from(*byte)) & 0xff) as usize] ^ (crc >> 8))
}

/// Unpacks a gzip file with one member.
pub fn gunzip(file: &[u8]) -> Option<Vec<u8>> {
    let [0x1f, 0x8b, 8, flags, _, _, _, _, _, _, rest @ ..] = file else { return None };
    let mut rest = rest;
    if flags & 4 != 0 {
        let [low, high, after @ ..] = rest else { return None };
        rest = after.get(usize::from(u16::from_le_bytes([*low, *high]))..)?;
    }
    // A name, then a comment, each up to a zero.
    for flag in [8, 16] {
        if flags & flag != 0 {
            let end = rest.iter().position(|byte| *byte == 0)?;
            rest = &rest[end + 1..];
        }
    }
    if flags & 2 != 0 {
        rest = rest.get(2..)?;
    }
    let mut out = Vec::new();
    let taken = inflate(rest, &mut out)?;
    let [a, b, c, d, e, f, g, h, ..] = rest.get(taken..)? else { return None };
    let is_whole = u32::from_le_bytes([*a, *b, *c, *d]) == checksum(&out)
        && u32::from_le_bytes([*e, *f, *g, *h]) == out.len() as u32;
    is_whole.then_some(out)
}

/// A gzip file with one member, which holds `data` in stored blocks.
pub fn gzip(data: &[u8]) -> Vec<u8> {
    // The method is deflate; no flags, no time, and an unknown system.
    let mut file = vec![0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 255];
    let blocks = data.len().div_ceil(0xffff).max(1);
    for block in 0..blocks {
        let rest = &data[block * 0xffff..];
        let part = &rest[..rest.len().min(0xffff)];
        let length = part.len() as u16;
        file.push(u8::from(block + 1 == blocks));
        file.extend(length.to_le_bytes());
        file.extend((!length).to_le_bytes());
        file.extend_from_slice(part);
    }
    file.extend(checksum(data).to_le_bytes());
    file.extend((data.len() as u32).to_le_bytes());
    file
}

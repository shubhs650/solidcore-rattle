// SPDX-License-Identifier: Apache-2.0
//! The fixed part of the program that `tools/parity/parity` writes: random values of a seed, and the loop
//! that prints what each call gives. The same text is compiled by rustc and by Rattle.
#![allow(unused, dead_code, clippy::all)]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Debug;
use std::io::Write;

/// A stream of random numbers, the same for the same seed.
pub struct Random {
    state: u64,
    /// What kind of numbers this case is made of.
    style: u64,
    /// Numbers to give next, which belong together.
    planned: Vec<f64>,
    /// Numbers that were given, some of which come again.
    given: Vec<f64>,
    depth: u32,
}

impl Random {
    fn new(call: u64, seed: u64) -> Random {
        let mut r = Random {
            state: call.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ seed.wrapping_mul(0xd1b5_4a32_d192_ed03),
            style: 0,
            planned: Vec::new(),
            given: Vec::new(),
            depth: 0,
        };
        r.style = r.below(10) as u64;
        r
    }

    pub fn next(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    pub fn below(&mut self, count: usize) -> usize {
        ((self.next() >> 32) * (count as u64) >> 32) as usize
    }

    fn one_in(&mut self, count: usize) -> bool {
        self.below(count) == 0
    }

    /// Between 0 and 1.
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / 9_007_199_254_740_992.0
    }

    fn fresh(&mut self) -> f64 {
        match self.style {
            // On a grid, where things coincide
            0..=2 => self.below(9) as f64 - 4.0,
            // As people type them
            3..=4 => (self.below(2001) as f64 - 1000.0) / 100.0,
            5..=6 => (self.unit() - 0.5) * 20.0,
            7 => self.unit(),
            // Beside a grid, by about a tolerance
            8 => (self.below(9) as f64 - 4.0) + (self.unit() - 0.5) * 1e-6,
            _ => match self.below(12) {
                0 => 0.0,
                1 => -0.0,
                2 => f64::INFINITY,
                3 => f64::NEG_INFINITY,
                4 => f64::NAN,
                5 => f64::MIN_POSITIVE,
                6 => 5e-324,
                7 => f64::MAX,
                8 => (self.unit() - 0.5) * 1e12,
                9 => (self.unit() - 0.5) * 1e-9,
                10 => f64::from_bits(self.next()),
                _ => (self.unit() - 0.5) * 1e200,
            },
        }
    }

    pub fn float(&mut self) -> f64 {
        if let Some(planned) = self.planned.pop() {
            return planned;
        }
        // Two or three numbers that make a unit vector
        if self.one_in(8) {
            let axis = self.below(3);
            let sign = if self.one_in(2) { 1.0 } else { -1.0 };
            if self.one_in(2) {
                for i in 0..3 {
                    self.planned.push(if i == axis { sign } else { 0.0 });
                }
            } else {
                let (a, b) = (self.unit() - 0.5, self.unit() - 0.5);
                let c = if self.one_in(2) { 0.0 } else { self.unit() - 0.5 };
                let length = (a * a + b * b + c * c).sqrt();
                if length > 0.0 {
                    self.planned.push(c / length);
                    self.planned.push(b / length);
                    self.planned.push(a / length);
                }
            }
            if let Some(planned) = self.planned.pop() {
                return planned;
            }
        }
        if !self.given.is_empty() && self.one_in(5) {
            let i = self.below(self.given.len());
            return self.given[i];
        }
        let new = self.fresh();
        self.given.push(new);
        new
    }

    fn count(&mut self) -> usize {
        self.depth += 1;
        if self.depth > 40 {
            return 0;
        }
        match self.below(12) {
            0 => 0,
            1 => 1,
            2..=8 => 2 + self.below(4),
            _ => 3 + self.below(12),
        }
    }

    /// Spoils a text in one place.
    pub fn bend(&mut self, text: &str) -> String {
        let chars: Vec<char> = text.chars().collect();
        if chars.is_empty() {
            return String::new();
        }
        let at = self.below(chars.len());
        let length = 1 + self.below(6);
        let (before, after) = (&chars[..at], &chars[(at + length).min(chars.len())..]);
        let new = ["", "0", "-", "\"", "null", "[]", "{}", "1.5", "e9", "true", ",", ":", " "][self.below(13)];
        before.iter().copied().chain(new.chars()).chain(after.iter().copied()).collect()
    }
}

/// Makes a random value, or none if the type's own functions refused all that were tried.
pub trait Vary: Sized {
    fn vary(r: &mut Random) -> Option<Self>;
}

impl Vary for f64 {
    fn vary(r: &mut Random) -> Option<f64> {
        Some(r.float())
    }
}

impl Vary for f32 {
    fn vary(r: &mut Random) -> Option<f32> {
        Some(r.float() as f32)
    }
}

macro_rules! vary_whole {
    ($($ty:ident)*) => {
        $(impl Vary for $ty {
            fn vary(r: &mut Random) -> Option<$ty> {
                Some(match r.below(40) {
                    0 => $ty::MAX,
                    1 => $ty::MIN,
                    2..=5 => r.below(60) as $ty,
                    _ => r.below(7) as $ty,
                })
            }
        })*
    };
}
vary_whole!(u8 u16 u32 u64 i8 i16 i32 i64);

/// Sizes stay small, since a huge one only runs out of memory.
impl Vary for usize {
    fn vary(r: &mut Random) -> Option<usize> {
        Some(if r.one_in(8) { r.below(60) } else { r.below(7) })
    }
}

impl Vary for isize {
    fn vary(r: &mut Random) -> Option<isize> {
        Some(r.below(13) as isize - 6)
    }
}

impl Vary for bool {
    fn vary(r: &mut Random) -> Option<bool> {
        Some(r.one_in(2))
    }
}

impl Vary for char {
    fn vary(r: &mut Random) -> Option<char> {
        let chars = ['a', 'b', 'Z', '0', '9', ' ', '-', '_', '.', '"', '\\', '\n', 'é', '≤', '\u{1f600}'];
        Some(chars[r.below(chars.len())])
    }
}

impl Vary for String {
    fn vary(r: &mut Random) -> Option<String> {
        let count = r.below(8);
        let mut text = String::new();
        for _ in 0..count {
            text.push(char::vary(r)?);
        }
        Some(text)
    }
}

impl Vary for () {
    fn vary(_: &mut Random) -> Option<()> {
        Some(())
    }
}

impl<T: Vary> Vary for Vec<T> {
    fn vary(r: &mut Random) -> Option<Vec<T>> {
        let count = r.count();
        let mut all = Vec::new();
        for _ in 0..count {
            all.push(T::vary(r)?);
        }
        Some(all)
    }
}

impl<T: Vary> Vary for Option<T> {
    fn vary(r: &mut Random) -> Option<Option<T>> {
        if r.one_in(3) { Some(None) } else { T::vary(r).map(Some) }
    }
}

impl<T: Vary, E: Vary> Vary for Result<T, E> {
    fn vary(r: &mut Random) -> Option<Result<T, E>> {
        if r.one_in(4) { E::vary(r).map(Err) } else { T::vary(r).map(Ok) }
    }
}

impl<T: Vary> Vary for Box<T> {
    fn vary(r: &mut Random) -> Option<Box<T>> {
        r.depth += 1;
        if r.depth > 60 { None } else { T::vary(r).map(Box::new) }
    }
}

impl<T: Vary, const N: usize> Vary for [T; N] {
    fn vary(r: &mut Random) -> Option<[T; N]> {
        let mut all = Vec::new();
        for _ in 0..N {
            all.push(T::vary(r)?);
        }
        all.try_into().ok()
    }
}

impl<K: Vary + Ord, V: Vary> Vary for BTreeMap<K, V> {
    fn vary(r: &mut Random) -> Option<BTreeMap<K, V>> {
        let mut map = BTreeMap::new();
        for _ in 0..r.count() {
            map.insert(K::vary(r)?, V::vary(r)?);
        }
        Some(map)
    }
}

impl<T: Vary + Ord> Vary for BTreeSet<T> {
    fn vary(r: &mut Random) -> Option<BTreeSet<T>> {
        let mut set = BTreeSet::new();
        for _ in 0..r.count() {
            set.insert(T::vary(r)?);
        }
        Some(set)
    }
}

impl<T: Vary> Vary for std::ops::Range<T> {
    fn vary(r: &mut Random) -> Option<std::ops::Range<T>> {
        Some(T::vary(r)?..T::vary(r)?)
    }
}

impl<T: Vary + 'static> Vary for &'static T {
    fn vary(r: &mut Random) -> Option<&'static T> {
        let it: &'static T = Box::leak(Box::new(T::vary(r)?));
        Some(it)
    }
}

impl<T: Vary + 'static> Vary for &'static [T] {
    fn vary(r: &mut Random) -> Option<&'static [T]> {
        let it: &'static [T] = Vec::leak(Vec::vary(r)?);
        Some(it)
    }
}

impl Vary for &'static str {
    fn vary(r: &mut Random) -> Option<&'static str> {
        let it: &'static String = Box::leak(Box::new(String::vary(r)?));
        Some(it.as_str())
    }
}

macro_rules! vary_tuple {
    ($($name:ident)*) => {
        impl<$($name: Vary),*> Vary for ($($name,)*) {
            fn vary(r: &mut Random) -> Option<($($name,)*)> {
                Some(($($name::vary(r)?,)*))
            }
        }
    };
}
vary_tuple!(A);
vary_tuple!(A B);
vary_tuple!(A B C);
vary_tuple!(A B C D);
vary_tuple!(A B C D E);

/// `{:?}` gives the shortest text that reads back as the same number, so it tells all numbers apart but
/// for the bits of a NaN.
///
/// Rattle writes `PhantomData` with no type after it, so the type is left out here.
pub fn show<T: Debug>(it: &T) -> String {
    let text = format!("{it:?}");
    let mut parts = text.split("PhantomData<");
    let mut plain = String::from(parts.next().unwrap_or_default());
    for part in parts {
        plain.push_str("PhantomData");
        let mut depth = 1;
        for (at, c) in part.char_indices() {
            match c {
                '<' => depth += 1,
                '>' => depth -= 1,
                _ => {}
            }
            if depth == 0 {
                plain.push_str(&part[at + 1..]);
                break;
            }
        }
    }
    plain
}

/// An error of `serde_json`, without the place, which this project's own doesn't always give.
pub fn plain(text: &str) -> String {
    text.split(" at line ").next().unwrap_or_default().to_owned()
}

fn hash(text: &str) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for byte in text.bytes() {
        hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

/// `FIRST_CALL FIRST_SEED END_CALL SEEDS [show]` runs the cases from the first on, in order.
///
/// A line says that a case starts, and the next how it ended, so what kills the program is known.
fn main() {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize| words.get(i).and_then(|word| word.parse::<u64>().ok()).unwrap_or(0);
    let (first_call, first_seed, end_call, seeds) = (number(0), number(1), number(2), number(3));
    let shows = words.len() > 4;
    let mut out = std::io::stdout();
    for call in first_call..end_call.min(CALLS.len() as u64) {
        let from = if call == first_call { first_seed } else { 0 };
        for seed in from..seeds {
            let _ = write!(out, "{call} {seed} ");
            let _ = out.flush();
            let mut random = Random::new(call, seed);
            let line = match (CALLS[call as usize])(&mut random) {
                None => "-".to_owned(),
                Some(text) if shows => text.replace('\n', "\\n"),
                Some(text) => format!("{:016x}", hash(&text)),
            };
            let _ = writeln!(out, "{line}");
        }
    }
}

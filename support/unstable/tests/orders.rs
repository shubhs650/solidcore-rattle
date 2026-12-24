// SPDX-License-Identifier: Apache-2.0
//! Fixed cases, and what Rust 1.99.1's own functions make of them. `tools/parity/sorts` prints these
//! numbers from the standard library, and compares many more cases.

use std::cmp::Ordering;
use unstable::Kind;

pub struct Random(pub u64);

impl Random {
    pub fn next(&mut self) -> u64 {
        // xorshift64*
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    pub fn below(&mut self, limit: u64) -> u64 {
        (self.next() >> 11) % limit
    }
}

/// Keys with few or many repeats, in different patterns.
pub fn keys(random: &mut Random, len: usize) -> Vec<u32> {
    let range = [2, 5, 40, 1000, 1 << 31][random.below(5) as usize];
    let mut keys: Vec<u32> = (0..len).map(|_| random.below(range) as u32).collect();
    match random.below(8) {
        0 => keys.sort(),
        1 => {
            keys.sort();
            keys.reverse();
        }
        2 => {
            // Sorted, but for a few.
            keys.sort();
            for _ in 0..=len / 20 {
                let (a, b) = (random.below(len as u64) as usize, random.below(len as u64) as usize);
                keys.swap(a, b);
            }
        }
        3 => {
            // An organ pipe, which is hard on some pivots.
            keys.sort();
            let half = len / 2;
            keys[half..].reverse();
        }
        _ => {}
    }
    keys
}

/// A sort or a selection of `(key, place)` pairs, given the place to select and a comparison.
pub type Run<'a> = &'a dyn Fn(&mut [(u32, u32)], Option<usize>, &mut dyn FnMut(&(u32, u32), &(u32, u32)) -> Ordering);

/// A number that stands for the order in which `run` leaves many slices, and its comparisons.
pub fn digest(cases: u64, longest: u64, run: Run<'_>) -> u64 {
    let mut random = Random(0x9E37_79B9_7F4A_7C15);
    let mut digest = 0xCBF2_9CE4_8422_2325_u64;
    let mut add = |value: u64| digest = (digest ^ value).wrapping_mul(0x100_0000_01B3);
    for case in 0..cases {
        let len = 1 + random.below(if case % 4 == 0 { longest } else { 70 }) as usize;
        let keys = keys(&mut random, len);
        let mut items: Vec<(u32, u32)> = keys.into_iter().zip(0..).collect();
        let select = (case % 2 == 0).then(|| random.below(len as u64) as usize);
        let mut comparisons = 0;
        run(&mut items, select, &mut |a, b| {
            comparisons += 1;
            a.0.cmp(&b.0)
        });
        for (_, place) in &items {
            add(u64::from(*place));
        }
        add(comparisons);
    }
    for case in 0..cases / 100 {
        let len = 100 + random.below(longest) as usize;
        let mut items: Vec<(u32, u32)> = (0..len as u32).map(|place| (0, place)).collect();
        let select = (case % 2 == 0).then(|| len / 2 + random.below(9) as usize);
        let mut adversary = Adversary { values: vec![u32::MAX; len], given: 0, candidate: 0 };
        run(&mut items, select, &mut |a, b| adversary.compare(a.1 as usize, b.1 as usize));
        for (_, place) in &items {
            add(u64::from(*place));
        }
    }
    digest
}

/// M. D. McIlroy's "A Killer Adversary for Quicksort": it decides what an element's value is only when
/// asked, so that each pivot turns out to be a bad one. So a sort reaches the steps that it falls back to.
struct Adversary {
    /// `u32::MAX` for an element that has no value yet: it is above all that have one.
    values: Vec<u32>,
    given: u32,
    candidate: usize,
}

impl Adversary {
    fn compare(&mut self, a: usize, b: usize) -> Ordering {
        if self.values[a] == u32::MAX && self.values[b] == u32::MAX {
            let lower = if a == self.candidate { a } else { b };
            self.values[lower] = self.given;
            self.given += 1;
        }
        if self.values[a] == u32::MAX {
            self.candidate = a;
        } else if self.values[b] == u32::MAX {
            self.candidate = b;
        }
        self.values[a].cmp(&self.values[b])
    }
}

fn ours(kind: Kind) -> u64 {
    digest(3000, 3000, &|items, select, compare| match select {
        Some(index) => unstable::select_nth_by(items, kind, index, compare),
        None => unstable::sort_by(items, kind, compare),
    })
}

#[test]
fn a_word_is_sorted_as_in_rust() {
    assert_eq!(ours(Kind::Word), 0x7E69_1D4A_16B7_E893);
}

#[test]
fn a_pair_is_sorted_as_in_rust() {
    assert_eq!(ours(Kind::Pair), 0xA5BF_98E9_257A_08D7);
}

#[test]
fn a_record_is_sorted_as_in_rust() {
    assert_eq!(ours(Kind::Record), 0xB1E4_8806_90E0_46E1);
}

#[test]
fn a_block_is_sorted_as_in_rust() {
    assert_eq!(ours(Kind::Block), 0x1298_3566_224E_462F);
}

#[test]
fn a_large_type_is_sorted_as_in_rust() {
    assert_eq!(ours(Kind::Large), 0xB262_E163_EC39_BA09);
}

#[test]
fn elements_need_no_clone() {
    struct Name(String);
    let mut names: Vec<Name> = (0..50).map(|i| Name(format!("{}", i * 37 % 50))).collect();
    unstable::sort_by_key(&mut names, Kind::Record, |name| name.0.clone());
    assert!(names.windows(2).all(|pair| pair[0].0 < pair[1].0));
}

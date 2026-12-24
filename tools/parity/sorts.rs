// SPDX-License-Identifier: Apache-2.0
//! Compares support/unstable with the standard library's own functions: see tools/parity/sorts.

#[path = "../../support/unstable/tests/orders.rs"]
#[allow(dead_code)]
mod orders;

use orders::digest;
use std::cmp::Ordering;
use unstable::Kind;

type Compare<'a> = &'a mut dyn FnMut(&(u32, u32), &(u32, u32)) -> Ordering;

/// Runs the standard library's function on elements of the type that `wrap` makes.
fn theirs<T>(
    items: &mut [(u32, u32)],
    select: Option<usize>,
    compare: Compare<'_>,
    wrap: impl Fn((u32, u32)) -> T,
    item: impl Fn(&T) -> (u32, u32),
) {
    let mut wrapped: Vec<T> = items.iter().map(|it| wrap(*it)).collect();
    let mut compare = |a: &T, b: &T| compare(&item(a), &item(b));
    match select {
        Some(index) => {
            wrapped.select_nth_unstable_by(index, &mut compare);
        }
        None => wrapped.sort_unstable_by(&mut compare),
    }
    for (to, from) in items.iter_mut().zip(&wrapped) {
        *to = item(from);
    }
}

/// Eight bytes, but not `Copy`.
struct NotCopy(u32, u32);

fn check<T>(
    name: &str,
    kind: Kind,
    cases: u64,
    longest: u64,
    wrap: impl Fn((u32, u32)) -> T,
    item: impl Fn(&T) -> (u32, u32),
) -> bool {
    let of = |cases, longest| digest(cases, longest, &|items, select, compare| theirs(items, select, compare, &wrap, &item));
    let ours = digest(cases, longest, &|items, select, compare| match select {
        Some(index) => unstable::select_nth_by(items, kind, index, compare),
        None => unstable::sort_by(items, kind, compare),
    });
    let same = of(cases, longest) == ours;
    println!("{name} as {kind:?}: {}; the tests' digest is {:#x}", if same { "same" } else { "DIFFERS" }, of(3000, 3000));
    same
}

fn main() {
    let number = |at: usize, or: u64| std::env::args().nth(at).map_or(or, |word| word.parse().expect("a number"));
    let (cases, longest) = (number(1, 40_000), number(2, 20_000));
    let same = std::thread::scope(|scope| {
        let all = [
            scope.spawn(move || check("8 bytes, Copy", Kind::Word, cases, longest, |it| it, |it| *it)),
            scope.spawn(move || check("8 bytes", Kind::Pair, cases, longest, |it| NotCopy(it.0, it.1), |it| (it.0, it.1))),
            scope.spawn(move || check("16 bytes, Copy", Kind::Pair, cases, longest, |it| (it, 0_u64), |it| it.0)),
            scope.spawn(move || check("32 bytes", Kind::Record, cases, longest, |it| (it, [0_u64; 3]), |it| it.0)),
            scope.spawn(move || check("80 bytes", Kind::Record, cases, longest, |it| (it, [0_u64; 9]), |it| it.0)),
            scope.spawn(move || check("88 bytes", Kind::Block, cases, longest, |it| (it, [0_u64; 10]), |it| it.0)),
            scope.spawn(move || {
                check("a Cell inside", Kind::Block, cases, longest, std::cell::Cell::new, std::cell::Cell::get)
            }),
            scope.spawn(move || check("104 bytes", Kind::Large, cases, longest, |it| (it, [0_u64; 12]), |it| it.0)),
        ];
        all.into_iter().fold(true, |same, one| one.join().expect("a comparison panicked") && same)
    });
    std::process::exit(i32::from(!same));
}

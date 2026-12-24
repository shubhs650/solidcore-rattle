// SPDX-License-Identifier: Apache-2.0 OR MIT
// Ported from the Rust standard library 1.99.1 (library/core/src/slice/sort), by the Rust project's
// developers: ipnsort and its selection, by Lukas Bergdoll and Orson Peters.
//! `sort_unstable_by` and `select_nth_unstable_by` as Rust 1.99 has them, in safe code.
//!
//! An unstable sort may leave equal elements in any order, and a selection may leave the elements on
//! each side in any order. Where solidcore reads that order, it is part of the result, so the port has to
//! make the same moves as Rust's library. These functions make the same comparisons, in the same order,
//! and the same moves.
//!
//! They move indices, and rearrange the elements at the end, so they need neither `unsafe` code nor `Clone`.
//!
//! Rust's library picks some of its steps by the type's size and by whether it is `Copy`. Rattle lays some
//! types out differently, so the caller names the steps: see [`Kind`].

use std::cmp::Ordering;

/// Which steps Rust's library takes for a type, on x86-64.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A `Copy` type of at most 8 bytes.
    Word,
    /// Any other type of at most 16 bytes, without a `Cell` or the like inside.
    Pair,
    /// One of at most 85 bytes.
    Record,
    /// One of at most 96 bytes, or a smaller one that has a `Cell` or the like inside.
    Block,
    /// A larger one.
    Large,
}

impl Kind {
    fn small_sort_threshold(self) -> usize {
        match self {
            Kind::Word | Kind::Pair | Kind::Record => 32,
            Kind::Block | Kind::Large => 16,
        }
    }
}

/// `v.sort_unstable_by(compare)`.
pub fn sort_by<T>(v: &mut [T], kind: Kind, mut compare: impl FnMut(&T, &T) -> Ordering) {
    let mut order: Vec<usize> = (0..v.len()).collect();
    let mut sorter = Sorter { less: |a, b| is_less(v, a, b, &mut compare), kind };
    sorter.sort(&mut order);
    arrange(v, order);
}

/// `v.sort_unstable_by_key(key)`.
pub fn sort_by_key<T, K: Ord>(v: &mut [T], kind: Kind, mut key: impl FnMut(&T) -> K) {
    sort_by(v, kind, |a, b| key(a).cmp(&key(b)));
}

/// `v.select_nth_unstable_by(index, compare)`, without its result.
pub fn select_nth_by<T>(v: &mut [T], kind: Kind, index: usize, mut compare: impl FnMut(&T, &T) -> Ordering) {
    assert!(index < v.len(), "partition_at_index index {index} greater than length of slice {}", v.len());
    let mut order: Vec<usize> = (0..v.len()).collect();
    let mut sorter = Sorter { less: |a, b| is_less(v, a, b, &mut compare), kind };
    sorter.select(&mut order, index);
    arrange(v, order);
}

fn is_less<T>(v: &[T], a: usize, b: usize, compare: &mut impl FnMut(&T, &T) -> Ordering) -> bool {
    compare(&v[a], &v[b]) == Ordering::Less
}

/// Moves the element at `order[i]` to `i`, for each `i`.
fn arrange<T>(v: &mut [T], mut order: Vec<usize>) {
    for start in 0..order.len() {
        // Follow the cycle that `start` is in. Its first element travels along to the last place.
        let mut at = start;
        loop {
            let from = std::mem::replace(&mut order[at], at);
            if from == start || from == at {
                break;
            }
            v.swap(at, from);
            at = from;
        }
    }
}

/// Sorts slices of indices. `less` compares the elements that two of them stand for.
struct Sorter<F> {
    less: F,
    kind: Kind,
}

impl<F: FnMut(usize, usize) -> bool> Sorter<F> {
    fn sort(&mut self, v: &mut [usize]) {
        let len = v.len();
        if len < 2 {
            return;
        }
        if len <= 20 {
            self.insertion_sort(v, 1);
            return;
        }
        let (run, was_reversed) = self.existing_run(v);
        if run == len {
            if was_reversed {
                v.reverse();
            }
            return;
        }
        let limit = 2 * (len | 1).ilog2();
        self.quicksort(v, None, limit);
    }

    /// How long the sorted run at the start is, and whether it descends.
    fn existing_run(&mut self, v: &[usize]) -> (usize, bool) {
        let mut run = 2;
        let descends = (self.less)(v[1], v[0]);
        while run < v.len() && (self.less)(v[run], v[run - 1]) == descends {
            run += 1;
        }
        (run, descends)
    }

    fn quicksort(&mut self, v: &mut [usize], ancestor: Option<usize>, limit: u32) {
        let (mut v, mut ancestor, mut limit) = (v, ancestor, limit);
        loop {
            if v.len() <= self.kind.small_sort_threshold() {
                self.small_sort(v);
                return;
            }
            if limit == 0 {
                self.heapsort(v);
                return;
            }
            limit -= 1;

            let pivot = self.choose_pivot(v);
            if let Some(smallest) = ancestor
                && !(self.less)(smallest, v[pivot])
            {
                // The pivot is the smallest element. What equals it is in place now.
                let not_greater = self.partition(v, pivot, true);
                v = &mut v[not_greater + 1..];
                ancestor = None;
                continue;
            }

            let smaller = self.partition(v, pivot, false);
            let (left, right) = v.split_at_mut(smaller);
            self.quicksort(left, ancestor, limit);
            ancestor = Some(right[0]);
            v = &mut right[1..];
        }
    }

    /// Puts the elements below the pivot first (or, with `or_equal`, those not above it), then the pivot,
    /// then the others. Returns how many come before the pivot.
    fn partition(&mut self, v: &mut [usize], pivot: usize, or_equal: bool) -> usize {
        v.swap(0, pivot);
        let (first, rest) = v.split_at_mut(1);
        let pivot = first[0];
        let mut goes_left = |it: usize| if or_equal { !(self.less)(pivot, it) } else { (self.less)(it, pivot) };
        let count = if self.kind == Kind::Large {
            partition_from_both_ends(rest, &mut goes_left)
        } else {
            partition_from_the_left(rest, &mut goes_left)
        };
        v.swap(0, count);
        count
    }

    fn choose_pivot(&mut self, v: &[usize]) -> usize {
        let eighth = v.len() / 8;
        let (a, b, c) = (0, eighth * 4, eighth * 7);
        if v.len() < 64 {
            self.median(v, a, b, c)
        } else {
            self.median_of_medians_of_three(v, a, b, c, eighth)
        }
    }

    fn median_of_medians_of_three(&mut self, v: &[usize], a: usize, b: usize, c: usize, n: usize) -> usize {
        if n * 8 < 64 {
            return self.median(v, a, b, c);
        }
        let eighth = n / 8;
        let mut inner = |at: usize| self.median_of_medians_of_three(v, at, at + eighth * 4, at + eighth * 7, eighth);
        let (a, b, c) = (inner(a), inner(b), inner(c));
        self.median(v, a, b, c)
    }

    fn median(&mut self, v: &[usize], a: usize, b: usize, c: usize) -> usize {
        let x = (self.less)(v[a], v[b]);
        let y = (self.less)(v[a], v[c]);
        if x != y {
            return a;
        }
        let z = (self.less)(v[b], v[c]);
        if z != x { c } else { b }
    }

    fn heapsort(&mut self, v: &mut [usize]) {
        let len = v.len();
        for i in (0..len + len / 2).rev() {
            let node = if i >= len {
                i - len
            } else {
                v.swap(0, i);
                0
            };
            self.sift_down(&mut v[..i.min(len)], node);
        }
    }

    fn sift_down(&mut self, v: &mut [usize], node: usize) {
        let mut node = node;
        loop {
            let mut child = 2 * node + 1;
            if child >= v.len() {
                break;
            }
            if child + 1 < v.len() && (self.less)(v[child], v[child + 1]) {
                child += 1;
            }
            if !(self.less)(v[node], v[child]) {
                break;
            }
            v.swap(node, child);
            node = child;
        }
    }

    /// Sorts `v`, whose first `sorted` elements are in order.
    fn insertion_sort(&mut self, v: &mut [usize], sorted: usize) {
        for tail in sorted..v.len() {
            self.insert_tail(&mut v[..=tail]);
        }
    }

    /// Moves the last element to its place among the others, which are in order.
    fn insert_tail(&mut self, v: &mut [usize]) {
        let mut gap = v.len() - 1;
        let moved = v[gap];
        while gap > 0 && (self.less)(moved, v[gap - 1]) {
            v[gap] = v[gap - 1];
            gap -= 1;
        }
        v[gap] = moved;
    }

    fn small_sort(&mut self, v: &mut [usize]) {
        if v.len() < 2 {
            return;
        }
        match self.kind {
            Kind::Word => self.small_sort_network(v),
            Kind::Pair | Kind::Record => self.small_sort_general(v),
            Kind::Block | Kind::Large => self.insertion_sort(v, 1),
        }
    }

    fn small_sort_general(&mut self, v: &mut [usize]) {
        let len = v.len();
        let half = len / 2;
        let sorted = if self.kind == Kind::Pair && len >= 16 {
            self.sort_eight(&mut v[..8]);
            self.sort_eight(&mut v[half..half + 8]);
            8
        } else if len >= 8 {
            self.sort_four(&mut v[..4]);
            self.sort_four(&mut v[half..half + 4]);
            4
        } else {
            1
        };
        let (left, right) = v.split_at_mut(half);
        self.insertion_sort(left, sorted);
        self.insertion_sort(right, sorted);
        self.merge_halves(v);
    }

    fn small_sort_network(&mut self, v: &mut [usize]) {
        let len = v.len();
        if len < 18 {
            self.sort_by_network(v);
            return;
        }
        let (left, right) = v.split_at_mut(len / 2);
        self.sort_by_network(left);
        self.sort_by_network(right);
        self.merge_halves(v);
    }

    fn sort_by_network(&mut self, v: &mut [usize]) {
        let (network, sorted): (&[(usize, usize)], usize) = match v.len() {
            13.. => (&NETWORK_OF_13, 13),
            9..=12 => (&NETWORK_OF_9, 9),
            _ => (&[], 1),
        };
        for &(a, b) in network {
            if (self.less)(v[b], v[a]) {
                v.swap(a, b);
            }
        }
        self.insertion_sort(v, sorted);
    }

    fn sort_four(&mut self, v: &mut [usize]) {
        let (a, b) = if (self.less)(v[1], v[0]) { (v[1], v[0]) } else { (v[0], v[1]) };
        let (c, d) = if (self.less)(v[3], v[2]) { (v[3], v[2]) } else { (v[2], v[3]) };
        let c_first = (self.less)(c, a);
        let b_last = (self.less)(d, b);
        let (min, max) = (if c_first { c } else { a }, if b_last { b } else { d });
        let left = match (c_first, b_last) {
            (true, _) => a,
            (false, true) => c,
            (false, false) => b,
        };
        let right = match (c_first, b_last) {
            (_, true) => d,
            (true, false) => b,
            (false, false) => c,
        };
        let (low, high) = if (self.less)(right, left) { (right, left) } else { (left, right) };
        v.copy_from_slice(&[min, low, high, max]);
    }

    fn sort_eight(&mut self, v: &mut [usize]) {
        let (left, right) = v.split_at_mut(4);
        self.sort_four(left);
        self.sort_four(right);
        self.merge_halves(v);
    }

    /// Merges the two halves, each in order, from both ends at once.
    fn merge_halves(&mut self, v: &mut [usize]) {
        let from = v.to_vec();
        let (len, half) = (v.len(), v.len() / 2);
        let (mut left, mut right) = (0, half);
        // One past the last ones that are left.
        let (mut left_end, mut right_end) = (half, len);
        for i in 0..half {
            if (self.less)(from[right], from[left]) {
                v[i] = from[right];
                right += 1;
            } else {
                v[i] = from[left];
                left += 1;
            }
            if (self.less)(from[right_end - 1], from[left_end - 1]) {
                v[len - 1 - i] = from[left_end - 1];
                left_end -= 1;
            } else {
                v[len - 1 - i] = from[right_end - 1];
                right_end -= 1;
            }
        }
        if len % 2 == 1 {
            if left < left_end {
                v[half] = from[left];
                left += 1;
            } else {
                v[half] = from[right];
                right += 1;
            }
        }
        assert!(
            left == left_end && right == right_end,
            "user-provided comparison function does not correctly implement a total order"
        );
    }

    fn select(&mut self, v: &mut [usize], index: usize) {
        if index == v.len() - 1 {
            let max = self.max_index(v);
            v.swap(max, index);
        } else if index == 0 {
            let min = self.min_index(v);
            v.swap(min, index);
        } else {
            self.select_loop(v, index);
        }
    }

    fn select_loop(&mut self, v: &mut [usize], index: usize) {
        let (mut v, mut index, mut ancestor) = (v, index, None);
        for _ in 0..16 {
            if v.len() <= 16 {
                self.insertion_sort(v, 1);
                return;
            }
            let pivot = self.choose_pivot(v);
            if let Some(smallest) = ancestor
                && !(self.less)(smallest, v[pivot])
            {
                let done = self.partition(v, pivot, true) + 1;
                if done > index {
                    return;
                }
                v = &mut v[done..];
                index -= done;
                ancestor = None;
                continue;
            }
            let smaller = self.partition(v, pivot, false);
            match smaller.cmp(&index) {
                Ordering::Less => {
                    ancestor = Some(v[smaller]);
                    v = &mut v[smaller + 1..];
                    index -= smaller + 1;
                }
                Ordering::Greater => v = &mut v[..smaller],
                Ordering::Equal => return,
            }
        }
        if v.len() <= 16 {
            self.insertion_sort(v, 1);
            return;
        }
        self.median_of_medians(v, index);
    }

    fn min_index(&mut self, v: &[usize]) -> usize {
        (1..v.len()).fold(0, |best, i| if (self.less)(v[i], v[best]) { i } else { best })
    }

    fn max_index(&mut self, v: &[usize]) -> usize {
        (1..v.len()).fold(0, |best, i| if (self.less)(v[best], v[i]) { i } else { best })
    }

    fn median_of_medians(&mut self, v: &mut [usize], k: usize) {
        let (mut v, mut k) = (v, k);
        loop {
            if v.len() <= 16 {
                self.insertion_sort(v, 1);
                return;
            }
            if k == v.len() - 1 {
                let max = self.max_index(v);
                v.swap(max, k);
                return;
            }
            if k == 0 {
                let min = self.min_index(v);
                v.swap(min, k);
                return;
            }
            let pivot = self.median_of_ninthers(v);
            match pivot.cmp(&k) {
                Ordering::Equal => return,
                Ordering::Greater => v = &mut v[..pivot],
                Ordering::Less => {
                    v = &mut v[pivot + 1..];
                    k -= pivot + 1;
                }
            }
        }
    }

    fn median_of_ninthers(&mut self, v: &mut [usize]) -> usize {
        let len = v.len();
        let count = match len {
            ..=1024 => len / 12,
            ..=131_072 => len / 64,
            _ => len / 1024,
        };
        let pivot = count / 2;
        let low = len / 2 - pivot;
        let high = count + low;
        let gap = (len - 9 * count) / 4;
        let mut a = low - 4 * count - gap;
        let mut b = high + gap;
        for i in low..high {
            self.ninther(v, [a, i - count, b, a + 1, i, b + 1, a + 2, i + count, b + 2]);
            a += 3;
            b += 3;
        }
        self.median_of_medians(&mut v[low..low + count], pivot);
        self.partition(v, low + pivot, false)
    }

    /// Moves the median of nine elements to the fifth place, and parts the others around it.
    fn ninther(&mut self, v: &mut [usize], places: [usize; 9]) {
        let [a, b, c, d, e, f, g, h, i] = places;
        let mut b = self.median_index(v, a, b, c);
        let mut h = self.median_index(v, g, h, i);
        let (mut d, mut f) = (d, f);
        if (self.less)(v[h], v[b]) {
            (b, h) = (h, b);
        }
        if (self.less)(v[f], v[d]) {
            (d, f) = (f, d);
        }
        if !(self.less)(v[e], v[d]) {
            if (self.less)(v[f], v[e]) {
                d = f;
            } else {
                if (self.less)(v[e], v[b]) {
                    v.swap(e, b);
                } else if (self.less)(v[h], v[e]) {
                    v.swap(e, h);
                }
                return;
            }
        }
        if (self.less)(v[d], v[b]) {
            d = b;
        } else if (self.less)(v[h], v[d]) {
            d = h;
        }
        v.swap(d, e);
    }

    fn median_index(&mut self, v: &[usize], a: usize, b: usize, c: usize) -> usize {
        let (a, c) = if (self.less)(v[c], v[a]) { (c, a) } else { (a, c) };
        if (self.less)(v[c], v[b]) {
            c
        } else if (self.less)(v[b], v[a]) {
            a
        } else {
            b
        }
    }
}

/// Rust's branchless partition for small types: the first element waits outside, and leaves a gap.
fn partition_from_the_left(v: &mut [usize], goes_left: &mut impl FnMut(usize) -> bool) -> usize {
    let Some(&waiting) = v.first() else { return 0 };
    let (mut count, mut gap) = (0, 0);
    for at in 1..v.len() {
        let it = v[at];
        let left = goes_left(it);
        v[gap] = v[count];
        v[count] = it;
        gap = at;
        count += usize::from(left);
    }
    let left = goes_left(waiting);
    v[gap] = v[count];
    v[count] = waiting;
    count + usize::from(left)
}

/// Its partition for large types.
fn partition_from_both_ends(v: &mut [usize], goes_left: &mut impl FnMut(usize) -> bool) -> usize {
    if v.is_empty() {
        return 0;
    }
    // Where the last moved element was, and the first element that was moved out.
    let mut gap: Option<(usize, usize)> = None;
    let (mut left, mut right) = (0, v.len());
    loop {
        while left < right && goes_left(v[left]) {
            left += 1;
        }
        loop {
            right -= 1;
            if left >= right || goes_left(v[right]) {
                break;
            }
        }
        if left >= right {
            break;
        }
        let waiting = match gap {
            Some((at, waiting)) => {
                v[at] = v[left];
                waiting
            }
            None => v[left],
        };
        gap = Some((right, waiting));
        v[left] = v[right];
        left += 1;
    }
    if let Some((at, waiting)) = gap {
        v[at] = waiting;
    }
    left
}

const NETWORK_OF_9: [(usize, usize); 25] = [
    (0, 3), (1, 7), (2, 5), (4, 8), (0, 7), (2, 4), (3, 8), (5, 6), (0, 2),
    (1, 3), (4, 5), (7, 8), (1, 4), (3, 6), (5, 7), (0, 1), (2, 4), (3, 5),
    (6, 8), (2, 3), (4, 5), (6, 7), (1, 2), (3, 4), (5, 6),
];

const NETWORK_OF_13: [(usize, usize); 45] = [
    (0, 12), (1, 10), (2, 9), (3, 7), (5, 11), (6, 8), (1, 6), (2, 3), (4, 11),
    (7, 9), (8, 10), (0, 4), (1, 2), (3, 6), (7, 8), (9, 10), (11, 12), (4, 6),
    (5, 9), (8, 11), (10, 12), (0, 5), (3, 8), (4, 7), (6, 11), (9, 10), (0, 1),
    (2, 5), (6, 9), (7, 8), (10, 11), (1, 3), (2, 4), (5, 6), (9, 10), (1, 2),
    (3, 4), (5, 7), (6, 8), (2, 3), (4, 5), (6, 7), (8, 9), (3, 4), (5, 6),
];

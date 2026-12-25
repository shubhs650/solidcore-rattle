// SPDX-License-Identifier: Apache-2.0
//! Whether a surface of triangles closes.
//!
//! `closed.rt` is this file with contracts, for Rattle; `closed.rustc.rs` is the same without them, for rustc.
//! `port check` compares the two.

use std::cmp::Ordering;

/// A side of a triangle as the triangle runs along it: from one corner to another, with the node in its middle.
#[derive(Clone, Copy)]
struct Side {
    from: u32,
    to: u32,
    middle: u32,
}

/// Whether the triangles run along each side as often one way as the other, with the same middle node, so that the
/// surface has no border. That `true` means this is proved.
pub fn closes(triangles: &[[u32; 6]]) -> bool {
    let mut there = sides(triangles);
    let mut back = turned(&there);
    there.sort_unstable_by(order);
    back.sort_unstable_by(order);
    are_same(&there, &back)
}

fn sides(triangles: &[[u32; 6]]) -> Vec<Side> {
    let mut sides = Vec::new();
    for triangle in triangles {
        sides.push(Side { from: triangle[0], to: triangle[1], middle: triangle[3] });
        sides.push(Side { from: triangle[1], to: triangle[2], middle: triangle[4] });
        sides.push(Side { from: triangle[2], to: triangle[0], middle: triangle[5] });
    }
    sides
}

fn turned(sides: &[Side]) -> Vec<Side> {
    let mut turned = Vec::new();
    for side in sides {
        turned.push(Side { from: side.to, to: side.from, middle: side.middle });
    }
    turned
}

fn order(a: &Side, b: &Side) -> Ordering {
    (a.from, a.to, a.middle).cmp(&(b.from, b.to, b.middle))
}

fn are_same(a: &[Side], b: &[Side]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    for index in 0..a.len() {
        let (one, other) = (a[index], b[index]);
        if one.from != other.from || one.to != other.to || one.middle != other.middle {
            return false;
        }
    }
    true
}

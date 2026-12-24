// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::spatial` has in this crate, besides all that the crates below have under this name.

use crate::geom::extent3d::Extent3d;
use crate::math::Point3;

#[derive(Clone)]
pub struct Entry {
    pub ordinal: usize,
    pub bbox: Extent3d,
}
pub struct Node {
    pub bbox: Extent3d,
    pub children: Option<(usize, usize)>,
    pub entries: Vec<usize>,
}

pub struct SpatialIndex {
    pub entries: Vec<Entry>,
    pub nodes: Vec<Node>,
    pub unbounded: Vec<usize>,
    pub len: usize,
}

pub fn finite(b: &Extent3d) -> bool {
    (0..3).all(|axis| {
        b.min_at(axis).is_finite() && b.max_at(axis).is_finite() && b.min_at(axis) <= b.max_at(axis)
    })
}
impl SpatialIndex {
    fn select(&self, keep: impl Fn(&Extent3d) -> bool) -> Vec<usize> {
        let mut result = self.unbounded.clone();
        let mut pending = Vec::new();
        if !self.nodes.is_empty() {
            pending.push(0);
        }
        while let Some(i) = pending.pop() {
            let Some(n) = self.nodes.get(i) else {
                continue;
            };
            if !keep(&n.bbox) {
                continue;
            }
            if let Some((left, right)) = n.children {
                pending.push(right);
                pending.push(left);
            } else {
                for &i in &n.entries {
                    if let Some(e) = self.entries.get(i) {
                        if keep(&e.bbox) {
                            result.push(e.ordinal);
                        }
                    }
                }
            }
        }
        result.sort_unstable();
        result
    }
    pub fn boxes_in_box(&self, bbox: &Extent3d, tol: f64) -> Vec<usize> {
        if !finite(bbox) || !tol.is_finite() || tol < 0.0 {
            return (0..self.len).collect();
        }
        self.select(|node| !bbox.are_disjoint(node, tol))
    }
    pub fn near_point(&self, p: Point3, tol: f64) -> Vec<usize> {
        if ![p.x, p.y, p.z, tol].iter().all(|x| x.is_finite()) || tol < 0.0 {
            return (0..self.len).collect();
        }
        self.select(|b| {
            (0..3).all(|axis| {
                let q = match axis {
                    0 => p.x,
                    1 => p.y,
                    _ => p.z,
                };
                !((q > b.max_at(axis) && q - b.max_at(axis) > tol)
                    || (q < b.min_at(axis) && b.min_at(axis) - q > tol))
            })
        })
    }
}

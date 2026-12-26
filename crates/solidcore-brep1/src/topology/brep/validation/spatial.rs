// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Call-local spatial candidates. Iterative balanced construction and traversal;
//! no recursion. Native predicates still decide acceptance, in original order.
pub(crate) use ::solidcore_geometry1::topology::brep::validation::spatial::*;
use crate::geom::extent3d::Extent3d;
use crate::math::Point3;
/// Methods of [`SpatialIndex`] that need more than its own crate has.
pub trait SpatialIndexInBrep1: Sized {
    fn new(boxes: impl IntoIterator<Item = Option<Extent3d>>) -> Self;
}

impl SpatialIndexInBrep1 for SpatialIndex {
    fn new(boxes: impl IntoIterator<Item = Option<Extent3d>>) -> Self {
        let mut entries = Vec::new();
        let mut unbounded = Vec::new();
        let mut len = 0;
        for (ordinal, bbox) in boxes.into_iter().enumerate() {
            len += 1;
            if let Some(bbox) = bbox.filter(finite) {
                entries.push(Entry { ordinal, bbox });
            } else {
                unbounded.push(ordinal);
            }
        }
        let mut out = Self {
            entries,
            nodes: Vec::new(),
            unbounded,
            len,
        };
        if out.entries.is_empty() {
            return out;
        }
        let bounds = out.entries.iter().skip(1).fold(
            out.entries.first().map_or_else(Extent3d::new, |e| e.bbox),
            |b, e| b.union(&e.bbox),
        );
        out.nodes.push(Node {
            bbox: bounds,
            children: None,
            entries: Vec::new(),
        });
        let mut pending = vec![(0, 0, out.entries.len(), 0)];
        while let Some((node, begin, end, axis)) = pending.pop() {
            if end - begin <= 8 {
                if let Some(n) = out.nodes.get_mut(node) {
                    n.entries.extend(begin..end);
                }
                continue;
            }
            if let Some(slice) = out.entries.get_mut(begin..end) {
                slice.sort_by(|a, b| {
                    a.bbox
                        .min_at(axis)
                        .total_cmp(&b.bbox.min_at(axis))
                        .then(a.ordinal.cmp(&b.ordinal))
                });
            }
            let mid = begin + (end - begin) / 2;
            let left = out.nodes.len();
            for (start, stop) in [(begin, mid), (mid, end)] {
                let bbox = out
                    .entries
                    .get(start)
                    .map_or_else(Extent3d::new, |e| e.bbox);
                let bbox = out
                    .entries
                    .get(start + 1..stop)
                    .unwrap_or_default()
                    .iter()
                    .fold(bbox, |b, e| b.union(&e.bbox));
                out.nodes.push(Node {
                    bbox,
                    children: None,
                    entries: Vec::new(),
                });
            }
            if let Some(n) = out.nodes.get_mut(node) {
                n.children = Some((left, left + 1));
            }
            pending.push((left + 1, mid, end, (axis + 1) % 3));
            pending.push((left, begin, mid, (axis + 1) % 3));
        }
        out
    }
}

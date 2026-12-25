// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::edge_along_face` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;

use crate::curve::curve::p2::CurveKind;
use crate::error::Result;
use crate::geom::tol::LARGE_SMALL_SIZE_RATIO;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, ClassObject, PointClassType};
use crate::kernel::Kernel;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face;
use crate::topology::{edge, Brep, EdgeId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;

pub const OP: &str = "boolean::topology_intersector::edge_along_face::merge_runs_beside_edges";

/// The tolerance the rule may give an edge, in body tolerances: half of
/// [`LARGE_SMALL_SIZE_RATIO`] (module docs, "The limit").
pub const LIMIT: f64 = 0.5 * LARGE_SMALL_SIZE_RATIO;

/// The edge a classification object names (an edge or its use), with its B-rep.
pub fn edge_of<O: ClassObject + 'static>(g: &impl ClassGeometry<O>, o: O) -> Option<(&Brep, EdgeId)> {
    match g.topology_entity(o)? {
        (b, EntityRef::Edge(e)) => Some((b, e)),
        (b, EntityRef::Edgeuse(eu)) => Some((b, eu1::edge(b, eu).ok()??)),
        _ => None,
    }
}

/// Whether handles `a` and `b` name one edge of one B-rep.
pub fn same_edge<O: ClassObject + 'static>(g: &impl ClassGeometry<O>, a: O, b: O) -> bool {
    match (edge_of(g, a), edge_of(g, b)) {
        (Some((ba, ea)), Some((bb, eb))) => core::ptr::eq(core::ptr::from_ref(ba), core::ptr::from_ref(bb)) && ea == eb,
        _ => false,
    }
}

/// One side's classifications of a face pair: the first face's or the second's.
pub fn side_classes<O>(pair: &FacePairIntersection<O>, second: bool) -> &[CurveClassification<O>] {
    if second {
        &pair.3.cc2
    } else {
        &pair.3.cc1
    }
}

/// The handle an edge was first listed under, and the face pairs that cut one of its
/// faces, each with whether the other operand's face is exact.
pub type EdgePairs<O> = (O, Vec<(usize, bool)>);

/// An interval to classify as on its edge: the pair, the curve, the interval, and the
/// parameters on the edge its two ends drop onto.
pub type Run = (usize, usize, usize, [f64; 2]);

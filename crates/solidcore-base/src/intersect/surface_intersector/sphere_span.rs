// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::sphere_span` has in this crate, besides all that the crates below have under this name.


use std::collections::VecDeque;

use crate::blend::fillet_section::interval::Ivl;
use crate::geom::vector3d::Vec3;

/// Why [`sphere_span_image`] gave no certificate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// At some parameter the image is farther from the 3D span than the tolerance: the
    /// enclosure of the distance there lies wholly over it.
    Off,
    /// A piece at the deepest bisection ([`MAX_DEPTH`]) did not certify.
    Depth,
    /// An enclosure failed: the net has no NURBS data, a weight's enclosure was not
    /// positive, or the net is not C¹ across a knot of full multiplicity (or is
    /// discontinuous across one of higher multiplicity).
    Enclosure,
}

/// Why [`fit_monotone_sweep`] refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepRefusal {
    /// A refitted span's image is not certified within the tolerance of its 3D span
    /// ([`sphere_bezier_image`]), for the reason given.
    Off(Refusal),
    /// A refitted span still turns back in the sweep coordinate: its rounded enclosures
    /// could not certify it.
    TurnsBack,
    /// A handle of a joint whose factor is 0 (a chain end included) falls on the joint
    /// point (no offset left across the sweep either): the trim would have a zero
    /// derivative there.
    Degenerate,
    /// The chains of control points do not hold whole cubic spans of the same count.
    Shape,
}

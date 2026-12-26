// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Geometric continuity of order `n` (G0 … G4) between two surfaces that share a curve, in the
//! linkage-curve formulation (moved to [`solidcore_nurbs::form_fill::linkage`], which documents it).
//! The kernel keeps [`surface_jet`], which reads a surface through its evaluator, and
//! [`from_partials`] in its vectors.
pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;

use solidcore_nurbs::plan::partials::MAX_PARTIAL_ORDER;

use crate::Vec3;

/// A surface's partial derivatives on the kernel's vector, as [`SurfaceEval::partials`] gives them.
pub type Partials = [[Vec3; MAX_PARTIAL_ORDER + 1]; MAX_PARTIAL_ORDER + 1];

pub(crate) use solidcore_nurbs::form_fill::linkage::{Jet, Target, MAX_CONTINUITY};

const _: () = assert!(MAX_CONTINUITY == MAX_PARTIAL_ORDER);

/// Height jet from the source surface's exact partial derivative data
/// ([`solidcore_nurbs::form_fill::linkage::from_partials`]).
pub fn from_partials(d: &Partials, n: Vec3, w: Vec3, order: usize) -> Option<Jet> {
    solidcore_nurbs::form_fill::linkage::from_partials(
        &d.map(|row| row.map(Vec3::to_array)),
        n.to_array(),
        w.to_array(),
        order,
    )
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::section_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};

/// Which open cross-sections of a blend to turn round, given each one's first and last point in
/// the blend's order (`ends`), so that each runs the way the one before it runs once that one is
/// turned: a blend joins its sections' stations in order, so a section drawn the other way round
/// would twist the blend through itself. The first stays; a later one is turned where its ends
/// lie further from the one before's as they are than crosswise (`|s - s'| + |e - e'|` greater
/// than `|s - e'| + |e - s'|`, `s'` and `e'` the one before's ends once turned); a tie keeps it.
///
/// # Errors
/// `InvalidInput` for a point not finite; `Unsupported` for a closed section, its ends within the
/// kernel's zone tolerance of each other (where two points are one): it has no ends to pair, and
/// its winding and seam would have to be matched, which a turn does not do.
pub fn open_section_turns(k: &crate::kernel::Kernel, ends: &[[Point3; 2]]) -> Result<Vec<bool>> {
    let invalid = |reason| SolidError::invalid_input(OP_TURNS, reason);
    let zone = crate::geom::tol::zone_tol_3d(k, crate::geom::tol::SmallTopoType::NormalSize);
    let mut out = Vec::new();
    let mut before: Option<[Point3; 2]> = None;
    for &[s, e] in ends {
        if !(finite(s) && finite(e)) {
            return Err(invalid("a section end that is not finite"));
        }
        if s.distance(e) <= zone {
            return Err(SolidError::Unsupported {
                operation: OP_TURNS,
                reason: "a closed section: its winding and seam are not matched by a turn",
            });
        }
        let turn = before.is_some_and(|[ps, pe]| {
            s.distance(ps) + e.distance(pe) > s.distance(pe) + e.distance(ps)
        });
        before = Some(if turn { [e, s] } else { [s, e] });
        out.push(turn);
    }
    Ok(out)
}

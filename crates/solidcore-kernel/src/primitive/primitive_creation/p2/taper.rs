// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p2::taper` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::primitive::primitive_creation::p2::taper::*;

use super::taper_walls::{
    circle_closing_at_apex, curvature_keeping_walls, has_corner, lines_and_arcs, CornerRefusal,
    TaperCornerRefusal, WallsInput,
};
use super::{as_bspline, PrimitiveCreationAccess};
use crate::curve::composite_curve::{
    CompositeCurve, OffsetCornerType, OffsetDirection, OffsetMapAttribute, OffsetParams,
    OffsetPiece,
};
use crate::curve::curve::p3::{compute_crvs_normal, crvs_fix_gaps};
use crate::curve::curve::p4::fix_chain_curves_list;
use crate::curve::curve::p5::crvs_cleanup;
use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::primitive::primitive_creation::p1::PrimitiveCreation;
use crate::primitive::primitive_creation::p3::{
    ruled_wall_from_offset, OffsetRuleOptions, RuledWall,
};
use crate::surface::surface::Surface;
use crate::topology::BrepId;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn split_curves_are_found_among_the_segments_by_interval_and_ends() -> Result<()> {
        let a = BSplineCurve::create_line_segment(3, Vec3::ZERO, Vec3::X)?;
        let b = BSplineCurve::create_line_segment(3, Vec3::X, Vec3::X + Vec3::Y)?;
        let reversed = BSplineCurve::create_line_segment(3, Vec3::X, Vec3::ZERO)?;
        assert!(same_curve(&a, &a.clone()));
        assert!(!same_curve(&a, &b));
        assert!(!same_curve(&a, &reversed));

        // the composite holds the segments in its own order; the link reads the
        // segment's current state, else the split curve's
        let split = vec![a.clone(), b.clone()];
        let mut generators = vec![b.clone(), a.clone()];
        let links = [Some(1), Some(0)];
        let before = current_curve(&split, links, &generators, 0)?;
        assert_eq!(before.map(|(i, _)| (i.min(), i.max())), Some((0.0, 1.0)));
        let mut edited = BSplineCurve::create_line_segment(3, Vec3::ZERO, Vec3::X)?;
        edited.edit_parameterization(&Extent1d::from_min_max(2.0, 5.0))?;
        if let Some(target) = generators.get_mut(1) {
            *target = edited;
        }
        let after = current_curve(&split, links, &generators, 0)?;
        assert_eq!(after.map(|(i, _)| (i.min(), i.max())), Some((2.0, 5.0)));
        assert!(current_curve(&split, [None, None], &generators, 2)?.is_none());
        Ok(())
    }
}

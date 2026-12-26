// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{
    ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NOT_CONVERGING, SM_ERR_NULL_POINTER,
};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    directional_derivs, is_dog_leg, line_point_distance, vec_lin_comb_two_vectors,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::SolutionArray;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, max3, rad_to_deg, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p2::{drop_vectors, SurfaceKind};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::ObjectHandle;

use super::boundary_moves::{fix_boundary_curves_bounded, MoveBound};
use super::knot_lines::KnotLines;
use super::p1::{fix_boundary_curves, DropPt, SM_ERR_OUTSIDE_OF_DOMAIN, SM_SUCCESS};

/// `SM_ERR_INVALID_INPUT` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_INVALID_INPUT;

/// `SM_ERR_NOT_WITHIN_TOLERANCE` (`SmMessages.h`): the curve point is not on the
/// surface normal line at its drop point.
pub(crate) use crate::error::SM_ERR_NOT_WITHIN_TOLERANCE;

/// `SM_ERR_BAD_SURFACE_POINT` (`SmMessages.h`): the span start is outside the domain.
pub(crate) use crate::error::SM_ERR_BAD_SURFACE_POINT;

/// `SM_ERR_BAD_TANGENT_DROP` (`SmMessages.h`): the curve tangent dropped to a surface
/// tangent that is not parallel to it.
pub(crate) use crate::error::SM_ERR_BAD_TANGENT_DROP;

/// How a traced UV polynomial may be changed before it is stored.
#[derive(Clone, Copy)]
pub enum BoundaryPolicy<'a> {
    /// The original boundary fix-up, for surfaces without a procedural definition.
    Unbounded,
    /// Boundary moves enclosed on the surface's net.
    Bounded(&'a Kernel, &'a MoveBound),
    /// Keep the Hermite jets and prove the whole polynomial stays in the domain.
    Preserve,
}

/// Flush with an explicit construction policy, including an unchanged, domain-proved
/// Hermite polynomial for a surface evaluated from its procedural definition.
pub fn flush_curve_with_policy(
    uv_domain: &Extent2d,
    ctrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    uv_tol_x: f64,
    uv_tol_y: f64,
    curves: &mut Vec<BSplineCurve>,
    fix_bc_change: &mut bool,
    policy: BoundaryPolicy<'_>,
) -> Result<()> {
    // no work: no knots
    let num_knots = knots.len();
    if num_knots == 0 {
        return Ok(());
    }

    #[cfg(feature = "test-support")]
    if let Some((_, reason)) = REFUSE_AFTER_PIECE
        .get()
        .filter(|(count, _)| *count == curves.len())
    {
        REFUSE_AFTER_PIECE.set(None);
        return Err(SolidError::intersect(OP_ADD, reason));
    }

    // postprocess the curve (not upstream: bounded moves where the surface allows it)
    let fixed = match policy {
        BoundaryPolicy::Bounded(k, b) => {
            let fixed =
                fix_boundary_curves_bounded(k, ctrl_poly, knots, uv_domain, uv_tol_x, uv_tol_y, b)?;
            b.clear_proved_span();
            fixed
        }
        BoundaryPolicy::Unbounded => fix_boundary_curves(ctrl_poly, uv_domain, uv_tol_x, uv_tol_y)?,
        BoundaryPolicy::Preserve => {
            prove_uv_domain(ctrl_poly, uv_domain)?;
            false
        }
    };
    if fixed {
        *fix_bc_change = true;
    }

    // for every knot - set knot multiplicy = [ 4 3 3 ... 4]
    let mut knot_mult: Vec<usize> = knots.iter().map(|_| 3).collect();
    if let Some(m) = knot_mult.first_mut() {
        *m = 4;
    }
    if let Some(m) = knot_mult.last_mut() {
        *m = 4;
    }

    // create degree 3 piecewise BSpline (C1 at a knot whose two spans share their
    // tangent; a corner where they do not, on a C0 knot line of the surface)
    let new_bsp = BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: 3,
        control_points: ctrl_poly,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &knot_mult,
        knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;

    // set output
    curves.push(new_bsp);
    knots.clear();
    ctrl_poly.clear();

    // all done
    Ok(())
}

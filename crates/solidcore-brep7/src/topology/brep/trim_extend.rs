// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::trim_extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep5::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep6::topology::brep::trim_extend::*;

pub mod curved;

use std::collections::BTreeMap;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::api_intersectors::intersect_curves;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::primitive::api_curves::create_line_segment;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::validation::{check_brep_with_keys, CheckLevel};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::{Brep, EdgeId, FaceId};
use crate::EntityRef;

/// Face `f` of `b`, on a plane, with its edge `e` (on
/// its outer loop) moved `distance` outward within the plane and its neighbouring edges carried
/// along their end tangents to meet it (module docs), as a new one-face body. `b` is unchanged.
///
/// # Errors
///
/// - `InvalidInput`: a distance not finite and positive; `e` not an edge of `f`'s outer loop;
/// - `Unsupported`: a surface that does not reach past its trims
///   ([`Surface::reaches_past_trims`]), a vertex loop, an edge curve
///   that cannot be offset, a neighbour that never meets the moved edge (it leaves the corner
///   along the edge's own line, or at a reflex corner into the face), neighbours that cross
///   before the distance, a moved edge that crosses the face's other edges or that the kernel's
///   check refuses;
/// - `NotConverged`: a spline edge whose offset is not within a tenth of the tolerance;
/// - those of the curve, intersection and face constructors.
pub fn extend_trim(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
    e: EdgeId,
    distance: f64,
) -> Result<TrimExtension> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a distance not finite and positive",
        ));
    }
    let g = grown(k, b, f, e, Move::By(distance))?;
    let mut nb = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    nb.set_tolerance(g.tol);
    let Built { face, edges, added } = build_into(k, &mut nb, g)?;
    let check = check_brep_with_keys(k, &mut nb, CheckLevel::Level2, &notify_ref)?;
    if !check.is_valid() {
        return Err(unsupported(
            "the extended trim crosses the face's other edges or is not valid",
        ));
    }
    Ok(TrimExtension {
        brep: nb,
        face,
        edges,
        added,
    })
}

/// Face `f` of `b`, on a plane, with its straight edge `e` (on its outer loop) moved outward,
/// parallel, until it passes through `through`, its neighbouring edges carried along their end
/// tangents to meet it, as [`extend_trim`] moves it by a distance: the trim grown to a corner
/// another face has moved to (an arch's leg grown to meet its extended top). One of the carried
/// neighbours must meet the moved edge at `through`, within ten of the body's tolerance. `b` is
/// unchanged.
///
/// # Errors
///
/// As [`extend_trim`], and `Unsupported` for a curved edge or one without two neighbours, a
/// point not outside the edge, or no carried neighbour meeting the moved edge at the point.
pub fn extend_trim_through(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
    e: EdgeId,
    through: Point3,
) -> Result<TrimExtension> {
    let g = grown(k, b, f, e, Move::Through(through))?;
    let mut nb = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    nb.set_tolerance(g.tol);
    let Built { face, edges, added } = build_into(k, &mut nb, g)?;
    let check = check_brep_with_keys(k, &mut nb, CheckLevel::Level2, &notify_ref)?;
    if !check.is_valid() {
        return Err(unsupported(
            "the extended trim crosses the face's other edges or is not valid",
        ));
    }
    Ok(TrimExtension {
        brep: nb,
        face,
        edges,
        added,
    })
}

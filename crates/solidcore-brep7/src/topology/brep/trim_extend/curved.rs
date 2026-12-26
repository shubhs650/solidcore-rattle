// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::trim_extend::curved` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::topology::brep::trim_extend::curved::*;
use crate::methods::*;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::curve::geodesic_offset::{
    geodesic_end, geodesic_from, geodesic_offset, geodesic_offset_between, GeodesicError, Overrun,
    Side,
};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::api_intersectors::intersect_curves;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::query::curve_surface_gap::curve_surface_gap_bound_within;
use crate::surface::extend::{Continuity, ExtendRefusal, SideExtension};
use crate::surface::side::BoxSide;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::validation::{check_brep_with_keys, CheckLevel};
use crate::topology::face::p1 as face_p1;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3::compute_loop_orientation_3d;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::{Brep, EdgeId, FaceId};

use super::{
    build_into, first_crossing, is_straight, loops_of, segment, Built, Grown, NewCurve,
    TrimExtension, Use,
};

/// Face `f` of `b`, on a curved surface (not a plane: [`super::extend_trim`] grows a plane's
/// trim), with its edge `e` (on its outer loop) moved `distance` outward across the surface
/// and its neighbouring edges carried along their geodesics to meet it, the surface continued
/// past its box as `how` says where the new trim needs it (module docs), as a new one-face body.
/// `b` is unchanged.
///
/// # Errors
///
/// - `ExtendRefused`, naming no distance, for a distance too long for the face: the picked
///   edge's geodesic offset folds over itself (the distance past the edge's radius of curvature
///   on the surface, [`ExtendRefusal::Folds`]); it or a carrying geodesic leaves the surface past
///   a side that cannot be continued ([`ExtendRefusal::LeavesSurface`], both told by
///   their [`Overrun`] variant); the grown trim runs past the surface's continuation
///   ([`ExtendRefusal::PastContinuation`]) or crosses the face's own outline
///   ([`ExtendRefusal::CrossesOutline`]);
/// - `InvalidInput`: a distance not finite and positive; `e` not an edge of `f`'s outer loop;
///   the picked edge's geodesic offset refused otherwise ([`geodesic_offset`]: the surface is
///   singular on its way);
/// - `Unsupported`: a plane, a vertex loop, an outer loop of fewer than three edges, an edge the
///   outer loop runs along twice (a seam), a face whose outer loop does not run round it
///   counter-clockwise about its normal, a picked edge with a corner within it, a neighbour
///   that never meets the moved edge within [`REACH`] times the distance (parallel to it, or at
///   a shallow angle), neighbours that meet the moved edge the wrong way round, a grown trim
///   that the kernel's check refuses; a moved edge proved farther than the body's tolerance
///   from the surface;
/// - `NotConverged`: the offset or a geodesic not within a tenth of the body's tolerance;
/// - those of the extension ([`Surface::extended_sides`], refused past a pole, an apex or a
///   full turn, or a weight that vanishes), of the lifts, the intersections and the face
///   constructor.
pub fn extend_trim_on_surface(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
    e: EdgeId,
    distance: f64,
    how: Continuity,
) -> Result<TrimExtension> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a distance not finite and positive",
        ));
    }
    let own = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP, "a face without a surface"))?
        .clone();
    if own.reaches_past_trims() {
        return Err(unsupported(
            "a plane, whose trim grows within the plane (`extend_trim`)",
        ));
    }
    let tol = b.tolerance();
    let whole = own.natural_uv_domain_with_nurb(k)?;
    let loops = loops_of(k, b, f)?;
    let outer = loops
        .first()
        .ok_or_else(|| SolidError::invalid_input(OP, "a face without loops"))?;
    let Some(at) = outer.iter().position(|u| u.edge == e) else {
        return Err(SolidError::invalid_input(
            OP,
            "an edge not on the face's outer loop",
        ));
    };
    if outer.iter().filter(|u| u.edge == e).count() > 1 {
        return Err(unsupported(
            "an edge the outer loop runs along twice (a seam): the face lies on both its sides",
        ));
    }
    if outer.len() < 3 {
        return Err(unsupported("an outer loop of fewer than three edges"));
    }
    // the face's side: its upward use's sense against the surface's normal
    let old_same = match fp2::upward_faceuse(b, f)? {
        Some(fu) => b.faceuse(fu)?.orientation == OrientType::Same,
        None => true,
    };
    // the face lies to its outer loop's left about the surface's normal where the loop winds
    // counter-clockwise about it
    let left = winds_left(k, b, f, old_same)?;

    // the sides the grown trim crosses, found on the surface continued as itself
    let probe = grown(
        k,
        &own,
        &BoxSide::ALL,
        Continuity::Natural,
        GROWTH * distance,
    )?;
    let trial = trimmed(k, &probe, &own, &whole, outer, at, distance, left, tol)?;
    let crossed = sides_crossed(k, &own, &whole, trial.fresh(), tol)?;
    let (on, trim) = if crossed.is_empty() {
        // within the box the continued surface is the face's own, bit for bit
        (own.clone(), trial)
    } else {
        // each side crossed continued as asked as far as the probe's
        let on = grown(k, &own, &crossed, how, GROWTH * distance)?;
        let trim = if how == Continuity::Natural {
            // continued as itself, the surface past the sides crossed is the probe's
            trial
        } else {
            // the geodesics the corners are found on run on past it: there the surface
            // continued on as itself (the face does not reach it)
            let work = grown(
                k,
                &on,
                &BoxSide::ALL,
                Continuity::Natural,
                GROWTH * distance,
            )?;
            trimmed(k, &work, &own, &whole, outer, at, distance, left, tol)?
        };
        let on_whole = on.natural_uv_domain_with_nurb(k)?;
        if !sides_crossed(k, &on, &on_whole, trim.fresh(), tol)?.is_empty() {
            return Err(too_long(ExtendRefusal::PastContinuation));
        }
        (on, trim)
    };
    if crosses_itself(k, &trim, tol)? {
        return Err(too_long(ExtendRefusal::CrossesOutline));
    }

    // the face facing the way the old one did: its upward use's sense against the surface's
    // normal, as the old face's was against the old surface's
    let middle = middle_of(k, outer.get(at))?;
    let flip = normal_at(k, &on, &on.natural_uv_domain_with_nurb(k)?, middle)?
        .dot(normal_at(k, &own, &whole, middle)?)
        < 0.0;

    let mut curves = trim.outer;
    let mut counts = vec![curves.len()];
    for l in loops.into_iter().skip(1) {
        counts.push(l.len());
        for u in l {
            curves.push(NewCurve {
                from: Some(u.edge),
                orientation: u.orientation(),
                curve: u.curve,
            });
        }
    }
    let domain = on.natural_uv_domain_with_nurb(k)?;
    let g = Grown {
        surface: on,
        domain,
        counts,
        curves,
        tol,
    };
    let mut nb = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    nb.set_tolerance(tol);
    let Built { face, edges, added } = build_into(k, &mut nb, g)?;
    // built facing the surface's normal (`build_into`): turned over (its surface's u and v
    // swapped) where that is not the way the old face faced
    if old_same == flip {
        face_p1::turn_over(k, &mut nb, face)?;
        nb.refresh_cached_topology();
    }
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

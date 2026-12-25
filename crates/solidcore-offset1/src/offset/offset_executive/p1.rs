// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::p1` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_section::interval::Ivl;
use crate::boolean::merge::p4::KernelManifoldIntersector;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::offset::OffsetFailure;
use crate::error::{
    ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::assert_array::ObjectKey as AssertKey;
use crate::geom::attribute::{ids, Attribute, Behavior};
use crate::geom::context::{Context, MarkType};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{Solution, SolutionArray};
use crate::geom::tol::Relation;
use crate::geom::vector2d::Point2;
use crate::heal::stitch::p1::{BorrowedStitchEdits, StitchEditContext};
use crate::heal::stitch::p2 as stitch;
use crate::intersect::topology_solver::p1::TopologySolver;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::offset::offset_geometry_creation::{MateSsiAhead, OffsetGeometryCreation, SsiData};

use crate::query::curve_surface_gap::point_face_gap_bound;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{self as bp1, SetRegionVoidType};
use crate::topology::brep::p4::shrink_geometry;
use crate::topology::brep::p7::{self as bp7, FaceCurvesInput, SelfIntersectionCurve};
use crate::topology::brep::p9::CurveIdentity;
use crate::topology::brep_cache::{
    arena_identity, make_brep_cache, BrepCache, BrepObjects, CacheObject, CacheSource,
};
use crate::topology::edge::{self, NotificationStores, NotifyEnv, NotifyState};
use crate::topology::edgeuse::{p1 as eu, p2 as eu2, p3 as eu3};
use crate::topology::face::{p2 as face, p3 as face3};
use crate::topology::topology;
use crate::topology::topology_traverser::face_edges;
use crate::topology::trimming_tools::iso_curve_seam;
use crate::topology::{loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, VertexId};
use super::reach::Held;

pub const OP: &str = "offset::offset_executive::p1";

/// Geometry returned by `BuildOffsetOfVertex` (out-parameters upstream).
#[derive(Debug, Clone, Default)]
pub struct VertexOffset {
    /// New cap surface, absent when no cap is necessary.
    pub surface: Option<Surface>,
    /// Its 3D trimming curves.
    pub trim_curves: Vec<Curve>,
    /// Orientations of the trimming curves.
    pub curve_orientations: Vec<OrientType>,
}

/// A defect of p1 ([`OffsetFailure::Defect`]): `why` says which step failed and why that
/// is the kernel's fault, with `status`, the status of the site it replaced
/// (`SM_ERR_NULL_POINTER` for an upstream `NER`, else `SM_ERR`).
#[track_caller]
pub fn defect(why: &'static str, status: i32) -> SolidError {
    Failure::new(OP, OffsetFailure::Defect { why })
        .with_status(status)
        .into_error()
}

/// The certified B-spline of the implicit offset surface `offset`: a bicubic B-spline within
/// `tolerance` of the exact offset of its extended (else its own) base at every parameter, in
/// the base's parametrisation, with the certified bound of that distance
/// ([`crate::offset::construction::sheets::certified_offset`]; not upstream, WR-718: upstream
/// fits NLib's `N_SrfOffset` and checks it at samples). What
/// [`OffsetExecutive::replace_implicit_offsets`] puts in an offset face's place, and what an
/// export that cannot keep the offset writes for it (#21926). The base must have a B-spline
/// form (`SM_CAST_PTR` to `SmBSplineSurface`, which every subclass passes: plane, extrusion,
/// revolution, cone, sphere, torus); its NURB is made where it is missing
/// (`GetOrCreateGwNurbPointer`).
///
/// # Errors
///
/// [`OffsetFailure::OffsetBaseKindUnsupported`] (`SM_ERR`) for a base with no B-spline form
/// (an offset surface: an offset of an offset); those of `certified_offset` (the cancel token
/// is polled inside, #2136 / #2372).
pub fn certified_offset_surface(
    kernel: &Kernel,
    offset: &OffsetSurface,
    tolerance: f64,
) -> Result<(Surface, f64)> {
    // (not upstream) with "Certify geometry" off the net is sampled, as a shell's or a thicken's
    // sheets are ([`offset_sheet_surface`]): an export of an imported degree-12 loft's offset spent
    // over a minute proving a net no one asked to be proved
    offset_sheet_surface(kernel, offset, tolerance, tolerance, kernel.uncertified())
        .map(|(net, bound, _)| (net, bound))
}

/// [`certified_offset_surface`], or with `sampled` (a shell or a thicken with "Certify geometry"
/// off, [`Kernel::uncertified`]) the net refined by sampling the exact offset instead of proving
/// it (`sheets::sampled_offset`), its sampled bound stated and the sheet marked unproved
/// ([`solidcore::surface::offset_definition::sampled_sheet_surface`]); a net sampling does not
/// settle is the certified one, as [`certified_offset_surface`] builds it.
///
/// # Errors
///
/// Those of [`certified_offset_surface`].
pub fn offset_sheet_surface(
    kernel: &Kernel,
    offset: &OffsetSurface,
    tolerance: f64,
    coarsest: f64,
    sampled: bool,
) -> Result<(Surface, f64, bool)> {
    // get SmOffsetSurface base (use extended surface if there is one)
    let base = offset
        .extended_base_surface()
        .unwrap_or_else(|| offset.base_surface());
    let Some(nurb) = crate::topology::brep::p3::with_nurb(kernel, base)? else {
        return Err(failed(OffsetFailure::OffsetBaseKindUnsupported {
            surface_type: base.type_code(),
        }));
    };
    let base_nurb = present(
        nurb.gw_nurb(),
        "the base's B-spline form has no NURB, though `with_nurb` makes it from the \
         surface's own exact definition where it is missing",
    )?;
    let (made, unproved) = if sampled {
        crate::offset::construction::sheets::sampled_offset_within(
            kernel,
            base_nurb,
            offset.offset_distance(),
            tolerance,
            coarsest,
        )?
    } else {
        let made = crate::offset::construction::sheets::certified_offset_within(
            kernel,
            base_nurb,
            offset.offset_distance(),
            tolerance,
            coarsest,
        )?;
        (made, false)
    };
    // the sheet keeps its definition: the base it was certified on, offset by the distance. Its
    // bound is the one a reader proves from the stored numbers, so a written sheet reads back with
    // the bound it was stored with.
    let base_surface = Surface::from(
        crate::nurbs::b_spline_surface::p1::BSplineSurface::from_nurb(base_nurb.clone(), false),
    );
    let net =
        crate::nurbs::b_spline_surface::p1::BSplineSurface::from_nurb(made.surface.clone(), false);
    let distance = offset.offset_distance();
    let circle_joints = made.circle_joints;
    if unproved {
        // the bound sampled, stated as it is: nothing proved to remember
        let sheet = crate::surface::offset_definition::sampled_sheet_surface(
            made.surface,
            base_surface,
            distance,
            made.bound,
        )?;
        return Ok((sheet, made.bound, made.circle_joints));
    }
    // "Certify geometry" off (`Kernel::uncertified`): the bound the construction proved itself,
    // not proved again on the sheet. On: the bound the sheet's record states and its reader
    // proves again from the stored numbers (`sheet_bound`), which the construction's last round
    // already took on every patch (`CertifiedOffset::record_bound`, the same value bit for bit),
    // proved here only where that round could not give it.
    let bound = if kernel.uncertified() {
        made.bound
    } else if let Some(bound) = made.record_bound {
        bound
    } else {
        crate::surface::offset_definition::sheet_bound(kernel, &base_surface, &net, distance)?
    };
    // the proof is the one the sheet's record states: the kernel's certificates keep it by the
    // numbers' content, so the body's writer and its reader read it, not prove it again (a bound
    // the construction reached another way, the same value bit for bit, is kept under the same
    // key; one `sheet_bound` just proved is kept already)
    if !kernel.uncertified() {
        crate::surface::offset_definition::keep_sheet_bound(
            kernel,
            &base_surface,
            &net,
            distance,
            bound,
        );
    }
    let sheet = crate::surface::offset_definition::certified_sheet_surface(
        made.surface,
        base_surface,
        distance,
        bound,
    )?;
    Ok((sheet, bound, circle_joints))
}

/// The failure of p1 for `cause`, with the cause's status (that of the site it replaced).
#[track_caller]
pub fn failed(cause: OffsetFailure) -> SolidError {
    Failure::new(OP, cause).into_error()
}

/// `value`, or the defect `why` with `SM_ERR_NULL_POINTER` ([`defect`]): a link or entity
/// of a B-rep, or of the executive's own data, that is not there.
#[track_caller]
pub fn present<T>(value: Option<T>, why: &'static str) -> Result<T> {
    match value {
        Some(v) => Ok(v),
        None => Err(defect(why, SM_ERR_NULL_POINTER)),
    }
}

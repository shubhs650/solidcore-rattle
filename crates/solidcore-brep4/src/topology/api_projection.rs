// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SM_API` projections: a B-rep's visible edges projected onto a plane, its silhouette
//! curves, and a curve projected onto a B-rep or a surface.
//!
//! Upstream: `source/SM_API/src/SmApiBrep.cpp`, `source/SM_API/src/SmApiCurves.cpp`,
//! `source/SM_API/inc/SmApiBrep.h`, `source/SM_API/inc/SmApiCurves.h`;
//! `source/SMLib/src/SmCrvOnSurf.cpp`, `source/SMLib/inc/SmCurve.h`.
//!
//! | Rust                               | Upstream                                          |
//! |------------------------------------|---------------------------------------------------|
//! | [`project_brep_onto_plane`]        | `SmApiProjectBrepOntoPlane`                       |
//! | [`create_silhouette_curves`]       | `SmApiCreateSilhouetteCurves`                     |
//! | [`project_curve_onto_brep`]        | `SmApiProjectCurve(SmBrep*, SmBSplineCurve*, ..)` |
//! | [`project_curve_onto_surface`], [`SurfaceProjection`] | `SmApiProjectCurve(const SmBSplineCurve*, const SmSurface*, ..)` |
//! | `plane_projection` (private)       | `SmCurve::CreatePlaneProjection` (virtual dispatch: the `SmBSplineCurve` override, `SM_ERR` otherwise) |
//! | `crv_on_surf_plane_projection` (private) | `SmCrvOnSurf::CreatePlaneProjection`        |
//!
//! [`project_brep_onto_plane`] draws what is visible, not the body's outline: it projects the
//! visible curves of hidden-curve removal ([`crate::blend::hcr`]), so an edge between two faces
//! that both face the viewer is drawn (a smooth one is not), and any part another face hides is
//! left out, an outline edge included. The outline of a whole body for a sketch's projection is
//! [`crate::eval::outline`]: every stretch of an edge between a face that faces the viewer and
//! one that does not, hidden or not.
//!
//! Deviations:
//! - **Context.** `SmApiGetOrCreateContext()` is the caller's [`Kernel`].
//! - **Null pointers.** A null B-rep, curve or surface is `None`. Where upstream
//!   dereferences a null B-rep (`SmApiCreateSilhouetteCurves` with a usable normal) the
//!   port returns [`SolidError::InvalidInput`].
//! - **Statuses.** The `SM_ERR_INVALID_INPUT` and `SM_ERR` the wrappers return themselves
//!   are a [`TopologyFailure`](crate::error::topology::TopologyFailure) with that code.
//! - **Overflowing normal (UB-169).** A normal whose squared length overflows unitizes
//!   to a zero vector. `SmApiProjectBrepOntoPlane` then ignores the failed
//!   `MakeUnitOrthoVectors` and places its plane with the uninitialised outputs; the port
//!   returns that failure. `SmApiCreateSilhouetteCurves` reaches `SmHCR`'s UB-169, which
//!   the port's HCR reports as [`SolidError::InvalidInput`].
//! - **Output arrays.** A caller's `SmTArray<SmCurve*>` is a `Vec<Option<Curve>>`;
//!   upstream's appends and restores on failure are kept (an error leaves it as it
//!   was). The output slots are [`add_curve_output_slots`] (`SmApiAddCurveOutputSlots`).
//! - **HCR scene.** The `SmHCR` scene copy notifies through a private arena-only store,
//!   with the source in a key namespace of its own (as `sweep::topology_sweep` builds its
//!   HCR sessions): upstream's scene is a private copy nothing else sees.
//! - **Curve projections.** `SmCurve::CreatePlaneProjection` and its `SmCrvOnSurf`
//!   override are kept beside their only callers here (no unit owns them); every
//!   `SmBSplineCurve`-derived kind projects the NURB its kind makes. A kind without its
//!   NURB makes it with the curve's own owner, as upstream's virtual `MakeNurb` does on
//!   the object (an owned ellipse's edge tolerance sets its arc tolerance), but on a copy,
//!   since the curve is shared. The edge tolerance an owned ellipse needs is the one
//!   recorded on the curve ([`Curve::owner_zone_tol_3d`], as the curve cache reads it):
//!   the bare curve cannot reach its edge, so an ellipse owned through an edge, edge use
//!   or curve without that record is [`SolidError::InvalidInput`] (upstream reads
//!   `GetEdge()->GetTolerance()`). The approximation tolerance of a curve on a surface
//!   (`SmTol::GetApproxTol3d(this)`) reads the same record the same way.
//! - **Curve onto a surface.** The drop reads the `SmBSplineCurve` through an exact
//!   [`Curve`] wrapper (`clone_exact`: its knots untouched).
//! - `SM_ASSERT_VALID` and the `SM_DEBUG_CODE` drawing are not ported.
//! - **Recursion.** `plane_projection` of a curve on a surface projects the lifted
//!   B-spline once (depth 2).
use crate::methods::*;

use crate::blend::hcr::{Hcr, HcrOptions};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_INVALID_INPUT};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{zone_tol_3d, SmallTopoType, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{min2, Point3, Vec3, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, ProjectionType};
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::ParallelProjectionOptions;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::Brep;
use crate::EntityRef;

pub const OP: &str = "topology::api_projection";
const OP_PROJ: &str = "topology::api_projection::plane_projection";

/// `sNormal.Unitize() != SM_SUCCESS` returns `SM_ERR_INVALID_INPUT`.
pub fn unit_normal(normal: Vec3) -> Result<Vec3> {
    normal.unitize().map_err(|e| {
        Failure::new(OP, TopologyFailure::ZeroLengthVector)
            .caused_by(e)
            .into_error()
    })
}

/// `pBrep->CalculateBoundingBox(BBox)`, and the length of its diagonal. Upstream
/// ignores the status (the box then stays empty); it is passed on here (WR-658).
pub fn box_and_length(k: &Kernel, brep: &Brep) -> Result<(Extent3d, f64)> {
    let bbox = qbrep::calculate_bounding_box(k, brep, BoundingBoxOptions::default())?;
    let diagonal = bbox.size();
    let length = diagonal.length();
    Ok((bbox, length))
}

/// The identity of the source B-rep's objects for the HCR scene copy: in a key
/// namespace of its own.
pub fn source_ref(e: EntityRef) -> ObjectRef {
    let r = crate::topology::loopuse::notify_ref(e);
    ObjectRef {
        type_code: r.type_code,
        key: ObjectKey(r.key.0 | 1 << 40),
    }
}

/// The view of an `SmHCR`: its two constructors.
pub enum View<'a> {
    /// `SmHCR(.., const SmVector3d& crViewVector, ..)`.
    Vector(Vec3),
    /// `SmHCR(.., const SmAxis2Placement& crViewTransformation, ..)`.
    Transform(&'a Axis2Placement),
}

/// What [`project_curve_onto_surface`] appends to (upstream's optional output arrays).
#[derive(Debug, Default)]
pub struct SurfaceProjection<'a> {
    /// `pOptCurves2d`: the UV curves on the surface.
    pub curves_2d: Option<&'a mut Vec<Curve>>,
    /// `pOptCurves3d`: the 3D curves on the surface (one per UV curve).
    pub curves_3d: Option<&'a mut Vec<Curve>>,
}

/// `SmApiProjectCurve(const SmBSplineCurve*, const SmSurface*, ..)`: `curve` dropped
/// onto `surface` over its natural UV domain (`DropAndTrimCurve` at the length of the
/// curve's box diagonal, at least `1`, keeping every drop curve) and, when asked, each
/// UV curve lifted (`LiftCurve` at `SM_ZONE_TOL_3D`). The curves are appended to the
/// outputs only on full success.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for no curve or surface; those of `DropAndTrimCurve` and of
/// `LiftCurve`.
pub fn project_curve_onto_surface(
    k: &Kernel,
    curve: Option<&BSplineCurve>,
    surface: Option<&Surface>,
    outputs: SurfaceProjection<'_>,
) -> Result<()> {
    let Some(curve) = curve else {
        return Err(SolidError::topology(OP, TopologyFailure::NoCurveGiven));
    };
    let Some(surface) = surface else {
        return Err(Failure::new(OP, TopologyFailure::NoSurfaceGiven)
            .with_status(SM_ERR_INVALID_INPUT)
            .into_error());
    };

    let interval = curve.natural_interval();
    let crv_bbox = ignored(curve.calculate_bounding_box(
        &interval,
        BoundingBoxRequest {
            normal: true,
            pseudo: false,
            polar: false,
        },
    ))?
    .and_then(|b| b.normal)
    .unwrap_or_else(Extent3d::new);
    let mut approx_tol = crv_bbox.size().length();
    if approx_tol < 1.0 {
        approx_tol = 1.0;
    }

    // the drop reads the curve through the `SmCurve` interface: an exact wrapper (its
    // knots untouched)
    let curve = Curve::from(curve.clone_exact());
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let curves_on_srf_2d = surface
        .drop_and_trim_curve::<NoObject>(
            k, &domain, &curve, &interval, approx_tol, true, false, None,
        )?
        .uv_curves;

    // Lift into a local array so the outputs are only touched on full success.
    let mut curves_3d = Vec::new();
    if outputs.curves_3d.is_some() {
        for uv in &curves_on_srf_2d {
            let lifted =
                surface.lift_curve(k, &domain, uv, &uv.natural_interval(), ZONE_TOL_3D, false)?;
            curves_3d.push(lifted.curve);
        }
    }

    if let Some(out) = outputs.curves_2d {
        out.extend(curves_on_srf_2d);
    }
    if let Some(out) = outputs.curves_3d {
        out.extend(curves_3d);
    }
    Ok(())
}

/// `SmCurve::CreatePlaneProjection(ctx, SM_PT_PARALLEL, point, normal, direction)`:
/// the `SmBSplineCurve` override for every kind derived from it (on the NURB the kind
/// makes with the curve's owner, on a copy when it has none yet), the `SmCrvOnSurf` override for a curve on a
/// surface (and an `SmTangentField`, which inherits it); `SM_ERR` otherwise (the
/// `SmCurve` base).
pub fn plane_projection(
    k: &Kernel,
    curve: &Curve,
    plane_point: Point3,
    plane_normal: Vec3,
    direction: Vec3,
) -> Result<Curve> {
    let bs = |b: &BSplineCurve| {
        b.create_plane_projection(
            ProjectionType::Parallel,
            plane_point,
            plane_normal,
            direction,
        )
        .map(Curve::from)
    };
    // A kind without its NURB makes it as upstream's virtual `MakeNurb` does on the
    // object itself, with the curve's own owner (an owned ellipse's edge tolerance sets
    // its arc tolerance), on a copy: the caller's curve is shared.
    let owner = curve.owner();
    match curve.kind() {
        CurveKind::BSpline(c) => bs(c),
        CurveKind::Line(c) => {
            if c.base().gw_nurb().is_some() {
                bs(c.base())
            } else {
                let mut n = c.copy();
                n.make_nurb_owned(owner)?;
                bs(n.base())
            }
        }
        CurveKind::Ellipse(c) => {
            if c.base().gw_nurb().is_some() {
                bs(c.base())
            } else {
                // GetEdge()->GetTolerance(): the edge tolerance recorded on the curve; a
                // curve owned through an edge, edge use or curve without that record
                // cannot reach its edge from here
                let edge_tol = curve.owner_zone_tol_3d();
                if edge_tol.is_none() && owner.is_some_and(owner_reaches_edge) {
                    return Err(SolidError::invalid_input(
                        OP_PROJ,
                        "owned ellipse without its edge tolerance recorded",
                    ));
                }
                let mut n = c.copy(k)?;
                n.make_nurb_owned_with_edge_tol(k, owner, edge_tol)?;
                bs(n.base())
            }
        }
        CurveKind::Parabola(c) => {
            if c.base().gw_nurb().is_some() {
                bs(c.base())
            } else {
                let mut n = c.copy();
                n.make_nurb(owner)?;
                bs(n.base())
            }
        }
        CurveKind::Hyperbola(c) => {
            if c.base().gw_nurb().is_some() {
                bs(c.base())
            } else {
                let mut n = c.copy();
                n.make_nurb(owner)?;
                bs(n.base())
            }
        }
        // SmTol::GetApproxTol3d(this) = .5 * GetZoneTol3d(this)
        CurveKind::CrvOnSurf(c) => {
            let tol = 0.5 * curve_zone_tol_3d(k, curve)?;
            crv_on_surf_plane_projection(k, c, tol, plane_point, plane_normal, direction)
        }
        CurveKind::TangentField(c) => {
            let tol = 0.5 * curve_zone_tol_3d(k, curve)?;
            crv_on_surf_plane_projection(k, c.base(), tol, plane_point, plane_normal, direction)
        }
        CurveKind::Hermite(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::Conic(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::Composite(_) => Err(SolidError::topology(
            OP_PROJ,
            TopologyFailure::NoPlaneProjection,
        )),
    }
}

/// `SmTol::GetZoneTol3d(const SmObject*)` of a curve: its edge's tolerance, as recorded
/// on the curve ([`Curve::owner_zone_tol_3d`]), else the system zone tolerance for a
/// curve no edge owns.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a curve owned through an edge, edge use or curve
/// without that record (the bare curve cannot reach its edge).
fn curve_zone_tol_3d(k: &Kernel, curve: &Curve) -> Result<f64> {
    if let Some(tol) = curve.owner_zone_tol_3d() {
        return Ok(tol);
    }
    if curve.owner().is_some_and(owner_reaches_edge) {
        return Err(SolidError::invalid_input(
            OP_PROJ,
            "owned curve without its edge tolerance recorded",
        ));
    }
    Ok(zone_tol_3d(k, SmallTopoType::NormalSize))
}

/// Whether an owner chain from `owner` leads to an edge (`SmCurve::GetEdge`): the owner
/// is an edge, an edge use or a curve.
fn owner_reaches_edge(owner: ObjectRef) -> bool {
    owner.type_code == EDGE_TYPE
        || owner.type_code == EDGEUSE_TYPE
        || crate::curve::curve::p2::is_kind_of(owner.type_code)
}

/// `SmCrvOnSurf::CreatePlaneProjection`: the curve lifted to a B-spline (`LiftCurve`
/// of its UV curve, an `SmBSplineCurve`, over the UV curve's natural interval at
/// `approx_tol`, the curve's `SmTol::GetApproxTol3d`), then that curve's projection.
fn crv_on_surf_plane_projection(
    k: &Kernel,
    c: &CrvOnSurf,
    approx_tol: f64,
    plane_point: Point3,
    plane_normal: Vec3,
    direction: Vec3,
) -> Result<Curve> {
    let uv = c.uv_curve();
    // SM_CAST_PTR(SmBSplineCurve, m_pUVCurve); NER
    if !matches!(
        uv.kind(),
        CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Parabola(_)
            | CurveKind::Hyperbola(_)
    ) {
        return Err(SolidError::topology(
            OP_PROJ,
            TopologyFailure::CurveNotBSpline { entity: None },
        ));
    }

    // Lift this curve to a BSplineCurve
    let lifted = c.surface().lift_curve(
        k,
        c.uv_domain(),
        uv,
        &uv.natural_interval(),
        approx_tol,
        false,
    )?;

    // Pass along the call to SmBSplineCurve::CreatePlaneProjection
    plane_projection(k, &lifted.curve, plane_point, plane_normal, direction)
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::face::p2::*;
pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
pub(crate) use ::solidcore_geometry4::topology::face::p2::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::a_object;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::{Kernel, Rng};
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::query::face::p3 as qf3;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId,
    VertexId, VertexuseId,
};

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub(crate) use crate::error::SM_UNSURE as UNSURE;

// ---- simple data access ---------------------------------------------------------------------

/// `GetSurface`: the face's surface (`None` for a face without one).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn surface(b: &Brep, f: FaceId) -> Result<Option<&Surface>> {
    Ok(b.face(f)?.surface.as_ref())
}

/// The surface of `f`, which upstream dereferences.
pub fn surface_deref(b: &Brep, f: FaceId) -> Result<&Surface> {
    surface(b, f)?.ok_or_else(|| null("face without surface"))
}

/// `GetUVDomain`: the domain of the surface the face uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn uv_domain(b: &Brep, f: FaceId) -> Result<Extent2d> {
    Ok(b.face(f)?.uv_domain)
}

/// `GetTolerance` (`SM_USE_OLDTOL`): the face's stored zone tolerance.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn tolerance(b: &Brep, f: FaceId) -> Result<f64> {
    Ok(b.face(f)?.tolerance)
}

/// `GetUpwardFaceuse`: the face use on the side of the surface normal (the primary
/// one; `None` during construction or destruction).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn upward_faceuse(b: &Brep, f: FaceId) -> Result<Option<FaceuseId>> {
    Ok(b.face(f)?.faceuse)
}

/// `GetFaceuses`: the primary face use and its mate (both `None` without face use).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuses(b: &Brep, f: FaceId) -> Result<(Option<FaceuseId>, Option<FaceuseId>)> {
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok((None, None));
    };
    Ok((Some(fu), b.faceuse(fu)?.mate))
}

/// `GetLoops`: the loops of the primary face use's loop uses selected as
/// [`eu1::faceuse_loopuses`] selects them (all, the outer one, or the uses of
/// `target_loops` on this face use, in their order); none without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`]; [`SolidError::InvalidInput`] for a selected loop
/// use without loop (upstream stores the null pointer; it is reported instead).
pub fn loops(
    b: &Brep,
    f: FaceId,
    target_loops_only: bool,
    target_loops: Option<&[LoopId]>,
) -> Result<Vec<LoopId>> {
    // Loopuses for this one Faceuse
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok(Vec::new());
    };
    let lus = eu1::faceuse_loopuses(b, fu, target_loops_only, target_loops)?;

    // for every Loopuse - get assoc Loop
    lus.into_iter()
        .map(|lu| {
            b.loopuse(lu)?
                .loop_
                .ok_or_else(|| null("GetLoops: loop use without loop"))
        })
        .collect()
}

/// `GetOuterLoops`: [`loops`] of the outer loop only.
///
/// # Errors
///
/// Those of [`loops`].
pub fn outer_loops(b: &Brep, f: FaceId) -> Result<Vec<LoopId>> {
    loops(b, f, true, None)
}

/// The edge of `eu`, which upstream dereferences.
pub fn edge_deref(b: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| null("edge use without edge"))
}

/// The curve of edge `e`, which upstream dereferences.
pub fn edge_curve(b: &Brep, e: EdgeId) -> Result<&Curve> {
    b.edge(e)?
        .curve
        .as_ref()
        .ok_or_else(|| null("edge without curve"))
}

// ---- UV trim curve helpers ------------------------------------------------------------------

/// The holder of `eu`'s UV trim curve (the curve `GetUVTrimCurve` returns), which
/// upstream dereferences.
pub fn uv_trim_curve_holder(b: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    match eu1::uv_trim_curve(b, eu)? {
        (Some(_), Some(owner)) => Ok(owner),
        _ => Err(null("edge use without UV trim curve")),
    }
}

/// The UV trim curve held by `holder`.
pub fn held_curve(b: &Brep, holder: EdgeuseId) -> Result<&Curve> {
    b.edgeuse(holder)?
        .uv_trim_curve
        .as_ref()
        .ok_or_else(|| null("edge use without UV trim curve"))
}

/// Mutable access to the UV trim curve held by `holder`.
pub fn held_curve_mut(b: &mut Brep, holder: EdgeuseId) -> Result<&mut Curve> {
    b.edgeuse_mut(holder)?
        .uv_trim_curve
        .as_mut()
        .ok_or_else(|| null("edge use without UV trim curve"))
}

/// `edit` of the UV trim curve `holder` holds, between `SM_NO_PRE_EDIT` and
/// `SM_NO_POST_EDIT` with the curve as caller and first data object, after reporting
/// the curve's and the edge use's owner links.
pub fn notify_around_edit(
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    holder: EdgeuseId,
    edit: impl Fn(&mut Curve) -> Result<()>,
) -> Result<()> {
    let holder_ref = (env.key_of)(EntityRef::Edgeuse(holder));
    let edge_ref = eu1::edge(b, holder)?.map(|e| (env.key_of)(EntityRef::Edge(e)));
    let this = {
        let curve = held_curve_mut(b, holder)?;
        let Some(ctx) = env.context.as_deref_mut() else {
            return Err(null("FixUVTrimCurves: no context"));
        };
        ObjectRef {
            type_code: curve.type_code(),
            key: ctx.geometry_key(curve.notify_identity_slot())?,
        }
    };
    // (the links a callback reads through GetOwner() / GetEdge())
    object::report_owner_link(env.context.as_deref_mut(), this.key, Some(holder_ref));
    object::report_owner_link(env.context.as_deref_mut(), holder_ref.key, edge_ref);
    let notify = |env: &mut NotifyEnv<'_>, operation| {
        a_object::notify(
            env.attributes,
            env.context.as_deref_mut(),
            operation,
            this,
            Some(this),
            None,
            None,
        )
    };
    notify(env, NotifyOperation::PreEdit)?;
    edit(held_curve_mut(b, holder)?)?;
    notify(env, NotifyOperation::PostEdit)
}

/// Not upstream (#18162): a UV trim and its edge's tolerances before an edit ([`trim_before`]).
pub struct TrimBefore {
    /// The trim, copied for evaluation.
    pub trim: Curve,
    /// The edge's tolerance.
    pub tolerance: f64,
    /// The tolerance the edge's trims are fitted at.
    pub fit: f64,
}

/// Saves a surface's owner and puts it back (`SmRescueSurfaceOwner`: the constructor
/// saves, the destructor restores).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RescueSurfaceOwner {
    owner: Option<ObjectRef>,
    /// The face tolerance cached on the surface ([`Surface::owner_zone_tol_3d`]), put
    /// back with the owner (a caller that may change the face's tolerance meanwhile
    /// re-syncs it from the B-rep).
    zone_tol_3d: Option<f64>,
}

impl RescueSurfaceOwner {
    /// Saves `surface`'s owner.
    #[must_use]
    pub fn new(surface: &Surface) -> Self {
        Self {
            owner: surface.owner(),
            zone_tol_3d: surface.owner_zone_tol_3d(),
        }
    }

    /// The saved owner.
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectRef> {
        self.owner
    }

    /// Restores the saved owner on `surface` (the destructor).
    pub fn restore(self, surface: &mut Surface) {
        surface.set_owner(self.owner);
        if self.zone_tol_3d.is_some() {
            surface.set_owner_zone_tol_3d(self.zone_tol_3d);
        }
    }
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::live` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::super::invalid;
use super::super::AttributeHandle;
use super::super::AttributeStore;
use super::super::Brep;
use super::super::EdgeId;
use super::super::EntityRef;
use super::super::ErrorInfo;
use super::super::FaceId;
use super::super::FilletBody;
use super::super::FilletBrep;
use super::super::FilletObject;
use super::super::Kernel;
use super::super::Result;
use super::super::SecondBase;
use super::super::SolidError;
use super::geometry::{InsertionBody, InsertionGeometry, InsertionNotifications, SurfaceBinding};
use super::begin_face_marker;
use super::edge_attribute_users;
use super::end_face_marker;
use super::has_edge_attribute;
use super::FaceMarker;
use crate::blend::fillet_geom::p1::{FilletEdgeType, FilletErrorType};
use crate::blend::fillet_geom::p1::{FilletGeomId, FilletSolverId, FilletSurfaceStorage};
use crate::blend::fillet_geom::p4::IntersectionFaceRole;
use crate::blend::fillet_solver::p2::SolverErrorObject;
use crate::boolean::topology_intersector::{p1::TopologyIntersector, p3::CurveOnSurfaces};
use crate::geom::{context::Context, object::ObjectRef};
use crate::topology::{brep::p3::topology_ref, edgeuse, BrepId};

/// The fillet surface `SmFilletGeom::GetFilletSurface()` names during insertion: the
/// surface of the fillet B-rep face that took it over, or, when no face took it over,
/// the geometry's own surface. Upstream both are one `SmSurface*`; a surface no face
/// owns is only ever registered (`RegisterExistingSSI`, a pair no face loop queries)
/// and named in a merge error note.
#[derive(Debug, Clone, Copy)]
pub enum InsertionSurface {
    /// The surface in a fillet B-rep face's slot.
    Face(SurfaceBinding),
    /// The surface the geometry still owns (`FilletSurfaceStorage::Owned`).
    Owned(FilletGeomId),
}
impl InsertionSurface {
    /// The object upstream's surface pointer stands for in SSI registrations and
    /// error notes. The geometry's own surface is named as the geometry's fillet
    /// surface, which no face's current surface ever equals.
    pub fn handle(self) -> FilletObject {
        match self {
            Self::Face(binding) => FilletObject::Surface(binding),
            Self::Owned(g) => FilletObject::SolverError(SolverErrorObject::FilletSurface(g)),
        }
    }
}

/// Captured actual Curve slot and its issued identity in this Session.
/// A replacement or relocation is an explicit capability boundary.
#[derive(Debug)]
pub struct LiveCurveBinding {
    pub object: FilletObject,
    pub identity: ObjectRef,
}

/// Why a pseudo body edge has its primary edge use and its mate: the fillet builds the pseudo
/// body's edges between two faces, each with both edge uses.
pub const PSEUDO_EDGE_USES: &str =
    "the fillet builds each edge of its pseudo body between two faces, with both edge uses";

/// A reviewed defect: something of the bodies the fillet built (the pseudo and intermediate
/// bodies) is missing, `why` saying why it is there. Status `SM_ERR_NULL_POINTER`, the
/// fork's `NER`, as the phrase cause it replaces had.
pub fn built_defect(op: &'static str, why: &'static str) -> SolidError {
    crate::error::Failure::new(op, crate::error::blend::BlendFailure::Defect { why })
        .with_status(crate::error::SM_ERR_NULL_POINTER)
        .into_error()
}

/// Whether `uv`, the UV curve fillet edge `edge` of `pseudo` carries for face `face` of
/// `target`, is that face's: at five points along it the face's surface puts it within
/// `tol` (the merge's tolerance) of the edge's 3D curve. `false` for an edge without a
/// curve or a face without a surface.
///
/// # Errors
/// Those of the curve and surface evaluations.
pub fn uv_on_face(
    k: &Kernel,
    pseudo: &FilletBrep,
    edge: EdgeId,
    uv: &crate::curve::curve::Curve,
    target: &Brep,
    face: FaceId,
    tol: f64,
) -> Result<bool> {
    let (Some(curve), Some(surface)) = (
        pseudo.brep().edge(edge)?.curve.as_ref(),
        target.face(face)?.surface.as_ref(),
    ) else {
        return Ok(false);
    };
    let span = crate::topology::edge::interval(pseudo.brep(), edge)?;
    let uv_span = uv.natural_interval();
    // the distance from `p` to the curve: the nearest of 64 samples, refined between its
    // neighbours by a ternary search on the distance
    let distance = |p: crate::math::Point3| -> Result<f64> {
        let at = |t: f64| curve.evaluate_point(k, t).map(|q| q.distance(p));
        let (lo, hi) = (span.min(), span.max());
        let step = (hi - lo) / 64.0;
        let mut best = (lo, at(lo)?);
        for i in 1..=64 {
            let t = lo + step * f64::from(i);
            let d = at(t)?;
            if d < best.1 {
                best = (t, d);
            }
        }
        let (mut a, mut b) = ((best.0 - step).max(lo), (best.0 + step).min(hi));
        for _ in 0..60 {
            let (m1, m2) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
            if at(m1)? < at(m2)? {
                b = m2;
            } else {
                a = m1;
            }
        }
        Ok(best.1.min(at(0.5 * (a + b))?))
    };
    for s in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let q = uv.evaluate_point(k, uv_span.min() + s * (uv_span.max() - uv_span.min()))?;
        let p = surface.evaluate_point(k, crate::math::Point2::new(q.x, q.y))?;
        if distance(p)? > tol {
            return Ok(false);
        }
    }
    Ok(true)
}

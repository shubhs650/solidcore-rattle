// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p4` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::p2::SolverErrorObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_intersector::StepSolve as StepSolveFlags;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as edgeuse_p3, BinormalOptions};
use crate::topology::{Brep, EdgeId, EdgeuseId, VertexuseId};

pub const OP: &str = "blend::fillet_solver::p4";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

#[track_caller]
pub fn fail(cause: SolverFailure) -> SolidError {
    SolidError::blend_solver(OP, cause)
}

/// A rail edge of the caller's fillet geometry without its 3D curve:
/// [`BlendFailure::FilletSetUpInvalid`] ([`FilletSetUp::RailCurve`]), status
/// `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn rail_without_curve() -> SolidError {
    SolidError::blend(OP, BlendFailure::FilletSetUpInvalid(FilletSetUp::RailCurve))
}

/// An edge use of the caller's body without an edge: [`BlendFailure::EdgeUseWithoutEdge`]
/// at the edge use, status `SM_ERR_NULL_POINTER`.
pub fn edge_use_without_edge(edgeuse: EdgeuseId) -> SolidError {
    SolidError::blend_at(
        OP,
        BlendFailure::EdgeUseWithoutEdge,
        crate::error::EntityRef::Edgeuse(edgeuse),
    )
}

// =====================================================================================
// SHARED: data model (sTsectPnts), state passed between the chunks, public resolver
// =====================================================================================

/// An entry of `sTsectPnts` (an `SmTsectPnt*`): which storage the point lives in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TsRef {
    /// `&pVU->GetTsectPnt()`: the point stored in a pseudo-B-rep fillet vertex use.
    Vertexuse(VertexuseId),
    /// A point this call allocated (`new SmTsectPnt`, owned by `sDeletePnts`): an index
    /// into [`TsectStore`].
    Local(usize),
}

/// The locals of the trace (:2028-2090), set by C3.
#[derive(Debug, Clone)]
pub struct TraceLocals {
    /// `sDomain1`, `sDomain2` after `SetupOffsetExtension`.
    pub domains: [Extent2d; 2],
    /// `dThisApproxTol3d = GetThisApproxTol3d()`.
    pub approx_tol_3d: f64,
    /// `dAngleTol = GetThisAngTolRad()`.
    pub angle_tol: f64,
    /// `sDir`: the trace start direction.
    pub dir: Vec3,
    /// `bReverseTracing`.
    pub reverse_tracing: bool,
    /// `bExtendBefore` (the local; `m_bExtendBefore` is the solver's).
    pub extend_before: bool,
    /// `bExtendAfter` (the local).
    pub extend_after: bool,
}

/// One pass of the `lWhichSurf` loop after collection (:1593-1752): the UV trim curve
/// of `GetEdgeuse(lWhichSurf)` and `sAllTsectPnts`.
#[derive(Debug, Clone)]
pub struct SurfPass {
    /// `pUVCurveFilletedEdge` (a copy of the edge use's trim curve).
    pub uv_curve: Curve,
    /// `sAllTsectPnts`.
    pub all: Vec<TsRef>,
}

/// `SM_CAST_PTR(SmBSplineCurve, pCurve)`: the B-spline part of the kinds derived from
/// `SmBSplineCurve` (`SmLine`, `SmEllipse`/`SmCircle`, `SmParabola`, `SmHyperbola`),
/// `None` (upstream `NULL`) for the others.
pub const fn bspline_curve_cast(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Hermite(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::Conic(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}

/// `SM_CAST_PTR(SmBSplineSurface, pSurface) != NULL`: the kinds derived from
/// `SmBSplineSurface` (`SmPlane`, `SmSurfOfRevolution`, `SmSurfOfExtrusion`, and
/// through `SmSurfOfRevolution` `SmCone`/`SmCylinder`, `SmSphere`, `SmTorus`).
fn is_bspline_surface(surface: &Surface) -> bool {
    matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::ProceduralBlend(_)
    )
}

/// The `aPointAndDerivatives[2]` of an `Evaluate(t, 1, ..)` call.
pub fn c1_pos_and_tangent(pv: &[Vec3]) -> Result<[Vec3; 2]> {
    match pv {
        [p, d, ..] => Ok([*p, *d]),
        _ => Err(invalid("short curve evaluation")),
    }
}

/// Not upstream: the name of the rail end's foot `uv` on the closed base surface `base`
/// nearest `near`, its edge use's trim curve at the rail's end ([`super::p1::period_name_nearest`]),
/// taken only where it lies nearer `near` than `uv` does: a foot already named on the trim
/// curve's side keeps its name. On a closed edge, whose trim curve's ends name one point a
/// period apart, each end's foot can be named at the other end's name (a round on a
/// cylinder's rim: the feet at 0 and 2 pi r named 2 pi r and 0); both are then across, and
/// [`c1_collect_points`] keeps both names. On a surface that does not close, `uv` itself.
///
/// # Errors
///
/// Those of [`super::p1::period_name_nearest`].
pub fn rail_end_named_by_trim_end(
    k: &Kernel,
    base: &Surface,
    uv: Point2,
    near: Point2,
) -> Result<Point2> {
    let named = super::p1::period_name_nearest(k, base, uv, near)?;
    Ok(if named.distance(near) < uv.distance(near) {
        named
    } else {
        uv
    })
}

/// `lWhichSurf` as a `UVPos` index.
pub fn c2_srf_index(which_surf: usize) -> Result<crate::intersect::surface_intersector::p1::SrfIndex> {
    use crate::intersect::surface_intersector::p1::SrfIndex;
    match which_surf {
        0 => Ok(SrfIndex::First),
        1 => Ok(SrfIndex::Second),
        _ => Err(invalid("surface index past the pair")),
    }
}

/// The `kk` loop of :1830-1843: `None` when `t` is within `SM_EFF_ZERO_SQRT*dScale`
/// of a parameter already present (the scan stops at the first entry that is either
/// that close or greater than `t`), else the insert index.
pub fn c2_insert_index(proj_params: &[f64], t: f64, d_scale: f64) -> Option<usize> {
    use crate::math::EFF_ZERO_SQRT;
    let mut index_of_insert = proj_params.len();
    for (kk, &p) in proj_params.iter().enumerate() {
        if (t - p).abs() < EFF_ZERO_SQRT * d_scale {
            return None;
        } else if t < p {
            index_of_insert = kk;
            break;
        }
    }
    Some(index_of_insert)
}

/// :1960-1977: `SM_CAST_PTR(SmBSplineSurface, pBaseSrf)`, else (another level of
/// offset surface) `SM_CAST_PTR(SmBSplineSurface, pOffsetSurf->GetBaseSurface())`;
/// `NER` when the base is not an offset surface or its base not a B-spline.
pub fn c3_bspline_base(base: &Surface, side: usize) -> Result<&Surface> {
    if is_bspline_surface(base) {
        return Ok(base);
    }
    // If the base surface is not an SmBSplineSurface, maybe it's another level of
    // offset surface; check one more level.
    let SurfaceKind::OffsetSurface(offset) = base.kind() else {
        return Err(fail(SolverFailure::BaseSurfaceNotBSpline {
            side,
            kind: base.type_string(),
        }));
    };
    let inner = offset.base_surface();
    if is_bspline_surface(inner) {
        Ok(inner)
    } else {
        Err(fail(SolverFailure::BaseSurfaceNotBSpline {
            side,
            kind: inner.type_string(),
        }))
    }
}

/// Not upstream (#17218): each surface's `[u, v]` period, `None` where not periodic.
pub fn uv_periods_of(k: &Kernel, surfaces: &[Surface; 2]) -> Result<[[Option<f64>; 2]; 2]> {
    let mut periods = [[None; 2]; 2];
    for (surface, period) in surfaces.iter().zip(periods.iter_mut()) {
        let [pu, pv] = period;
        let nat = surface.natural_uv_domain_if_built();
        if surface.is_periodic(k, &nat, SurfParamType::U)? {
            *pu = Some(nat.size().x);
        }
        if surface.is_periodic(k, &nat, SurfParamType::V)? {
            *pv = Some(nat.size().y);
        }
    }
    Ok(periods)
}

/// Not upstream (tangency-labs/solidcraft#16686): the trace's account of a flush that
/// could not make its fillet geometry (its surface not skinned, or its self-intersection
/// not smoothed). Such a flush returns before the geometry gets its surface, centre line
/// and rails; upstream only notes the solver's (sticky, never reset) status, and with
/// every point processed returns success, leaving the geometry without curves (or with
/// an earlier pass's) for later steps to dereference or merge.
///
/// Every pass flushes into the same geometry (the solver's last), so a later flush that
/// makes it overwrites it whole, as upstream: the failure is then spent. That is judged
/// on the intersector's own flags, not on the pass's outcome: a pass whose trace fails
/// skips its flush and can still return success, and a pass that flushes and then fails
/// (joining its curves) did make the geometry. The cusp recovery that follows a missed
/// point reads the geometry's centre line for where the pass ran into trouble, and while
/// a failure is pending that centre line is an earlier pass's, or missing: the next pass
/// would start from where an earlier pass stopped. So a pending failure is returned
/// before such a recovery, and at the end. After the boundary branch (no centre line
/// read) a later pass may still make the geometry. Two failures in a row (the boundary
/// branch between them): the latest is returned, as the one whose geometry is left.
#[derive(Debug, Default)]
pub struct UnmadeGeometry {
    /// The failure of the latest pass whose flush left the geometry unmade, until a
    /// later flush makes it.
    pending: Option<SolidError>,
}

impl UnmadeGeometry {
    /// After a pass: `unmade` and `made` are the intersector's flags (a flush could not
    /// make the geometry; a flush made it), `stat` the pass's outcome. A failed flush
    /// ends its pass, so with both flags the failure came last.
    pub fn after_pass(&mut self, unmade: bool, made: bool, stat: Result<()>) {
        if unmade {
            if let Err(e) = stat {
                self.pending = Some(e);
                return;
            }
        }
        if made {
            self.pending = None;
        }
    }

    /// Before the cusp recovery, which would read the unmade geometry's stale centre line.
    pub fn before_cusp_recovery(&mut self) -> Result<()> {
        self.pending.take().map_or(Ok(()), Err)
    }

    /// Once the passes are done.
    pub fn finish(self) -> Result<()> {
        self.pending.map_or(Ok(()), Err)
    }
}

/// The `RecordFilletError` message at :2103 and :2332.
pub const C4_RADIUS_TOO_LARGE: &str = "Offset surface intersection failed, probably radius too large";

/// :2384, `dNextT = dT + dSkipSize*(1.0+0.1*ii)`.
pub fn c4_next_t(t: f64, skip_size: f64, ii: u32) -> f64 {
    t + skip_size * (1.0 + 0.1 * f64::from(ii))
}

/// `SM_CAST_PTR(SmBSplineSurface, pSur)` of an owned surface: the surface when its kind
/// derives from `SmBSplineSurface`, else `None` (the half is then lost, as upstream).
pub fn c5_bspline_surface_cast(surface: Surface) -> Option<Surface> {
    is_bspline_surface(&surface).then_some(surface)
}

/// :2520-2551: `pRailCurve->DropPoint(sTrimIvl, sPnt, NULL, dDroppingTol, NULL, ..)`
/// (default `SM_SO_MINIMIZE`) with the dropping tolerance `tol`, then `10*tol`, then
/// `20*tol` (the double loop counter runs 10, 20, 30; the tolerance is updated after
/// each drop, so `30*tol` is never used). Returns the last dropped parameter
/// (`dSplitAtParam`, which every drop writes); `SM_ERR` when no drop succeeds.
pub fn c5_drop_split_param(
    k: &Kernel,
    rail_curve: &Curve,
    trim_ivl: &Extent1d,
    pnt: Point3,
    approx_tol_3d: f64,
    split_at_param: f64,
) -> Result<f64> {
    use crate::geom::global_solver::SolverOperation;

    let mut split_at_param = split_at_param;
    let mut dropping_tol = approx_tol_3d;
    let mut success = false;
    let mut scale = 10.0;
    while scale < 39.0 {
        let dropped = rail_curve.drop_point(
            k,
            trim_ivl,
            pnt,
            None,
            dropping_tol,
            None,
            SolverOperation::Minimize,
        )?;
        success = dropped.success;
        split_at_param = dropped.parameter;
        dropping_tol = approx_tol_3d * scale;
        if success {
            break;
        }
        scale += 10.0;
    }
    if !success {
        return Err(fail(SolverFailure::SplitPointDoesNotDropOnRail {
            tol: approx_tol_3d,
        }));
    }
    Ok(split_at_param)
}

/// `SmVector3d::Unitize()` in place (`bSignalBadInput = TRUE`): a vector of squared
/// length below `SM_EFF_ZERO_SQ` becomes `(0, 0, 1)` and the status is
/// `SM_ERR_INVALID_INPUT`; otherwise the unit vector (unchanged when already within
/// `SM_EFF_ZERO_SQ` of unit squared length).
pub fn c6_unitize(v: &mut Vec3) -> Result<()> {
    match v.unitize() {
        Ok(u) => {
            *v = u;
            Ok(())
        }
        Err(e) => {
            *v = Vec3::Z;
            Err(e)
        }
    }
}

// =====================================================================================
// CALLEES of topology.edgeuse_p3 (ported): thin adapters with upstream's defaults
// =====================================================================================

/// `SER(pEU->GetOrCreateUVTrimCurve(rpUVTrimCurve))` with the defaults
/// (`pdOptDistToSurf = pdOptDeviation = NULL`, `bOKToMakeUVTrimCurve = TRUE`,
/// `SmEdgeuse.h:127-136`): [`edgeuse_p3::get_or_create_uv_trim_curve`] (which builds
/// and attaches a missing curve to `brep`), its failing status returned, then a copy
/// of the curve attached to the edge use or its mate (`GetUVTrimCurve`).
pub fn get_or_create_uv_trim_curve(k: &Kernel, brep: &mut Brep, edgeuse: EdgeuseId) -> Result<Curve> {
    edgeuse_p3::get_or_create_uv_trim_curve(k, brep, edgeuse, false, false, true)?.status?;
    // a successful fetch with bOKToMakeUVTrimCurve = TRUE always leaves a curve
    eu::uv_trim_curve(brep, edgeuse)?.0.cloned().ok_or_else(|| {
        SolidError::blend_null_defect(
            OP,
            "the edge use has no uv trim curve after one was fetched or made",
        )
    })
}

/// `SmEdgeuse::EvaluateBinormal(t, FALSE, rPnt, rBinVec, &sTangent, NULL, &sUVParameter)`
/// ([`edgeuse_p3::evaluate_binormal`]; `bUse3DOnly = FALSE`: get or create the UV trim
/// curve, so the target B-rep may change; no `pOptUVDir`).
pub fn evaluate_binormal(
    k: &Kernel,
    brep: &mut Brep,
    edgeuse: EdgeuseId,
    t: f64,
) -> Result<BinormalEval> {
    edgeuse_p3::evaluate_binormal(k, brep, edgeuse, t, false, &BinormalOptions::default())
}

/// The inputs of `sFI.DoPointIntersection(m_crContext, sTsectPnts, bExtendBefore,
/// bExtendAfter, &sDir, NULL, &dThisApproxTol3d, &dAngleTol, ..)`.
#[derive(Debug, Clone, Copy)]
pub struct PointIntersectionArgs {
    /// `bExtendBefore`.
    pub extend_before: bool,
    /// `bExtendAfter`.
    pub extend_after: bool,
    /// `&sDir` (the end direction is `NULL`).
    pub start_dir: Option<Vec3>,
    /// `&dThisApproxTol3d`.
    pub approx_tol_3d: f64,
    /// `&dAngleTol`.
    pub ang_tol_rad: f64,
}

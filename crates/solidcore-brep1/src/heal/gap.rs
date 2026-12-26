// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::heal::gap::*;
pub(crate) use ::solidcore_geometry4::heal::gap::*;
pub(crate) use ::solidcore_geometry6::heal::gap::*;
pub(crate) use ::solidcore_geometry7::heal::gap::*;
pub(crate) use ::solidcore_geometry8::heal::gap::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{are_same_to_tol, eff_zero_param};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::{drop_result_verdict, DropVerdict};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::vertexuse as vu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};

use crate::error::heal::HealFailure;

/// Methods of [`Gap`] that need more than its own crate has.
pub trait GapInBrep1: Sized {
    fn assign(&mut self, other: &Self);
}

impl GapInBrep1 for Gap {
    /// `operator=(const SmGap&)`: copies the gap length, and the topology and
    /// parameters when `other` is of the same class.
    fn assign(&mut self, other: &Self) {
        *self.length_mut() = other.length();
        match (self, other) {
            (Self::VertexEdge(a), Self::VertexEdge(o)) => {
                a.vertexuse = o.vertexuse;
                a.edge_t = o.edge_t;
            }
            (Self::VertexFaceTrimCurve(a), Self::VertexFaceTrimCurve(o)) => {
                a.vertexuse = o.vertexuse;
                a.uv_trim_curve_t = o.uv_trim_curve_t;
            }
            (Self::VertexFace(a), Self::VertexFace(o)) => {
                a.vertexuse = o.vertexuse;
                a.face_uv = o.face_uv;
            }
            (Self::EdgeEdge(a), Self::EdgeEdge(o)) => {
                a.edgeuse0 = o.edgeuse0;
                a.edgeuse1 = o.edgeuse1;
                a.edge_t0 = o.edge_t0;
                a.edge_t1 = o.edge_t1;
            }
            (Self::EdgeFaceTrimCurve(a), Self::EdgeFaceTrimCurve(o)) => {
                a.edgeuse = o.edgeuse;
                a.edge_t = o.edge_t;
                a.uv_trim_curve_t = o.uv_trim_curve_t;
            }
            (Self::EdgeFace(a), Self::EdgeFace(o)) => {
                a.edgeuse = o.edgeuse;
                a.edge_t = o.edge_t;
                a.face_uv = o.face_uv;
            }
            _ => {}
        }
    }
}

// ---- gap array ------------------------------------------------------------------------

/// A list of gaps and the index of the longest one added (`SmGapArray`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GapArray {
    /// `m_lMaxGap3d`: the index of the longest gap added (`SM_BIG_ULONG` = `None`).
    max_gap_3d: Option<usize>,
    /// `m_sGaps`.
    gaps: Vec<Gap>,
}

impl GapArray {
    /// `SmGapArray()`: empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            max_gap_3d: None,
            gaps: Vec::new(),
        }
    }

    /// `operator[]`: the gap at `index`.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<&Gap> {
        self.gaps.get(index)
    }

    /// `ReSet`: empties the list.
    pub fn reset(&mut self) {
        self.gaps.clear();
        self.max_gap_3d = None;
    }

    /// `GetSize`.
    #[must_use]
    pub fn len(&self) -> usize {
        self.gaps.len()
    }

    /// True when the list is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.gaps.is_empty()
    }

    /// `GetMaxGap`: the longest gap added.
    #[must_use]
    pub fn max_gap(&self) -> Option<&Gap> {
        self.max_gap_3d.and_then(|i| self.gaps.get(i))
    }

    /// `GetMaxGapLength`: its length, `0` without one.
    #[must_use]
    pub fn max_gap_length(&self) -> f64 {
        self.max_gap().map_or(0.0, Gap::length)
    }

    /// The index of the longest gap added (`m_lMaxGap3d`).
    #[must_use]
    pub const fn max_gap_index(&self) -> Option<usize> {
        self.max_gap_3d
    }

    /// `Add`: appends `gap`, noting it as the longest when it is longer than the
    /// current longest (or the first).
    pub fn add(&mut self, gap: Gap) {
        let longer = match self.max_gap() {
            None => true,
            Some(m) => gap.length() > m.length(),
        };
        if longer {
            self.max_gap_3d = Some(self.gaps.len());
        }
        self.gaps.push(gap);
    }

    /// Appends every gap exactly as sequential calls to [`Self::add`] (WR-90).
    ///
    /// Finite lengths retain the earliest maximum; nonfinite lengths follow the
    /// existing `add` comparison semantics, including a leading NaN staying selected.
    pub fn append(&mut self, other: &Self) {
        for gap in other.gaps.iter().copied() {
            self.add(gap);
        }
    }
}

/// Methods of [`GapFunction`] that need more than its own crate has.
pub trait GapFunctionInBrep1<'a>: Sized {
    fn sampled_crv_srf_upper_bound_on_net(
        &mut self,
        k: &Kernel,
        uv_trim: Option<&Curve>,
        bound: f64,
        limit: f64,
    ) -> Result<Option<f64>>;
}

impl<'a> GapFunctionInBrep1<'a> for GapFunction<'a> {
    /// Net-accelerated sampled upper bound for a `CrvSrf` gap function against `limit`
    /// (not upstream): evaluates the exact same sample parameters `sample_normalized_values`
    /// that [`Self::crv_srf_gap`] samples, bounding each sample against `other`'s certified
    /// B-spline net `N` (`|S(u, v) - N(u, v)| <= bound`) using `uv_trim` as a zero-drop
    /// candidate witness first and falling back to a drop on `N`. By the triangle inequality,
    /// any in-domain witness `(u, v)` proves at that sample parameter that
    /// `min_{uv} |P - S(uv)| <= |P - S(u, v)| <= |P - N(u, v)| + bound`.
    ///
    /// This is a **sampled measurement** matching `crv_srf_gap`'s sample set, NOT a full-span
    /// curve-to-surface enclosure (`docs/validity-and-tolerances.md` §10). Returns
    /// `Ok(Some(max_upper))` only when every sampled parameter is bounded `<= limit`; returns
    /// `Ok(None)` as soon as any sample cannot be bounded, so the caller falls back to `S`.
    fn sampled_crv_srf_upper_bound_on_net(
        &mut self,
        k: &Kernel,
        uv_trim: Option<&Curve>,
        bound: f64,
        limit: f64,
    ) -> Result<Option<f64>> {
        let GapGeometry::CrvSrf { curve, other } = self.geometry else {
            return Ok(None);
        };
        if !(bound.is_finite() && bound >= 0.0 && limit.is_finite() && bound <= limit) {
            return Ok(None);
        }
        let vals = self.sample_normalized_values(k)?;
        let cu = self.sample_cnt_u;
        let domain = other.natural_uv_domain_with_nurb(k)?;
        let tol = self.xsect_tol_3d;
        let mut max_upper = 0.0_f64;
        let mut guess: Option<Point2> = None;

        for ii in 0..cu {
            let this_u = self.sample_ivl_u.evaluate(at(&vals, ii)?);
            let Some(this_pos) = ignored(curve.evaluate_point(k, this_u))? else {
                return Ok(None);
            };
            if !(this_pos.x.is_finite() && this_pos.y.is_finite() && this_pos.z.is_finite()) {
                return Ok(None);
            }
            let mut sample_upper: Option<f64> = None;

            if let Some(trim) = uv_trim {
                if trim.natural_interval().contains_value(this_u, EFF_ZERO) {
                    if let Some(uv_pt) = ignored(trim.evaluate_point(k, this_u))? {
                        let uv = Point2::new(uv_pt.x, uv_pt.y);
                        if domain.contains_point(uv, 0.0) {
                            if let Some(q) =
                                ignored(NetScope::with_net(k, || other.evaluate_point(k, uv)))?
                            {
                                if let Some(upper) = certified_triangle_upper(this_pos, q, bound) {
                                    if upper <= limit {
                                        sample_upper = Some(upper);
                                        guess = Some(uv);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if sample_upper.is_none() {
                let (mut ok, mut uv, mut dist) =
                    NetScope::with_net(k, || surface_drop(k, other, this_pos, &domain, guess))?;
                let try_global = guess.is_some()
                    && (!ok
                        || dist > tol * 100.0
                        || (dist > tol && domain.is_point_on_boundary(uv, EFF_ZERO).0));
                if try_global {
                    (ok, uv, dist) =
                        NetScope::with_net(k, || surface_drop(k, other, this_pos, &domain, None))?;
                }
                let _ = dist;
                if ok && domain.contains_point(uv, 0.0) {
                    if let Some(q) = ignored(NetScope::with_net(k, || other.evaluate_point(k, uv)))?
                    {
                        if let Some(upper) = certified_triangle_upper(this_pos, q, bound) {
                            if upper <= limit {
                                sample_upper = Some(upper);
                                guess = Some(uv);
                            }
                        }
                    }
                }
            }

            let Some(upper) = sample_upper else {
                return Ok(None);
            };
            max_upper = max_upper.max(upper);
        }

        Ok(Some(max_upper))
    }
}

/// For a procedural surface whose exact definition `S` is proved to stay within a finite
/// uniform bound `B` of its B-spline net `N` (`|S(u, v) - N(u, v)| <= B` over the domain)
/// and whose evaluations on `k` currently use `S` rather than `N`, returns `Some(B)`.
///
/// Uncertified blends (`ProceduralBlend::is_uncertified`, whose stored bound is only a
/// sampled estimate) return `None` so callers fall through to exact `S`.
pub fn certified_net_bound(k: &Kernel, surface: &Surface) -> Option<f64> {
    if let SurfaceKind::ProceduralBlend(pb) = surface.kind() {
        let b = pb.bound();
        if !pb.is_uncertified() && !pb.net_answers(k) && b.is_finite() && b >= 0.0 {
            return Some(b);
        }
    }
    if let Some(sweep) = surface.procedural_sweep() {
        let b = sweep.bound();
        if !sweep.sweep.net_answers(k) && b.is_finite() && b >= 0.0 {
            return Some(b);
        }
    }
    None
}

/// Outward-rounded upper bound on `|a - b| + bound` using [`crate::geom::certified::distance`],
/// `nurbs::math::gamma`, and `next_up`, so every rounding step moves outward in the object's
/// own frame (`docs/definitions-and-certificates.md` §7).
pub fn certified_triangle_upper(a: Point3, b: Point3, bound: f64) -> Option<f64> {
    use crate::geom::certified::{distance, gamma, next_up, UNDERFLOW_ROOT};
    if !(a.x.is_finite()
        && a.y.is_finite()
        && a.z.is_finite()
        && b.x.is_finite()
        && b.y.is_finite()
        && b.z.is_finite()
        && bound.is_finite()
        && bound >= 0.0)
    {
        return None;
    }
    let d = distance(a, b);
    // `gamma(6)` encloses `distance`'s `gamma(5)` plus the rounding of `gamma` itself.
    let d_err = next_up(next_up(gamma(6) * d.value) + UNDERFLOW_ROOT);
    let d_hi = next_up(d.value + d_err);
    let upper = next_up(d_hi + bound);
    upper.is_finite().then_some(upper)
}

/// Certified-net upper bound for a point-to-surface gap against `limit` (not upstream):
/// checks candidate in-domain UV `witnesses` on `surface`'s certified B-spline net `N` first,
/// then falls back to dropping `point` on `N`. Returns `Ok(Some(upper))` only when the
/// outward-rounded triangle bound `|point - N(uv)| + bound <= limit`, proving
/// `min |point - S| <= limit`.
pub fn certified_pt_srf_upper_bound(
    k: &Kernel,
    surface: &Surface,
    point: Point3,
    witnesses: &[Point2],
    bound: f64,
    limit: f64,
) -> Result<Option<f64>> {
    if !(bound.is_finite()
        && bound >= 0.0
        && limit.is_finite()
        && bound <= limit
        && point.x.is_finite()
        && point.y.is_finite()
        && point.z.is_finite())
    {
        return Ok(None);
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    for &uv in witnesses {
        if uv.x.is_finite() && uv.y.is_finite() && domain.contains_point(uv, 0.0) {
            if let Some(q) = ignored(NetScope::with_net(k, || surface.evaluate_point(k, uv)))? {
                if let Some(upper) = certified_triangle_upper(point, q, bound) {
                    if upper <= limit {
                        return Ok(Some(upper));
                    }
                }
            }
        }
    }
    let (ok, uv, _) = NetScope::with_net(k, || surface_drop(k, surface, point, &domain, None))?;
    if ok && domain.contains_point(uv, 0.0) {
        if let Some(q) = ignored(NetScope::with_net(k, || surface.evaluate_point(k, uv)))? {
            if let Some(upper) = certified_triangle_upper(point, q, bound) {
                if upper <= limit {
                    return Ok(Some(upper));
                }
            }
        }
    }
    Ok(None)
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve_cache` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve_cache::*;
pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;

use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::object;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{approx_tol_3d, context_approx_tol_3d, is_zero, SmallTopoType};
use crate::geom::tree::{
    AuxDataType, CurveSpanRef, NodeData, NodeGeomType, NodeId, Tree, TreeNode, TreeOwner,
};
use crate::geom::vector3d::{acos, sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::crv_basic::Curve as Nurb;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::{
    copy_nurb_curve, create_bez_segments, crv_split, crv_trim, to_euclid,
};

// Canonical query-only reservations. Ordinary cache construction does not inspect
// these headers or allocate observer data. Native calls with a Kernel are metered
// at dispatch; the no-Kernel leaf helpers below are reserved here instead.
pub fn query_charge(k: &Kernel, amount: Option<u64>) -> Result<()> {
    crate::curve::curve::p3::charge_query_work(k, amount, OP_TESS)
}

pub fn query_nurb_copy(k: &Kernel, n: &Nurb) -> Result<()> {
    if k.context.proof_work().is_none() {
        return Ok(());
    }
    query_charge(
        k,
        (|| {
            let points = u64::try_from(n.cpts().len()).ok()?;
            let knots = u64::try_from(n.knots().len()).ok()?;
            // Compact copy, possible knot COW and both fix-up scratch vectors.
            224_u64
                .checked_add(points.checked_mul(33)?)?
                .checked_add(knots.checked_mul(21)?)?
                .checked_add(knots.checked_mul(2)?.checked_add(8)?.checked_mul(48)?)
        })(),
    )
}

pub fn query_nurb_partition(k: &Kernel, n: &Nurb, splitting: bool) -> Result<()> {
    if k.context.proof_work().is_none() {
        return Ok(());
    }
    query_charge(
        k,
        (|| {
            let points = u64::try_from(n.cpts().len()).ok()?;
            let knots = u64::try_from(n.knots().len()).ok()?;
            let p = u64::try_from(n.degree()).ok()?;
            let q = p.checked_add(1)?;
            let out_points = if splitting {
                points.checked_add(q)?
            } else {
                points.checked_add(p.checked_mul(2)?)?
            };
            let out_knots = knots.checked_add(q.checked_mul(2)?)?;
            let triangle = p.checked_mul(q)?.checked_div(2)?;
            1264_u64
                .checked_add(out_points.checked_mul(32)?)?
                .checked_add(out_knots.checked_mul(8)?)?
                .checked_add(points.checked_add(knots)?.checked_mul(2)?)?
                .checked_add(q.checked_mul(8)?)?
                .checked_add(triangle.checked_mul(if splitting { 1 } else { 2 })?)
        })(),
    )
}

pub fn query_output_space<O: Copy + PartialEq>(
    k: &Kernel,
    cache: &mut CurveCache<O>,
    span_capacity: &mut usize,
    leaves: &mut Vec<Nurb>,
    leaf_capacity: &mut usize,
    n: &Nurb,
    copying: bool,
) -> Result<()> {
    let work = k.context.proof_work();
    crate::curve::curve::p2::proof_vec_capacity(
        work,
        &mut cache.spans,
        span_capacity,
        1,
        264,
        OP_TESS,
    )?;
    crate::curve::curve::p2::proof_vec_capacity(work, leaves, leaf_capacity, 1, 120, OP_TESS)?;
    if copying {
        query_nurb_copy(k, n)?;
    }
    query_charge(k, Some(512))
}

/// The Bezier decomposition of a curve (`SmCurveCache`). `O` is the caller's
/// object handle type of the decomposition [`Tree`].
#[derive(Debug, Clone)]
pub struct CurveCache<O> {
    /// `m_crCurve` (a copy, see the module deviations).
    pub curve: Curve,
    /// The curve's handle, reported as the tree's owner object.
    pub curve_handle: Option<O>,
    /// `m_sInterval`: the interval covered by the tree.
    pub interval: Extent1d,
    /// `m_pTree`.
    pub tree: Option<Tree<O>>,
    /// `m_pContinuities`: continuity at every knot of the curve (full trees only).
    pub continuities: Vec<ContinuityType>,
    /// `m_bTriedToCreateAnalytical`.
    pub tried_analytic: bool,
    /// `m_pAnalyticalCurve`.
    pub analytic: Option<Curve>,
    /// `m_sBezMgr` until the tree is built (then in the tree).
    pub spans: Vec<BezierSpan>,
    /// `m_sParentMgr` until the tree is built (then in the tree).
    pub parents: Vec<BezierAux1d>,
    /// The tessellation controls.
    pub opts: CurveCacheOptions,
    /// `SmTol::GetZoneTol3d(&m_crCurve)` resolved by the caller: the tolerance of the
    /// edge whose shape the curve defines (see the module deviations). `None` for a
    /// curve that defines no edge's shape.
    pub owner_zone_tol_3d: Option<f64>,
}

impl<O: Copy + PartialEq> CurveCache<O> {
    /// A cache of `curve` over `interval` with the tessellation controls `opts`,
    /// not tessellated yet (`SmCurveCache::SmCurveCache`).
    #[must_use]
    pub fn new(curve: Curve, interval: Extent1d, opts: CurveCacheOptions) -> Self {
        Self {
            curve,
            curve_handle: None,
            interval,
            tree: None,
            continuities: Vec::new(),
            tried_analytic: false,
            analytic: None,
            spans: Vec::new(),
            parents: Vec::new(),
            opts,
            owner_zone_tol_3d: None,
        }
    }

    /// This cache in another handle space, naming the curve `handle` (not upstream; see
    /// [`crate::curve::curve::p5::make_curve_cache`]): what a build with `handle` gives,
    /// since the handle is only stored. `None` when the tree names other objects.
    pub fn retag<P: Copy + PartialEq>(&self, handle: Option<P>) -> Option<CurveCache<P>> {
        let tree = match &self.tree {
            Some(t) => Some(t.retag_curve_tree(handle)?),
            None => None,
        };
        let analytic = match &self.analytic {
            Some(a) => Some(a.clone_detached().ok()?),
            None => None,
        };
        Some(CurveCache {
            curve: self.curve.clone_detached().ok()?,
            curve_handle: handle,
            interval: self.interval,
            tree,
            continuities: self.continuities.clone(),
            tried_analytic: self.tried_analytic,
            analytic,
            spans: self.spans.clone(),
            parents: self.parents.clone(),
            opts: self.opts,
            owner_zone_tol_3d: self.owner_zone_tol_3d,
        })
    }

    /// Sets the handle of the cached curve, reported as the owner object of the
    /// tree built afterwards.
    pub fn set_curve_handle(&mut self, handle: Option<O>) {
        self.curve_handle = handle;
    }

    /// Sets the zone tolerance of the edge whose shape the cached curve defines
    /// (`SmTol::GetZoneTol3d(&m_crCurve)`, resolved by the caller, which holds the
    /// B-rep): the tessellation's approximation tolerance is half of it. `None` (the
    /// default) for a curve that defines no edge's shape.
    pub fn set_owner_zone_tol_3d(&mut self, zone_tol_3d: Option<f64>) {
        self.owner_zone_tol_3d = zone_tol_3d;
    }

    /// `SmCurveCache_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        TYPE
    }

    /// `"SmCurveCache_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        TYPE_STRING
    }

    /// [`is_kind_of`] (`IsKindOf`).
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        is_kind_of(t)
    }

    /// The cached curve (`GetCurve`).
    #[must_use]
    pub const fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The interval covered by the decomposition (`m_sInterval`).
    #[must_use]
    pub const fn interval(&self) -> &Extent1d {
        &self.interval
    }

    /// The tessellation controls.
    #[must_use]
    pub const fn options(&self) -> &CurveCacheOptions {
        &self.opts
    }

    /// The decomposition tree, once built (`GetTree`).
    #[must_use]
    pub const fn tree(&self) -> Option<&Tree<O>> {
        self.tree.as_ref()
    }

    /// The continuity at every knot of the curve, computed by full-tree
    /// tessellations (`GetContinuitiesArray`).
    #[must_use]
    pub fn continuities(&self) -> &[ContinuityType] {
        &self.continuities
    }

    /// The leaf spans in curve order (`m_sBezMgr`).
    #[must_use]
    pub fn spans(&self) -> &[BezierSpan] {
        match &self.tree {
            Some(t) if self.spans.is_empty() => t.curve_spans(),
            _ => &self.spans,
        }
    }

    /// The parent data (`m_sParentMgr`).
    #[must_use]
    pub fn parents(&self) -> &[BezierAux1d] {
        match &self.tree {
            Some(t) if self.parents.is_empty() => t.curve_parents(),
            _ => &self.parents,
        }
    }

    /// Number of leaf spans (`GetSpanCount`); zero before tessellation.
    #[must_use]
    pub fn span_count(&self) -> usize {
        self.spans().len()
    }

    /// Leaf span `index` (`GetAt`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index out of range (upstream `SM_ASSERT`).
    pub fn span(&self, index: usize) -> Result<&BezierSpan> {
        self.spans()
            .get(index)
            .ok_or_else(|| invalid(OP_SPAN, "span index out of range"))
    }

    /// Parent data `index` (`GetParentAt`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index out of range (upstream `SM_ASSERT`).
    pub fn parent(&self, index: usize) -> Result<&BezierAux1d> {
        self.parents()
            .get(index)
            .ok_or_else(|| invalid(OP_PARENT, "parent index out of range"))
    }

    /// The continuity of the knot `index` (`(*m_pContinuities)[index]`).
    pub fn continuity(&self, index: usize) -> Result<ContinuityType> {
        self.continuities
            .get(index)
            .copied()
            .ok_or_else(|| invalid(OP_TESS, "continuity index out of range"))
    }

    /// Appends the next leaf span made from `bez` and its properties, returning the
    /// Bezier for the leaf list (`OutputSegment`; `copy` is upstream's
    /// `pSegmentBeziersMgr`: copy the Bezier out of scratch memory).
    pub fn output_segment(
        &mut self,
        bez: &Nurb,
        copy: bool,
        max_length: f64,
        max_chord_height_squared: f64,
        max_turning_angle_deg: f64,
        left_continuity: ContinuityType,
        right_continuity: ContinuityType,
    ) -> Nurb {
        let num_span = self.spans.len() as u64;
        // (a zero-filled GetNewElement slot: no constructor runs, so the pseudo box's
        // basis stays zero until build_tree sets it)
        let mut new = BezierSpan {
            pseudo_box: PseudoBox::zero_filled(),
            ..BezierSpan::default()
        };

        // a leaf node is its own left and right most bezier component
        new.aux.left = num_span;
        new.aux.right = num_span;
        new.aux.conts = [left_continuity, right_continuity];
        new.aux.max_length = max_length;
        new.aux.max_chord_height_squared = max_chord_height_squared;
        new.aux.max_turning_angle_deg = max_turning_angle_deg;

        // note: the pseudo box is set later in build_tree
        let u = bez.knots();
        let u0 = u.first().copied().unwrap_or(0.0);
        let um = u.get(bez.m()).copied().unwrap_or(0.0);
        // (SetMinMax status ignored upstream)
        let _ = new.aux.interval.set_min_max(u0, um);
        self.spans.push(new);

        // when asked copy the Bezier to working memory
        if copy {
            copy_nurb_curve(bez)
        } else {
            bez.clone()
        }
    }

    /// The largest leaf interval: the cache interval split into
    /// `min_segments` (when above one).
    pub fn max_step(&self) -> f64 {
        if self.opts.min_segments > 1 {
            (self.interval.max() - self.interval.min()) / self.opts.min_segments as f64
        } else {
            self.interval.max() - self.interval.min()
        }
    }

    /// The tessellation tests of `Tessellate` (`bPassTests1` / `bPassTests2`).
    pub fn passes(
        &self,
        c: &SpanConstants,
        ivl: &Extent1d,
        ch_tol_sq: f64,
        angle_tol_deg: f64,
        max_step: f64,
        approx_tol: f64,
    ) -> bool {
        let o = &self.opts;
        !((c.max_turning_angle_deg > 90.0)
            || (ivl.length() > max_step)
            || (o.chord_height_tolerance != 0.0 && c.max_chord_height_squared > ch_tol_sq)
            || (o.angle_tol_deg != 0.0 && c.max_turning_angle_deg > angle_tol_deg)
            || (o.off_axis_tolerance != 0.0 && c.off_axis_distance > o.off_axis_tolerance)
            || (o.max_3d_distance != 0.0 && c.max_length > o.max_3d_distance)
            || (c.curve_distance > approx_tol))
    }

    /// The data of node data `r` during the build (copied out).
    pub fn aux_of(&self, r: CurveSpanRef) -> Result<BezierAux1d> {
        match r {
            CurveSpanRef::Span(i) => self.spans.get(i).map(|s| s.aux),
            CurveSpanRef::Parent(i) => self.parents.get(i).copied(),
        }
        .ok_or_else(|| invalid(OP_TREE, "span data index out of range"))
    }
}

/// `SmTol::GetApproxTol3d(&m_crCurve)`: half the curve's zone tolerance, the
/// `SmCurve` branch of `SmTol::GetZoneTol3d(const SmObject*)` (the tolerance of the
/// edge whose shape the curve defines, else the system value). The edge's tolerance
/// is `owner_zone_tol_3d`, resolved by the cache's builder, which holds the B-rep, else
/// the one recorded on the curve ([`Curve::owner_zone_tol_3d`]).
///
/// # Errors
///
/// [`SolidError::Unported`] for a curve with an owner and no resolved or recorded
/// tolerance: the owner may be (or lead to) an edge whose tolerance only the B-rep holds.
pub fn curve_approx_tol_3d(k: &Kernel, curve: &Curve, owner_zone_tol_3d: Option<f64>) -> Result<f64> {
    if let Some(zone_tol_3d) = owner_zone_tol_3d.or_else(|| curve.owner_zone_tol_3d()) {
        return Ok(0.5 * zone_tol_3d);
    }
    if curve.owner().is_some() {
        // DISPATCH GAP: SmTol::GetZoneTol3d(const SmObject*) (geom.tol, green) on a curve
        // whose owner neither the builder resolved nor the curve records (the edge's
        // tolerance needs the `&Brep`): an edge's curve borrowed from its record. A
        // caller with the B-rep passes topology::edge::evaluation_curve's copy, which
        // carries the edge's tolerance (or builds with make_curve_cache_with_zone_tol)
        return Err(SolidError::Unported {
            upstream: "SmTol::GetZoneTol3d(const SmObject*)",
            unit: "geom.tol",
        });
    }
    Ok(approx_tol_3d(k, SmallTopoType::NormalSize))
}

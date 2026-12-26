// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, are_parallel, are_perpendicular, are_same, eff_zero, scaled_zero_sq_of,
    xsect_tol_3d_from_zones, zone_tol3d, ScaledZero, UNINIT_TOL, ZONE_TOL_3D,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SurfaceIntersector};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::is_live_topology_member;
use crate::topology::face::p2 as face_p2;
use crate::topology::{Brep, EdgeuseId};
use crate::EntityRef;

use super::p1::{
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
};
use super::p3::curve_is_degenerate;
use super::p7::NoObject;
const OP_UV: &str = "intersect::curve_class::p2::interval_uv";
pub const OP_REFINE: &str = "intersect::curve_class::p2::refine_cci_to_surfaces";

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep3<O: ClassObject + 'static>: Sized {
    fn assign_from(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
    ) -> Result<()>;
    fn has_dead_topology_point_object(
        &self,
        geometry: &impl ClassGeometry<O>,
        brep: Option<&Brep>,
    ) -> Result<bool>;
    fn interval_min_uv(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        uv: Point2,
    ) -> Result<Point2>;
    fn interval_max_uv(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        uv: Point2,
    ) -> Result<Point2>;
    fn interval_uv_at(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        uv: Point2,
    ) -> Result<Point2>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep3<O> for CurveClassification<O> {
    /// Makes this classification a copy of `other` (`operator=`): every member, the
    /// target loops and the intervals (the interval array is sized with
    /// [`CurveClassification::set_size`], so an empty `other` frees it). An owned curve
    /// of `other` is deep-copied upstream: its handle is copied when the curve can be
    /// copied, else (`SmCurve::Copy` fails, status ignored) this classification keeps its
    /// curve, or none when it owned it (upstream freed it first).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when `other` owns a handle that is not a curve; those
    /// of [`CurveClassification::set_size`] (none for a valid `other`).
    fn assign_from(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
    ) -> Result<()> {
        self.native_material_face = None;
        self.native_foreign_support = None;
        let mut copied_curve = true;
        // when needed - free old curve
        if self.is_curve_owned && self.curve.is_some() {
            self.curve = None;
        }

        // copy member values
        self.is_curve_owned = other.is_curve_owned;
        match other.curve {
            Some(c) if self.is_curve_owned => {
                // deep copy (the handle stands for the copy); on failure m_cpCurve is
                // left unchanged (status ignored)
                let curve = geometry.curve(c).ok_or(SolidError::invalid_input(
                    OP_CC,
                    "owned classification curve is not a curve",
                ))?;
                copied_curve = ignored(curve.copy(k))?.is_some();
                if copied_curve {
                    self.curve = Some(c);
                }
            }
            _ => self.curve = other.curve,
        }

        // sm_CopiedUVCurve1: the copy keeps `other`'s curve handle, so the UV curve of the
        // copied SmCrvOnSurf is `other`'s UV curve
        self.uv_curve1 = other.uv_curve1;
        self.is_curve_current = other.is_curve_current;
        self.surface1 = other.surface1;
        self.surface2 = other.surface2;
        self.doing_cross_hatch = other.doing_cross_hatch;
        self.doing_fillets = other.doing_fillets;
        self.ok_to_set_tolerance = other.ok_to_set_tolerance;
        self.source_reach = other.source_reach;
        self.seam_hint = other.seam_hint;
        if copied_curve && self.curve == other.curve {
            self.native_material_face = other.native_material_face;
            self.native_foreign_support = other.native_foreign_support;
        }
        self.tgt_loops_only = other.tgt_loops_only;
        self.tgt_loops.clear();
        self.tgt_loops.extend_from_slice(&other.tgt_loops);
        self.other_classification = other.other_classification;
        self.face = other.face;
        self.uv_curve2 = other.uv_curve2;
        self.ti = other.ti;

        self.src_zone_tol_3d = other.src_zone_tol_3d;

        self.interval = other.interval;
        self.set_size(k, other.data.len())?;
        for (dst, src) in self.data.iter_mut().zip(&other.data) {
            *dst = *src;
        }
        self.ignore_tangency = other.ignore_tangency;

        // all done
        Ok(())
    }

    /// Whether a vertex, edge or face of an interval boundary classification is no
    /// longer live topology of `brep` (`HasDeadTopologyPointObject`); false for no brep
    /// and for an empty classification. The objects resolve through
    /// [`ClassGeometry::topology_entity`]; one of another B-rep is not a member of `brep`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for a topology object the adapter cannot resolve to a
    /// B-rep (`SmBrep::IsLiveTopologyMember`, unit `topology.brep_p1`).
    fn has_dead_topology_point_object(
        &self,
        geometry: &impl ClassGeometry<O>,
        brep: Option<&Brep>,
    ) -> Result<bool> {
        let Some(brep) = brep else {
            return Ok(false);
        };
        if self.size() == 0 {
            return Ok(false); // empty classification has no interval boundaries to inspect
        }

        // point classifications: 0..IvlCnt inclusive
        for i in 0..=self.size() {
            let (point_class, _) = self.point_class_by_index(i)?;
            let Some(obj) = point_class.object() else {
                continue;
            };
            let obj_class = point_class.point_class();
            if obj_class == PointClassType::Vertex
                || obj_class == PointClassType::Edge
                || obj_class == PointClassType::Face
            {
                let (b, e) = geometry.topology_entity(obj).ok_or_else(|| {
                    SolidError::unported("SmBrep::IsLiveTopologyMember", "topology.brep_p1")
                })?;
                if !(std::ptr::eq(core::ptr::from_ref(b), core::ptr::from_ref(brep)) && is_live_topology_member(brep, Some(e))) {
                    return Ok(true);
                }
            }
        }

        Ok(false)
    }

    /// The UV point of the start of interval `index` on the classified face's surface
    /// (`SmCurveInterval::GetMinUV`): the point of a 2D curve, the UV point of a curve on
    /// a surface (the caller's `uv` when that evaluation fails, its status being
    /// ignored), else the curve point dropped to the face's surface.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()` or no curve; `SM_ERR` for a 3D
    /// curve without a face or face surface; [`SolidError::Unported`] for a face the
    /// adapter cannot resolve to a B-rep ([`ClassGeometry::topology_entity`];
    /// `SmFace::GetSurface`, unit `topology.face_p2`); those of the surface drop.
    fn interval_min_uv(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        uv: Point2,
    ) -> Result<Point2> {
        let param = self.at(index)?.interval.min();
        self.interval_uv_at(k, geometry, param, uv)
    }

    /// The UV point of the end of interval `index` (`SmCurveInterval::GetMaxUV`; see
    /// [`CurveClassification::interval_min_uv`]).
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::interval_min_uv`].
    fn interval_max_uv(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        uv: Point2,
    ) -> Result<Point2> {
        let param = self.at(index)?.interval.max();
        self.interval_uv_at(k, geometry, param, uv)
    }

    /// `GetMinUV` / `GetMaxUV` at curve parameter `param`.
    fn interval_uv_at(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        uv: Point2,
    ) -> Result<Point2> {
        let curve = self.curve_geometry(geometry)?;

        // set output - UV point
        if curve.dim() == 2 {
            // (status ignored: an undefined point on failure)
            let p = ignored(curve.evaluate_point(k, param))?.unwrap_or(Vec3::UNDEF);
            return Ok(Point2::new(p.x, p.y));
        }
        if let CurveKind::CrvOnSurf(c) = curve.kind() {
            // (status ignored: rUV unchanged on failure)
            return Ok(ignored(c.evaluate_uv_point(k, param))?.unwrap_or(uv));
        }

        // Curve is 3d branch - Use drop point
        let Some(face) = self.face else {
            // check state - the surface must be given (the caller's classification, rule 9)
            return Err(SolidError::intersect(OP_UV, IntersectFailure::NoClassFace));
        };
        let surface = match geometry.topology_entity(face) {
            Some((b, EntityRef::Face(f))) => face_p2::surface(b, f)?,
            Some(_) => {
                return Err(SolidError::invalid_input(
                    OP_UV,
                    "face handle is not a face",
                ))
            }
            None => {
                return Err(SolidError::unported(
                    "SmFace::GetSurface",
                    "topology.face_p2",
                ))
            }
        };
        let surface = surface.ok_or_else(|| {
            Failure::new(OP_UV, IntersectFailure::FaceWithoutSurface)
                .with_status(SM_ERR)
                .into_error()
        })?;

        // (EvaluatePoint's status is ignored upstream: an undefined point on failure)
        let point = ignored(curve.evaluate_point(k, param))?.unwrap_or(Vec3::UNDEF);
        let drop = surface.drop_point::<NoObject>(
            k,
            point,
            &surface.natural_uv_domain_with_nurb(k)?,
            &DropPointOptions::default(),
        )?;
        Ok(drop.result_uv)
    }
}

/// Tightens a classification-curve / `edge` intersection `solution` onto its surfaces
/// (`sm_RefineCCIToSurfaces`). The recursion counter is bumped first and nothing is
/// done past `MAX_REFINE_RECURSION` (5) levels; nothing is done either for a solution
/// that is not a point (a range whose curve parameters differ at both ends) or for a
/// classification without both its surfaces. `sss_point` is the caller's value of the
/// output point.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for no edge where the refinement starts (upstream
/// dereferences it); [`SolidError::Unported`] from there on: the edge's curve
/// (`SmEdge::GetCurve`, unit `topology.edge`) comes first.
pub fn refine_cci_to_surfaces<O: ClassObject + 'static, S: Copy>(
    classification: &CurveClassification<O>,
    solution: &Solution<S>,
    edge: Option<O>,
    sss_point: Point3,
    recursion_count: u64,
) -> Result<RefineCci> {
    // init outputs
    let out = RefineCci {
        sss_point_flag: false,
        sss_point,
        deviation: 0.0,
        recursion_count: recursion_count.saturating_add(1),
    };

    if recursion_count > MAX_REFINE_RECURSION {
        return Ok(out); // just return with no changes.
    }

    // no work case - Not an intersection curve point solution
    let point_solution = solution.solution_type == SolutionType::SingleValue
        || are_same(solution.start.param(0)?, solution.end.param(0)?)
        || are_same(solution.start.param(1)?, solution.end.param(1)?);
    if !point_solution || classification.surface1().is_none() || classification.surface2().is_none()
    {
        return Ok(out);
    }

    // get ClassCurve and EdgeCurve xsect points (pEdge->GetCurve() comes first)
    if edge.is_none() {
        return Err(SolidError::invalid_input(OP_CC, "no edge"));
    }
    // this entry point has no adapter to resolve the edge ([`refine_cci_to_surfaces_in`]
    // has one)
    // DISPATCH GAP: SmEdge::GetCurve (topology.edge, green)
    // Proof (unreachable): B-rep-less entry point; library callers use the `_in` twin, only
    // difftest and a unit test call this one; 0 hits in the green difftest sweep.
    Err(SolidError::unported("SmEdge::GetCurve", "topology.edge"))
}

/// `SM_TOL_LINE double dTripleProdLim` of part 2a.
pub const TRIPLE_PROD_LIM: f64 = 0.0043633092847466;

/// The entry of a list upstream indexes unchecked (`InvalidInput` past its end).
pub fn entry<T: Copy>(list: &[T], index: usize) -> Result<T> {
    list.get(index).copied().ok_or(SolidError::invalid_input(
        OP_REFINE,
        "index past the surface list",
    ))
}

/// `SmSurface::Evaluate(uv, 1, 1, FALSE, FALSE, FALSE, aSrfEval)` (status ignored
/// upstream): upstream's 1d layout `[D, Dv, Du, Duv]`, undefined for a failed
/// evaluation.
pub fn srf_eval_11(k: &Kernel, surface: &Surface, uv: Point2) -> Result<[Vec3; 4]> {
    let mut vals = [Vec3::UNDEF; 4];
    let flags = EvaluateFlags {
        u_side: Side::Right,
        v_side: Side::Right,
        only_upper_half: false,
        non_zero_tangents: true,
    };
    if let Some(d) = ignored(surface.evaluate(k, uv, 1, 1, flags))? {
        let at = |i: usize, j: usize| d.get(i).and_then(|r| r.get(j)).copied();
        for (slot, (i, j)) in vals.iter_mut().zip([(0, 0), (0, 1), (1, 0), (1, 1)]) {
            if let Some(v) = at(i, j) {
                *slot = v;
            }
        }
    }
    Ok(vals)
}

/// `SmCurve::Evaluate(t, 1, bFromLeft, pv)` (status ignored upstream): the point and
/// tangent, undefined for a failed evaluation.
pub fn crv_eval_1(k: &Kernel, curve: &Curve, t: f64, from_left: bool) -> Result<[Vec3; 2]> {
    let mut pv = [Vec3::UNDEF; 2];
    if let Some(d) = ignored(curve.evaluate(k, t, 1, from_left, true))? {
        for (slot, v) in pv.iter_mut().zip(d) {
            *slot = v;
        }
    }
    Ok(pv)
}

/// `EvaluateNormal(uv, FALSE, FALSE, n)` with its status ignored (an undefined vector
/// for a failure).
pub fn normal_or_undef(k: &Kernel, surface: &Surface, uv: Point2) -> Result<Vec3> {
    Ok(ignored(surface.evaluate_normal(k, uv, Side::Right, Side::Right))?.unwrap_or(Vec3::UNDEF))
}

/// `SmSurfaceIntersector(s1, s1->GetNaturalUVDomain(), s2, ..).RefinePoint(uv1, uv2,
/// SM_IP_CROSSING, &normal, NULL, FALSE, bPtWasRefined, sUVs)` with its status ignored:
/// `bFoundAnswer` is set `TRUE` before a failing local intersection, and `sUVs` keep
/// their (undefined) values when nothing is refined.
pub fn refine_on_pair(
    k: &Kernel,
    s1: &Surface,
    s2: &Surface,
    uv1: Point2,
    uv2: Point2,
    normal: Vec3,
) -> Result<(bool, [Point2; 2])> {
    let ssi = SurfaceIntersector::new(
        k,
        s1,
        &s1.natural_uv_domain_with_nurb(k)?,
        s2,
        &s2.natural_uv_domain_with_nurb(k)?,
        false,
    )?;
    let r = ssi.refine_point(
        k,
        uv1,
        uv2,
        IntersectionPointType::Crossing,
        Some(normal),
        None,
        false,
    );
    Ok(match ignored(r)? {
        Some(Some(uvs)) => (true, uvs),
        Some(None) => (false, [Point2::UNDEF; 2]),
        None => (true, [Point2::UNDEF; 2]),
    })
}

/// The B-rep edge behind `edge` (`SmEdge::GetInterval` and the like).
pub fn tail_edge_interval<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<Extent1d> {
    let (b, e) = super::p7::edge_of(geometry, edge, "SmEdge::GetInterval")?;
    crate::topology::edge::interval(b, e)
}

/// `pEdge->GetCurve()`, copied.
pub fn tail_edge_curve<O: ClassObject + 'static>(geometry: &impl ClassGeometry<O>, edge: O) -> Result<Curve> {
    Ok(super::p3::edge_curve(geometry, edge)?
        .ok_or(SolidError::invalid_input(OP_REFINE, "edge without a curve"))?
        .clone())
}

/// Whether `surface` is owned by face `f` of `b` (`sFaceList[ii] ==
/// pCSurfaceUnique->GetOwner()`): the owner reference is the face's (its recorded
/// geometry owner key, its notify reference, or the default owner of the face's own
/// surface).
pub fn is_owned_by_face(b: &Brep, f: crate::topology::FaceId, surface: &Surface) -> bool {
    let Some(owner) = surface.owner() else {
        return false;
    };
    let entity = EntityRef::Face(f);
    b.geometry_owner_key(entity) == Some(owner)
        || b.notify_serial()
            .is_some_and(|s| crate::topology::brep::p3::topology_ref(s, entity) == owner)
        || (b.face(f).ok().and_then(|r| r.surface.as_ref()?.owner()) == Some(owner)
            && crate::topology::brep::p1::default_face_owner(b, f) == owner)
}

/// What [`tail_apply`] changed (`bModifiedCurve`, `bModifiedEdgeCurve`,
/// `bModifiedMateCurve`).
#[derive(Clone, Copy)]
#[allow(clippy::struct_excessive_bools)]
pub struct Modified {
    pub curve: bool,
    pub edge_curve: bool,
    pub mate_curve: bool,
}

/// `SER(pSrcCurve3d->LocalCurveIntersect(..))` and the solution update after it:
/// `false` for a failing status (upstream returns it; every caller ignores it).
#[allow(clippy::too_many_arguments)]
pub fn tail_curve_curve<O: ClassObject + 'static, S: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    edge: O,
    src_curve: &Curve,
    edge_curve: &Curve,
    xsect_tol_3d: f64,
    solution: &mut Solution<S>,
    out: &mut RefineCci,
) -> Result<bool> {
    let edge_interval = tail_edge_interval(geometry, edge)?;
    let r = ignored(crate::curve::curve::p3::local_curve_intersect(
        k,
        src_curve,
        &classification.interval(),
        edge_curve,
        &edge_interval,
        xsect_tol_3d,
        solution.start.param(0)?,
        solution.start.param(1)?,
    ))?;
    let Some(r) = r else {
        return Ok(false);
    };
    if let Some(ci) = r {
        out.deviation = ci.deviation;
        solution.start.solution_value = ci.deviation;
        *solution.start.param_mut(0)? = ci.my_param;
        *solution.start.param_mut(1)? = ci.other_param;
    }
    // (else upstream only warns: refined curve/edge intersection failed)
    Ok(true)
}

/// The mutable-adapter dispatch gap of the large-gap part: an adapter that cannot lend
/// what upstream edits (`upstream` names the edit).
pub fn mutable_gap(upstream: &'static str) -> SolidError {
    // DISPATCH GAP: SmBrep mutable owning context (an adapter that cannot lend the
    // object mutably)
    SolidError::unported(upstream, "topology.brep_p1")
}

/// `sm_GetCCISurfaceGaps` of the large-gap part over its copied surfaces and its
/// current UV curve list.
pub fn new_gaps<O, S: Copy>(
    k: &Kernel,
    class_curve_point: Point3,
    edge_curve_point: Point3,
    solution: &Solution<S>,
    surfaces: &[Surface],
    st: &LargeGap<O>,
) -> Result<super::p1::CciSurfaceGaps> {
    let srfs: Vec<&Surface> = surfaces.iter().collect();
    let uvs: Vec<Option<&Curve>> = st.uv_curves.iter().map(Option::as_ref).collect();
    super::p1::get_cci_surface_gaps(
        k,
        class_curve_point,
        edge_curve_point,
        solution,
        &srfs,
        &uvs,
        st.edge_surface_count,
    )
}

/// `sUVPoints[i] = uv` (`InvalidInput` past the list, which upstream writes unchecked).
pub fn set_uv(points: &mut [Point2], i: usize, uv: Point2) -> Result<()> {
    *points.get_mut(i).ok_or(SolidError::invalid_input(
        OP_REFINE,
        "index past the UV point list",
    ))? = uv;
    Ok(())
}

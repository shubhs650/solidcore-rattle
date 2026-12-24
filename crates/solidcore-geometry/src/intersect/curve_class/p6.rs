// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p6` has in this crate, besides all that the crates below have under this name.


use super::p1::compute_face_point_class;
use super::p1::compute_face_point_class_in;
use super::p1::missing_defect;
use super::p1::src_zone_tol_3d_of;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p3::are_coincident_maybe;
use super::p3::connect_intervals;
use super::p3::Coincident;
use super::curve_is_degenerate;
use super::CurveClassification;
use super::CurveInterval;
use super::IntervalPosition;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{gap_past_bound, xsect_tol_3d_from_zones, zone_tol3d, ScaledZero};
use crate::intersect::point_class::object_zone_tol_3d;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::MergeOutputs;
use crate::intersect::point_class::PointClassType as Pc;
use crate::intersect::point_class::PointClassification;
use crate::intersect::point_class::Precedence;
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{
    edge, edge as topo_edge, vertex as topo_vertex, Brep, EdgeId, VertexId, VertexuseId,
};

pub const OP: &str = "intersect::curve_class::p6";

/// `target = target.Combine(other)` through adapter `a` (which makes or defers the
/// vertex move of the propagated surf/surf/surf point).
fn combine_in<O: ClassObject>(
    a: &mut impl Imprint<O>,
    target: &mut PointClassification<O>,
    other: &PointClassification<O>,
) -> Result<()> {
    if a.combine(target, other)? == Precedence::Other {
        *target = *other;
    }
    Ok(())
}

impl<O: ClassObject> CurveClassification<O> {

    /// Integrates a homogeneous interval, combining classifications in upstream order.
    ///
    /// # Errors
    /// Propagates tolerance, geometry and unported p2/p7 failures. Invalid indices and
    /// a restart without progress return an error instead of recursing indefinitely.
    /// A surf/surf/surf point propagated to a vertex classification defers
    /// (`SmVertex::SetPoint`; [`Self::insert_curve_interval_mut`] makes the move).
    pub fn insert_curve_interval(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        input: &CurveInterval<O>,
    ) -> Result<()> {
        self.insert_curve_interval_in(&mut ReadOnly { k, g: geometry }, input)
    }

    /// `InsertCurveInterval` over either kind of adapter.
    pub fn insert_curve_interval_in(
        &mut self,
        a: &mut impl Imprint<O>,
        input: &CurveInterval<O>,
    ) -> Result<()> {
        // every restart removes one interval, or splits an interval the input ends inside
        // of, which happens at most once at each of the input's two ends. Starting from n
        // intervals, the two splits add at most two, and a removal (`connect_intervals`
        // joins two into one) needs at least two left, so there are at most n + 1
        // removals and two splits: n + 3 restarts, with no slack. A split that is refused
        // (`insert_point_class_in` false) still sets its flag; that end is then never
        // retried, which only leaves the part beyond it unlabelled (below).
        let allowed = self.size().saturating_add(3);
        let mut restarts = allowed;
        let mut split = [false; 2];
        loop {
            if !self.insert_curve_interval_step(a, input, &mut split)? {
                return Ok(());
            }
            restarts = match restarts.checked_sub(1) {
                Some(left) => left,
                None => {
                    return Err(SolidError::intersect(
                        OP,
                        IntersectFailure::RepairDidNotSettle { restarts: allowed },
                    ))
                }
            };
        }
    }

    /// Whether this classification's curve over `[lo, hi]` lies on the edge or face that
    /// `on` is classified to (not upstream, WR-647), as far as the curve's midpoint and its
    /// point at the far end `far` (`lo` or `hi`) show: each drops onto the edge's curve
    /// over the edge's interval (the face's surface) within the intersection tolerance of
    /// the two zones, as the coincident-edge branch of `MergeInterval` tests an interval's
    /// midpoint against its edge, and, for a face, also classifies inside the face's trims
    /// (`sm_ComputeFacePointClass`: Face, or an Edge or Vertex of its boundary).
    ///
    /// The test is sampled (two points), not a certificate. It is used only to narrow
    /// upstream's label, never to widen it: upstream labels the whole part with the input
    /// unconditionally, and a part this test finds off is split away instead. The default is
    /// the split, because the input (a range solution) claims only its own extent; the
    /// part beyond keeps upstream's label only when the samples agree with it. So any
    /// other class, an edge without a curve, an object the adapter does not resolve to
    /// topology (a stand-in adapter without B-reps), and a failed drop or classification
    /// are "not on" (the split), except a defect (`is_defect`, `InvalidInput`,
    /// `PortInvariant`) and an unported, cancelled or uncertified call, which propagate.
    /// Residual risk: a drop that fails on a part that does lie on the object splits it, as
    /// upstream never does, and a split there can still fail a later stage.
    fn part_lies_on(
        &self,
        a: &mut impl Imprint<O>,
        on: &PointClassification<O>,
        lo: f64,
        hi: f64,
        far: f64,
    ) -> Result<bool> {
        let r: Result<bool> = (|| {
            let part = Extent1d::from_min_max(lo, hi);
            for t in [part.evaluate(0.5), far] {
                if !self.point_lies_on(a, on, t)? {
                    return Ok(false);
                }
            }
            Ok(true)
        })();
        match r {
            Ok(on) => Ok(on),
            Err(e)
                if e.is_unported_or_cancelled()
                    || e.is_defect()
                    || matches!(
                        e,
                        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
                    ) =>
            {
                Err(e)
            }
            Err(_) => Ok(false),
        }
    }

    /// One point of [`Self::part_lies_on`]: the curve's point at parameter `t`.
    fn point_lies_on(
        &self,
        a: &mut impl Imprint<O>,
        on: &PointClassification<O>,
        t: f64,
    ) -> Result<bool> {
        let (k, g) = (a.kernel(), a.geometry());
        if on.object().and_then(|o| g.topology_entity(o)).is_none() {
            return Ok(false);
        }
        let src_zone_tol_3d = src_zone_tol_3d_of(k, Some(self));
        let point = self.curve_geometry(g)?.evaluate_point(k, t)?;
        match on.point_class() {
            Pc::Edge => {
                let e = edge_object(on)?;
                let Some(curve) = super::p3::edge_curve(g, e)? else {
                    return Ok(false);
                };
                let xsect_tol_3d =
                    xsect_tol_3d_from_zones(k, src_zone_tol_3d, object_zone_tol_3d(k, g, Some(e))?);
                let drop = curve.drop_point(
                    k,
                    &super::p3::edge_interval(g, e)?,
                    point,
                    None,
                    xsect_tol_3d,
                    None,
                    SolverOperation::Normalize,
                )?;
                Ok(drop.success && drop.distance < xsect_tol_3d)
            }
            Pc::Face => {
                let f = face_object(on)?;
                let surface = face_surface(g, f)?;
                let xsect_tol_3d =
                    xsect_tol_3d_from_zones(k, object_zone_tol_3d(k, g, Some(f))?, src_zone_tol_3d);
                let opts = DropPointOptions {
                    guess_uv: None,
                    operation: SolverOperation::Minimize,
                    tgt_seam_side: None,
                    want_solutions: false,
                };
                let drop = surface.drop_point::<crate::surface::surface::p4::NoObject>(
                    k,
                    point,
                    &surface.natural_uv_domain_with_nurb(k)?,
                    &opts,
                )?;
                if !(drop.success && drop.gap < xsect_tol_3d) {
                    return Ok(false);
                }
                // inside the face's trims, not only on its surface
                let mut pc = PointClassification::new(src_zone_tol_3d);
                let r = a.compute_face_point_class(point, src_zone_tol_3d, f, &mut pc);
                Ok(face_point_classified(r)?
                    && matches!(pc.point_class(), Pc::Face | Pc::Edge | Pc::Vertex))
            }
            _ => Ok(false),
        }
    }

    // true means upstream's tail-recursive restart after removal of an interval, or (not
    // upstream) after splitting an interval an E-E-E or F-F-F input ends inside of;
    // `split` records the splits made at the input's start and end.
    fn insert_curve_interval_step(
        &mut self,
        a: &mut impl Imprint<O>,
        input: &CurveInterval<O>,
        split: &mut [bool; 2],
    ) -> Result<bool> {
        let tol = input.mid.obj_zone_tol_3d(a.kernel(), a.geometry())?;
        let fa = self.find_interval(a.kernel(), a.geometry(), input.min(), BIG_DOUBLE, tol)?;
        let fb = self.find_interval(a.kernel(), a.geometry(), input.max(), BIG_DOUBLE, tol)?;
        let (mut i, mut j, mut pa, mut pb) = (fa.index, fb.index, fa.position, fb.position);
        if pb == IntervalPosition::Start && j > i {
            pb = IntervalPosition::End;
            j -= 1;
        }
        if pa == IntervalPosition::End && i < j {
            pa = IntervalPosition::Start;
            i += 1;
        }
        if i != j {
            for index in [i, j] {
                let (coin, end) =
                    are_coincident_maybe(a.kernel(), a.geometry(), self, self, index, None)?;
                match coin {
                    // unsure only for an end classified to an edge whose object is not an
                    // edge (`are_coincident_maybe`): the classification's object (rule 9)
                    Coincident::Unsure => {
                        return Err(Failure::new(OP, IntersectFailure::NoClassObject)
                            .with_status(crate::error::SM_ERR)
                            .into_error())
                    }
                    Coincident::Yes => {
                        connect_intervals(self, index, end, false)?;
                        return Ok(true);
                    }
                    Coincident::No => {}
                }
            }
            if (input.start.point_class() == Pc::Face
                && input.mid.point_class() == Pc::Face
                && input.end.point_class() == Pc::Face)
                || (input.start.point_class() == Pc::Edge
                    && input.mid.point_class() == Pc::Edge
                    && input.end.point_class() == Pc::Edge)
            {
                // Not upstream (WR-647): upstream combines the input into the whole of
                // every interval from i to j, which is the input's extent only when the
                // input starts and ends on those intervals' boundaries (its [B53] and
                // big-cube cases). An input that ends inside interval j (or starts inside
                // interval i) would label the rest of that interval, where the curve may
                // have left the edge or face, as on it. Such an interval is split at the
                // input's end first (once per end), so the combined intervals are the
                // input's extent, unless the part beyond the end lies on the input's edge
                // or face at its midpoint and far end (`part_lies_on`): that part is then
                // labelled with the input, as upstream labels it. An end whose split is
                // refused (an interior classification there conflicts) was tested off, so
                // its interval gets the input only at its other end, if that end is a
                // boundary; its middle stays as it was, over the input's part too.
                for (at, inside, done, end, param) in [
                    (
                        1,
                        pb == IntervalPosition::Inside,
                        split[1],
                        &input.end,
                        input.max(),
                    ),
                    (
                        0,
                        pa == IntervalPosition::Inside,
                        split[0],
                        &input.start,
                        input.min(),
                    ),
                ] {
                    if inside && !done {
                        if let Some(flag) = split.get_mut(at) {
                            *flag = true;
                        }
                        // the part of the interval beyond the input's end
                        let (lo, hi) = if at == 1 {
                            (param, self.at(j)?.interval.max())
                        } else {
                            (self.at(i)?.interval.min(), param)
                        };
                        let far = if at == 1 { hi } else { lo };
                        if !self.part_lies_on(a, &input.mid, lo, hi, far)?
                            && self.insert_point_class_in(a, end, param, BIG_DOUBLE, false)?
                        {
                            return Ok(true);
                        }
                    }
                }
                // An end left inside its interval (its part beyond the input lies on the
                // input's edge or face, or its split was refused) leaves the part of
                // interval i before the input's start (of interval j after its end) not
                // covered by the input. That part is labelled with the input, as upstream
                // labels it, only when the samples of `part_lies_on` (its midpoint and far
                // end) lie on the input's edge or face.
                let beyond_start = pa == IntervalPosition::Inside && {
                    let lo = self.at(i)?.interval.min();
                    self.part_lies_on(a, &input.mid, lo, input.min(), lo)?
                };
                let beyond_end = pb == IntervalPosition::Inside && {
                    let hi = self.at(j)?.interval.max();
                    self.part_lies_on(a, &input.mid, input.max(), hi, hi)?
                };
                for index in i..=j {
                    let reaches_start = index > i || pa != IntervalPosition::Inside || beyond_start;
                    let reaches_end = index < j || pb != IntervalPosition::Inside || beyond_end;
                    let ivl = self.at_mut(index)?;
                    if reaches_start {
                        combine_in(a, &mut ivl.start, &input.start)?;
                    }
                    if reaches_start && reaches_end {
                        combine_in(a, &mut ivl.mid, &input.mid)?;
                    }
                    if reaches_end {
                        combine_in(a, &mut ivl.end, &input.end)?;
                    }
                }
                return Ok(false);
            }
            while i < j {
                let first = *self.at(i)?;
                let last = *self.at(j)?;
                if interval_degenerate(a.kernel(), a.geometry(), self, &first)? {
                    i += 1;
                } else if interval_degenerate(a.kernel(), a.geometry(), self, &last)? {
                    j -= 1;
                } else {
                    break;
                }
            }
            if j == i + 1 {
                let first = *self.at(i)?;
                let last = *self.at(j)?;
                if first.start.point_class() != Pc::Vertex {
                    if first.interval.length() < last.interval.length() * 10.0 {
                        connect_intervals(self, i, IntervalPosition::End, false)?;
                        return Ok(true);
                    }
                    if last.interval.length() < first.interval.length() * 10.0 {
                        connect_intervals(self, j, IntervalPosition::Start, false)?;
                        return Ok(true);
                    }
                }
                for (index, ivl) in [(i, first), (j, last)] {
                    if ivl.start.point_class() == Pc::Vertex
                        && ivl.end.point_class() == Pc::Vertex
                        && ivl.interval.length() < self.interval().length() / 1000.0
                    {
                        if ivl.start.deviation() < ivl.end.deviation() / 1000.0 {
                            // RemovePointClass's status is ignored upstream.
                            ignore_status(self.remove_point_class(index, IntervalPosition::End))?;
                            return Ok(true);
                        } else if ivl.end.deviation() < ivl.start.deviation() / 1000.0 {
                            ignore_status(self.remove_point_class(index, IntervalPosition::Start))?;
                            return Ok(true);
                        }
                    }
                }
            }
            if i != j && input.mid.point_class() == Pc::Edge {
                return Ok(false);
            }
        }
        if pa == pb && matches!(pa, IntervalPosition::Start | IntervalPosition::End) {
            let ivl = self.at_mut(i)?;
            let end = if pa == IntervalPosition::Start {
                &mut ivl.start
            } else {
                &mut ivl.end
            };
            combine_in(a, end, &input.start)?;
            combine_in(a, end, &input.end)?;
            return Ok(false);
        }
        if pa == IntervalPosition::Start {
            combine_in(a, &mut self.at_mut(i)?.start, &input.start)?;
        } else if pa == IntervalPosition::Inside {
            if !self.insert_point_class_in(a, &input.start, input.min(), BIG_DOUBLE, false)? {
                return Ok(false);
            }
            i += 1;
        } else {
            return Err(SolidError::intersect(
                OP,
                IntersectFailure::IntervalEndMisplaced,
            ));
        }
        if pb == IntervalPosition::End {
            combine_in(a, &mut self.at_mut(i)?.end, &input.end)?;
        } else if pb == IntervalPosition::Inside {
            let found =
                self.find_interval(a.kernel(), a.geometry(), input.max(), BIG_DOUBLE, tol)?;
            if found.position != IntervalPosition::Inside {
                return Ok(false);
            }
            self.insert_point_class_in(a, &input.end, input.max(), BIG_DOUBLE, false)?;
        } else {
            return Err(SolidError::intersect(
                OP,
                IntersectFailure::IntervalEndMisplaced,
            ));
        }
        combine_in(a, &mut self.at_mut(i)?.mid, &input.mid)?;
        Ok(false)
    }

    /// `SmTol::IsDegenerate(m_cpCurve, rIvl.m_vInterval, &tol)`.
    pub fn is_degenerate_interval(&self, a: &impl Imprint<O>, index: usize, tol: f64) -> Result<bool> {
        let curve = match self.curve() {
            Some(c) => Some(
                a.geometry()
                    .curve(c)
                    .ok_or_else(|| SolidError::invalid_input(OP, "unresolved curve handle"))?,
            ),
            None => None,
        };
        curve_is_degenerate(a.kernel(), curve, &self.at(index)?.interval, tol)
    }

    /// `if (pMate) (*pMate) = value` for `GetPointClassMateByIndex(boundary)`.
    pub fn set_mate(
        &mut self,
        a: &impl Imprint<O>,
        boundary: usize,
        value: &PointClassification<O>,
    ) -> Result<()> {
        if let Some(m) = self.point_class_mate_interval(a.kernel(), a.geometry(), boundary)? {
            self.at_mut(m)?.end = *value;
        }
        Ok(())
    }
}

/// A `FindVertexSector` call of `MergeInterval` (its other arguments are constant:
/// `bValidateSector = FALSE`, `bUVSpaceOkay` at its default `TRUE`).
pub struct SectorQuery<'c, O> {
    pub vertex: O,
    pub curve: &'c Curve,
    pub uv_curve: Option<&'c Curve>,
    pub param_at_vertex: f64,
    pub param_ivl_end: f64,
    pub orientation: OrientType,
    pub zone_tol_3d: f64,
}

/// The B-rep edits of `MergeInterval` and `MergePointClass` over either kind of
/// adapter: a read-only one defers each edit, a [`MergeIntervalBrep`] makes it.
pub trait Imprint<O: ClassObject> {
    type Geometry: ClassGeometry<O>;
    fn kernel(&self) -> &Kernel;
    fn geometry(&self) -> &Self::Geometry;
    /// `SmPointClassification::MergeIntoObject(srcPoint, pOptNewEdges, pOptNewVertices)`.
    fn merge_into_object(
        &mut self,
        pc: &mut PointClassification<O>,
        src_point: Point3,
    ) -> Result<MergeOutputs<O>>;
    /// `sm_ComputeFacePointClass(point, srcZoneTol3d, pFace, rPointClass)`.
    fn compute_face_point_class(
        &mut self,
        point: Point3,
        src_zone_tol_3d: f64,
        face: O,
        pc: &mut PointClassification<O>,
    ) -> Result<()>;
    /// `sm_SetDoFilletingGeometry(index, this, todo)`.
    fn set_do_filleting_geometry(
        &mut self,
        this: &CurveClassification<O>,
        index: usize,
        other: Option<&CurveClassification<O>>,
        todo: u64,
    ) -> Result<()>;
    /// Explicitly linked actual local peer, without an opaque classification handle.
    fn set_do_filleting_geometry_linked(
        &mut self,
        _this: &CurveClassification<O>,
        _index: usize,
        _other: &CurveClassification<O>,
        _todo: u64,
    ) -> Result<()> {
        Err(SolidError::unported(
            "sm_SetDoFilletingGeometry (linked peer context)",
            "intersect.curve_class_p7",
        ))
    }
    /// `ClassifyFaceInterval(index, TRUE, pNewF, pFace)` (other arguments at their
    /// defaults).
    fn classify_face_interval(
        &mut self,
        cc: &mut CurveClassification<O>,
        index: usize,
        face: O,
        old_face: O,
    ) -> Result<()>;
    /// `pBrep->GlueVertices(pSurvivor, pToDelete)`.
    fn glue_vertices(&mut self, survivor: O, deleted: O) -> Result<()>;
    /// `pBrep->MakeWireEdge(pRegion, pStartV, pEndV, curve, interval, SM_OT_SAME)`.
    fn make_wire_edge(
        &mut self,
        region: O,
        start: O,
        end: O,
        curve: Curve,
        interval: &Extent1d,
    ) -> Result<O>;
    /// `pFace->FindVertexSector(...)`: the vertex use (of the face's B-rep) whose
    /// sector holds the curve.
    fn find_vertex_sector(
        &mut self,
        face: O,
        query: SectorQuery<'_, O>,
    ) -> Result<Option<VertexuseId>>;
    /// `pBrep->MakeEdgeInFaceWithVU(pFace, vus, curve, uv, interval, SM_OT_SAME, tol)`:
    /// the new edge and the new face of a split.
    fn make_edge_in_face_with_vu(
        &mut self,
        face: O,
        vertexuses: [VertexuseId; 2],
        curve: Curve,
        uv_curve: Option<Curve>,
        interval: Extent1d,
        curve_zone_tol_3d: f64,
    ) -> Result<(O, Option<O>)>;
    /// `pEdge->SetTolerance(tol)` (defaults: only if larger, cascade to boundaries).
    fn set_edge_tolerance(&mut self, edge: O, tolerance: f64) -> Result<()>;
    /// Not upstream (#23891): whether the merge's tolerance growth is bounded by the two
    /// inputs' certificates (validity §8). If it is, the merge refuses a measured gap past
    /// the sum of the two entities' tolerances (`EdgeMergeOverreaches`) instead of growing
    /// an edge to cover it. Imported data, a self-merge of the body's own
    /// self-intersection curves, a read-only adapter and an adapter whose construction
    /// does not carry its own approximation error keep upstream's growth
    /// ([`MergeIntervalBrep::growth_is_bounded`]).
    fn growth_is_bounded(&self) -> bool;
    /// `pVertex->SetExact(exact)`.
    fn set_vertex_exact(&mut self, vertex: O, exact: bool) -> Result<()>;
    /// `pVertex->RefreshTolerance(FALSE)`.
    fn refresh_vertex_tolerance(&mut self, vertex: O) -> Result<()>;
    /// `target.Combine(other)`, whose propagated surf/surf/surf point moves the
    /// vertex of a vertex classification (`SmVertex::SetPoint`).
    fn combine(
        &mut self,
        target: &mut PointClassification<O>,
        other: &PointClassification<O>,
    ) -> Result<Precedence>;
}

/// A read-only adapter: every B-rep edit defers.
pub struct ReadOnly<'a, G> {
    pub k: &'a Kernel,
    pub g: &'a G,
}

/// `Unported` for an edit a read-only adapter cannot make.
fn read_only(upstream: &'static str) -> SolidError {
    // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
    SolidError::unported(upstream, "topology.brep_p1")
}

impl<O: ClassObject, G: ClassGeometry<O>> Imprint<O> for ReadOnly<'_, G> {
    type Geometry = G;
    fn kernel(&self) -> &Kernel {
        self.k
    }
    fn geometry(&self) -> &G {
        self.g
    }
    fn merge_into_object(
        &mut self,
        pc: &mut PointClassification<O>,
        src_point: Point3,
    ) -> Result<MergeOutputs<O>> {
        pc.merge_into_object(self.k, src_point)
    }
    /// Not upstream (#25013): a face the adapter resolves to its B-rep is classified on a
    /// scratch copy that stands for that B-rep ([`Brep::clone_standing_for_self`]: the same
    /// ids), since the classification builds the face's trimmed-surface cache, an edit a
    /// read-only adapter does not make; the model is not touched. The offset's piecewise merge
    /// classifies the ends of its lamina edges this way. A face it cannot resolve stays the
    /// unported `SmFace::GetSurface`.
    fn compute_face_point_class(
        &mut self,
        point: Point3,
        src_zone_tol_3d: f64,
        face: O,
        pc: &mut PointClassification<O>,
    ) -> Result<()> {
        let g = self.g;
        let Some((brep, EntityRef::Face(f))) = g.topology_entity(face) else {
            return compute_face_point_class(point, src_zone_tol_3d, face, pc);
        };
        let mut ids = pc.map_objects(&mut |o| {
            g.topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_mut)
        })?;
        let mut scratch = brep.clone_standing_for_self()?;
        compute_face_point_class_in(self.k, &mut scratch, f, point, src_zone_tol_3d, &mut ids)?;
        *pc = ids.map_objects(&mut |e| g.topology_handle_in(brep, e).ok_or_else(unresolved_mut))?;
        Ok(())
    }
    fn set_do_filleting_geometry(
        &mut self,
        this: &CurveClassification<O>,
        index: usize,
        other: Option<&CurveClassification<O>>,
        todo: u64,
    ) -> Result<()> {
        super::p7::set_do_filleting_geometry(self.k, self.g, index, this, other, todo)
    }
    fn set_do_filleting_geometry_linked(
        &mut self,
        this: &CurveClassification<O>,
        index: usize,
        other: &CurveClassification<O>,
        todo: u64,
    ) -> Result<()> {
        super::p7::set_do_filleting_geometry_linked(self.k, self.g, index, this, other, todo)
    }
    fn classify_face_interval(
        &mut self,
        cc: &mut CurveClassification<O>,
        index: usize,
        face: O,
        old_face: O,
    ) -> Result<()> {
        cc.classify_face_interval(
            self.k,
            self.g,
            index,
            true,
            face,
            Some(old_face),
            true,
            None,
        )
    }
    fn glue_vertices(&mut self, _survivor: O, _deleted: O) -> Result<()> {
        Err(read_only(
            "SmBrep mutable owning context (SmBrep::GlueVertices)",
        ))
    }
    fn make_wire_edge(
        &mut self,
        _region: O,
        _start: O,
        _end: O,
        _curve: Curve,
        _interval: &Extent1d,
    ) -> Result<O> {
        Err(read_only(
            "SmBrep mutable owning context (SmBrep::MakeWireEdge)",
        ))
    }
    fn find_vertex_sector(
        &mut self,
        _face: O,
        _query: SectorQuery<'_, O>,
    ) -> Result<Option<VertexuseId>> {
        Err(read_only(
            "SmBrep mutable owning context (SmFace::FindVertexSector)",
        ))
    }
    fn make_edge_in_face_with_vu(
        &mut self,
        _face: O,
        _vertexuses: [VertexuseId; 2],
        _curve: Curve,
        _uv_curve: Option<Curve>,
        _interval: Extent1d,
        _curve_zone_tol_3d: f64,
    ) -> Result<(O, Option<O>)> {
        Err(read_only(
            "SmBrep mutable owning context (SmBrep::MakeEdgeInFaceWithVU)",
        ))
    }
    fn set_edge_tolerance(&mut self, _edge: O, _tolerance: f64) -> Result<()> {
        Err(read_only(
            "SmBrep mutable owning context (SmEdge::SetTolerance)",
        ))
    }
    fn growth_is_bounded(&self) -> bool {
        // nothing is written, so there is no growth to bound
        false
    }
    fn set_vertex_exact(&mut self, _vertex: O, _exact: bool) -> Result<()> {
        Err(read_only(
            "SmBrep mutable owning context (SmVertex::SetExact)",
        ))
    }
    fn refresh_vertex_tolerance(&mut self, _vertex: O) -> Result<()> {
        Err(read_only(
            "SmBrep mutable owning context (SmVertex::RefreshTolerance)",
        ))
    }
    fn combine(
        &mut self,
        target: &mut PointClassification<O>,
        other: &PointClassification<O>,
    ) -> Result<Precedence> {
        target.combine(other)
    }
}

pub fn unresolved_mut() -> SolidError {
    SolidError::invalid_input(OP, "topology handle does not resolve mutably")
}

pub fn wrong_target(kind: &'static str) -> SolidError {
    SolidError::invalid_input(OP, kind)
}

// ---- the objects MergeInterval casts its classification objects to ------------------------

pub fn null_object(what: &'static str) -> SolidError {
    SolidError::invalid_input(OP, what)
}

/// The object of a classification `MergeInterval` casts to `kind` (`(SmFace*)`,
/// `(SmVertex*)`, `(SmEdge*)`): a missing object or one of another kind is undefined
/// behaviour upstream.
pub fn object_of<O: ClassObject>(
    pc: &PointClassification<O>,
    kind: ClassObjectKind,
    what: &'static str,
) -> Result<O> {
    pc.object()
        .filter(|o| o.class_kind() == kind)
        .ok_or_else(|| null_object(what))
}

pub fn face_object<O: ClassObject>(pc: &PointClassification<O>) -> Result<O> {
    object_of(
        pc,
        ClassObjectKind::Face,
        "classification object is not a face",
    )
}

pub fn edge_object<O: ClassObject>(pc: &PointClassification<O>) -> Result<O> {
    object_of(
        pc,
        ClassObjectKind::Edge,
        "classification object is not an edge",
    )
}

pub fn entity_of<'g, O: ClassObject>(
    g: &'g impl ClassGeometry<O>,
    o: O,
    upstream: &'static str,
) -> Result<(&'g Brep, EntityRef)> {
    g.topology_entity(o)
        .ok_or_else(|| SolidError::invalid_input(OP, upstream))
}

/// `pFace->GetSurface()` (dereferenced upstream).
pub fn face_surface<O: ClassObject>(g: &impl ClassGeometry<O>, f: O) -> Result<&Surface> {
    match entity_of(g, f, "unresolved face (SmFace::GetSurface)")? {
        (b, EntityRef::Face(f)) => crate::topology::face::p2::surface(b, f)?
            .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::FaceWithoutSurface)),
        _ => Err(wrong_target("handle does not name a face")),
    }
}

/// `SM_SUCCESS == sm_ComputeFacePointClass(...)`: a failed projection is a classify
/// error upstream only warns about; unported callees and undefined behaviour
/// (invalid input) still propagate.
pub fn face_point_classified(r: Result<()>) -> Result<bool> {
    match r {
        Ok(()) => Ok(true),
        Err(e)
            if matches!(
                e,
                SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
            ) =>
        {
            Err(e)
        }
        Err(e) => Ok(ignored(Err::<(), _>(e))?.is_some()),
    }
}

fn interval_degenerate<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &CurveClassification<O>,
    ivl: &CurveInterval<O>,
) -> Result<bool> {
    let curve = cc
        .curve()
        .and_then(|o| geometry.curve(o))
        .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::NoSourceCurve))?;
    let surface = cc
        .surface1()
        .map(|o| {
            geometry
                .surface(o)
                .ok_or_else(|| SolidError::invalid_input(OP, "surface handle does not resolve"))
        })
        .transpose()?;
    let tol = super::xsect_tol_2d_or_3d_for_classify_pair(
        k,
        curve,
        surface,
        ivl.min(),
        ivl.start.obj_zone_tol_3d(k, geometry)?,
        ivl.max(),
        ivl.end.obj_zone_tol_3d(k, geometry)?,
    )?;
    curve_is_degenerate(k, Some(curve), &ivl.interval, tol)
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Proto topology, part 1: the containers of the Boolean's intersect-insert-relate
//! phase (vertex and edge definitions, proto vertices, edges and faces, and their
//! manager), their accessors and list management, evaluation, and the static helpers
//! of `SmProtoTopology.cpp`.
//!
//! Deviation: deleting a proto edge removes every incident entry at its endpoints
//! (#374), including the two entries of a closed edge. Upstream removes only one.
pub(crate) use ::solidcore_brep3::topology::proto_topology::p1::proto::*;
pub(crate) use ::solidcore_brep4::topology::proto_topology::p1::proto::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::Curve;
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{within_coincidence_tol, xsect_tol3d, zone_tol3d, GAP_REMEASURE_ULPS};
use crate::intersect::curve_class::{src_zone_tol_3d_of, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::face_normal_at_uv;
use crate::query::face::p2 as face_p2;
use crate::surface::surface::Surface;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2_topology;
use crate::topology::proto_topology::p2::EXACT_TOL_FACTOR;
use crate::topology::topology as topo;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, FaceId, VertexId};

use crate::curve::curve::p1::GlobalPointSolveOptions;

use crate::error::topology::TopologyFailure;

/// Not upstream (#15718): whether two edge definitions on lines are one piece within
/// `tol`, decided over both whole pieces: each end of the first definition's interval lies
/// within `tol` of the second's segment (the piece itself, not its infinite line), and
/// each end of the second's within `tol` of the first's ([`end_within_segment`], rounding
/// counted). The distance from a point to a segment is convex in the point (a segment is
/// convex), so along a piece its maximum is reached at one of the piece's ends: the four
/// end checks bound every point of each piece within `tol` of the other piece, in both
/// directions (their Hausdorff distance). Two pieces of one line shifted along it by more
/// than `tol` are therefore two pieces, as two crossing pieces are; upstream's
/// [`are_same_curve`] drops one midpoint onto the other's curve instead. `false` when either
/// curve is not a line or either piece has zero length (nothing combined: the definitions
/// are kept).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a missing curve; those of the end evaluations.
fn exact_lines_coincide<O: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    d1: &EdgeDefinition<O>,
    d2: &EdgeDefinition<O>,
    tol: f64,
) -> Result<bool> {
    use crate::curve::curve::CurveKind;
    let c1 = curve_of(geometry, d1.xsect_curve_3d)?;
    let c2 = curve_of(geometry, d2.xsect_curve_3d)?;
    let line = |c: &Curve| matches!(c.kind(), CurveKind::Line(_));
    if !line(c1) || !line(c2) {
        return Ok(false);
    }
    let ends = |c: &Curve, ivl: &Extent1d| -> Result<[Point3; 2]> {
        Ok([
            c.evaluate_point(k, ivl.min())?,
            c.evaluate_point(k, ivl.max())?,
        ])
    };
    let p1 = ends(c1, &d1.xsect_interval)?;
    let p2 = ends(c2, &d2.xsect_interval)?;
    Ok(p1.iter().all(|&p| end_within_segment(p, p2, tol))
        && p2.iter().all(|&p| end_within_segment(p, p1, tol)))
}

/// Whether a curve interval and an edge definition overlap over a segment
/// (`sm_AreOverlapping`): an end of either curve drops (within the larger of the
/// interval's source zone tolerance and the definition's tolerance) to the interior
/// of the other. `classification` is the classification `interval` belongs to (its
/// curve and tolerance; upstream reaches it through the interval's back pointer).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a missing curve; [`SolidError::Unported`] from
/// the drops.
pub fn are_overlapping<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    interval: &CurveInterval<O>,
    ed: &EdgeDefinition<O>,
) -> Result<bool> {
    // locals
    let ci_curve = classification.curve();
    let ci_domain = *interval.interval();
    let ed_curve = ed.xsect_curve_3d();
    let ed_domain = ed.xsect_interval();

    // tolerance
    let zone_tol_3d = zone_tol3d(
        k,
        max2(src_zone_tol_3d_of(k, Some(classification)), ed.tolerance(k)),
    );

    // Drop ED->Curve Start and End Pts to CI->CurveClassification->Curve
    {
        let Some(start_pt) = eval_point_or_no(k, curve_of(geometry, ed_curve)?, ed_domain.min())?
        else {
            return Ok(false);
        };
        if drop_is_interior(
            k,
            geometry,
            ci_curve,
            &ci_domain,
            start_pt,
            zone_tol_3d,
            ci_domain.evaluate(0.1),
        )? {
            return Ok(true);
        }

        let Some(end_pt) = eval_point_or_no(k, curve_of(geometry, ed_curve)?, ed_domain.max())?
        else {
            return Ok(false);
        };
        if drop_is_interior(
            k,
            geometry,
            ci_curve,
            &ci_domain,
            end_pt,
            zone_tol_3d,
            ci_domain.evaluate(0.9),
        )? {
            return Ok(true);
        }
    }

    // Drop CI->Curve->EndPts to ED->Curve
    {
        let Some(start_pt) = eval_point_or_no(k, curve_of(geometry, ci_curve)?, ci_domain.min())?
        else {
            return Ok(false);
        };
        if drop_is_interior(
            k,
            geometry,
            ed_curve,
            &ed_domain,
            start_pt,
            zone_tol_3d,
            ci_domain.evaluate(0.1),
        )? {
            return Ok(true);
        }

        let Some(end_pt) = eval_point_or_no(k, curve_of(geometry, ci_curve)?, ci_domain.max())?
        else {
            return Ok(false);
        };
        if drop_is_interior(
            k,
            geometry,
            ed_curve,
            &ed_domain,
            end_pt,
            zone_tol_3d,
            ed_domain.evaluate(0.9),
        )? {
            return Ok(true);
        }
    }

    // none of the CI or CD curve endpoints drop to the interior of the other curve
    Ok(false)
}

/// One curve intersection between a topology object of each B-rep
/// (`SmEdgeDefinition`). Its curves are handles to the caller's geometry.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeDefinition<O> {
    /// `m_pXSectCurve3d`.
    pub xsect_curve_3d: Option<O>,
    /// `m_pXSectUVCurve1`.
    pub xsect_uv_curve1: Option<O>,
    /// `m_pXSectUVCurve2`.
    pub xsect_uv_curve2: Option<O>,
    /// `m_pXSectInterval`.
    pub xsect_interval: Extent1d,
    /// `m_pSrcTopo1` (never null: set by the constructor and by `set_src_topo`).
    pub src_topo1: O,
    /// `m_pSrcTopo2` (never null, as `src_topo1`).
    pub src_topo2: O,
    /// `m_pSrcTopo1_TYPE`.
    pub src_topo1_type: ClassObjectKind,
    /// `m_pSrcTopo2_TYPE`.
    pub src_topo2_type: ClassObjectKind,
    /// `m_pProtoEdge`.
    pub proto_edge: Option<ProtoEdgeId>,
    /// `m_dTol`.
    pub tol: f64,
    /// `m_pFinalEdge1`.
    pub final_edge1: Option<O>,
    /// `m_pFinalEdge2`.
    pub final_edge2: Option<O>,
    /// Not upstream (#34987): the intersection curve `xsect_curve_3d` was cut from and the
    /// interval it was cut over, in that curve's parameter ([`EdgeDefinition::cut_from`]).
    /// `None` for a definition that was not made from a classified interval.
    pub xsect_source: Option<(O, Extent1d)>,
}

impl<O: ClassObject + 'static> EdgeDefinition<O> {
    /// `SmEdgeDefinition(pXSectCurve3d, pXSectInterval, pSrcTopo1, pSrcTopo2, dTol,
    /// pXSectUVCurve1, pXSectUVCurve2, pMyProtoEdge)`; the source objects' types are
    /// cached.
    #[must_use]
    pub fn new(
        xsect_curve_3d: Option<O>,
        xsect_interval: Extent1d,
        src_topo1: O,
        src_topo2: O,
        tol: f64,
        xsect_uv_curve1: Option<O>,
        xsect_uv_curve2: Option<O>,
        proto_edge: Option<ProtoEdgeId>,
    ) -> Self {
        Self {
            xsect_curve_3d,
            xsect_uv_curve1,
            xsect_uv_curve2,
            xsect_interval,
            src_topo1,
            src_topo2,
            src_topo1_type: src_type(src_topo1),
            src_topo2_type: src_type(src_topo2),
            proto_edge,
            tol,
            final_edge1: None,
            final_edge2: None,
            xsect_source: None,
        }
    }

    /// Not upstream (#34987): this definition, recording that its curve is a trimmed copy
    /// of the intersection curve `curve` over `interval`. The copy is another object, and
    /// the definition's own interval may be reparametrised to its proto edge's, so only
    /// this record says which piece of which curve the definition is
    /// ([`EdgeDefinition::is_another_piece_of`]). A definition copied or split from this one
    /// keeps the record: its piece lies within `interval`.
    #[must_use]
    pub fn cut_from(mut self, curve: Option<O>, interval: Extent1d) -> Self {
        self.xsect_source = curve.map(|c| (c, interval));
        self
    }

    /// Not upstream (#34987): whether the interval `tgt_domain` of the intersection curve
    /// `tgt_curve`, whose natural interval is `natural`, is another piece of the curve this
    /// definition was cut from: the same curve, over an interval that shares no more than
    /// an end with the definition's. Two such pieces are two different runs of points,
    /// however near each other they lie. Both intervals must lie within `natural`, so that
    /// neither is read a period off the other; `false` for a definition with no record
    /// ([`EdgeDefinition::cut_from`]).
    #[must_use]
    pub fn is_another_piece_of(
        &self,
        tgt_curve: Option<O>,
        tgt_domain: &Extent1d,
        natural: &Extent1d,
    ) -> bool {
        let (Some((source, cut)), Some(tgt)) = (self.xsect_source, tgt_curve) else {
            return false;
        };
        let within = |i: &Extent1d| natural.min() <= i.min() && i.max() <= natural.max();
        source == tgt
            && within(&cut)
            && within(tgt_domain)
            && (tgt_domain.min() >= cut.max() || tgt_domain.max() <= cut.min())
    }

    /// The copy constructor `SmEdgeDefinition(const SmEdgeDefinition&)`: everything
    /// but the final edges (left null).
    #[must_use]
    pub fn copy_definition(&self) -> Self {
        Self {
            final_edge1: None,
            final_edge2: None,
            ..self.clone()
        }
    }

    /// The destructor `~SmEdgeDefinition`: the curves it deletes, those not consumed
    /// by an imprint (the 3d and first UV curve when B-rep 1's source is an edge, the
    /// second UV curve when B-rep 2's is).
    #[must_use]
    pub fn destroy(mut self) -> Vec<O> {
        let mut deleted = Vec::new();
        if self.src_topo_type(1) == PointClassType::Edge {
            deleted.extend(self.xsect_curve_3d.take());
            deleted.extend(self.xsect_uv_curve1.take());
        }
        if self.src_topo_type(2) == PointClassType::Edge {
            deleted.extend(self.xsect_uv_curve2.take());
        }
        deleted
    }

    /// Deletes all three curves (`Destruct`): the handles deleted.
    pub fn destruct(&mut self) -> Vec<O> {
        let mut deleted = Vec::new();
        deleted.extend(self.xsect_curve_3d.take());
        deleted.extend(self.xsect_uv_curve1.take());
        deleted.extend(self.xsect_uv_curve2.take());
        deleted
    }

    /// The 3d intersection curve (`GetXSectCurve3d`).
    #[must_use]
    pub const fn xsect_curve_3d(&self) -> Option<O> {
        self.xsect_curve_3d
    }

    /// The curve interval (`GetXSectInterval`).
    #[must_use]
    pub const fn xsect_interval(&self) -> Extent1d {
        self.xsect_interval
    }

    /// The tolerance (`GetTolerance`, as an `SmZoneTol3d`).
    #[must_use]
    pub fn tolerance(&self, k: &Kernel) -> f64 {
        zone_tol3d(k, self.tol)
    }

    /// The raw tolerance `m_dTol` (read directly by `Imprint`).
    #[must_use]
    pub const fn raw_tolerance(&self) -> f64 {
        self.tol
    }

    /// The UV curve on B-rep `which`'s face (1, else 2) (`GetXSectUVCurve`).
    #[must_use]
    pub const fn xsect_uv_curve(&self, which: i32) -> Option<O> {
        if which == 1 {
            self.xsect_uv_curve1
        } else {
            self.xsect_uv_curve2
        }
    }

    /// The source object in B-rep `which` (`GetSrcTopo`).
    #[must_use]
    pub const fn src_topo(&self, which: i32) -> Option<O> {
        if which == 1 {
            Some(self.src_topo1)
        } else {
            Some(self.src_topo2)
        }
    }

    /// The classification type of the cached source type in B-rep `which`
    /// (`GetSrcTopo_TYPE`): vertex, edge, face, region, else unknown.
    #[must_use]
    pub fn src_topo_type(&self, which: i32) -> PointClassType {
        let t = if which == 1 {
            self.src_topo1_type
        } else {
            self.src_topo2_type
        };
        match t {
            ClassObjectKind::Vertex => PointClassType::Vertex,
            ClassObjectKind::Edge => PointClassType::Edge,
            ClassObjectKind::Face => PointClassType::Face,
            ClassObjectKind::Region => PointClassType::Region,
            _ => PointClassType::Unknown,
        }
    }

    /// The owning proto edge (`GetProtoEdge`).
    #[must_use]
    pub const fn proto_edge(&self) -> Option<ProtoEdgeId> {
        self.proto_edge
    }

    /// The edge made in B-rep `which` (`GetFinalEdge`).
    #[must_use]
    pub const fn final_edge(&self, which: i32) -> Option<O> {
        if which == 1 {
            self.final_edge1
        } else {
            self.final_edge2
        }
    }

    /// Sets the edge made in B-rep `which` (1, else 2) (the imprint's write of
    /// `m_pFinalEdge`).
    pub fn set_final_edge(&mut self, which: i32, edge: Option<O>) {
        if which == 1 {
            self.final_edge1 = edge;
        } else {
            self.final_edge2 = edge;
        }
    }

    /// Sets the 3d curve (`SetXSectCurve3d`).
    pub fn set_xsect_curve_3d(&mut self, curve: Option<O>) {
        self.xsect_curve_3d = curve;
    }

    /// Sets the UV curve of B-rep `which` (1, else 2) (`SetXSectCurveUV`).
    pub fn set_xsect_curve_uv(&mut self, which: i32, curve: Option<O>) {
        if which == 1 {
            self.xsect_uv_curve1 = curve;
        } else {
            self.xsect_uv_curve2 = curve;
        }
    }

    /// Sets the owning proto edge (`SetProtoEdge`).
    pub fn set_proto_edge(&mut self, pe: Option<ProtoEdgeId>) {
        self.proto_edge = pe;
    }

    /// Sets the curve interval (`SetXSectInterval(const SmExtent1d&)`).
    pub fn set_xsect_interval(&mut self, interval: Extent1d) {
        self.xsect_interval = interval;
    }

    /// Sets the source object of B-rep `which` (1, else 2) and caches its type
    /// (`SetSrcTopo`; the classification type is unused).
    pub fn set_src_topo(&mut self, which: i32, _t: PointClassType, topo: O) {
        if which == 1 {
            self.src_topo1 = topo;
            self.src_topo1_type = src_type(topo);
        } else {
            self.src_topo2 = topo;
            self.src_topo2_type = src_type(topo);
        }
    }

    /// The 3d curve's point at the start (or end) of the interval
    /// (`GetEndPosition(SmBoolean, SmPoint3d&)`; the evaluation status is ignored
    /// upstream, passed on as the fork does, bcc6f01).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a curve; [`SolidError::Unported`] from
    /// the evaluation.
    pub fn end_position(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        at_start: bool,
    ) -> Result<Point3> {
        // pick end param
        let param = if at_start {
            self.xsect_interval.min()
        } else {
            self.xsect_interval.max()
        };

        // evaluate Pos3d (passed on, fork bcc6f01)
        curve_of(geometry, self.xsect_curve_3d)?.evaluate_point(k, param)
    }

    /// The point and/or tangent of the 3d curve at `param` (`Evaluate`): `None` for
    /// what was not asked.
    ///
    /// # Errors
    ///
    /// Those of the curve's evaluation; [`SolidError::InvalidInput`] without a curve.
    pub fn evaluate(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        want_pos: bool,
        want_tan: bool,
    ) -> Result<(Option<Point3>, Option<Vec3>)> {
        if !want_pos && !want_tan {
            return Ok((None, None));
        }

        let curve = curve_of(geometry, self.xsect_curve_3d)?;
        if !want_tan {
            return Ok((Some(curve.evaluate_point(k, param)?), None));
        }

        // Caller wants the deriv vector.
        let pt_vec = curve.evaluate(k, param, 1, true, true)?;
        let pos = pt_vec
            .first()
            .copied()
            .ok_or(dangling("evaluation result"))?;
        let tan = pt_vec
            .get(1)
            .copied()
            .ok_or(dangling("evaluation result"))?;
        Ok((want_pos.then_some(pos), Some(tan)))
    }

    /// [`EdgeDefinition::evaluate`] at the middle of the interval (`EvaluateMid`).
    ///
    /// # Errors
    ///
    /// Those of [`EdgeDefinition::evaluate`].
    pub fn evaluate_mid(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        want_pos: bool,
        want_tan: bool,
    ) -> Result<(Option<Point3>, Option<Vec3>)> {
        let param = self.xsect_interval.mid();
        self.evaluate(k, geometry, param, want_pos, want_tan)
    }

    /// Whether `position` is an interior point of the definition near its start (or
    /// end) (`IsInteriorPoint`): farther than `tol` from that end, dropping onto the
    /// 3d curve (minimising, guessed at that end) within `tol` of it, in that half of
    /// the interval, with the drop point farther than `tol` from the end. The parameter is the drop
    /// parameter when the result is `true` (or the end parameter when the position
    /// is at the end).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a curve; [`SolidError::Unported`] from
    /// the drop.
    pub fn is_interior_point(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        position: Point3,
        tol: f64,
        at_start: bool,
    ) -> Result<(bool, f64)> {
        let guess = if at_start {
            self.xsect_interval.min()
        } else {
            self.xsect_interval.max()
        };
        let mut param = guess;

        // fork bcc6f01: no end position, no evidence
        let Some(end_pos) = eval_point_or_no(k, curve_of(geometry, self.xsect_curve_3d)?, guess)?
        else {
            return Ok((false, guess));
        };
        let dist = position.distance(end_pos);
        if dist < tol {
            return Ok((false, param));
        }

        // Drop the point to our 3d curve.
        let dropped = ignored(curve_of(geometry, self.xsect_curve_3d)?.drop_point(
            k,
            &self.xsect_interval,
            position,
            None,
            tol,
            Some(guess),
            SolverOperation::Minimize,
        ))?;
        let Some(d) = dropped else {
            return Ok((false, param));
        };
        param = d.parameter;
        if !d.success {
            return Ok((false, param));
        }

        // SM_SO_MINIMIZE succeeds for any converged closest point, however far away.
        // A true result lets UpdateEdges() trim this EdgeDef to the parameter, so the
        // position must actually lie on the curve. (`!(dDropDist <= sTol3d)`: a NaN
        // distance is rejected.)
        if d.distance.is_nan() || d.distance > tol {
            return Ok((false, param));
        }

        // Sometimes for very short Edges, the point will be at or near the far end.
        if at_start && param > self.xsect_interval.mid() {
            return Ok((false, param));
        }
        if !at_start && param < self.xsect_interval.mid() {
            return Ok((false, param));
        }

        // See whether the split point is interior to this EdgeDef (in 3d).
        let edge_pt = match self.evaluate(k, geometry, param, true, false) {
            Ok((Some(p), _)) => p,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // fork bcc6f01: no value, no evidence
            Err(_) => return Ok((false, param)),
            Ok((None, _)) => Vec3::UNDEF,
        };
        let dist = edge_pt.distance(end_pos);
        Ok((dist > tol, param))
    }
}

// ---- SmProtoTopologyManager -------------------------------------------------------------

/// The proto topology of one Boolean (`SmProtoTopologyManager`): the lists of proto
/// vertices, edges and faces, and the store every proto object and definition of
/// the operation lives in (upstream allocates them with `new (pOwner)`).
#[derive(Debug, Clone, PartialEq)]
pub struct ProtoTopologyManager<O> {
    /// `m_pBrep1`.
    pub brep1: O,
    /// `m_pBrep2`.
    pub brep2: O,
    /// `m_pTI`.
    pub ti: O,
    /// `m_dTol`.
    pub tol: f64,
    /// Not upstream: tighter of the two operand B-reps' tolerances, for bounding the
    /// vertex tolerance that `same_contact` combining may introduce (`Test #82`).
    pub min_brep_tol: f64,
    pub max_brep_tol: f64,
    /// Not upstream (#33616): how many crossings classified onto a vertex of each B-rep were
    /// left without a proto vertex because the two vertices lie farther apart than their
    /// intersection tolerance (`find_or_create_proto_vertex_crossing`).
    pub apart_vertex_crossings: usize,
    /// `m_dCaptureDistance`.
    pub capture_distance: f64,
    /// `m_sPVs`.
    pub pvs: Vec<ProtoVertexId>,
    /// `m_sPEs`.
    pub pes: Vec<ProtoEdgeId>,
    /// `m_sPFs`.
    pub pfs: Vec<ProtoFaceId>,
    /// Every vertex definition made (`None` once deleted).
    pub vertex_def_store: Vec<Option<VertexDefinition<O>>>,
    /// Every edge definition made.
    pub edge_def_store: Vec<Option<EdgeDefinition<O>>>,
    /// Every proto vertex made.
    pub pv_store: Vec<Option<ProtoVertex>>,
    /// Every proto edge made.
    pub pe_store: Vec<Option<ProtoEdge>>,
    /// Every proto face made.
    pub pf_store: Vec<Option<ProtoFace<O>>>,
    /// Not upstream (WR-619): final vertices `(vertex, max_gap, speck_start, speck_end)`
    /// whose collapsed speck definition `SmEdgeDefinition::Imprint` skipped, so
    /// `ImprintIntersections` grows each vertex's tolerance to cover the speck's span.
    pub skipped_speck_vertices: Vec<(O, f64, Point3, Point3)>,
    /// Not upstream: the contact points a rule has proved one point
    /// ([`ProtoTopologyManager::set_declared_contacts`]).
    pub declared_contacts: Vec<DeclaredContact>,
    /// Not upstream: the uncertainty regions of the points each listed proto vertex was
    /// made of or took in ([`ProtoTopologyManager::find_proto_vertex_within`]).
    pub regions: Vec<(ProtoVertexId, DeclaredContact)>,
    /// Not upstream: the points a listed proto vertex took in on one face of a B-rep across
    /// that face's seam from a definition of its own on the same objects
    /// ([`ProtoTopologyManager::note_seam_straddle`]).
    pub seam_straddles: Vec<SeamStraddle>,
    /// Not upstream (#15718): pairs (B-rep 1's edge, B-rep 2's edge) of line edges whose
    /// two ends lie within their intersection tolerance of each other, end for end: one
    /// coincident interval, so a point where the two cross is no event and gets no vertex
    /// definition ([`ProtoTopologyManager::set_coincident_edges`]).
    pub coincident_edges: Vec<(O, O)>,
    /// Not upstream (WR-214): the first refusal of a proto edge from a proto vertex back
    /// to itself whose curve leaves its ends' reach of a definition on a vertex; the
    /// Boolean returns it once every proto edge is resolved
    /// ([`ProtoTopologyManager::take_self_loop_refusal`]).
    pub self_loop_refusal: Option<SolidError>,
    /// Derived `EntityRef`-keyed lookup cache for listed `EdgeDefinition`s and
    /// `VertexDefinition`s (pure cache; ignored by `PartialEq`).
    pub def_index: DefIndex,
    /// Derived per-PV region adjacency ordered by `region_seq` matching `self.regions`
    /// (pure cache; ignored by `PartialEq`).
    pub pv_regions: PvRegionIndex,
    /// Derived 3D spatial grid for listed `ProtoVertex` lookups once `pvs.len()` exceeds
    /// [`PV_SPATIAL_THRESHOLD`] (pure cache; ignored by `PartialEq`).
    pub pv_spatial: PvSpatialIndex,
}

/// Derived `EntityRef`-keyed lookup index for listed `EdgeDefinition`s and
/// `VertexDefinition`s. Ignored by `PartialEq` so cache residency never changes logical
/// equality of [`ProtoTopologyManager`].
#[derive(Debug, Clone, Default)]
pub struct DefIndex {
    /// Monotonic insertion sequence for listed `ProtoEdgeId`s (`None` when unlisted).
    pub pe_order: Vec<Option<u64>>,
    pub next_pe_order: u64,
    /// When `true`, edge-def maps must be rebuilt from `pes` (or callers fall back to
    /// `all_edge_definitions()`).
    pub ed_dirty: bool,
    /// `(Option<EntityRef>, Option<EntityRef>)` -> candidate `EdgeDefId`s for
    /// `check_overlapping_proto_edges`.
    pub ed_by_pair: BTreeMap<(Option<EntityRef>, Option<EntityRef>), Vec<EdgeDefId>>,
    /// Single-side `EntityRef` -> candidate `EdgeDefId`s (`0`: side 1, `1`: side 2).
    pub ed_by_side: (
        BTreeMap<EntityRef, Vec<EdgeDefId>>,
        BTreeMap<EntityRef, Vec<EdgeDefId>>,
    ),
    /// Listed `ProtoEdgeId`s incident to a given `ProtoVertexId` (by `start_pv`/`end_pv`).
    pub pe_by_pv: BTreeMap<ProtoVertexId, Vec<ProtoEdgeId>>,
    /// Listed `EdgeDefId`s whose `Some(src_topo)` did not resolve for `ed_by_pair`.
    pub ed_unresolvable: Vec<EdgeDefId>,
    /// Listed `EdgeDefId`s whose `Some(src_topo(which))` did not resolve for `ed_by_side`.
    pub ed_side_unresolvable: (Vec<EdgeDefId>, Vec<EdgeDefId>),
    /// Newly attached / updated `EdgeDefId`s waiting to be resolved with `geometry`.
    pub ed_pending: Vec<EdgeDefId>,

    /// Monotonic insertion sequence for listed `ProtoVertexId`s (`None` when unlisted).
    pub pv_order: Vec<Option<u64>>,
    pub next_pv_order: u64,
    /// When `true`, vertex-def maps must be rebuilt from `pvs`.
    pub vd_dirty: bool,
    /// Single-side `EntityRef` -> candidate `VertexDefId`s (`0`: side 1, `1`: side 2).
    pub vd_by_side: (
        BTreeMap<EntityRef, Vec<VertexDefId>>,
        BTreeMap<EntityRef, Vec<VertexDefId>>,
    ),
    /// Listed `VertexDefId`s whose `Some(src_topo(which))` did not resolve.
    pub vd_side_unresolvable: (Vec<VertexDefId>, Vec<VertexDefId>),
    /// Newly attached / updated `VertexDefId`s waiting to be resolved with `geometry`.
    pub vd_pending: Vec<VertexDefId>,
}

impl PartialEq for DefIndex {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl DefIndex {
    fn clear(&mut self) {
        self.clear_ed();
        self.clear_vd();
    }

    fn ed_side(&self, which: i32) -> &BTreeMap<EntityRef, Vec<EdgeDefId>> {
        if which == 1 {
            &self.ed_by_side.0
        } else {
            &self.ed_by_side.1
        }
    }

    fn ed_side_mut(&mut self, which: i32) -> &mut BTreeMap<EntityRef, Vec<EdgeDefId>> {
        if which == 1 {
            &mut self.ed_by_side.0
        } else {
            &mut self.ed_by_side.1
        }
    }

    fn ed_side_unres(&self, which: i32) -> &[EdgeDefId] {
        if which == 1 {
            &self.ed_side_unresolvable.0
        } else {
            &self.ed_side_unresolvable.1
        }
    }

    fn ed_side_unres_mut(&mut self, which: i32) -> &mut Vec<EdgeDefId> {
        if which == 1 {
            &mut self.ed_side_unresolvable.0
        } else {
            &mut self.ed_side_unresolvable.1
        }
    }

    fn vd_side(&self, which: i32) -> &BTreeMap<EntityRef, Vec<VertexDefId>> {
        if which == 1 {
            &self.vd_by_side.0
        } else {
            &self.vd_by_side.1
        }
    }

    fn vd_side_mut(&mut self, which: i32) -> &mut BTreeMap<EntityRef, Vec<VertexDefId>> {
        if which == 1 {
            &mut self.vd_by_side.0
        } else {
            &mut self.vd_by_side.1
        }
    }

    fn vd_side_unres(&self, which: i32) -> &[VertexDefId] {
        if which == 1 {
            &self.vd_side_unresolvable.0
        } else {
            &self.vd_side_unresolvable.1
        }
    }

    fn vd_side_unres_mut(&mut self, which: i32) -> &mut Vec<VertexDefId> {
        if which == 1 {
            &mut self.vd_side_unresolvable.0
        } else {
            &mut self.vd_side_unresolvable.1
        }
    }

    fn clear_ed(&mut self) {
        self.pe_order.clear();
        self.next_pe_order = 0;
        self.ed_dirty = false;
        self.ed_by_pair.clear();
        self.ed_by_side.0.clear();
        self.ed_by_side.1.clear();
        self.pe_by_pv.clear();
        self.ed_unresolvable.clear();
        self.ed_side_unresolvable.0.clear();
        self.ed_side_unresolvable.1.clear();
        self.ed_pending.clear();
    }

    fn clear_vd(&mut self) {
        self.pv_order.clear();
        self.next_pv_order = 0;
        self.vd_dirty = false;
        self.vd_by_side.0.clear();
        self.vd_by_side.1.clear();
        self.vd_side_unresolvable.0.clear();
        self.vd_side_unresolvable.1.clear();
        self.vd_pending.clear();
    }

    fn pe_order(&self, pe: ProtoEdgeId) -> Option<u64> {
        self.pe_order.get(pe.0 as usize).copied().flatten()
    }

    fn set_pe_order(&mut self, pe: ProtoEdgeId) {
        let idx = pe.0 as usize;
        while self.pe_order.len() <= idx {
            self.pe_order.push(None);
        }
        if let Some(slot) = self.pe_order.get_mut(idx) {
            *slot = Some(self.next_pe_order);
            self.next_pe_order = self.next_pe_order.wrapping_add(1);
        }
    }

    fn clear_pe_order(&mut self, pe: ProtoEdgeId) {
        if let Some(slot) = self.pe_order.get_mut(pe.0 as usize) {
            *slot = None;
        }
    }

    fn note_pe_endpoints(
        &mut self,
        pe: ProtoEdgeId,
        start: Option<ProtoVertexId>,
        end: Option<ProtoVertexId>,
    ) {
        if let Some(s) = start {
            let list = self.pe_by_pv.entry(s).or_default();
            if list.last() != Some(&pe) {
                list.push(pe);
            }
        }
        if let Some(e) = end {
            if Some(e) != start {
                let list = self.pe_by_pv.entry(e).or_default();
                if list.last() != Some(&pe) {
                    list.push(pe);
                }
            }
        }
    }

    fn pv_order(&self, pv: ProtoVertexId) -> Option<u64> {
        self.pv_order.get(pv.0 as usize).copied().flatten()
    }

    fn set_pv_order(&mut self, pv: ProtoVertexId) {
        let idx = pv.0 as usize;
        while self.pv_order.len() <= idx {
            self.pv_order.push(None);
        }
        if let Some(slot) = self.pv_order.get_mut(idx) {
            *slot = Some(self.next_pv_order);
            self.next_pv_order = self.next_pv_order.wrapping_add(1);
        }
    }

    fn clear_pv_order(&mut self, pv: ProtoVertexId) {
        if let Some(slot) = self.pv_order.get_mut(pv.0 as usize) {
            *slot = None;
        }
    }

    fn index_edge_def_pair(
        &mut self,
        ed: EdgeDefId,
        r1: std::result::Result<Option<EntityRef>, ()>,
        r2: std::result::Result<Option<EntityRef>, ()>,
    ) {
        match (r1, r2) {
            (Ok(k1), Ok(k2)) => {
                let bucket = self.ed_by_pair.entry((k1, k2)).or_default();
                if bucket.last() != Some(&ed) {
                    bucket.push(ed);
                }
            }
            _ => {
                if self.ed_unresolvable.last() != Some(&ed) {
                    self.ed_unresolvable.push(ed);
                }
            }
        }
    }

    fn index_edge_def_side_only(
        &mut self,
        ed: EdgeDefId,
        which: i32,
        res: std::result::Result<Option<EntityRef>, ()>,
    ) {
        match res {
            Ok(Some(entity)) => {
                let bucket = self.ed_side_mut(which).entry(entity).or_default();
                if bucket.last() != Some(&ed) {
                    bucket.push(ed);
                }
            }
            Ok(None) => {}
            Err(()) => {
                let unres = self.ed_side_unres_mut(which);
                if unres.last() != Some(&ed) {
                    unres.push(ed);
                }
            }
        }
    }

    fn index_edge_def<O: ClassObject + 'static>(
        &mut self,
        ed: EdgeDefId,
        d: &EdgeDefinition<O>,
        geometry: &impl ClassGeometry<O>,
    ) {
        let r1 = resolve_opt_entity(geometry, d.src_topo(1));
        let r2 = resolve_opt_entity(geometry, d.src_topo(2));
        self.index_edge_def_pair(ed, r1, r2);
        self.index_edge_def_side_only(ed, 1, r1);
        self.index_edge_def_side_only(ed, 2, r2);
    }

    fn index_edge_def_side<O: ClassObject + 'static>(
        &mut self,
        ed: EdgeDefId,
        which: i32,
        d: &EdgeDefinition<O>,
        geometry: &impl ClassGeometry<O>,
    ) {
        let r1 = resolve_opt_entity(geometry, d.src_topo(1));
        let r2 = resolve_opt_entity(geometry, d.src_topo(2));
        self.index_edge_def_pair(ed, r1, r2);
        let res = if which == 1 { r1 } else { r2 };
        self.index_edge_def_side_only(ed, which, res);
    }

    fn index_vertex_def_side<O: ClassObject + 'static>(
        &mut self,
        vd: VertexDefId,
        which: i32,
        src: Option<O>,
        geometry: &impl ClassGeometry<O>,
    ) {
        match resolve_opt_entity(geometry, src) {
            Ok(Some(entity)) => {
                let bucket = self.vd_side_mut(which).entry(entity).or_default();
                if bucket.last() != Some(&vd) {
                    bucket.push(vd);
                }
            }
            Ok(None) => {}
            Err(()) => {
                let unres = self.vd_side_unres_mut(which);
                if unres.last() != Some(&vd) {
                    unres.push(vd);
                }
            }
        }
    }

    fn index_vertex_def<O: ClassObject + 'static>(
        &mut self,
        vd: VertexDefId,
        v: &VertexDefinition<O>,
        geometry: &impl ClassGeometry<O>,
    ) {
        self.index_vertex_def_side(vd, 1, v.src_topo(1), geometry);
        self.index_vertex_def_side(vd, 2, v.src_topo(2), geometry);
    }
}

impl<O: ClassObject + 'static> ProtoTopologyManager<O> {
    /// `SmProtoTopologyManager(pBrep1, pBrep2, pTI, dCaptureDistance,
    /// dOverrideTol)`. Each B-rep is passed as its handle and its [`Brep`]. The
    /// tolerance is the topology intersector's approximation tolerance
    /// (`pTI->GetThisApproxTol3d()`, passed as `ti_approx_tol_3d`; the override is
    /// overwritten by it, as upstream); a tolerance below `SM_EFF_ZERO` becomes
    /// `min(1.25 * (tol1 + tol2), 0.5 * min(edge1, edge2))` from the B-reps'
    /// tolerances and smallest edge boxes ([`brep_p2::min_edge_bbox_size`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the edge box computation's unported callees;
    /// [`SolidError::NotFound`] for a dangling edge list.
    pub fn new(
        k: &Kernel,
        brep1: (O, &Brep),
        brep2: (O, &Brep),
        ti: O,
        ti_approx_tol_3d: f64,
        capture_distance: f64,
        override_tol: f64,
    ) -> Result<Self> {
        let _ = override_tol;
        let (brep1, b1) = brep1;
        let (brep2, b2) = brep2;
        // Get tol from pTI, which is from the SmMerge constructor.
        let mut tol = ti_approx_tol_3d;
        if tol < EFF_ZERO {
            let brep_tol = b1.tolerance() + b2.tolerance();
            // the edges found are unused, as upstream
            let (edge1_size, _) = brep_p2::min_edge_bbox_size(k, b1)?;
            let (edge2_size, _) = brep_p2::min_edge_bbox_size(k, b2)?;
            let edge_size = min2(edge1_size, edge2_size);
            tol = min2(brep_tol * 1.25, edge_size * 0.5);
        }
        Ok(Self {
            brep1,
            brep2,
            ti,
            tol,
            min_brep_tol: min2(b1.tolerance(), b2.tolerance()),
            max_brep_tol: max2(b1.tolerance(), b2.tolerance()),
            apart_vertex_crossings: 0,
            capture_distance,
            pvs: Vec::new(),
            pes: Vec::new(),
            pfs: Vec::new(),
            vertex_def_store: Vec::new(),
            edge_def_store: Vec::new(),
            pv_store: Vec::new(),
            pe_store: Vec::new(),
            pf_store: Vec::new(),
            skipped_speck_vertices: Vec::new(),
            declared_contacts: Vec::new(),
            regions: Vec::new(),
            seam_straddles: Vec::new(),
            coincident_edges: Vec::new(),
            self_loop_refusal: None,
            def_index: DefIndex::default(),
            pv_regions: PvRegionIndex::default(),
            pv_spatial: PvSpatialIndex::default(),
        })
    }

    /// Sets the coincident line edge pairs (B-rep 1's edge, B-rep 2's edge): two straight
    /// edges whose ends lie within their intersection tolerance of each other, end for end,
    /// are within it of each other everywhere (the vector between points at the same
    /// fraction along both is affine in it, so its length is convex and its ends bound it),
    /// one coincident interval.
    /// Where they cross is where two coincident pieces cross within their tolerance, not a
    /// feature: [`ProtoTopologyManager::find_or_create_proto_vertex_pcs`] makes no vertex
    /// definition for a point classified on one edge of a pair in each B-rep, unless it
    /// is the end of a face pair's curve that crosses both edges at a clear angle
    /// (`find_or_create_proto_vertex_crossing`). The
    /// Boolean's topology intersector sets them before intersecting. Not upstream
    /// (#15718).
    pub fn set_coincident_edges(&mut self, pairs: Vec<(O, O)>) {
        self.coincident_edges = pairs;
    }

    /// Whether `(edge1, edge2)` (of B-reps 1 and 2) is a coincident line edge pair
    /// ([`ProtoTopologyManager::set_coincident_edges`]). Not upstream.
    #[must_use]
    pub fn are_coincident_edges(&self, edge1: O, edge2: O) -> bool {
        self.coincident_edges.contains(&(edge1, edge2))
    }

    /// The coincident line edge pairs, `(B-rep 1's edge, B-rep 2's edge)`
    /// ([`ProtoTopologyManager::set_coincident_edges`]). Not upstream.
    #[must_use]
    pub(crate) fn coincident_edge_pairs(&self) -> &[(O, O)] {
        &self.coincident_edges
    }

    /// Final vertices `(vertex, max_gap, speck_start, speck_end)` whose collapsed speck
    /// definition `SmEdgeDefinition::Imprint` skipped (WR-619). Not upstream.
    #[must_use]
    pub fn skipped_speck_vertices(&self) -> &[(O, f64, Point3, Point3)] {
        &self.skipped_speck_vertices
    }

    /// Takes the refusal a proto edge from a proto vertex back to itself left
    /// (WR-214): its curve leaves its ends' reach of a definition on a vertex, so it can be
    /// neither split nor dropped. Not upstream. It also holds the refusal of a resolution
    /// that would grow a tolerance into another vertex definition (#18312,
    /// [`ProtoTopologyManager::refuse_growth_overlap`]), and the refusal of an overlapping
    /// proto edge group whose replacement failed part way (#18927,
    /// [`ProtoTopologyManager::resolve_overlapping_proto_edges`]).
    pub fn take_self_loop_refusal(&mut self) -> Option<SolidError> {
        self.self_loop_refusal.take()
    }

    /// Records the first such refusal (WR-214).
    pub fn note_self_loop_refusal(&mut self, refusal: SolidError) {
        if self.self_loop_refusal.is_none() {
            self.self_loop_refusal = Some(refusal);
        }
    }

    /// Records a final vertex whose collapsed speck definition was skipped at imprint.
    pub fn note_skipped_speck_vertex(
        &mut self,
        vertex: O,
        max_gap: f64,
        speck_start: Point3,
        speck_end: Point3,
    ) {
        self.skipped_speck_vertices
            .push((vertex, max_gap, speck_start, speck_end));
    }

    /// The destructor `~SmProtoTopologyManager`: first cuts the links between the
    /// listed proto edges and proto vertices (each listed edge's ends are cleared and
    /// each listed vertex's edge list emptied, so no destructor below unlists across
    /// them), then deletes the listed proto faces, then the listed proto edges (with their edge definitions, which delete the
    /// curves they own), then the listed proto vertices (with their vertex
    /// definitions). Returns the curve handles deleted. References to objects
    /// already deleted (a use after free upstream) are skipped. Objects that are not
    /// listed stay in the store (upstream allocates them from the context, not from
    /// the manager); the manager must not be used for anything else afterwards.
    #[must_use]
    pub fn destroy(&mut self) -> Vec<O> {
        // Cut the ProtoVertex <-> ProtoEdge links first: a ProtoVertex can still list a
        // ProtoEdge that has moved to another ProtoVertex, and its destructor would then
        // write into a deleted ProtoEdge.
        for &pe in &self.pes {
            if let Some(Some(e)) = self.pe_store.get_mut(pe.0 as usize) {
                e.set_start_proto_vertex(None);
                e.set_end_proto_vertex(None);
            }
        }
        for &pv in &self.pvs {
            if let Some(Some(v)) = self.pv_store.get_mut(pv.0 as usize) {
                v.proto_edges_mut().clear();
            }
        }

        let mut deleted = Vec::new();
        for pf in std::mem::take(&mut self.pfs) {
            if let Some(slot) = self.pf_store.get_mut(pf.0 as usize) {
                *slot = None;
            }
        }
        for pe in std::mem::take(&mut self.pes) {
            deleted.extend(self.delete_proto_edge(pe));
        }
        for pv in std::mem::take(&mut self.pvs) {
            self.delete_proto_vertex(pv);
        }
        self.skipped_speck_vertices.clear();
        self.def_index.clear();
        self.pv_regions.clear();
        self.pv_spatial.clear();
        deleted
    }

    /// `delete pPE` (`~SmProtoEdge`): deletes its edge definitions, unlists it from
    /// its end proto vertices (all occurrences, including closed edges); the curves
    /// deleted.
    fn delete_proto_edge(&mut self, pe: ProtoEdgeId) -> Vec<O> {
        let mut deleted = Vec::new();
        if self.def_index.pe_order(pe).is_some() {
            // Deleting a still-listed proto edge must preserve `all_edge_definitions`'s
            // dangling-PE error on subsequent queries.
            self.def_index.ed_dirty = true;
        }
        let Some(edge) = self.pe_store.get_mut(pe.0 as usize).and_then(Option::take) else {
            return deleted;
        };
        for ed in &edge.edge_defs {
            if let Some(d) = self
                .edge_def_store
                .get_mut(ed.0 as usize)
                .and_then(Option::take)
            {
                deleted.extend(d.destroy());
            }
        }
        for endpoint in [edge.start_pv, edge.end_pv].into_iter().flatten() {
            if let Some(Some(vertex)) = self.pv_store.get_mut(endpoint.0 as usize) {
                vertex.proto_edges.retain(|&incident| incident != pe);
            }
        }
        deleted
    }

    /// `delete pPV` (`~SmProtoVertex`): deletes its vertex definitions and clears it
    /// from the ends of the proto edges it lists.
    fn delete_proto_vertex(&mut self, pv: ProtoVertexId) {
        if self.def_index.pv_order(pv).is_some() {
            self.def_index.vd_dirty = true;
        }
        if self.pv_spatial.active && self.pv_spatial.is_listed(pv) {
            self.pv_spatial.mark_dirty();
        }
        let Some(vertex) = self.pv_store.get_mut(pv.0 as usize).and_then(Option::take) else {
            return;
        };
        for vd in &vertex.vertex_defs {
            if let Some(slot) = self.vertex_def_store.get_mut(vd.0 as usize) {
                *slot = None;
            }
        }
        for pe in &vertex.proto_edges {
            if let Some(Some(e)) = self.pe_store.get_mut(pe.0 as usize) {
                let _ = e.remove_proto_vertex(Some(pv));
            }
        }
    }

    /// Empties the three lists without deleting anything (`Reset`).
    pub fn reset(&mut self) {
        self.declared_contacts.clear();
        self.regions.clear();
        self.seam_straddles.clear();
        self.pvs.clear();
        self.pes.clear();
        self.pfs.clear();
        self.skipped_speck_vertices.clear();
        self.def_index.clear();
        self.pv_regions.clear();
        self.pv_spatial.clear();
    }

    /// Not upstream: notes that the proto vertex `straddle.pv` took in a point on one face of
    /// B-rep `straddle.side` across that face's seam from its definition `straddle.vd` on
    /// the same objects, which stands for both (the topology intersector's
    /// `seam_straddle` gives such a proto vertex a definition on the seam).
    pub fn note_seam_straddle(&mut self, straddle: SeamStraddle) {
        self.seam_straddles.push(straddle);
    }

    /// Not upstream: the points noted by [`ProtoTopologyManager::note_seam_straddle`],
    /// each at the proto vertex that holds it now.
    #[must_use]
    pub fn seam_straddles(&self) -> &[SeamStraddle] {
        &self.seam_straddles
    }

    /// Not upstream: notes `region`, the uncertainty region of a point `pv` was made of or
    /// took in, so that later points are compared with it.
    pub fn note_region(&mut self, pv: ProtoVertexId, region: DeclaredContact) {
        self.regions.push((pv, region));
        self.pv_regions.push(pv, region);
    }

    /// Not upstream: the contact points proved one point
    /// ([`DeclaredContact`]), set before the face pairs' proto vertices are made.
    pub fn set_declared_contacts(&mut self, contacts: Vec<DeclaredContact>) {
        self.declared_contacts = contacts;
    }

    // ---- simple access ---------------------------------------------------------------

    /// B-rep `which` (1, else 2) (`GetWhichBrep`).
    #[must_use]
    pub const fn which_brep(&self, which: i32) -> O {
        if which == 1 {
            self.brep1
        } else {
            self.brep2
        }
    }

    /// The topology intersector (`m_pTI`).
    #[must_use]
    pub const fn topology_intersector(&self) -> O {
        self.ti
    }

    /// The tolerance (`GetTolerance`, as an `SmZoneTol3d`).
    #[must_use]
    pub fn tolerance(&self, k: &Kernel) -> f64 {
        zone_tol3d(k, self.tol)
    }

    /// The raw tolerance `m_dTol` (read directly by the manager's own members).
    #[must_use]
    pub const fn raw_tolerance(&self) -> f64 {
        self.tol
    }

    /// Sets the tolerance (`SetTolerance`; the flags are unused).
    pub fn set_tolerance(&mut self, zone_tol_3d: f64) {
        self.tol = zone_tol_3d;
    }

    /// The capture distance (`GetCaptureDistance`).
    #[must_use]
    pub const fn capture_distance(&self) -> f64 {
        self.capture_distance
    }

    /// Sets the capture distance (`SetCaptureDistance`).
    pub fn set_capture_distance(&mut self, capture_distance: f64) {
        self.capture_distance = capture_distance;
        if self.pv_spatial.active {
            self.rebuild_pv_spatial();
        }
    }

    /// The listed proto vertices (`GetProtoVertices`).
    #[must_use]
    pub fn proto_vertices(&self) -> &[ProtoVertexId] {
        &self.pvs
    }

    /// The listed proto edges (`GetProtoEdges`).
    #[must_use]
    pub fn proto_edges(&self) -> &[ProtoEdgeId] {
        &self.pes
    }

    /// The listed proto faces (`GetProtoFaces`).
    #[must_use]
    pub fn proto_faces(&self) -> &[ProtoFaceId] {
        &self.pfs
    }

    /// Lists `pv` (`AddProtoVertex`).
    pub fn add_proto_vertex(&mut self, pv: ProtoVertexId) {
        if !self.def_index.vd_dirty {
            if self.def_index.pv_order(pv).is_some() {
                self.def_index.vd_dirty = true;
            } else if let Some(v) = self.pv_store.get(pv.0 as usize).and_then(Option::as_ref) {
                let mut valid = true;
                for &vd in &v.vertex_defs {
                    if self
                        .vertex_def_store
                        .get(vd.0 as usize)
                        .and_then(Option::as_ref)
                        .is_none_or(|d| d.proto_vertex != Some(pv))
                    {
                        valid = false;
                        break;
                    }
                }
                if valid {
                    self.def_index.set_pv_order(pv);
                    self.def_index.vd_pending.extend_from_slice(&v.vertex_defs);
                } else {
                    self.def_index.vd_dirty = true;
                }
            } else {
                self.def_index.vd_dirty = true;
            }
        }
        self.pvs.push(pv);
        if self.pv_spatial.active {
            if !self.pv_spatial.dirty {
                if self.pv_spatial.is_listed(pv) {
                    self.pv_spatial.mark_dirty();
                } else if let Some(v) = self.pv_store.get(pv.0 as usize).and_then(Option::as_ref) {
                    self.pv_spatial.insert(pv, v.position, v.tol);
                } else {
                    self.pv_spatial.mark_dirty();
                }
            }
        } else if self.pvs.len() > PV_SPATIAL_THRESHOLD {
            self.rebuild_pv_spatial();
        }
    }

    /// Lists `pe` (`AddProtoEdge`).
    pub fn add_proto_edge(&mut self, pe: ProtoEdgeId) {
        if !self.def_index.ed_dirty {
            if self.def_index.pe_order(pe).is_some() {
                self.def_index.ed_dirty = true;
            } else if let Some(e) = self.pe_store.get(pe.0 as usize).and_then(Option::as_ref) {
                let mut valid = true;
                for &ed in &e.edge_defs {
                    if self
                        .edge_def_store
                        .get(ed.0 as usize)
                        .and_then(Option::as_ref)
                        .is_none_or(|d| d.proto_edge != Some(pe))
                    {
                        valid = false;
                        break;
                    }
                }
                if valid {
                    let (start_pv, end_pv) = (e.start_pv, e.end_pv);
                    self.def_index.set_pe_order(pe);
                    self.def_index.note_pe_endpoints(pe, start_pv, end_pv);
                    self.def_index.ed_pending.extend_from_slice(&e.edge_defs);
                } else {
                    self.def_index.ed_dirty = true;
                }
            } else {
                self.def_index.ed_dirty = true;
            }
        }
        self.pes.push(pe);
    }

    /// Lists `pf` (`AddProtoFace`).
    pub fn add_proto_face(&mut self, pf: ProtoFaceId) {
        self.pfs.push(pf);
    }

    // ---- the store -------------------------------------------------------------------

    /// The vertex definition `vd`, if it exists.
    #[must_use]
    pub fn vertex_def(&self, vd: VertexDefId) -> Option<&VertexDefinition<O>> {
        self.vertex_def_store
            .get(vd.0 as usize)
            .and_then(Option::as_ref)
    }

    /// Mutable access to the vertex definition `vd`.
    pub fn vertex_def_mut(&mut self, vd: VertexDefId) -> Option<&mut VertexDefinition<O>> {
        self.def_index.vd_dirty = true;
        self.vertex_def_store
            .get_mut(vd.0 as usize)
            .and_then(Option::as_mut)
    }

    /// Internal mutable access to `vd` for callers that do not change `src_topo` or
    /// `proto_vertex`.
    pub fn vd_meta_mut(&mut self, vd: VertexDefId) -> Option<&mut VertexDefinition<O>> {
        self.vertex_def_store
            .get_mut(vd.0 as usize)
            .and_then(Option::as_mut)
    }

    /// The edge definition `ed`, if it exists.
    #[must_use]
    pub fn edge_def(&self, ed: EdgeDefId) -> Option<&EdgeDefinition<O>> {
        self.edge_def_store
            .get(ed.0 as usize)
            .and_then(Option::as_ref)
    }

    /// Mutable access to the edge definition `ed`.
    pub fn edge_def_mut(&mut self, ed: EdgeDefId) -> Option<&mut EdgeDefinition<O>> {
        self.def_index.ed_dirty = true;
        self.edge_def_store
            .get_mut(ed.0 as usize)
            .and_then(Option::as_mut)
    }

    /// Internal mutable access to `ed` for callers that do not change `src_topo` or
    /// `proto_edge`.
    pub fn ed_meta_mut(&mut self, ed: EdgeDefId) -> Option<&mut EdgeDefinition<O>> {
        self.edge_def_store
            .get_mut(ed.0 as usize)
            .and_then(Option::as_mut)
    }

    /// The proto vertex `pv`, if it exists.
    #[must_use]
    pub fn proto_vertex(&self, pv: ProtoVertexId) -> Option<&ProtoVertex> {
        self.pv_store.get(pv.0 as usize).and_then(Option::as_ref)
    }

    /// Mutable access to the proto vertex `pv`.
    pub fn proto_vertex_mut(&mut self, pv: ProtoVertexId) -> Option<&mut ProtoVertex> {
        self.def_index.vd_dirty = true;
        if self.pv_spatial.active {
            self.pv_spatial.mark_dirty();
        }
        self.pv_store
            .get_mut(pv.0 as usize)
            .and_then(Option::as_mut)
    }

    /// Internal mutable access to `pv` for callers that do not change `vertex_defs`.
    pub fn pv_meta_mut(&mut self, pv: ProtoVertexId) -> Option<&mut ProtoVertex> {
        self.pv_store
            .get_mut(pv.0 as usize)
            .and_then(Option::as_mut)
    }

    /// The proto edge `pe`, if it exists.
    #[must_use]
    pub fn proto_edge(&self, pe: ProtoEdgeId) -> Option<&ProtoEdge> {
        self.pe_store.get(pe.0 as usize).and_then(Option::as_ref)
    }

    /// Mutable access to the proto edge `pe`.
    pub fn proto_edge_mut(&mut self, pe: ProtoEdgeId) -> Option<&mut ProtoEdge> {
        self.def_index.ed_dirty = true;
        self.pe_store
            .get_mut(pe.0 as usize)
            .and_then(Option::as_mut)
    }

    /// Internal mutable access to `pe` for callers that do not change `edge_defs`,
    /// `start_pv`, or `end_pv`.
    pub fn pe_meta_mut(&mut self, pe: ProtoEdgeId) -> Option<&mut ProtoEdge> {
        self.pe_store
            .get_mut(pe.0 as usize)
            .and_then(Option::as_mut)
    }

    /// The proto face `pf`, if it exists.
    #[must_use]
    pub fn proto_face(&self, pf: ProtoFaceId) -> Option<&ProtoFace<O>> {
        self.pf_store.get(pf.0 as usize).and_then(Option::as_ref)
    }

    /// Mutable access to the proto face `pf`.
    pub fn proto_face_mut(&mut self, pf: ProtoFaceId) -> Option<&mut ProtoFace<O>> {
        self.pf_store
            .get_mut(pf.0 as usize)
            .and_then(Option::as_mut)
    }

    pub fn vd(&self, vd: VertexDefId) -> Result<&VertexDefinition<O>> {
        self.vertex_def(vd)
            .ok_or(dangling("vertex definition is deleted"))
    }

    fn ed(&self, ed: EdgeDefId) -> Result<&EdgeDefinition<O>> {
        self.edge_def(ed)
            .ok_or(dangling("edge definition is deleted"))
    }

    pub fn pv(&self, pv: Option<ProtoVertexId>) -> Result<&ProtoVertex> {
        pv.and_then(|pv| self.proto_vertex(pv))
            .ok_or(dangling("proto vertex is null or deleted"))
    }

    fn pv_mut(&mut self, pv: ProtoVertexId) -> Result<&mut ProtoVertex> {
        self.pv_meta_mut(pv)
            .ok_or(dangling("proto vertex is deleted"))
    }

    fn pe(&self, pe: Option<ProtoEdgeId>) -> Result<&ProtoEdge> {
        pe.and_then(|pe| self.proto_edge(pe))
            .ok_or(dangling("proto edge is null or deleted"))
    }

    fn pe_mut(&mut self, pe: ProtoEdgeId) -> Result<&mut ProtoEdge> {
        self.pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))
    }

    /// Attaches `ed` to `pe` (`pe.edge_defs.push(ed)` and `ed.proto_edge = Some(pe)`)
    /// while keeping [`DefIndex`] in sync.
    pub fn pe_attach_edge_def(&mut self, pe: ProtoEdgeId, ed: EdgeDefId) -> Result<()> {
        if self.proto_edge(pe).is_none() {
            return Err(dangling("proto edge is deleted"));
        }
        if self.edge_def(ed).is_none() {
            return Err(dangling("edge definition is deleted"));
        }
        if let Some(e) = self.pe_meta_mut(pe) {
            e.edge_defs.push(ed);
        }
        if let Some(d) = self.ed_meta_mut(ed) {
            d.proto_edge = Some(pe);
        }
        if !self.def_index.ed_dirty && self.def_index.pe_order(pe).is_some() {
            self.def_index.ed_pending.push(ed);
        }
        Ok(())
    }

    /// Removes `ed` from `pe.edge_defs` without dirtying [`DefIndex`].
    pub fn pe_remove_edge_def(&mut self, pe: ProtoEdgeId, ed: EdgeDefId) -> Result<()> {
        self.pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .remove_edge_definition(ed)
    }

    /// Clears `pe.edge_defs` without dirtying [`DefIndex`].
    pub fn pe_clear_edge_defs(&mut self, pe: ProtoEdgeId) -> Result<()> {
        self.pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .clear_edge_definitions();
        Ok(())
    }

    /// Sets `pe.start_pv` and records the endpoint in [`DefIndex`] when `pe` is listed.
    pub fn pe_set_start_pv(
        &mut self,
        pe: ProtoEdgeId,
        pv: Option<ProtoVertexId>,
    ) -> Result<()> {
        self.pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .set_start_proto_vertex(pv);
        if !self.def_index.ed_dirty && self.def_index.pe_order(pe).is_some() {
            self.def_index.note_pe_endpoints(pe, pv, None);
        }
        Ok(())
    }

    /// Sets `pe.end_pv` and records the endpoint in [`DefIndex`] when `pe` is listed.
    pub fn pe_set_end_pv(
        &mut self,
        pe: ProtoEdgeId,
        pv: Option<ProtoVertexId>,
    ) -> Result<()> {
        self.pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .set_end_proto_vertex(pv);
        if !self.def_index.ed_dirty && self.def_index.pe_order(pe).is_some() {
            self.def_index.note_pe_endpoints(pe, None, pv);
        }
        Ok(())
    }

    /// Replaces endpoint `from` with `to` on `pe` and records `to` in [`DefIndex`].
    fn pe_replace_pv(
        &mut self,
        pe: ProtoEdgeId,
        from: ProtoVertexId,
        to: ProtoVertexId,
    ) -> Result<()> {
        let e = self
            .pe_meta_mut(pe)
            .ok_or(dangling("proto edge is deleted"))?;
        e.replace_proto_vertex(Some(from), Some(to));
        let (s, n) = (e.start_pv, e.end_pv);
        if !self.def_index.ed_dirty && self.def_index.pe_order(pe).is_some() {
            self.def_index.note_pe_endpoints(pe, s, n);
        }
        Ok(())
    }

    /// Updates `ed`'s source object on side `which` and indexes the updated entry in
    /// [`DefIndex`] immediately.
    pub fn set_edge_def_src_topo(
        &mut self,
        ed: EdgeDefId,
        which: i32,
        t: PointClassType,
        topo: O,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<()> {
        self.ed_meta_mut(ed)
            .ok_or(dangling("edge definition is deleted"))?
            .set_src_topo(which, t, topo);
        if !self.def_index.ed_dirty {
            if let Some(d) = self
                .edge_def_store
                .get(ed.0 as usize)
                .and_then(Option::as_ref)
            {
                if d.proto_edge
                    .is_some_and(|pe| self.def_index.pe_order(pe).is_some())
                {
                    self.def_index.index_edge_def_side(ed, which, d, geometry);
                }
            }
        }
        Ok(())
    }

    /// Attaches `vd` to `pv` (`pv.vertex_defs.push(vd)` and `vd.proto_vertex = Some(pv)`)
    /// while keeping [`DefIndex`] in sync.
    pub fn pv_attach_vertex_def(
        &mut self,
        pv: ProtoVertexId,
        vd: VertexDefId,
    ) -> Result<()> {
        self.pv_meta_mut(pv)
            .ok_or(dangling("proto vertex is deleted"))?
            .vertex_defs
            .push(vd);
        let Some(d) = self.vd_meta_mut(vd) else {
            if self.def_index.pv_order(pv).is_some() {
                self.def_index.vd_dirty = true;
            }
            return Err(dangling("vertex definition is deleted"));
        };
        d.proto_vertex = Some(pv);
        if !self.def_index.vd_dirty && self.def_index.pv_order(pv).is_some() {
            self.def_index.vd_pending.push(vd);
        }
        Ok(())
    }

    /// Removes `vd` from `pv.vertex_defs` without dirtying [`DefIndex`].
    pub fn pv_remove_vertex_def(
        &mut self,
        pv: ProtoVertexId,
        vd: VertexDefId,
    ) -> Result<()> {
        self.pv_meta_mut(pv)
            .ok_or(dangling("proto vertex is deleted"))?
            .remove_vertex_definition(vd)
    }

    /// Replaces `pv.vertex_defs` with `vds` while keeping [`DefIndex`] in sync.
    pub fn pv_set_vertex_defs(
        &mut self,
        pv: ProtoVertexId,
        vds: Vec<VertexDefId>,
    ) -> Result<()> {
        let v = self
            .pv_meta_mut(pv)
            .ok_or(dangling("proto vertex is deleted"))?;
        v.vertex_defs = vds;
        if !self.def_index.vd_dirty && self.def_index.pv_order(pv).is_some() {
            if let Some(pv_ref) = self.pv_store.get(pv.0 as usize).and_then(Option::as_ref) {
                let mut valid = true;
                for &vd in &pv_ref.vertex_defs {
                    if self
                        .vertex_def_store
                        .get(vd.0 as usize)
                        .and_then(Option::as_ref)
                        .is_none_or(|d| d.proto_vertex != Some(pv))
                    {
                        valid = false;
                        break;
                    }
                }
                if valid {
                    self.def_index
                        .vd_pending
                        .extend_from_slice(&pv_ref.vertex_defs);
                } else {
                    self.def_index.vd_dirty = true;
                }
            }
        }
        Ok(())
    }

    /// Marks the vertex-definition side index dirty so the next query rebuilds it from
    /// `self.pvs`.
    pub fn mark_vd_index_dirty(&mut self) {
        self.def_index.vd_dirty = true;
    }

    /// Updates `vd`'s source object on side `which` and indexes the updated entry in
    /// [`DefIndex`] immediately.
    pub fn set_vertex_def_src_topo(
        &mut self,
        vd: VertexDefId,
        which: i32,
        t: PointClassType,
        topo: Option<O>,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<()> {
        self.vd_meta_mut(vd)
            .ok_or(dangling("vertex definition is deleted"))?
            .set_src_topo(which, t, topo)?;
        if !self.def_index.vd_dirty {
            if let Some(v) = self
                .vertex_def_store
                .get(vd.0 as usize)
                .and_then(Option::as_ref)
            {
                if v.proto_vertex
                    .is_some_and(|pv| self.def_index.pv_order(pv).is_some())
                {
                    self.def_index
                        .index_vertex_def_side(vd, which, v.src_topo(which), geometry);
                }
            }
        }
        Ok(())
    }

    /// Ensures the edge-definition lookup index is synchronized with `self.pes`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto edge (matching
    /// [`Self::all_edge_definitions`]).
    pub fn sync_edge_def_index(&mut self, geometry: &impl ClassGeometry<O>) -> Result<()> {
        if self.def_index.ed_dirty {
            self.def_index.clear_ed();
            self.def_index.ed_dirty = true;
            let mut seen_pes: BTreeSet<ProtoEdgeId> = BTreeSet::new();
            let mut all_valid = true;
            for &pe in &self.pes {
                let e = self
                    .pe_store
                    .get(pe.0 as usize)
                    .and_then(Option::as_ref)
                    .ok_or(dangling("proto edge is null or deleted"))?;
                if !seen_pes.insert(pe) {
                    all_valid = false;
                    break;
                }
                let (start_pv, end_pv) = (e.start_pv, e.end_pv);
                self.def_index.set_pe_order(pe);
                self.def_index.note_pe_endpoints(pe, start_pv, end_pv);
                for &ed in &e.edge_defs {
                    match self
                        .edge_def_store
                        .get(ed.0 as usize)
                        .and_then(Option::as_ref)
                    {
                        Some(d) if d.proto_edge == Some(pe) => {
                            self.def_index.index_edge_def(ed, d, geometry);
                        }
                        _ => {
                            all_valid = false;
                            break;
                        }
                    }
                }
                if !all_valid {
                    break;
                }
            }
            if all_valid {
                self.def_index.ed_dirty = false;
            } else {
                self.def_index.clear_ed();
                self.def_index.ed_dirty = true;
            }
            return Ok(());
        }
        if !self.def_index.ed_pending.is_empty() {
            let pending = core::mem::take(&mut self.def_index.ed_pending);
            for ed in pending {
                let Some(d) = self
                    .edge_def_store
                    .get(ed.0 as usize)
                    .and_then(Option::as_ref)
                else {
                    continue;
                };
                let Some(pe) = d.proto_edge else {
                    continue;
                };
                if self.def_index.pe_order(pe).is_none() {
                    continue;
                }
                self.def_index.index_edge_def(ed, d, geometry);
            }
        }
        Ok(())
    }

    /// Ensures the vertex-definition lookup index is synchronized with `self.pvs`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex (matching
    /// [`Self::all_vertex_definitions`]).
    pub fn sync_vertex_def_index(&mut self, geometry: &impl ClassGeometry<O>) -> Result<()> {
        if self.def_index.vd_dirty {
            self.def_index.clear_vd();
            self.def_index.vd_dirty = true;
            let mut seen_pvs: BTreeSet<ProtoVertexId> = BTreeSet::new();
            let mut all_valid = true;
            for &pv in &self.pvs {
                let v = self
                    .pv_store
                    .get(pv.0 as usize)
                    .and_then(Option::as_ref)
                    .ok_or(dangling("proto vertex is null or deleted"))?;
                if !seen_pvs.insert(pv) {
                    all_valid = false;
                    break;
                }
                self.def_index.set_pv_order(pv);
                for &vd in &v.vertex_defs {
                    match self
                        .vertex_def_store
                        .get(vd.0 as usize)
                        .and_then(Option::as_ref)
                    {
                        Some(d) if d.proto_vertex == Some(pv) => {
                            self.def_index.index_vertex_def(vd, d, geometry);
                        }
                        _ => {
                            all_valid = false;
                            break;
                        }
                    }
                }
                if !all_valid {
                    break;
                }
            }
            if all_valid {
                self.def_index.vd_dirty = false;
            } else {
                self.def_index.clear_vd();
                self.def_index.vd_dirty = true;
            }
            return Ok(());
        }
        if !self.def_index.vd_pending.is_empty() {
            let pending = core::mem::take(&mut self.def_index.vd_pending);
            for vd in pending {
                let Some(d) = self
                    .vertex_def_store
                    .get(vd.0 as usize)
                    .and_then(Option::as_ref)
                else {
                    continue;
                };
                let Some(pv) = d.proto_vertex else {
                    continue;
                };
                if self.def_index.pv_order(pv).is_none() {
                    continue;
                }
                self.def_index.index_vertex_def(vd, d, geometry);
            }
        }
        Ok(())
    }

    /// Orders candidate `EdgeDefId`s grouped by `(pe_order, pe)` into exact
    /// [`Self::all_edge_definitions`] order, enumerating each touched proto edge's
    /// definition list at most once (`O(|e.edge_defs|)` per owner instead of `O(N^2)`).
    fn order_grouped_edge_defs(
        &self,
        by_pe: BTreeMap<u64, (ProtoEdgeId, Option<Vec<EdgeDefId>>)>,
    ) -> Vec<EdgeDefId> {
        let mut out = Vec::new();
        for (_pe_ord, (pe, defs_opt)) in by_pe {
            let Some(e) = self.proto_edge(pe) else {
                continue;
            };
            match defs_opt {
                None => out.extend_from_slice(&e.edge_defs),
                Some(mut defs) if defs.len() == 1 => {
                    if let Some(ed) = defs.pop() {
                        if e.edge_defs.contains(&ed) {
                            out.push(ed);
                        }
                    }
                }
                Some(defs) => {
                    let wanted: BTreeSet<EdgeDefId> = defs.into_iter().collect();
                    for &ed in &e.edge_defs {
                        if wanted.contains(&ed) {
                            out.push(ed);
                        }
                    }
                }
            }
        }
        out
    }

    /// Orders candidate `VertexDefId`s grouped by `(pv_order, pv)` into exact
    /// [`Self::all_vertex_definitions`] order, enumerating each touched proto vertex's
    /// definition list at most once (`O(|p.vertex_defs|)` per owner instead of `O(N^2)`).
    fn order_grouped_vertex_defs(
        &self,
        by_pv: BTreeMap<u64, (ProtoVertexId, Vec<VertexDefId>)>,
    ) -> Vec<VertexDefId> {
        let mut out = Vec::new();
        for (_pv_ord, (pv, mut defs)) in by_pv {
            let Some(p) = self.proto_vertex(pv) else {
                continue;
            };
            if defs.len() == 1 {
                if let Some(vd) = defs.pop() {
                    if p.vertex_defs.contains(&vd) {
                        out.push(vd);
                    }
                }
            } else {
                let wanted: BTreeSet<VertexDefId> = defs.into_iter().collect();
                for &vd in &p.vertex_defs {
                    if wanted.contains(&vd) {
                        out.push(vd);
                    }
                }
            }
        }
        out
    }

    /// All listed `EdgeDefId`s whose `src_topo(which) == Some(target)`, in exact
    /// [`Self::all_edge_definitions`] order.
    ///
    /// # Errors
    ///
    /// Those of [`Self::all_edge_definitions`] on fallback.
    pub fn edge_defs_on_src_topo(
        &mut self,
        geometry: &impl ClassGeometry<O>,
        which: i32,
        target: O,
    ) -> Result<Vec<EdgeDefId>> {
        self.sync_edge_def_index(geometry)?;
        if self.def_index.ed_dirty {
            return self.all_edge_definitions();
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(target)) else {
            return self.all_edge_definitions();
        };
        let mut by_pe: BTreeMap<u64, (ProtoEdgeId, Option<Vec<EdgeDefId>>)> = BTreeMap::new();
        let mut record_match = |ed: EdgeDefId| {
            let Some(d) = self.edge_def(ed) else {
                return;
            };
            if d.src_topo(which) != Some(target) {
                return;
            }
            let Some(pe) = d.proto_edge else {
                return;
            };
            let Some(pe_ord) = self.def_index.pe_order(pe) else {
                return;
            };
            if let (_, Some(list)) = by_pe
                .entry(pe_ord)
                .or_insert_with(|| (pe, Some(Vec::new())))
            {
                list.push(ed);
            }
        };
        if let Some(bucket) = self.def_index.ed_side(which).get(&entity) {
            for &ed in bucket {
                record_match(ed);
            }
        }
        for &ed in self.def_index.ed_side_unres(which) {
            record_match(ed);
        }
        Ok(self.order_grouped_edge_defs(by_pe))
    }

    /// All listed `EdgeDefId`s that `update_edges` may act on: every definition of a
    /// proto edge ending at `calling_pv`, union every definition with
    /// `src_topo(which) == Some(old_edge)`, in exact [`Self::all_edge_definitions`] order.
    ///
    /// # Errors
    ///
    /// Those of [`Self::all_edge_definitions`] on fallback.
    pub fn edge_defs_for_update_edges(
        &mut self,
        geometry: &impl ClassGeometry<O>,
        which: i32,
        old_edge: O,
        calling_pv: Option<ProtoVertexId>,
    ) -> Result<Vec<EdgeDefId>> {
        self.sync_edge_def_index(geometry)?;
        let Some(cpv) = calling_pv else {
            return self.all_edge_definitions();
        };
        if self.def_index.ed_dirty {
            return self.all_edge_definitions();
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(old_edge)) else {
            return self.all_edge_definitions();
        };
        let mut by_pe: BTreeMap<u64, (ProtoEdgeId, Option<Vec<EdgeDefId>>)> = BTreeMap::new();
        if let Some(pes) = self.def_index.pe_by_pv.get(&cpv) {
            for &pe in pes {
                let Some(pe_ord) = self.def_index.pe_order(pe) else {
                    continue;
                };
                let Some(e) = self.proto_edge(pe) else {
                    continue;
                };
                if e.start_pv != Some(cpv) && e.end_pv != Some(cpv) {
                    continue;
                }
                by_pe.insert(pe_ord, (pe, None));
            }
        }
        let mut record_match = |ed: EdgeDefId| {
            let Some(d) = self.edge_def(ed) else {
                return;
            };
            if d.src_topo(which) != Some(old_edge) {
                return;
            }
            let Some(pe) = d.proto_edge else {
                return;
            };
            let Some(pe_ord) = self.def_index.pe_order(pe) else {
                return;
            };
            if let (_, Some(list)) = by_pe
                .entry(pe_ord)
                .or_insert_with(|| (pe, Some(Vec::new())))
            {
                list.push(ed);
            }
        };
        if let Some(bucket) = self.def_index.ed_side(which).get(&entity) {
            for &ed in bucket {
                record_match(ed);
            }
        }
        for &ed in self.def_index.ed_side_unres(which) {
            record_match(ed);
        }
        Ok(self.order_grouped_edge_defs(by_pe))
    }

    /// All listed `VertexDefId`s whose `src_topo(which) == Some(target)`, in exact
    /// [`Self::all_vertex_definitions`] order.
    ///
    /// # Errors
    ///
    /// Those of [`Self::all_vertex_definitions`] on fallback.
    pub fn vertex_defs_on_src_topo(
        &mut self,
        geometry: &impl ClassGeometry<O>,
        which: i32,
        target: O,
    ) -> Result<Vec<VertexDefId>> {
        self.sync_vertex_def_index(geometry)?;
        if self.def_index.vd_dirty {
            return self.all_vertex_definitions();
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(target)) else {
            return self.all_vertex_definitions();
        };
        let mut by_pv: BTreeMap<u64, (ProtoVertexId, Vec<VertexDefId>)> = BTreeMap::new();
        let mut record_match = |vd: VertexDefId| {
            let Some(v) = self.vertex_def(vd) else {
                return;
            };
            if v.src_topo(which) != Some(target) {
                return;
            }
            let Some(pv) = v.proto_vertex else {
                return;
            };
            let Some(pv_ord) = self.def_index.pv_order(pv) else {
                return;
            };
            by_pv
                .entry(pv_ord)
                .or_insert_with(|| (pv, Vec::new()))
                .1
                .push(vd);
        };
        if let Some(bucket) = self.def_index.vd_side(which).get(&entity) {
            for &vd in bucket {
                record_match(vd);
            }
        }
        for &vd in self.def_index.vd_side_unres(which) {
            record_match(vd);
        }
        Ok(self.order_grouped_vertex_defs(by_pv))
    }

    /// Rebuilds the 3D proto-vertex spatial grid from `self.pvs`. Leaves `dirty = true`
    /// if any listed PV is deleted or duplicated so `&self` queries preserve exact
    /// dangling-object errors.
    fn rebuild_pv_spatial(&mut self) {
        self.pv_spatial.reset_for_rebuild(self.capture_distance);
        let mut all_valid = true;
        for &pv in &self.pvs {
            if self.pv_spatial.is_listed(pv) {
                all_valid = false;
                break;
            }
            let Some(v) = self.pv_store.get(pv.0 as usize).and_then(Option::as_ref) else {
                all_valid = false;
                break;
            };
            self.pv_spatial.insert(pv, v.position, v.tol);
        }
        if !all_valid {
            self.pv_spatial.mark_dirty();
        }
    }

    /// Ensures the 3D proto-vertex spatial grid is synchronized when `self.pvs.len()`
    /// exceeds [`PV_SPATIAL_THRESHOLD`].
    pub fn ensure_pv_spatial_synced(&mut self) {
        if self.pvs.len() > PV_SPATIAL_THRESHOLD
            && (!self.pv_spatial.active || self.pv_spatial.dirty)
        {
            self.rebuild_pv_spatial();
        }
    }

    /// Updates `pv`'s grid cell after internal mutation of its `position` or `tol`.
    pub fn pv_spatial_update(&mut self, pv: ProtoVertexId) {
        if !self.pv_spatial.active || self.pv_spatial.dirty || !self.pv_spatial.is_listed(pv) {
            return;
        }
        if let Some(v) = self.pv_store.get(pv.0 as usize).and_then(Option::as_ref) {
            self.pv_spatial.update(pv, v.position, v.tol);
        }
    }

    /// Whether `pv` is currently in `self.pvs` (O(1) when `pv_spatial` is active & clean).
    fn is_listed_pv(&self, pv: ProtoVertexId) -> bool {
        if self.pv_spatial.active && !self.pv_spatial.dirty {
            self.pv_spatial.is_listed(pv)
        } else {
            self.pvs.contains(&pv)
        }
    }

    /// Listed `ProtoVertexId`s that hold a `VertexDefinition` with
    /// `(src_topo(1), src_topo(2)) == (topo1, topo2)`, keyed by `edge` on `edge_side`, in
    /// exact `self.pvs` order. Returns `Ok(None)` below [`PV_SPATIAL_THRESHOLD`] or when
    /// the index cannot resolve `edge` / is dirty (caller scans `self.pvs` directly).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex.
    pub fn proto_vertices_matching_vds(
        &mut self,
        geometry: &impl ClassGeometry<O>,
        edge_side: i32,
        edge: O,
        topo1: Option<O>,
        topo2: Option<O>,
    ) -> Result<Option<Vec<ProtoVertexId>>> {
        if self.pvs.len() <= PV_SPATIAL_THRESHOLD {
            return Ok(None);
        }
        self.sync_vertex_def_index(geometry)?;
        if self.def_index.vd_dirty {
            return Ok(None);
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(edge)) else {
            return Ok(None);
        };
        let mut ranked: Vec<(u64, ProtoVertexId)> = Vec::new();
        let mut collect = |vds: &[VertexDefId]| {
            for &vd in vds {
                let Some(v) = self.vertex_def(vd) else {
                    continue;
                };
                if v.src_topo(1) != topo1 || v.src_topo(2) != topo2 {
                    continue;
                }
                let Some(pv) = v.proto_vertex else {
                    continue;
                };
                let Some(pv_ord) = self.def_index.pv_order(pv) else {
                    continue;
                };
                if self
                    .proto_vertex(pv)
                    .is_some_and(|p| p.vertex_defs.contains(&vd))
                {
                    ranked.push((pv_ord, pv));
                }
            }
        };
        if let Some(bucket) = self.def_index.vd_side(edge_side).get(&entity) {
            collect(bucket);
        }
        collect(self.def_index.vd_side_unres(edge_side));
        ranked.sort_unstable();
        ranked.dedup();
        Ok(Some(ranked.into_iter().map(|(_, pv)| pv).collect()))
    }

    /// Compacts `ed_by_side` for `old_obj` after `update_edges`/`update_faces` moved
    /// entries to a split child so repeated splits of one face do not accumulate stale ids.
    pub fn compact_ed_side_bucket(
        &mut self,
        which: i32,
        old_obj: O,
        geometry: &impl ClassGeometry<O>,
    ) {
        if self.def_index.ed_dirty {
            return;
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(old_obj)) else {
            return;
        };
        let Some(mut bucket) = self.def_index.ed_side_mut(which).remove(&entity) else {
            return;
        };
        bucket.retain(|&ed| {
            self.edge_def(ed).is_some_and(|d| {
                resolve_opt_entity(geometry, d.src_topo(which)) == Ok(Some(entity))
                    && d.proto_edge
                        .is_some_and(|pe| self.def_index.pe_order(pe).is_some())
            })
        });
        if !bucket.is_empty() {
            self.def_index.ed_side_mut(which).insert(entity, bucket);
        }
    }

    /// Compacts `vd_by_side` for `old_obj` after `update_edges`/`update_faces`.
    pub fn compact_vd_side_bucket(
        &mut self,
        which: i32,
        old_obj: O,
        geometry: &impl ClassGeometry<O>,
    ) {
        if self.def_index.vd_dirty {
            return;
        }
        let Ok(Some(entity)) = resolve_opt_entity(geometry, Some(old_obj)) else {
            return;
        };
        let Some(mut bucket) = self.def_index.vd_side_mut(which).remove(&entity) else {
            return;
        };
        bucket.retain(|&vd| {
            self.vertex_def(vd).is_some_and(|v| {
                resolve_opt_entity(geometry, v.src_topo(which)) == Ok(Some(entity))
                    && v.proto_vertex
                        .is_some_and(|pv| self.def_index.pv_order(pv).is_some())
            })
        });
        if !bucket.is_empty() {
            self.def_index.vd_side_mut(which).insert(entity, bucket);
        }
    }

    /// Stores a vertex definition (`new (pOwner) SmVertexDefinition(..)`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn insert_vertex_definition(&mut self, vd: VertexDefinition<O>) -> Result<VertexDefId> {
        push_store(&mut self.vertex_def_store, vd).map(VertexDefId)
    }

    /// Stores an edge definition (`new (pOwner) SmEdgeDefinition(..)`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn insert_edge_definition(&mut self, ed: EdgeDefinition<O>) -> Result<EdgeDefId> {
        push_store(&mut self.edge_def_store, ed).map(EdgeDefId)
    }

    /// Stores a copy of the edge definition `ed` (the copy constructor
    /// `SmEdgeDefinition(const SmEdgeDefinition&)`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted definition or a full store.
    pub fn copy_edge_definition(&mut self, ed: EdgeDefId) -> Result<EdgeDefId> {
        let copy = self.ed(ed)?.copy_definition();
        self.insert_edge_definition(copy)
    }

    /// Deletes the vertex definition `vd` (`delete pVD`; `~SmVertexDefinition` does
    /// nothing else).
    pub fn delete_vertex_definition(&mut self, vd: VertexDefId) {
        if !self.def_index.vd_dirty {
            let still_listed = self
                .vertex_def_store
                .get(vd.0 as usize)
                .and_then(Option::as_ref)
                .and_then(|d| d.proto_vertex)
                .is_some_and(|pv| {
                    self.def_index.pv_order(pv).is_some()
                        && self
                            .pv_store
                            .get(pv.0 as usize)
                            .and_then(Option::as_ref)
                            .is_some_and(|v| v.vertex_defs.contains(&vd))
                });
            if still_listed {
                self.def_index.vd_dirty = true;
            }
        }
        if let Some(slot) = self.vertex_def_store.get_mut(vd.0 as usize) {
            *slot = None;
        }
    }

    /// Deletes the edge definition `ed` (`delete pED`): the curves deleted.
    pub fn delete_edge_definition(&mut self, ed: EdgeDefId) -> Vec<O> {
        if !self.def_index.ed_dirty {
            let still_listed = self
                .edge_def_store
                .get(ed.0 as usize)
                .and_then(Option::as_ref)
                .and_then(|d| d.proto_edge)
                .is_some_and(|pe| {
                    self.def_index.pe_order(pe).is_some()
                        && self
                            .pe_store
                            .get(pe.0 as usize)
                            .and_then(Option::as_ref)
                            .is_some_and(|e| e.edge_defs.contains(&ed))
                });
            if still_listed {
                self.def_index.ed_dirty = true;
            }
        }
        self.edge_def_store
            .get_mut(ed.0 as usize)
            .and_then(Option::take)
            .map(EdgeDefinition::destroy)
            .unwrap_or_default()
    }

    /// Deletes the proto edge `pe` (`delete pPE`, `~SmProtoEdge`): the curves deleted.
    pub fn delete_proto_edge_object(&mut self, pe: ProtoEdgeId) -> Vec<O> {
        self.delete_proto_edge(pe)
    }

    /// Drops every reference the listed proto faces (coincident proto edges) and
    /// proto edges (overlapping proto edges) hold to `pe`, before it is deleted.
    ///
    /// SolidCraft fix tangency-labs/smlib 93efd6d (UB-239), which does this in
    /// `RemoveProtoEdge` because every library caller deletes the edge next. Upstream
    /// keeps the references, and later passes over those lists
    /// (`GlueCoincidentBrepVertices`, `Resolve`) read the edge after the free. The port
    /// calls it at those library deletes, so `remove_proto_edge` and
    /// `delete_proto_edge_object` stay upstream's on their own.
    pub fn forget_proto_edge(&mut self, pe: ProtoEdgeId) {
        for i in 0..self.pfs.len() {
            if let Some(&pf) = self.pfs.get(i) {
                if let Some(Some(face)) = self.pf_store.get_mut(pf.0 as usize) {
                    face.coinc_proto_edges_mut().retain(|&x| x != pe);
                }
            }
        }
        for i in 0..self.pes.len() {
            if let Some(&other) = self.pes.get(i) {
                if let Some(Some(edge)) = self.pe_store.get_mut(other.0 as usize) {
                    edge.overlapping_pes.retain(|&x| x != pe);
                }
            }
        }
    }

    /// Deletes the proto vertex `pv` (`delete pPV`, `~SmProtoVertex`).
    pub fn delete_proto_vertex_object(&mut self, pv: ProtoVertexId) {
        self.delete_proto_vertex(pv);
    }

    // ---- constructors of the proto objects -------------------------------------------

    /// A proto vertex without vertex definitions (`SmProtoVertex(crPos, dTol,
    /// pOwner)`), not listed yet.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn new_proto_vertex(&mut self, position: Point3, tol: f64) -> Result<ProtoVertexId> {
        push_store(
            &mut self.pv_store,
            ProtoVertex {
                position,
                tol,
                vertex_defs: Vec::new(),
                proto_edges: Vec::new(),
                absorbed_proto_edge: false,
                absorbed_points: Vec::new(),
                absorbed_unbounded: false,
            },
        )
        .map(ProtoVertexId)
    }

    /// A proto vertex with one new vertex definition of `pc1`, `pc2` at `position`
    /// (gap computed) (`SmProtoVertex(crPC1, crPC2, rPosition, dTol, pOwner)`), not
    /// listed yet.
    ///
    /// # Errors
    ///
    /// Those of [`VertexDefinition::new`].
    pub fn new_proto_vertex_with_pcs(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc1: &PointClassification<O>,
        pc2: &PointClassification<O>,
        position: Point3,
        tol: f64,
    ) -> Result<ProtoVertexId> {
        let id = ProtoVertexId(
            u32::try_from(self.pv_store.len()).map_err(|_| dangling("store is full"))?,
        );
        let vd = VertexDefinition::new(k, geometry, pc1, pc2, position, tol, -1.0, Some(id))?;
        let vd_id = self.insert_vertex_definition(vd)?;
        push_store(
            &mut self.pv_store,
            ProtoVertex {
                position,
                tol,
                vertex_defs: vec![vd_id],
                proto_edges: Vec::new(),
                absorbed_proto_edge: false,
                absorbed_points: Vec::new(),
                absorbed_unbounded: false,
            },
        )
        .map(ProtoVertexId)
    }

    /// A proto edge from `start` to `end` over `interval` with the manager's
    /// tolerance (`SmProtoEdge(pStartPV, pEndPV, crIvl, pOwner)`), not listed yet.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn new_proto_edge(
        &mut self,
        k: &Kernel,
        start: Option<ProtoVertexId>,
        end: Option<ProtoVertexId>,
        interval: Extent1d,
    ) -> Result<ProtoEdgeId> {
        let tol = self.tolerance(k);
        push_store(
            &mut self.pe_store,
            ProtoEdge {
                xsect_interval: interval,
                start_pv: start,
                end_pv: end,
                edge_defs: Vec::new(),
                tol,
                overlapping_pes: Vec::new(),
                coinc_pfs: Vec::new(),
            },
        )
        .map(ProtoEdgeId)
    }

    /// A copy of the proto edge `pe` without definitions, overlaps or proto faces
    /// (the copy constructor `SmProtoEdge(const SmProtoEdge&)`), not listed.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted proto edge or a full store.
    pub fn copy_proto_edge(&mut self, pe: ProtoEdgeId) -> Result<ProtoEdgeId> {
        let src = self.pe(Some(pe))?;
        let copy = ProtoEdge {
            xsect_interval: src.xsect_interval,
            start_pv: src.start_pv,
            end_pv: src.end_pv,
            edge_defs: Vec::new(),
            tol: src.tol,
            overlapping_pes: Vec::new(),
            coinc_pfs: Vec::new(),
        };
        push_store(&mut self.pe_store, copy).map(ProtoEdgeId)
    }

    /// A proto face of the coincident faces `face1`, `face2` bounded by `coinc_pes`
    /// (`SmProtoFace(pBrep1Face, pBrep2Face, crCoincPEs, pOwner)`), not listed.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn new_proto_face(
        &mut self,
        face1: Option<O>,
        face2: Option<O>,
        coinc_pes: &[ProtoEdgeId],
    ) -> Result<ProtoFaceId> {
        push_store(
            &mut self.pf_store,
            ProtoFace {
                brep1_face: face1,
                brep2_face: face2,
                coinc_pes: coinc_pes.to_vec(),
            },
        )
        .map(ProtoFaceId)
    }

    // ---- SmVertexDefinition members that reach the manager --------------------------

    /// The number of proto edges at the vertex definition's proto vertex
    /// (`GetNumProtoEdges`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a proto vertex.
    pub fn vertex_def_num_proto_edges(&self, vd: VertexDefId) -> Result<usize> {
        Ok(self.pv(self.vd(vd)?.proto_vertex)?.num_proto_edges())
    }

    /// Resolves the vertex definition `vd` (`Resolve`): when its two object points
    /// are farther apart than the manager's tolerance and either classification has
    /// a gap, the position moves between them, proportionally closer to the object
    /// with the smaller gap but within both objects' zone tolerances. The status
    /// output is always 0. Not upstream (WR-306): the move goes through
    /// [`VertexDefinition::set_position`], so the tolerance grows to keep every absorbed
    /// hull point covered.
    ///
    /// Not upstream (#18274): a definition on a vertex that ends
    /// a seam edge ([`vertex::seam_edge`]), or on a seam edge itself, is put onto that seam,
    /// at the seam's point under the position worked out as upstream ([`onto_seam`]). The
    /// seam edge's curve is the seam, an iso line of its face's surface, and its vertex ends
    /// that line; a definition on the seam edge makes a vertex that splits it and ends both
    /// pieces. A vertex off the seam leaves the seam edge's trims off the seam, which the
    /// face's seam test refuses (test 36, a suspicious edge near the seam) when another edge
    /// runs beside the seam there: two edges crossing within tolerance, one of them a seam,
    /// are blended halfway (`find_position_from_pcs`), which puts the crossing off the seam
    /// by half the other edge's offset across it (#18689). Along the seam the definition
    /// still moves as upstream's, sharing the gap with the other object. With both sides on
    /// seams the first's seam holds it.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a proto vertex; [`SolidError::Unported`]
    /// from the classifications (topology objects); [`SolidError::Failed`] (from
    /// `set_position`, the definition unchanged) when an absorbed hull point lies at no
    /// finite distance from the new position, and the refusal
    /// ([`ProtoTopologyManager::refuse_growth_overlap`], the definition unchanged) when the
    /// growth reaches another vertex definition
    /// ([`ProtoTopologyManager::growth_reaches_another`]).
    pub fn resolve_vertex_definition(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        vd: VertexDefId,
    ) -> Result<i32> {
        let v = self.vd(vd)?;
        let dist1 = v.pc1.gap_3d(k, geometry, None)?;
        let dist2 = v.pc2.gap_3d(k, geometry, None)?;

        // statuses ignored upstream; passed on as the fork does (bcc6f01), except for a
        // classification with no object point (#18927; see `definition_object_point`)
        let pt1 = definition_object_point(k, geometry, &v.pc1, v.position)?;
        let pt2 = definition_object_point(k, geometry, &v.pc2, v.position)?;

        let dist = pt1.distance(pt2);

        // the manager's tolerance (through the proto vertex back pointer)
        self.pv(v.proto_vertex)?;
        let tol = self.tolerance(k);

        // (#18274) the seam a definition on a seam's vertex or edge keeps to, and the B-rep
        // whose vertex is kept on it too: the other one, when it is on no seam of its own
        let (seam, kept_in) = match seam_curve(geometry, &v.pc1)? {
            Some(c) => (
                Some(c),
                seam_curve(geometry, &v.pc2)?.is_none().then_some(2),
            ),
            None => (seam_curve(geometry, &v.pc2)?, Some(1)),
        };

        if dist > tol && dist1 + dist2 > EFF_ZERO {
            // Put it proportionally closer to the topo object with the smaller gap,
            // but not out of Tolerance
            let vec = pt2 - pt1;
            let vec_length = vec.length();
            let tol1 = object_zone_tol_3d(k, geometry, v.pc1.object())?;
            let tol2 = object_zone_tol_3d(k, geometry, v.pc2.object())?;
            let frac_min = 1. - tol2 / vec_length;
            let frac_max = tol1 / vec_length;
            let mut frac_ivl = Extent1d::from_min_max(0.0, 1.0);
            let disjoint = frac_max < frac_min;
            if !disjoint {
                frac_ivl.set_min_max(frac_min, frac_max)?;
            }

            let frac = dist1 / (dist1 + dist2);
            let frac = frac_ivl.clamp_value(frac);
            let position = pt1 + frac * vec;
            // Not upstream (WR-306): through `set_position`, so a definition that absorbed
            // a self-loop grows to keep the curve's hull covered from the new position (a
            // definition with no hull is moved as upstream moves it). Not upstream
            // (#18312): a growth into another vertex definition its tolerance kept clear of
            // is refused, with the definition unchanged. The move is upstream's, so "clear
            // before" is judged at the new position, as the self-loop split judges its own.
            if let Some(v) = self.vertex_def(vd) {
                if let Some(cover) = v.covering_tolerance(k, position) {
                    if self.growth_reaches_another(
                        k,
                        position,
                        v.tolerance(k),
                        position,
                        cover,
                        v.proto_vertex,
                        &[vd],
                    )? {
                        return Err(self.refuse_growth_overlap(cover));
                    }
                }
            }
            if let Some(v) = self.vd_meta_mut(vd) {
                v.set_position(k, position)?;
            }
        }
        if let Some(curve) = seam {
            let position = onto_seam(k, curve, self.vd(vd)?.position)?;
            if let Some(v) = self.vd_meta_mut(vd) {
                v.position = position;
                v.seam_kept = kept_in.map(|which| (which, position));
            }
        }
        Ok(0)
    }

    // ---- SmEdgeDefinition members that reach the manager ----------------------------

    /// The start proto vertex of the definition's proto edge
    /// (`SmEdgeDefinition::GetStartProtoVertex`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a proto edge.
    pub fn edge_def_start_proto_vertex(&self, ed: EdgeDefId) -> Result<Option<ProtoVertexId>> {
        Ok(self.pe(self.ed(ed)?.proto_edge)?.start_pv)
    }

    /// The end proto vertex of the definition's proto edge
    /// (`SmEdgeDefinition::GetEndProtoVertex`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a proto edge.
    pub fn edge_def_end_proto_vertex(&self, ed: EdgeDefId) -> Result<Option<ProtoVertexId>> {
        Ok(self.pe(self.ed(ed)?.proto_edge)?.end_pv)
    }

    /// The 3d curve's point at the end of the definition bounded by `which_pv`
    /// (`SmEdgeDefinition::GetEndPosition(SmProtoVertex*, SmPoint3d&)`; the
    /// evaluation status is ignored upstream, passed on as the fork does, bcc6f01).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `which_pv` bounds neither end of the proto edge;
    /// [`SolidError::InvalidInput`] without a proto edge or curve.
    pub fn edge_def_end_position_at(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        ed: EdgeDefId,
        which_pv: Option<ProtoVertexId>,
    ) -> Result<Point3> {
        let d = self.ed(ed)?;
        let pe = self.pe(d.proto_edge)?;
        let t = if which_pv == pe.start_pv {
            d.xsect_interval.min()
        } else if which_pv == pe.end_pv {
            d.xsect_interval.max()
        } else {
            return Err(SolidError::topology(
                OP_END,
                TopologyFailure::ProtoVertexNotAnEnd,
            ));
        };
        curve_of(geometry, d.xsect_curve_3d)?.evaluate_point(k, t)
    }

    /// Whether the intersection interval `tgt_curve` over `tgt_domain` between
    /// `tgt_start`, `tgt_end` has the shape of the definition `ed`
    /// (`IsSameEdgeDefinition`), and whether it also comes from the same source
    /// objects (the midpoint classifications' objects).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without a proto edge or curve;
    /// [`SolidError::Unported`] from the curve comparison.
    pub fn is_same_edge_definition(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        ed: EdgeDefId,
        tgt_start: Option<ProtoVertexId>,
        tgt_end: Option<ProtoVertexId>,
        mid_pc1: &PointClassification<O>,
        mid_pc2: &PointClassification<O>,
        tgt_curve: Option<O>,
        tgt_domain: &Extent1d,
    ) -> Result<(bool, bool)> {
        let d = self.ed(ed)?;
        let pe = self.pe(d.proto_edge)?;
        let (start, end) = (pe.start_pv, pe.end_pv);

        // First, it would have to have the same two ProtoVertices.
        let forward =
            (start == tgt_start && end == tgt_end) || (end == tgt_start && start == tgt_end);
        if !forward {
            return Ok((false, false));
        }

        // Not upstream (#34987): another piece of the intersection curve this definition
        // was cut from is another edge. Upstream's rule for one curve is the same interval
        // (`are_same_curve`), but a definition holds a trimmed copy of its curve, so the
        // rule never met the curve the copy came from and the midpoint drop below decided:
        // within the capture distance, and (#18475) within ten reaches, two pieces between
        // the same two proto vertices were one edge. A plane 1e-4 under the apex of a cone
        // leaning 5 degrees cuts an ellipse 1.5e-4 across that its own start and the cone's
        // seam cut into the arcs [0, 0.2385] and [0.2385, 1]; the first arc's midpoint is
        // 5.5e-5 from the second's end, under ten reaches (1e-4), so the second arc made
        // no edge and the loop stayed open (every plane less than 1.8e-4 under the apex).
        if tgt_curve.is_some() {
            let natural = curve_of(geometry, tgt_curve)?.natural_interval();
            if d.is_another_piece_of(tgt_curve, tgt_domain, &natural) {
                return Ok((false, false));
            }
        }

        // The 3d curves have to be roughly the same (use the stored larger
        // CaptureDistance).
        let tol = self.capture_distance;
        if !are_same_curve(
            k,
            geometry,
            d.xsect_curve_3d,
            &d.xsect_interval,
            tgt_curve,
            tgt_domain,
            tol,
        )? {
            return Ok((false, false));
        }

        // when ED->SrcTopos are the same as the TgtInterval->MidPt->Objects
        let identical =
            mid_pc1.object() == Some(d.src_topo1) && mid_pc2.object() == Some(d.src_topo2);

        // Not upstream (#18475): two curves of one face pair between the same two proto
        // vertices are one edge unless they are plainly two branches. The capture distance above
        // only says where to look (docs/booleans.md, "One edge or two"): where two equal holes
        // cross with their axes 1e-5 apart, the walls meet in one loop that the second hole's
        // seam cuts into two arcs with the same two ends, one over the top of the first hole and
        // one under it, their midpoints 0.0085 apart on the first hole's far side. Taken for one
        // edge, the lower arc made no edge, the arc kept had ends of one edge each, and a piece
        // of the second hole's wall inside the first stayed in the result. A curve's midpoint
        // that lies farther than `TWO_BRANCHES_BEYOND_REACH` times the two curves' tolerances
        // (the stored definition's and the manager's, which the intersection curves are
        // approximated to) together from the incoming curve, farther than the smaller of the
        // two end proto vertices' tolerances, and outside both their balls, is another branch.
        // Nearer, two curves of one loop are one edge as before: the end chamfer of a shaft,
        // built twice, has its two circles 1.5e-5 apart along their whole lengths (a gap of
        // 1.5 reaches), and splitting them into two edges changed the volume of the solid. A
        // screw seated 3.9e-4 off its hole of the same radius has the two circles 39 reaches
        // apart under vertices of tolerance 5e-3: kept as two edges, the operands' edges were
        // related twice and the boolean failed (#24058).
        if identical && d.xsect_curve_3d != tgt_curve {
            let reach = d.tolerance(k) + self.tolerance(k);
            let gap = midpoint_drop_distance(
                k,
                geometry,
                d.xsect_curve_3d,
                &d.xsect_interval,
                tgt_curve,
                tgt_domain,
                tol,
            )?;
            // The end proto vertices are read only for a gap beyond the reach: curves that
            // coincide are one edge whatever the ends hold.
            if let Some(g) = gap.filter(|g| *g > TWO_BRANCHES_BEYOND_REACH * reach) {
                let ball = self.pv(start)?.tolerance(k).min(self.pv(end)?.tolerance(k));
                if g > ball && !self.midpoint_in_end_ball(k, geometry, d, start, end)? {
                    return Ok((false, false));
                }
            }
        }
        Ok((true, identical))
    }

    /// Not upstream (#18475): whether the midpoint of the definition `d`'s interval lies
    /// within the ball (tolerance) of one of its proto edge's end proto vertices `start`,
    /// `end`. `false` for a midpoint that cannot be evaluated.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a missing curve or a deleted proto vertex.
    fn midpoint_in_end_ball(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        d: &EdgeDefinition<O>,
        start: Option<ProtoVertexId>,
        end: Option<ProtoVertexId>,
    ) -> Result<bool> {
        let Some(mid) = eval_point_or_no(
            k,
            curve_of(geometry, d.xsect_curve_3d)?,
            d.xsect_interval.mid(),
        )?
        else {
            return Ok(false);
        };
        for pv in [start, end] {
            let v = self.pv(pv)?;
            if mid.distance(v.position()) <= v.tolerance(k) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    // ---- SmProtoVertex members that reach the manager -------------------------------

    /// Lists the vertex definition `vd` at `pv` and makes `pv` its proto vertex
    /// (`AddVertexDefinition(SmVertexDefinition*)`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn add_vertex_definition(&mut self, pv: ProtoVertexId, vd: VertexDefId) -> Result<()> {
        self.pv_attach_vertex_def(pv, vd)
    }

    /// The first vertex definition at `pv` with source objects `topo1`, `topo2`
    /// (`FindMatchingVertexDefinition`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn find_matching_vertex_definition(
        &self,
        pv: ProtoVertexId,
        topo1: Option<O>,
        topo2: Option<O>,
    ) -> Result<Option<VertexDefId>> {
        for &vd in &self.pv(Some(pv))?.vertex_defs {
            let v = self.vd(vd)?;
            if v.src_topo(1) == topo1 && v.src_topo(2) == topo2 {
                return Ok(Some(vd));
            }
        }
        Ok(None)
    }

    /// All vertex definitions at `pv` whose source topology objects are `topo1` and `topo2`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn matching_vertex_definitions(
        &self,
        pv: ProtoVertexId,
        topo1: Option<O>,
        topo2: Option<O>,
    ) -> Result<Vec<VertexDefId>> {
        let mut out = Vec::new();
        for &vd in &self.pv(Some(pv))?.vertex_defs {
            let v = self.vd(vd)?;
            if v.src_topo(1) == topo1 && v.src_topo(2) == topo2 {
                out.push(vd);
            }
        }
        Ok(out)
    }

    /// Not upstream (WR-410, tangency-labs/solidcore#1059; the SolidCraft fork's
    /// `SmProtoVertex::AddCrossing`): an intersection curve crosses an edge at `pv`
    /// (`pc1`, `pc2`, the crossing's classifications, with their parameters set, at angle
    /// `asin(crossing_sine)`; `curve`, the intersection curve and its parameter at the
    /// crossing). The vertex definition of the crossing's source objects takes its
    /// position from the certified crossing that fixes it best
    /// ([`VertexDefinition::place_by_crossing`]); placed again, it moves `pv` (the
    /// average of its definitions) with it and widens `pv`'s tolerance to its own.
    /// Nothing for an unknown angle or no matching definition.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects; those of
    /// [`VertexDefinition::place_by_crossing`].
    pub fn add_crossing(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pv: ProtoVertexId,
        pc1: &PointClassification<O>,
        pc2: &PointClassification<O>,
        crossing_sine: f64,
        curve: Option<(O, f64)>,
    ) -> Result<()> {
        // (upstream's `!(sine >= 0)`: a NaN sine is unknown)
        if crossing_sine.is_nan() || crossing_sine < 0.0 {
            return Ok(());
        }
        let topo1 = as_topology(pc1.object());
        let topo2 = as_topology(pc2.object());
        let matching = self.matching_vertex_definitions(pv, topo1, topo2)?;
        let Some(&first) = matching.first() else {
            return Ok(());
        };
        let vd = if matching.len() == 1 {
            first
        } else {
            let mut near = if let Some((c, t)) = curve {
                match geometry.curve(c) {
                    Some(crv) => Some(crv.evaluate_point(k, t)?),
                    None => None,
                }
            } else {
                None
            };
            if near.is_none() && pc1.are_parameters_set() {
                near = Some(pc1.find_obj_point_3d(k, geometry)?);
            }
            if near.is_none() && pc2.are_parameters_set() {
                near = Some(pc2.find_obj_point_3d(k, geometry)?);
            }
            let Some(target) = near else {
                return Ok(());
            };
            let mut chosen = first;
            let mut best = BIG_DOUBLE;
            for &cand in &matching {
                let dist = target.distance_squared(self.vd(cand)?.position);
                if dist < best {
                    best = dist;
                    chosen = cand;
                }
            }
            chosen
        };

        // Placed again by a crossing that fixes it more closely, it moves this
        // ProtoVertex, the average of its VertexDefinitions, with it.
        let old = self.vd(vd)?.position;
        let def = self
            .vd_meta_mut(vd)
            .ok_or(dangling("vertex definition is deleted"))?;
        let crossed = def.place_by_crossing(k, geometry, pc1, pc2, crossing_sine, curve)?;
        // (#3062) and then on its three faces' common point, where it has one
        let moved = def.place_on_three_surfaces(k, geometry)? || crossed;
        if moved {
            if !self.def_index.vd_dirty && self.def_index.pv_order(pv).is_some() {
                self.def_index.vd_pending.push(vd);
            }
            let (new, vd_tol) = {
                let v = self.vd(vd)?;
                (v.position, v.tolerance(k))
            };
            let count = self.pv(Some(pv))?.vertex_defs.len() as f64;
            let p = self.pv_mut(pv)?;
            // (#16637: through `set_position`, so a vertex that absorbed definitions keeps
            // covering them)
            p.set_position(p.position + (new - old) / count);
            p.tol = max2(p.tol, vd_tol);
            self.pv_spatial_update(pv);
        }
        Ok(())
    }

    /// The vertex definition at `pv` closest to `position`
    /// (`GetClosestVertexDefinition`; the first of equally close ones).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn closest_vertex_definition(
        &self,
        pv: ProtoVertexId,
        position: Point3,
    ) -> Result<Option<VertexDefId>> {
        let mut ret = None;
        let mut min_dist = BIG_DOUBLE;
        for &vd in &self.pv(Some(pv))?.vertex_defs {
            let dist = position.distance_squared(self.vd(vd)?.position);
            if dist < min_dist {
                ret = Some(vd);
                min_dist = dist;
            }
        }
        Ok(ret)
    }

    /// The B-rep `which` vertex at `pv` connected to the source of the edge
    /// definition `ed` and closest to its start (or end) (`GetFinalVertex`). Not upstream
    /// (#34101): among vertices that are the same point to rounding, the one whose
    /// definition is also on the edge's other source.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects or a missing curve; those of
    /// the `geometry` topology walks.
    pub fn proto_vertex_final_vertex(
        &self,
        k: &Kernel,
        geometry: &(impl ClassGeometry<O> + ProtoTopology<O>),
        pv: ProtoVertexId,
        which: i32,
        ed: EdgeDefId,
        at_start: bool,
    ) -> Result<Option<O>> {
        let vds = &self.pv(Some(pv))?.vertex_defs;
        if vds.is_empty() {
            return Ok(None);
        }

        let d = self.ed(ed)?;
        let brep_topo_ed = d.src_topo(which);
        let other_topo_ed = d.src_topo(3 - which);
        let ed_pos = d.end_position(k, geometry, at_start)?;

        // (vertex, distance to the edge's end, whether the definition's vertex on the other
        // B-rep is connected to the edge's other source)
        let mut candidates = Vec::new();
        for &vd in vds {
            let Some(vtx) = self.vd(vd)?.final_vertex(which) else {
                continue;
            };
            if are_connected(geometry, brep_topo_ed, Some(vtx))? {
                let dist = ed_pos.distance(geometry.vertex_point(vtx)?);
                let other_side = match self.vd(vd)?.final_vertex(3 - which) {
                    Some(other) => are_connected(geometry, other_topo_ed, Some(other))?,
                    None => false,
                };
                candidates.push((vtx, dist, other_side));
            }
        }

        let mut ret_val = None;
        let mut max_dist = BIG_DOUBLE;
        let mut ret_other_side = false;
        for &(vtx, dist, other_side) in &candidates {
            if dist < max_dist {
                max_dist = dist;
                ret_val = Some(vtx);
                ret_other_side = other_side;
            }
        }

        // Not upstream (#34101): two definitions at one proto vertex (two shells of one
        // B-rep touching there) can each put a vertex on this side's face at the same point,
        // so the nearest is decided by rounding alone. Among vertices the same point to
        // rounding (`GAP_REMEASURE_ULPS` units in the last place of the largest coordinate),
        // the edge's own end is the one whose definition's vertex on the other B-rep is on the
        // edge's other source; vertices farther apart are still chosen by distance.
        if let (Some(nearest), false) = (ret_val, ret_other_side) {
            let at = geometry.vertex_point(nearest)?;
            let size = at.x.abs().max(at.y.abs()).max(at.z.abs());
            let same_point = GAP_REMEASURE_ULPS * (next_up(size) - size);
            let mut best = BIG_DOUBLE;
            for &(vtx, dist, other_side) in &candidates {
                if other_side
                    && dist < best
                    && at.distance(geometry.vertex_point(vtx)?) <= same_point
                {
                    best = dist;
                    ret_val = Some(vtx);
                }
            }
        }
        Ok(ret_val)
    }

    /// Merges `other` into `pv` (`CombineProtoVertex`): the larger tolerance, all of
    /// `other`'s vertex definitions (re-owned, still listed at `other`), the position
    /// averaged over the definitions (`other` contributing its own position once per
    /// definition), and `other`'s proto edges re-pointed and listed at `pv`. Not upstream:
    /// the uncertainty regions of `other`'s points, and (#16637) `other`'s absorbed points,
    /// which are listed at `pv` too, the averaged position covering all of them
    /// ([`ProtoVertex::set_position`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn combine_proto_vertex(&mut self, pv: ProtoVertexId, other: ProtoVertexId) -> Result<()> {
        // If they're the same, do nothing.
        if other == pv {
            return Ok(());
        }
        let o = self.pv(Some(other))?.clone();
        let this = self.pv_mut(pv)?;
        this.tol = max2(this.tol, o.tol);
        this.absorbed_proto_edge = this.absorbed_proto_edge || o.absorbed_proto_edge;
        // Not upstream (#16637): the definitions `other` combined away are this one's
        // (covered where the position is written below).
        this.absorb(&o.absorbed_points, !o.absorbed_unbounded);

        // the average of all VDs, starting with what is here already
        let mut ave_pos = (this.vertex_defs.len() as f64) * this.position;
        self.pv_spatial_update(pv);

        for &vd in &o.vertex_defs {
            self.add_vertex_definition(pv, vd)?;
            ave_pos += o.position;
        }
        let this = self.pv_mut(pv)?;
        let num_vds = this.vertex_defs.len();
        this.set_position(ave_pos / num_vds as f64);
        self.pv_spatial_update(pv);

        // Replace pOtherPV with 'this' in all of pOtherPV's ProtoEdges.
        for &pe in &o.proto_edges {
            self.pe_replace_pv(pe, other, pv)?;
        }

        self.pv_mut(pv)?
            .proto_edges
            .extend_from_slice(&o.proto_edges);

        // Not upstream: `pv` now holds `other`'s points, so it keeps their uncertainty
        // regions ([`ProtoTopologyManager::find_proto_vertex_within`]).
        if !self.pv_regions.of(other).is_empty() {
            for (of, _) in &mut self.regions {
                if *of == other {
                    *of = pv;
                }
            }
            self.pv_regions.merge_into(pv, other);
        }
        for straddle in &mut self.seam_straddles {
            if straddle.pv == other {
                straddle.pv = pv;
            }
        }
        Ok(())
    }

    // ---- SmProtoEdge members that reach the manager ---------------------------------

    /// The unique group of proto edges overlapping `pe`, directly or through other
    /// members (`GetOverlappingPEGroup`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn overlapping_pe_group(&self, pe: ProtoEdgeId) -> Result<Vec<ProtoEdgeId>> {
        // start with this PE's overlapping PEs
        let mut group = self.pe(Some(pe))?.overlapping_pes.clone();
        let mut this_iter_cnt = 0usize;

        // chase Overlapping PE associations until the whole group is found
        while this_iter_cnt < group.len() {
            let last_iter_cnt = this_iter_cnt;
            this_iter_cnt = group.len();

            for ii in last_iter_cnt..this_iter_cnt {
                let member = *group.get(ii).ok_or(dangling("group index"))?;
                for &o in &self.pe(Some(member))?.overlapping_pes {
                    if !group.contains(&o) {
                        group.push(o);
                    }
                }
            }
        }
        Ok(group)
    }

    /// The position of the end of `pe` bounded by `which_pv`
    /// (`SmProtoEdge::GetEndPosition(SmProtoVertex*, SmPoint3d&)`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `which_pv` bounds neither end; those of
    /// [`ProtoTopologyManager::proto_edge_end_position`].
    pub fn proto_edge_end_position_at(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        which_pv: Option<ProtoVertexId>,
    ) -> Result<Point3> {
        let e = self.pe(Some(pe))?;
        if which_pv == e.start_pv {
            self.proto_edge_end_position(k, geometry, pe, true)
        } else if which_pv == e.end_pv {
            self.proto_edge_end_position(k, geometry, pe, false)
        } else {
            Err(SolidError::topology(
                OP_END,
                TopologyFailure::ProtoVertexNotAnEnd,
            ))
        }
    }

    /// The start (or end) position of `pe` (`SmProtoEdge::GetEndPosition(SmBoolean,
    /// SmPoint3d&)`): the average of its definitions' end points, or its proto
    /// vertex's position without definitions.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a missing proto vertex, definition or curve.
    pub fn proto_edge_end_position(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        at_start: bool,
    ) -> Result<Point3> {
        let e = self.pe(Some(pe))?;
        if e.edge_defs.is_empty() {
            let pv = if at_start { e.start_pv } else { e.end_pv };
            return Ok(self.pv(pv)?.position);
        }

        // average position of all EdgeDefs
        let mut ave_pt = Vec3::new(0.0, 0.0, 0.0);
        for &ed in &e.edge_defs {
            ave_pt += self.ed(ed)?.end_position(k, geometry, at_start)?;
        }
        Ok(ave_pt / e.edge_defs.len() as f64)
    }

    /// The average point and/or tangent of the definitions of `pe` at `param`
    /// (`SmProtoEdge::Evaluate`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` without definitions; those of
    /// [`EdgeDefinition::evaluate`].
    pub fn proto_edge_evaluate(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        param: f64,
        want_pos: bool,
        want_tan: bool,
    ) -> Result<(Option<Point3>, Option<Vec3>)> {
        let e = self.pe(Some(pe))?;
        let num_eds = e.edge_defs.len();
        if num_eds == 0 {
            return Err(SolidError::topology(
                OP_EVALUATE,
                TopologyFailure::ProtoEdgeWithoutDefinitions,
            ));
        }

        let mut sum_pts = Vec3::new(0.0, 0.0, 0.0);
        let mut sum_tans = Vec3::new(0.0, 0.0, 0.0);
        for &ed in &e.edge_defs {
            let (p, t) = self
                .ed(ed)?
                .evaluate(k, geometry, param, want_pos, want_tan)?;
            if let Some(p) = p {
                sum_pts += p;
            }
            if let Some(t) = t {
                sum_tans += t;
            }
        }

        Ok((
            want_pos.then(|| sum_pts / num_eds as f64),
            want_tan.then(|| sum_tans / num_eds as f64),
        ))
    }

    /// [`ProtoTopologyManager::proto_edge_evaluate`] at the middle of the interval
    /// (`SmProtoEdge::EvaluateMid`).
    ///
    /// # Errors
    ///
    /// Those of [`ProtoTopologyManager::proto_edge_evaluate`].
    pub fn proto_edge_evaluate_mid(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        want_pos: bool,
        want_tan: bool,
    ) -> Result<(Option<Point3>, Option<Vec3>)> {
        let param = self.pe(Some(pe))?.xsect_interval.mid();
        self.proto_edge_evaluate(k, geometry, pe, param, want_pos, want_tan)
    }

    /// Whether the intersection interval has the shape of a definition of `pe`
    /// (`IsSameProtoEdge`); the second value (always `false` when the first is not
    /// `true` with an identical definition) tells whether that definition also comes
    /// from the same source objects.
    ///
    /// # Errors
    ///
    /// Those of [`ProtoTopologyManager::is_same_edge_definition`].
    pub fn is_same_proto_edge(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        tgt_start: Option<ProtoVertexId>,
        tgt_end: Option<ProtoVertexId>,
        mid_pc1: &PointClassification<O>,
        mid_pc2: &PointClassification<O>,
        tgt_curve: Option<O>,
        tgt_domain: &Extent1d,
    ) -> Result<(bool, bool)> {
        let e = self.pe(Some(pe))?;
        let mut found_same_shape_only = false;

        // does this PE run between the Tgt PVs
        let forward = (tgt_start == e.start_pv && tgt_end == e.end_pv)
            || (tgt_start == e.end_pv && tgt_end == e.start_pv);
        if !forward {
            return Ok((false, false));
        }

        for &ed in &e.edge_defs {
            let (same, identical) = self.is_same_edge_definition(
                k, geometry, ed, tgt_start, tgt_end, mid_pc1, mid_pc2, tgt_curve, tgt_domain,
            )?;
            if same {
                if identical {
                    return Ok((true, true));
                }
                found_same_shape_only = true;
            }
        }
        Ok((found_same_shape_only, false))
    }

    /// Relates `pe` and the coincident proto face `pf` both ways, each without
    /// duplicates (`SmProtoEdge::RelateCoincidentPF`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects.
    pub fn relate_coincident_pf(&mut self, pe: ProtoEdgeId, pf: ProtoFaceId) -> Result<()> {
        let e = self.pe_mut(pe)?;
        if !e.coinc_pfs.contains(&pf) {
            e.coinc_pfs.push(pf);
        }
        let f = self
            .proto_face_mut(pf)
            .ok_or(dangling("proto face is deleted"))?;
        if !f.coinc_pes.contains(&pe) {
            f.coinc_pes.push(pe);
        }
        Ok(())
    }

    // ---- SmProtoTopologyManager -----------------------------------------------------

    /// The vertex definitions of all listed proto vertices, in list order
    /// (`GetAllVertexDefinitions`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex.
    pub fn all_vertex_definitions(&self) -> Result<Vec<VertexDefId>> {
        let mut out = Vec::new();
        for &pv in &self.pvs {
            out.extend_from_slice(&self.pv(Some(pv))?.vertex_defs);
        }
        Ok(out)
    }

    /// The edge definitions of all listed proto edges, in list order
    /// (`GetAllEdgeDefinitions`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto edge.
    pub fn all_edge_definitions(&self) -> Result<Vec<EdgeDefId>> {
        let mut out = Vec::new();
        for &pe in &self.pes {
            out.extend_from_slice(&self.pe(Some(pe))?.edge_defs);
        }
        Ok(out)
    }

    /// The closest listed proto vertex containing `position`, and its distance
    /// ([`BIG_DOUBLE`] for none) (`FindProtoVertex`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex.
    pub fn find_proto_vertex(&self, position: Point3) -> Result<(Option<ProtoVertexId>, f64)> {
        // Init outputs.
        let mut ret_val = None;
        let mut min_dist = BIG_DOUBLE;

        // for every ProtoVertex - find the closest one to rPosition that's within
        // max(m_dTol, GetCaptureDistance())
        let cands = self.pv_spatial.query_candidates(position);
        let ids: &[ProtoVertexId] = cands.as_deref().unwrap_or(&self.pvs);
        for &id in ids {
            let pv = self.pv(Some(id))?;
            if face_p2::proto_vertex_contains_point(self, pv, position) {
                let this_dist = face_p2::proto_vertex_distance_to(pv, position);
                if this_dist < min_dist {
                    ret_val = Some(id);
                    min_dist = this_dist;
                }
            }
        }
        Ok((ret_val, min_dist))
    }

    /// Not upstream: the closest listed proto vertex containing `position` (as
    /// [`ProtoTopologyManager::find_proto_vertex`]) that is not provably farther from it than
    /// their combined tolerance: the proto vertex's tolerance plus `tolerance`, the point's
    /// (zone tolerance), unless a [`DeclaredContact`] holds both. The capture distance only
    /// says where to look; two points farther apart than their tolerances reach are two
    /// points (docs/booleans.md, "One point or two"), and a rule that proves them one
    /// contact point declares it ([`ProtoTopologyManager::set_declared_contacts`]). The
    /// distance is taken as at least its rounded value shrunk by `γ_4` (three differences,
    /// three squares, a sum and a root), so only pairs proved apart are refused; a NaN
    /// distance is apart.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex.
    pub fn find_proto_vertex_within(
        &self,
        k: &Kernel,
        position: Point3,
        tolerance: f64,
        region: Option<&DeclaredContact>,
    ) -> Result<Option<ProtoVertexId>> {
        self.find_proto_vertex_within_if(k, position, tolerance, region, |_| Ok(true))
    }

    /// The closest reachable proto vertex satisfying an additional incidence predicate.
    pub fn find_proto_vertex_within_if(
        &self,
        k: &Kernel,
        position: Point3,
        tolerance: f64,
        region: Option<&DeclaredContact>,
        compatible: impl Fn(ProtoVertexId) -> Result<bool>,
    ) -> Result<Option<ProtoVertexId>> {
        let point = DeclaredContact::of_point(position, tolerance);
        let region = region.unwrap_or(&point);
        let mut ret_val = None;
        let mut min_dist = BIG_DOUBLE;
        let cands = self.pv_spatial.query_candidates(position);
        let ids: &[ProtoVertexId] = cands.as_deref().unwrap_or(&self.pvs);
        for &id in ids {
            let pv = self.pv(Some(id))?;
            if !face_p2::proto_vertex_contains_point(self, pv, position) {
                continue;
            }
            let this_dist = face_p2::proto_vertex_distance_to(pv, position);
            let size = largest_coordinate(pv.position).max(largest_coordinate(position));
            let apart = !within_coincidence_tol(
                k,
                this_dist * (1.0 - gamma(4)),
                pv.tolerance(k),
                tolerance,
                size,
            );
            // (the proto vertex's own ball, and the regions of the points it holds)
            let own = DeclaredContact::of_point(pv.position, pv.tolerance(k));
            let one_region = || {
                region.overlaps(k, &own)
                    || self
                        .pv_regions
                        .of(id)
                        .iter()
                        .any(|(_, r)| region.overlaps(k, r))
            };
            if apart
                && !one_region()
                && !self
                    .declared_contacts
                    .iter()
                    .any(|c| c.holds(position) && c.holds(pv.position))
            {
                continue;
            }
            if this_dist < min_dist && compatible(id)? {
                ret_val = Some(id);
                min_dist = this_dist;
            }
        }
        Ok(ret_val)
    }

    /// Not upstream: combines every two listed proto vertices that one point does not
    /// tell apart (docs/booleans.md, "One point or two"). A point is taken in by the
    /// closest proto vertex its region is not proved apart from
    /// ([`ProtoTopologyManager::find_proto_vertex_within`]); a proto vertex made after it,
    /// or a second one its region also reaches, stays another proto vertex although the
    /// point may lie at either, so the two are not proved two places. After the face pairs'
    /// proto vertices are made, each noted region is compared with every other listed proto
    /// vertex within the capture distance of the region's point, as that lookup does (the
    /// proto vertex's own ball and the regions of the points it holds), and the two are
    /// combined (as `SplitIntersectingProtoEdges` combines and deletes), until no region
    /// reaches a second proto vertex. A proto edge between the two becomes a self-loop,
    /// which [`ProtoTopologyManager::resolve_proto_edge`] drops within its ends' reach or
    /// refuses.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted listed proto vertex; those of
    /// [`ProtoTopologyManager::combine_proto_vertex`] and the removal (passed on, as the
    /// combine of `SplitIntersectingProtoEdges`).
    pub fn combine_proto_vertices_not_proved_apart(&mut self, k: &Kernel) -> Result<()> {
        self.combine_proto_vertices_if(k, |_, _, _| Ok(true))
    }

    pub fn combine_proto_vertices_if(
        &mut self,
        k: &Kernel,
        compatible: impl Fn(&Self, ProtoVertexId, ProtoVertexId) -> Result<bool>,
    ) -> Result<()> {
        self.ensure_pv_spatial_synced();
        // sweeps over the regions until one combines nothing (each combine removes a
        // listed proto vertex, so there are at most as many as proto vertices)
        let mut combined = true;
        while combined {
            combined = false;
            let mut i = 0;
            while let Some(&(of, region)) = self.regions.get(i) {
                let other = if self.is_listed_pv(of) {
                    self.proto_vertex_not_apart_from(k, of, &region, |id| compatible(self, of, id))?
                } else {
                    None
                };
                let Some(gone) = other else {
                    i += 1;
                    continue;
                };
                // (the same region is compared again: its proto vertex now holds more)
                self.combine_proto_vertex(of, gone)?;
                self.pv_mut(gone)?.clear_vertex_definitions();
                self.remove_proto_vertex(gone)?;
                self.delete_proto_vertex_object(gone);
                // (a region whose proto vertex is gone without a combine reaches nothing)
                if !self.pv_regions.of(gone).is_empty() {
                    self.regions.retain(|(at, _)| *at != gone);
                    self.pv_regions.clear_pv(gone);
                }
                combined = true;
            }
        }
        Ok(())
    }

    /// Not upstream: the unconditional `Test #82` vertex tolerance limit on a result of
    /// these two operand B-reps (`LARGE_SMALL_SIZE_RATIO * min(tol1, tol2)`).
    #[must_use]
    pub fn wide_vertex_limit(&self) -> f64 {
        crate::geom::tol::LARGE_SMALL_SIZE_RATIO * self.min_brep_tol
    }

    /// Not upstream: `Test #82`'s ratio limit at the coarser operand's tolerance
    /// (`LARGE_SMALL_SIZE_RATIO * max(tol1, tol2)`), used when deciding whether a second
    /// crossing on the same source topology can still reuse an existing vertex definition.
    #[must_use]
    pub fn result_wide_vertex_limit(&self) -> f64 {
        crate::geom::tol::LARGE_SMALL_SIZE_RATIO * self.max_brep_tol
    }

    /// Not upstream: whether `pv` has any self-loop proto edge (`start == end == pv`),
    /// whose distinct endpoint vertex definitions `resolve_proto_edge` (`WR-579`) needs
    /// preserved so it can split the self-loop at captured definitions.
    pub(crate) fn proto_vertex_has_self_loop(&self, pv: ProtoVertexId) -> bool {
        self.proto_vertex(pv).is_some_and(|p| {
            p.proto_edges().iter().any(|&pe| {
                self.proto_edge(pe).is_some_and(|e| {
                    e.start_proto_vertex() == Some(pv) && e.end_proto_vertex() == Some(pv)
                })
            })
        })
    }

    /// Not upstream: whether two points on the same proto vertex `pv` are connected by
    /// `pv`'s noted uncertainty regions (`self.regions`) or held by one [`DeclaredContact`]
    /// (`self.declared_contacts`), so [`ProtoTopologyManager::find_proto_vertex_within`] /
    /// [`ProtoTopologyManager::combine_proto_vertices_not_proved_apart`] did not prove them
    /// apart even though their point distance exceeds `VD_TOL_FACTOR * (t1 + t2)`.
    ///
    /// # Errors
    /// The kernel's cancellation.
    pub fn points_not_proved_apart_at(
        &self,
        k: &Kernel,
        pv: ProtoVertexId,
        p1: Point3,
        t1: f64,
        p2: Point3,
        t2: f64,
    ) -> Result<bool> {
        for contact in &self.declared_contacts {
            k.check_cancelled(OP)?;
            if contact.holds(p1) && contact.holds(p2) {
                return Ok(true);
            }
        }
        let pv_regs = self.pv_regions.of(pv);
        if pv_regs.is_empty() {
            if !self.regions.is_empty() {
                k.check_cancelled(OP)?;
            }
            return Ok(false);
        }
        for _ in pv_regs {
            k.check_cancelled(OP)?;
        }
        let b1 = DeclaredContact::of_point(p1, t1);
        let b2 = DeclaredContact::of_point(p2, t2);
        let mut visited = vec![false; pv_regs.len()];
        let mut stack = Vec::new();
        for (i, (_, r)) in pv_regs.iter().enumerate() {
            k.check_cancelled(OP)?;
            if r.overlaps(k, &b1) {
                if r.overlaps(k, &b2) {
                    return Ok(true);
                }
                if let Some(slot) = visited.get_mut(i) {
                    *slot = true;
                }
                stack.push(*r);
            }
        }
        while let Some(cur) = stack.pop() {
            for (i, (_, r)) in pv_regs.iter().enumerate() {
                k.check_cancelled(OP)?;
                if visited.get(i).copied().unwrap_or(true) {
                    continue;
                }
                if cur.overlaps(k, r) {
                    if r.overlaps(k, &b2) {
                        return Ok(true);
                    }
                    if let Some(slot) = visited.get_mut(i) {
                        *slot = true;
                    }
                    stack.push(*r);
                }
            }
        }
        Ok(false)
    }

    /// Not upstream: a listed proto vertex other than `of` that `region` is not proved
    /// apart from, looked for as [`ProtoTopologyManager::find_proto_vertex_within`] does
    /// (within the capture distance of the region's point; its own ball, or a region of a
    /// point it holds).
    fn proto_vertex_not_apart_from(
        &self,
        k: &Kernel,
        of: ProtoVertexId,
        region: &DeclaredContact,
        compatible: impl Fn(ProtoVertexId) -> Result<bool>,
    ) -> Result<Option<ProtoVertexId>> {
        let centre = region.a + (region.b - region.a) * 0.5;
        let cands = self.pv_spatial.query_candidates(centre);
        let ids: &[ProtoVertexId] = cands.as_deref().unwrap_or(&self.pvs);
        for &id in ids {
            if id == of {
                continue;
            }
            let pv = self.pv(Some(id))?;
            if !face_p2::proto_vertex_contains_point(self, pv, centre) {
                continue;
            }
            let own = DeclaredContact::of_point(pv.position, pv.tolerance(k));
            if region.overlaps(k, &own)
                || self
                    .pv_regions
                    .of(id)
                    .iter()
                    .any(|(_, r)| region.overlaps(k, r))
            {
                if !compatible(id)? {
                    continue;
                }
                return Ok(Some(id));
            }
        }
        Ok(None)
    }

    /// The first edge definition (of the listed proto edges) whose B-rep `which`
    /// source or final edge is `target_edge` (`FindEdgeDefinitionFromEdge`).
    ///
    /// # Errors
    ///
    /// Those of [`ProtoTopologyManager::all_edge_definitions`].
    pub fn find_edge_definition_from_edge(
        &self,
        target_edge: Option<O>,
        which: i32,
    ) -> Result<Option<EdgeDefId>> {
        for ed in self.all_edge_definitions()? {
            let d = self.ed(ed)?;
            if d.src_topo(which) == target_edge {
                return Ok(Some(ed));
            }
            if d.final_edge(which) == target_edge {
                return Ok(Some(ed));
            }
        }
        Ok(None)
    }

    /// Unlists the vertex definition `vd` from its proto vertex (not deleted), and
    /// with `remove_owner_if_empty` unlists and deletes that proto vertex when it has
    /// no definitions left (`RemoveVertexDefinition`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects or no proto vertex; the
    /// removals' `SM_ERR` (passed on as the fork does, bcc6f01).
    pub fn remove_vertex_definition(
        &mut self,
        vd: VertexDefId,
        remove_owner_if_empty: bool,
    ) -> Result<()> {
        let owner = self
            .vd(vd)?
            .proto_vertex
            .ok_or(dangling("vertex definition has no proto vertex"))?;

        // status ignored upstream; passed on as the fork does (bcc6f01)
        self.pv_mut(owner)?.remove_vertex_definition(vd)?;

        if remove_owner_if_empty && self.pv(Some(owner))?.vertex_defs.is_empty() {
            self.remove_proto_vertex(owner)?;
            self.delete_proto_vertex(owner);
        }
        Ok(())
    }

    /// Unlists the first entry `pv` (`RemoveProtoVertex`; nothing is deleted).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `pv` is not listed.
    pub fn remove_proto_vertex(&mut self, pv: ProtoVertexId) -> Result<()> {
        match self.pvs.iter().position(|&x| x == pv) {
            Some(i) => {
                self.pvs.remove(i);
                if !self.def_index.vd_dirty {
                    self.def_index.clear_pv_order(pv);
                }
                if self.pv_spatial.active && !self.pv_spatial.dirty {
                    self.pv_spatial.remove(pv);
                }
                Ok(())
            }
            None => Err(SolidError::topology(OP, TopologyFailure::NotOnOwnerList)),
        }
    }

    /// Unlists the first entry `pe` and unlists it at its end proto vertices
    /// (`RemoveProtoEdge`; nothing is deleted).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `pe` is not listed; [`SolidError::InvalidInput`] for deleted
    /// objects; the end proto vertices' `SM_ERR` when `pe` is not listed there (passed
    /// on as the fork does, bcc6f01).
    pub fn remove_proto_edge(&mut self, pe: ProtoEdgeId) -> Result<()> {
        match self.pes.iter().position(|&x| x == pe) {
            Some(i) => {
                self.pes.remove(i);
                if !self.def_index.ed_dirty {
                    self.def_index.clear_pe_order(pe);
                }
            }
            None => return Err(SolidError::topology(OP, TopologyFailure::NotOnOwnerList)),
        }

        // remove End PV->PE back pointers (statuses ignored upstream; passed on as the
        // fork does, bcc6f01)
        let e = self.pe(Some(pe))?;
        let (start, end) = (e.start_pv, e.end_pv);
        if let Some(s) = start {
            self.pv_mut(s)?.remove_proto_edge(pe)?;
        }
        if let Some(e) = end {
            self.pv_mut(e)?.remove_proto_edge(pe)?;
        }
        Ok(())
    }

    /// Adds `survivor` to the coincident proto edges of every listed proto face that
    /// has `removed` there and not `survivor` yet: the faces bounded by a proto edge
    /// combined away are bounded by the one it was combined into (SolidCraft change,
    /// tangency-labs/smlib 93efd6d, in `SplitIntersectingProtoEdges`).
    pub fn hand_over_coincident_proto_edge(&mut self, survivor: ProtoEdgeId, removed: ProtoEdgeId) {
        for i in 0..self.pfs.len() {
            if let Some(&pf) = self.pfs.get(i) {
                if let Some(Some(face)) = self.pf_store.get_mut(pf.0 as usize) {
                    let list = face.coinc_proto_edges_mut();
                    if list.contains(&removed) && !list.contains(&survivor) {
                        list.push(survivor);
                    }
                }
            }
        }
    }

    /// The proto edges with a definition from the same source objects as the
    /// interval pair's midpoints that overlaps `interval1` over a segment
    /// (`CheckOverlappingProtoEdges`; upstream appends them to `rOverlappingPEs`).
    /// Only intervals on a B-rep edge are checked. `classification1` is the
    /// classification `interval1` belongs to.
    ///
    /// # Errors
    ///
    /// Those of [`are_overlapping`]; [`SolidError::InvalidInput`] for deleted
    /// objects.
    pub fn check_overlapping_proto_edges(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        classification1: &CurveClassification<O>,
        interval1: &CurveInterval<O>,
        interval2: &CurveInterval<O>,
    ) -> Result<Vec<Option<ProtoEdgeId>>> {
        let mut out = Vec::new();
        let mid1 = &interval1.mid;
        let mid2 = &interval2.mid;
        if mid1.edge_object().is_none() && mid2.edge_object().is_none() {
            return Ok(out);
        }

        let obj1 = as_topology(mid1.object());
        let obj2 = as_topology(mid2.object());
        if !self.def_index.ed_dirty {
            if let (Ok(k1), Ok(k2)) = (
                resolve_opt_entity(geometry, obj1),
                resolve_opt_entity(geometry, obj2),
            ) {
                let bucket = self.def_index.ed_by_pair.get(&(k1, k2));
                if bucket.is_none()
                    && self.def_index.ed_unresolvable.is_empty()
                    && self.def_index.ed_pending.is_empty()
                {
                    return Ok(out);
                }
                let mut by_pe: BTreeMap<u64, (ProtoEdgeId, Option<Vec<EdgeDefId>>)> =
                    BTreeMap::new();
                let mut push_if_match = |ed: EdgeDefId| {
                    let Some(d) = self.edge_def(ed) else {
                        return;
                    };
                    if d.src_topo(1) != obj1 || d.src_topo(2) != obj2 {
                        return;
                    }
                    let Some(pe) = d.proto_edge else {
                        return;
                    };
                    let Some(pe_ord) = self.def_index.pe_order(pe) else {
                        return;
                    };
                    if let (_, Some(list)) = by_pe
                        .entry(pe_ord)
                        .or_insert_with(|| (pe, Some(Vec::new())))
                    {
                        list.push(ed);
                    }
                };
                if let Some(eds) = bucket {
                    for &ed in eds {
                        push_if_match(ed);
                    }
                }
                for &ed in &self.def_index.ed_unresolvable {
                    push_if_match(ed);
                }
                for &ed in &self.def_index.ed_pending {
                    push_if_match(ed);
                }
                for ed in self.order_grouped_edge_defs(by_pe) {
                    let d = self.ed(ed)?;
                    if are_overlapping(k, geometry, classification1, interval1, d)? {
                        out.push(d.proto_edge);
                    }
                }
                return Ok(out);
            }
        }
        for ed in self.all_edge_definitions()? {
            let d = self.ed(ed)?;
            if d.src_topo(1) != obj1 || d.src_topo(2) != obj2 {
                continue;
            }
            if are_overlapping(k, geometry, classification1, interval1, d)? {
                out.push(d.proto_edge);
            }
        }
        Ok(out)
    }

    /// Makes and lists a proto face (`CreateProtoFace`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn create_proto_face(
        &mut self,
        face1: Option<O>,
        face2: Option<O>,
        coinc_pes: &[ProtoEdgeId],
    ) -> Result<ProtoFaceId> {
        let pf = self.new_proto_face(face1, face2, coinc_pes)?;
        self.add_proto_face(pf);
        Ok(pf)
    }

    /// Whether two definitions of one proto edge can be combined, and which to
    /// delete (`CanCombineEdgeDefinitions`; 0 neither, 1 the first, 2 the second):
    /// the second when both come from the same source objects; otherwise, for
    /// connected source pairs with the same curve, the one on higher-dimensional
    /// topology.
    ///
    /// # Errors
    ///
    /// Those of the `geometry` topology walks and of [`find_ed_on_degen_face`] but its statuses
    /// (those too, passed on as the fork does, bcc6f01).
    pub fn can_combine_edge_definitions(
        &self,
        k: &Kernel,
        geometry: &(impl ClassGeometry<O> + ProtoTopology<O>),
        ed1: EdgeDefId,
        ed2: EdgeDefId,
    ) -> Result<u64> {
        self.can_combine_edge_definitions_within(k, geometry, ed1, ed2, ED_TOL_FACTOR)
    }

    /// [`ProtoTopologyManager::can_combine_edge_definitions`] with the distance allowed
    /// between the two curves `factor` times the definitions' summed tolerances
    /// (upstream's [`ED_TOL_FACTOR`], or 1 for exactly placed definitions; see
    /// `proto_topology::p2`).
    ///
    /// # Errors
    ///
    /// Those of [`ProtoTopologyManager::can_combine_edge_definitions`].
    pub fn can_combine_edge_definitions_within(
        &self,
        k: &Kernel,
        geometry: &(impl ClassGeometry<O> + ProtoTopology<O>),
        ed1: EdgeDefId,
        ed2: EdgeDefId,
        factor: f64,
    ) -> Result<u64> {
        let d1 = self.ed(ed1)?;
        let d2 = self.ed(ed2)?;
        let (t11, t12, t21, t22) = (d1.src_topo1, d1.src_topo2, d2.src_topo1, d2.src_topo2);

        // If they're sitting on the same topology in both Breps, combine.
        if t11 == t21 && t12 == t22 {
            return Ok(2);
        }

        // If either pair is not connected in their Brep, can't combine.
        if !are_connected(geometry, Some(t11), Some(t21))?
            || !are_connected(geometry, Some(t12), Some(t22))?
        {
            return Ok(0);
        }

        // Check distance: if they're too far apart, we can't combine them. (Upstream
        // compares the second curve over the first definition's interval.)
        let domain1 = d1.xsect_interval;
        let tol = (d1.tolerance(k) + d2.tolerance(k)) * factor;
        let same = if factor == EXACT_TOL_FACTOR {
            // Not upstream (#15718): at the exact radius both definitions are lines
            // (`edge_combine_factor`), and the decision is a certificate over both whole
            // pieces, not upstream's one midpoint.
            exact_lines_coincide(k, geometry, d1, d2, tol)?
        } else {
            are_same_curve(
                k,
                geometry,
                d1.xsect_curve_3d,
                &domain1,
                d2.xsect_curve_3d,
                &domain1,
                tol,
            )?
        };
        if !same {
            return Ok(0);
        }

        // Check dimensionality - [vertex:0, edge:1, face:2]
        let dim11 = topo_dimension(t11);
        let dim12 = topo_dimension(t12);
        let dim21 = topo_dimension(t21);
        let dim22 = topo_dimension(t22);

        let mut can_delete = 0;
        if dim11 < dim21 && dim12 <= dim22 {
            can_delete = 2;
        }
        if dim21 < dim11 && dim22 <= dim12 {
            can_delete = 1;
        }
        if dim12 < dim22 && dim11 <= dim21 {
            can_delete = 2;
        }
        if dim22 < dim12 && dim21 <= dim11 {
            can_delete = 1;
        }

        // check for coincident edges (e.g. unstitched edges or degenerate faces)
        let is_edge = |t: O| t.class_kind() == ClassObjectKind::Edge;
        if is_edge(t11) && is_edge(t12) && is_edge(t21) && is_edge(t22) {
            if t11 != t21 && t12 == t22 {
                let n = find_ed_on_degen_face(geometry, t11, t21)?;
                if n != 0 {
                    return Ok(n);
                }
            } else if t11 == t21 && t12 != t22 {
                let n = find_ed_on_degen_face(geometry, t12, t22)?;
                if n != 0 {
                    return Ok(n);
                }
            }
        }
        Ok(can_delete)
    }

    /// Removes the proto vertex `pv` when it has no proto edges and lies on the curve
    /// of `pe` (the first definition's curve over the proto edge's interval, within
    /// twice the proto edge's tolerance) (`RemoveCoincidentNoEdgeProtoVertex`; the
    /// proto vertex is unlisted, not deleted). When the point solve fails or finds
    /// nothing the answer is `false`, nothing removed (WR-73: upstream returns
    /// `SM_SUCCESS` from its `SmBoolean` function there, which reads as `true`). A proto
    /// vertex that has proto edges is `false` without its point solve (not upstream: no
    /// outcome of the solve gives another answer).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects or a missing curve;
    /// [`SolidError::Unported`] and [`SolidError::Cancelled`] from the point solve, where it
    /// runs (it runs for every proto vertex under an already-fired cancel token).
    pub fn remove_coincident_no_edge_proto_vertex(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pe: ProtoEdgeId,
        pv: ProtoVertexId,
    ) -> Result<bool> {
        let e = self.pe(Some(pe))?;

        // no work - ProtoEdge is already terminated by ProtoVertex.
        if e.start_pv == Some(pv) || e.end_pv == Some(pv) {
            return Ok(false);
        }

        // no work - ProtoEdge does not have any EdgeDefinitions
        let Some(&first_ed) = e.edge_defs.first() else {
            return Ok(false);
        };

        let p = self.pv(Some(pv))?;
        let vertex_pos = p.position;
        let edge_zone_tol = e.tolerance(k);
        let xsect_tol = xsect_tol3d(k, edge_zone_tol + edge_zone_tol);

        let crv_handle = self.ed(first_ed)?.xsect_curve_3d;
        let crv = curve_of(geometry, crv_handle)?;
        let crv_ivl = e.xsect_interval;

        // (not upstream) a proto vertex with proto edges is never removed, and a miss is
        // FALSE as well (WR-73): the answer is FALSE whatever the point solve finds, so it
        // is not run. A boolean of N tools in one call ran 4 N^2 - 2 N of these solves for
        // nothing.
        //
        // Under an already-fired cancel token the solve runs as it did (it is where this
        // test notices the cancel, when it builds a curve's cache; a line's or a circle's
        // solve does not), so from the same caches the call returns what it returned. A
        // skipped solve leaves its curve's cache cold, which a later cancelled call can
        // show as another label or outcome; the boolean asks the token again after this
        // step.
        if !p.proto_edges.is_empty() && k.check_cancelled(OP_REMOVE_COINCIDENT).is_ok() {
            return Ok(false);
        }

        // XSect ProtoEdgeCurve/ProtoVertexPosition
        let opts = GlobalPointSolveOptions {
            handle: Some(CurveHandle(crv.natural_interval())),
            ..GlobalPointSolveOptions::default()
        };
        k.work_counters.add_proto_vertex_point_solve();
        let sols = ignored(crv.global_point_solve(
            k,
            &crv_ivl,
            SolverOperation::Intersect,
            vertex_pos,
            xsect_tol,
            SolutionRequested::All,
            &opts,
        ))?;
        // upstream returns SM_SUCCESS here, which reads as TRUE (the proto vertex is
        // not removed): WR-73; the port answers FALSE
        // (tangency-labs/solidcore#848)
        let Some(sols) = sols else {
            return Ok(false);
        };
        if sols.is_empty() {
            return Ok(false);
        }

        // When the ProtoVertex is Edgeless and XSects a ProtoEdge - remove it
        if p.proto_edges.is_empty() {
            let removed = self.remove_proto_vertex(pv);
            // fork bcc6f01: a vertex it could not remove was not removed
            if removed.is_err() {
                return Ok(false);
            }
            return Ok(true);
        }
        Ok(false)
    }

    /// The proto vertex to combine at a proto edge split (`sm_WhichPVToCombine`):
    /// `split_pv` when the edge was split, else the end proto vertex containing the
    /// edge's point at `split_param`, if any.
    ///
    /// # Errors
    ///
    /// Without `split_pv`: [`SolidError::InvalidInput`] for a deleted proto edge or a
    /// proto edge without start or end proto vertex (upstream dereferences them), and
    /// those of [`ProtoTopologyManager::proto_edge_evaluate`] upstream does not ignore
    /// ([`SolidError::Unported`], [`SolidError::InvalidInput`]).
    pub fn which_pv_to_combine(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        orig_pe: ProtoEdgeId,
        split_param: f64,
        split_pv: Option<ProtoVertexId>,
    ) -> Result<Option<ProtoVertexId>> {
        if split_pv.is_some() {
            return Ok(split_pv);
        }

        // locals
        let e = self.pe(Some(orig_pe))?;
        let start_pv = e.start_pv;
        let end_pv = e.end_pv;

        // Eval PE at SplitParam (status ignored: the point stays `SmPoint3d()`)
        let split_pt =
            match self.proto_edge_evaluate(k, geometry, orig_pe, split_param, true, false) {
                Ok((Some(p), _)) => p,
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
                    | SolidError::InvalidInput { .. }
                    | SolidError::PortInvariant { .. }),
                ) => return Err(e),
                // fork bcc6f01: no value, no evidence
                Err(_) => return Ok(None),
                Ok((None, _)) => Vec3::UNDEF,
            };

        // return matching End PV or NULL for none
        if face_p2::proto_vertex_contains_point(self, self.pv(start_pv)?, split_pt) {
            Ok(start_pv)
        } else if face_p2::proto_vertex_contains_point(self, self.pv(end_pv)?, split_pt) {
            Ok(end_pv)
        } else {
            Ok(None)
        }
    }
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::native_affine::{exact_four_products_zero, of_line};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{eff_zero_ang_rad, scaled_zero, xsect_tol_3d_from_zones, ScaledZero};
use crate::intersect::curve_class::p3::{curve_is_degenerate, straight_run_on_line};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

use super::p1::{
    get_curve_curve_angle, missing_defect, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
    TouchData, PC_NO_OBJECT,
};

const OP_INDEX: &str = "intersect::curve_class::p7::point_class_by_index";
const OP_COLLAPSE: &str = "intersect::curve_class::p7::collapse_interval";
const OP_COIN: &str = "intersect::curve_class::p7::are_coincident_maybe";
pub const OP_FACE: &str = "intersect::curve_class::p7::classify_face_interval";
const OP_FILLET: &str = "intersect::curve_class::p7::set_do_filleting_geometry";
pub const OP_GEOM: &str = "intersect::curve_class::p7";

/// `SM_UNDEF_ULONG`: the loop index of a touch found without a target list.
pub const UNDEF_LOOP_INDEX: u64 = 123_456_789;

/// The verdict of [`CurveClassification::are_coincident_maybe`] (upstream `SmBoolean`
/// `FALSE`, `TRUE`, `UNSURE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CoincidentMaybe {
    /// `FALSE`: not a coincident-maybe case, or not a fixable one.
    No,
    /// `TRUE`: a fixable coincident-maybe case (remove the reported interval end).
    Fixable,
    /// `UNSURE`: an edge classification whose object is not an edge.
    Unsure,
}

impl CoincidentMaybe {
    /// The upstream value (`FALSE` 0, `TRUE` 1, `UNSURE` 2).
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::No => 0,
            Self::Fixable => 1,
            Self::Unsure => 2,
        }
    }
}

impl<O: ClassObject> CurveClassification<O> {
    /// The point classification at interval boundary `index` (`0 ..= size()`) and its
    /// curve parameter (`GetPointClassByIndex`): the start of interval `index`, or the
    /// end of the last interval for `index == size()`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index > size()` or an empty classification
    /// (upstream reads outside the intervals).
    pub fn point_class_by_index(&self, index: usize) -> Result<(&PointClassification<O>, f64)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            let ivl = self.at(index - 1)?;
            return Ok((&ivl.end, ivl.interval.max()));
        }
        let ivl = self.at(index)?;
        Ok((&ivl.start, ivl.interval.min()))
    }

    /// Where [`CurveClassification::point_class_by_index`]'s pointer points: the
    /// interval, and whether it is that interval's end (else its start).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`].
    pub fn point_class_by_index_interval(&self, index: usize) -> Result<(usize, bool)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            return Ok((index - 1, true));
        }
        Ok((index, false))
    }

    /// [`CurveClassification::point_class_by_index`], mutable.
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::point_class_by_index`].
    pub fn point_class_by_index_mut(
        &mut self,
        index: usize,
    ) -> Result<(&mut PointClassification<O>, f64)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            let ivl = self.at_mut(index - 1)?;
            let param = ivl.interval.max();
            return Ok((&mut ivl.end, param));
        }
        let ivl = self.at_mut(index)?;
        let param = ivl.interval.min();
        Ok((&mut ivl.start, param))
    }

    /// The point classification sharing boundary `index` with the one
    /// [`CurveClassification::point_class_by_index`] returns
    /// (`GetPointClassMateByIndex`): the end of interval `index - 1`. The first and
    /// last boundaries have no mate, except that boundary 0 of a curve closed over the
    /// classified interval mates the end of the last interval.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index > size()`, a missing curve at the first
    /// or last boundary (upstream dereferences it), and an empty classification whose
    /// curve is closed; those of [`Curve::is_closed`].
    pub fn point_class_mate_by_index(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<&PointClassification<O>>> {
        match self.point_class_mate_interval(k, geometry, index)? {
            Some(i) => Ok(Some(&self.at(i)?.end)),
            None => Ok(None),
        }
    }

    /// The interval whose end [`CurveClassification::point_class_mate_by_index`]
    /// returns (where its pointer points), `None` for no mate.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_mate_by_index`].
    pub fn point_class_mate_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<usize>> {
        let size = self.size();
        if index > size {
            return Err(bad_boundary());
        }

        // No mate for first and last one unless interval is closed
        if index == size || index == 0 {
            let zone_tol_3d = src_zone_tol_3d_of(k, Some(self));
            let xsect_tol_3d = xsect_tol_3d_from_zones(k, zone_tol_3d, zone_tol_3d);

            let curve = self.curve_geometry(geometry)?;
            if curve.is_closed(k, &self.interval(), xsect_tol_3d)? && index == 0 {
                if size == 0 {
                    return Err(bad_boundary());
                }
                return Ok(Some(size - 1));
            }
            return Ok(None);
        }

        Ok(Some(index - 1))
    }

    /// Removes interval `index` whose length is degenerate (`CollapseInterval`): the
    /// combined end classification (see [`PointClassification::combine`]) becomes both
    /// ends and the neighbours' shared ends; interval parameters are not changed.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `index >= size()`, fewer than two intervals, or an interval that is
    /// not degenerate within the pair tolerance of its ends
    /// ([`xsect_tol_2d_or_3d_for_classify_pair`]); [`SolidError::InvalidInput`] for a
    /// missing curve; those of the tolerance and degeneracy computations and of
    /// [`PointClassification::combine`].
    pub fn collapse_interval(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<()> {
        // check input - lInterval index is valid
        if index >= self.size() {
            return Err(SolidError::intersect(
                OP_COLLAPSE,
                IntersectFailure::IntervalIndexPastEnd {
                    index,
                    size: self.size(),
                },
            ));
        }

        // Do not squeeze out the only interval.  [B232]
        if self.size() < 2 {
            return Err(SolidError::intersect(
                OP_COLLAPSE,
                IntersectFailure::OnlyInterval,
            ));
        }

        // locals
        let ivl = *self.at(index)?;

        let start_tol = ivl.start.obj_zone_tol_3d(k, geometry)?;
        let end_tol = ivl.end.obj_zone_tol_3d(k, geometry)?;
        let curve = self.curve_geometry(geometry)?;
        let surface1 = self.surface1_geometry(geometry)?;
        let xsect_tol_2d_or_3d = xsect_tol_2d_or_3d_for_classify_pair(
            k,
            curve,
            surface1,
            ivl.min(),
            start_tol,
            ivl.max(),
            end_tol,
        )?;

        // no work and an error - CurveClassification interval is not degenerate
        if !curve_is_degenerate(k, Some(curve), &ivl.interval, xsect_tol_2d_or_3d)? {
            return Err(SolidError::intersect(
                OP_COLLAPSE,
                IntersectFailure::IntervalNotDegenerate,
            ));
        }

        // pick the PtClassification data to persist
        let mut start = ivl.start;
        let kept = match start.combine(&ivl.end)? {
            Precedence::This => start,
            Precedence::Other => ivl.end,
        };
        {
            let target = self.at_mut(index)?;
            target.start = kept;
            target.end = kept;
        }

        // propagate the persistent PtClassification data to the neighbour boundaries
        if index >= 1 {
            self.at_mut(index - 1)?.end = kept;
        }
        if index + 2 <= self.size() {
            self.at_mut(index + 1)?.start = kept;
        }

        // compress the m_vData array
        self.remove_at(index)
    }

    /// The interval end classifications to vertices and edges, each boundary once, in
    /// curve order (`GetPointClassifiesConnectedTo`): all of them for an empty
    /// `targets`, else those whose object is connected to one of `targets` (the touch
    /// then records which). Touches carry `loop_dir` [`CrvDirOnFaceType::Uninit`]
    /// and, without targets, `loop_index` [`UNDEF_LOOP_INDEX`].
    ///
    /// [`CrvDirOnFaceType::Uninit`]: super::p1::CrvDirOnFaceType::Uninit
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification (upstream reads its
    /// missing first interval); those of [`PointClassification::is_connected_to_any`].
    pub fn point_classifies_connected_to(
        &self,
        geometry: &impl ClassGeometry<O>,
        targets: &[O],
    ) -> Result<Vec<TouchData<O>>> {
        // locals
        let mut touches = Vec::new();
        let mut found_index = UNDEF_LOOP_INDEX;
        let first = self.at(0).map_err(|_| empty_classification(OP_GEOM))?;

        let push = |touches: &mut Vec<TouchData<O>>, param: f64, index: usize, found_index: u64| {
            touches.push(TouchData {
                connected_to: if targets.is_empty() {
                    None
                } else {
                    usize::try_from(found_index)
                        .ok()
                        .and_then(|i| targets.get(i).copied())
                },
                loop_dir: super::p1::CrvDirOnFaceType::Uninit,
                loop_index: found_index,
                param,
                pt_classify_index: index as u64,
                pt_classify: None,
            });
        };

        // When First Interval Start Edge/Vertex Object is connected to a target
        if is_vertex_or_edge(&first.start)
            && (targets.is_empty()
                || connected_any(geometry, &first.start, targets, &mut found_index)?)
        {
            push(&mut touches, first.interval.min(), 0, found_index);
        }

        // for every Interval End
        for (ii, ivl) in self.intervals().iter().enumerate() {
            if is_vertex_or_edge(&ivl.end)
                && (targets.is_empty()
                    || connected_any(geometry, &ivl.end, targets, &mut found_index)?)
            {
                push(&mut touches, ivl.interval.max(), ii + 1, found_index);
            }
        }

        Ok(touches)
    }

    /// Whether an interval interior is classified to a face (`IsCrossingFace`; upstream
    /// default `pOptTgtFace = NULL`): to `target_face`, or to any face for `None`.
    #[must_use]
    pub fn is_crossing_face(&self, target_face: Option<O>) -> bool {
        self.intervals().iter().any(|ivl| {
            ivl.mid.point_class() == PointClassType::Face
                && (target_face.is_none() || ivl.mid.object() == target_face)
        })
    }

    /// Whether interval `index` of `self` or of its partner `other` (`self` again to
    /// check one classification) only looks coincident with an edge and can be fixed by
    /// removing the interval (`AreCoincidentMaybe`; upstream default
    /// `bReportProb = FALSE`, whose messages are not reproduced). Returns the verdict
    /// and the interval end to remove ([`IntervalPosition::Inside`] when none was
    /// picked; a picked end stays reported when the case turns out not fixable, as
    /// upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index` past either classification or a missing
    /// curve; [`SolidError::Unported`] in the edge-coincidence branch (edge tolerances
    /// and curves, the topology units).
    pub fn are_coincident_maybe(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
        index: usize,
        report_prob: bool,
    ) -> Result<(CoincidentMaybe, IntervalPosition)> {
        self.are_coincident_maybe_with(k, geometry, other, index, report_prob, None)
    }

    /// [`CurveClassification::are_coincident_maybe`], taking the seam runs already proved
    /// by earlier calls over the same geometry from `proofs` and adding those it proves
    /// (not upstream, #27212; see [`SeamProofs`]). `None` proves every run whole.
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::are_coincident_maybe`].
    pub(crate) fn are_coincident_maybe_with(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
        index: usize,
        report_prob: bool,
        mut proofs: Option<&mut SeamProofs<O>>,
    ) -> Result<(CoincidentMaybe, IntervalPosition)> {
        let _ = report_prob;

        // init output
        let mut position = IntervalPosition::Inside;
        let mut rtn = false;

        let this_ivl = self.at(index)?;
        let other_ivl = other.at(index)?;

        // no work - neither interval coincident (maybe) with an edge
        let edge = PointClassType::Edge;
        if (this_ivl.mid.point_class() != edge
            || (this_ivl.end.point_class() != edge && this_ivl.start.point_class() != edge))
            && (other_ivl.mid.point_class() != edge
                || (other_ivl.end.point_class() != edge && other_ivl.start.point_class() != edge))
        {
            return Ok((CoincidentMaybe::No, position));
        }

        // check four times: this(Start, Mid), other(Start, Mid), this(End, Mid),
        // other(End, Mid)
        for ii in 0..4 {
            // select tgt classification and interval
            let (tgt_class, tgt_ivl, mate_ivl, mate_owner) = if ii == 0 || ii == 2 {
                (self, this_ivl, other_ivl, other)
            } else {
                (other, other_ivl, this_ivl, self)
            };
            let tgt_curve_3d = tgt_class.curve_geometry(geometry)?;
            let on_surface = tgt_curve_3d.dim() == 2 && tgt_class.surface1().is_some();

            // select target end of the tgt interval
            let (tgt_beg, tgt_end, mate_beg, end_beg, end_end, tgt_param) = if ii < 2 {
                (
                    &tgt_ivl.start,
                    &tgt_ivl.end,
                    &mate_ivl.start,
                    IntervalPosition::Start,
                    IntervalPosition::End,
                    tgt_ivl.interval.min(),
                )
            } else {
                (
                    &tgt_ivl.end,
                    &tgt_ivl.start,
                    &mate_ivl.end,
                    IntervalPosition::End,
                    IntervalPosition::Start,
                    tgt_ivl.interval.max(),
                )
            };
            let tgt_mid = &tgt_ivl.mid;
            let mate_mid = &mate_ivl.mid;

            // when this interval mid and beg point look coincident with an edge
            if tgt_beg.point_class() == edge
                && tgt_mid.point_class() == edge
                && tgt_mid.object() == tgt_beg.object()
            {
                let xsect_tol_3d = xsect_tol_3d_from_zones(
                    k,
                    src_zone_tol_3d_of(k, Some(mate_owner)),
                    tgt_mid.obj_zone_tol_3d(k, geometry)?,
                );

                // get Edge, Interval, and Curve lengths
                let Some(edge_obj) = tgt_beg
                    .object()
                    .filter(|o| o.class_kind() == ClassObjectKind::Edge)
                else {
                    // probable bug - PointClassify classifies to SmEdge but its object
                    // is not an SmEdge
                    return Ok((CoincidentMaybe::Unsure, position));
                };
                let edge_param = tgt_beg.t_param();

                let edge_curve = edge_curve(geometry, edge_obj)?;
                let edge_ivl = edge_interval(geometry, Some(edge_obj))?;

                // Not upstream (#15718): a straight interval whose two ends lie within the
                // intersection tolerance of a straight edge's line runs along that edge, by
                // certificate (`straight_run_on_line`): it is coincident, not "maybe", and no
                // heuristic below removes it as mislabelled. Upstream's case 1 removed such a
                // run when it was short beside its edge, so two edges that coincide over a
                // piece never got their edge definition and were never made one.
                if !on_surface
                    && straight_run_on_line(
                        k,
                        tgt_curve_3d,
                        &tgt_ivl.interval,
                        edge_curve,
                        &edge_ivl,
                        xsect_tol_3d,
                    )?
                {
                    continue;
                }
                // Not upstream (tangency-labs/solidcore#3339): an interval from a vertex that
                // runs along a seam within the intersection tolerance over its whole length,
                // by enclosure (`Curve::proved_near`), and inside the other face, is
                // coincident with the seam, not mislabelled. The
                // heuristics below remove a short run beside its edge because the face on the
                // edge's other side meets the curve too; across a seam that face is this one,
                // so the removal lost the run: a tool wall through a cut ball's rim within the
                // tolerance of the rim's seam vertex was left open there. (#27212: the part
                // of the run an earlier call proved is taken from `proofs`.)
                if !on_surface
                    && tgt_end.point_class() == PointClassType::Vertex
                    && mate_mid.point_class() == PointClassType::Face
                    && seam_edge(geometry, edge_obj)?
                    && SeamProofs::proved_near(
                        proofs.as_deref_mut(),
                        k,
                        SeamRun {
                            curve: tgt_class.curve(),
                            edge: edge_obj,
                            tolerance: xsect_tol_3d,
                        },
                        (tgt_curve_3d, &tgt_ivl.interval),
                        (edge_curve, &edge_ivl),
                    )?
                {
                    continue;
                }
                let tgt_curve: Cow<'_, Curve> = if on_surface {
                    Cow::Owned(crv_on_surf(
                        k,
                        tgt_curve_3d,
                        tgt_class.surface1_geometry(geometry)?,
                    )?)
                } else {
                    Cow::Borrowed(tgt_curve_3d)
                };
                let edge_len = edge_curve.approximate_length(k, &edge_ivl, 4, false)?.0;
                let cm_len = tgt_curve
                    .approximate_length(k, &tgt_ivl.interval, 4, false)?
                    .0;
                let total_cc_len = tgt_curve
                    .approximate_length(k, &self.interval(), 4, false)?
                    .0;

                // curve/edge angle at curve/edge intersection
                let angle_rad = get_curve_curve_angle(
                    k,
                    Some(edge_curve),
                    edge_param,
                    Some(&tgt_curve),
                    tgt_param,
                    xsect_tol_3d,
                )?;

                // case 1: original heuristic - left in to preserve current behavior
                let this_zone_tol_3d = src_zone_tol_3d_of(k, Some(self)) / 1000.0;
                let tgt_beg_gap_3d = tgt_beg.gap_3d(k, geometry, None)?;

                if (tgt_class.ignore_tangency() || tgt_beg_gap_3d > this_zone_tol_3d)
                    && (cm_len < edge_len / 10.0
                        || (self.ignore_tangency() && cm_len < total_cc_len / 2.0))
                {
                    // conclude this target interval is mislabeled as coincident
                    position = end_beg;
                    rtn = true;
                }

                // case 2: Curve runs close to vertex and intersects an existing edge
                // attached to the vertex
                let near_vertex = tgt_end.gap_3d(k, geometry, None)? > scaled_zero() * 100.0;
                let tight_crv_xsect = tgt_beg.gap_3d(k, geometry, None)? < scaled_zero() * 100.0;

                if !rtn
                    && tgt_end.point_class() == PointClassType::Vertex
                    && near_vertex
                    && tight_crv_xsect
                    && (cm_len < edge_len / 10.0
                        || cm_len < total_cc_len / 10.0
                        || cm_len < EFF_ZERO_SQRT)
                {
                    // remove the non-vertex end of the interval
                    position = end_end;
                    rtn = true;
                }

                // case 3: not yet an action (a place for a break upstream)
                let _ = !rtn && angle_rad > eff_zero_ang_rad() * 10.0;

                // when a coincident segment was identified
                if rtn {
                    let mb = mate_beg.point_class();
                    let mm = mate_mid.point_class();
                    let mate_mergeable = (mb == mm
                        && (mb == PointClassType::Edge
                            || mb == PointClassType::Face
                            || mb == PointClassType::Region))
                        || (mm == PointClassType::Face && mb == PointClassType::Unknown);

                    if mate_mergeable {
                        return Ok((CoincidentMaybe::Fixable, position));
                    }
                    // look for other fixable cases of coincident-maybe
                    rtn = false;
                }
            }
        }

        // arrive here when no removable coincident-maybe segments were found
        Ok((CoincidentMaybe::No, position))
    }

    /// Classifies interval `index`, known to lie on `face`, against it
    /// (`ClassifyFaceInterval`; upstream defaults `bUVSpaceOkay = TRUE`,
    /// `lFaceIndx = SM_UNDEF_ULONG`): through the vertex sector or edge side at its
    /// classified ends, else (with `do_point_classify`) by classifying a point near its
    /// middle (in UV space through the surface-1 UV curve when there is one and
    /// `uv_space_okay`). An interval found inside the face gets its interior, and any
    /// unknown or face end, classified to it. Only intervals whose interior is unknown,
    /// or classified to `old_face` (when given), are considered.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()` or a missing curve where it is
    /// used; `SM_ERR_NULL_POINTER` for a vertex or edge end without its object; those
    /// of the curve evaluations and face queries; [`SolidError::Unported`] for
    /// `FindVertexSector` (unit `topology.face_p4`), for a `PointClassify` that needs
    /// a UV trim curve made, and for face or edge handles the adapter cannot resolve.
    pub fn classify_face_interval(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()> {
        self.classify_face_interval_with(
            k,
            &mut ReadOnly(geometry),
            index,
            do_point_classify,
            face,
            old_face,
            uv_space_okay,
            face_index,
        )
    }

    #[allow(clippy::too_many_arguments)] // upstream's arguments
    pub fn classify_face_interval_with(
        &mut self,
        k: &Kernel,
        access: &mut impl FaceQueries<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()> {
        // locals
        let mut ivl = *self.at(index)?;
        let src_zone_tol_3d = src_zone_tol_3d_of(k, Some(&*self));
        let ctx = FaceIntervalContext {
            doing_fillets: self.doing_fillets(),
            curve: self.curve(),
            uv_curve1: self.uv_curve1(),
            src_zone_tol_3d,
            face,
            old_face,
            do_point_classify,
            uv_space_okay,
            face_index,
        };
        let r = classify_face_interval_on(k, access, &ctx, &mut ivl);
        *self.at_mut(index)? = ivl;
        r
    }

    /// The resolved surface 1, if any.
    pub fn surface1_geometry<'g>(
        &self,
        geometry: &'g impl ClassGeometry<O>,
    ) -> Result<Option<&'g Surface>> {
        match self.surface1() {
            Some(s) => geometry
                .surface(s)
                .map(Some)
                .ok_or(SolidError::invalid_input(
                    OP_GEOM,
                    "unresolved surface handle",
                )),
            None => Ok(None),
        }
    }
}

/// Copies fillet geometry from the other classification's topology onto the topology
/// interval `index` of `this` was merged into (`sm_SetDoFilletingGeometry`): with bit
/// 1 of `todo` the start vertex position, bit 2 the end vertex position, bit 4 the
/// interior edge curve (the other edge's curve trimmed to the matching range,
/// reparametrised to this edge's interval and reversed when it runs the other way).
/// Nothing is done unless `this` is doing fillets with an other classification;
/// `other` is the classification that handle names. Processing stops at the first
/// requested item whose ends are not both classified to vertices (edges).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for `index` past either classification or a missing
/// `other` when `this` names one; `SM_ERR_NULL_POINTER` for a missing vertex or edge
/// object; [`SolidError::Unported`] for the topology edits (units `topology.vertex`,
/// `topology.edge`).
pub fn set_do_filleting_geometry<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: Option<&CurveClassification<O>>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(k, &mut ReadOnly(geometry), index, this, other, todo, false)
}

/// The same operation with an explicitly linked, actual local peer.
/// # Errors
/// The shared fillet geometry operation fails or lacks editing context.
pub(super) fn set_do_filleting_geometry_linked<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: &CurveClassification<O>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(
        k,
        &mut ReadOnly(geometry),
        index,
        this,
        Some(other),
        todo,
        true,
    )
}

pub fn set_do_filleting_geometry_with<O: ClassObject>(
    k: &Kernel,
    access: &mut impl FilletAccess<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: Option<&CurveClassification<O>>,
    todo: u64,
    linked: bool,
) -> Result<()> {
    // no work - don't have DoingFillet Data
    if !this.doing_fillets() || (!linked && this.other_classification().is_none()) {
        return Ok(());
    }

    // locals
    let other = other.ok_or(SolidError::invalid_input(
        OP_FILLET,
        "no other classification",
    ))?;
    let this_ivl = this.at(index)?;
    let other_ivl = other.at(index)?;

    // when asked - set StartVertex Geometry
    if todo & 1 != 0 {
        if this_ivl.start.point_class() != PointClassType::Vertex
            || other_ivl.start.point_class() != PointClassType::Vertex
        {
            return Ok(());
        }
        let this_v = this_ivl
            .start
            .vertex_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let other_v = other_ivl
            .start
            .vertex_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let point = vertex_point(access.geometry(), other_v)?;
        access.set_vertex_point(k, this_v, point)?;
    }

    // when asked - set EndVertex Geometry
    if todo & 2 != 0 {
        if this_ivl.end.point_class() != PointClassType::Vertex
            || other_ivl.end.point_class() != PointClassType::Vertex
        {
            return Ok(());
        }
        let this_v = this_ivl
            .end
            .vertex_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let other_v = other_ivl
            .end
            .vertex_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let point = vertex_point(access.geometry(), other_v)?;
        access.set_vertex_point(k, this_v, point)?;
    }

    // when asked - set MidEdge Geometry
    if todo & 4 != 0 {
        if this_ivl.mid.point_class() != PointClassType::Edge
            || other_ivl.mid.point_class() != PointClassType::Edge
        {
            return Ok(());
        }

        // this mid edge
        let this_edge = this_ivl
            .mid
            .edge_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let this_edge_curve = edge_curve(access.geometry(), this_edge)?;
        let this_edge_ivl = edge_interval(access.geometry(), Some(this_edge))?;

        // other mid edge
        let other_edge = other_ivl
            .mid
            .edge_object()
            .ok_or_else(|| missing_defect(OP_FILLET, PC_NO_OBJECT))?;
        let other_edge_curve = edge_curve(access.geometry(), other_edge)?;
        let other_edge_ivl = edge_interval(access.geometry(), Some(other_edge))?;

        // DropPoint locals
        let other_start_guess = other_edge_ivl.min();
        let other_end_guess = other_edge_ivl.max();
        let xsect_tol_3d = edge_pair_xsect_tol_3d(k, access.geometry(), this_edge, other_edge)?;

        // this and other edge end point samples (statuses ignored)
        let sample = |c: &Curve, t: f64| -> Result<[Vec3; 2]> {
            Ok(match ignored(c.evaluate(k, t, 1, true, true))? {
                Some(v) => [
                    v.first().copied().unwrap_or(Vec3::UNDEF),
                    v.get(1).copied().unwrap_or(Vec3::UNDEF),
                ],
                None => [Vec3::UNDEF; 2],
            })
        };
        let this_start = sample(this_edge_curve, this_edge_ivl.min())?;
        let this_end = sample(this_edge_curve, this_edge_ivl.max())?;
        let other_start = sample(other_edge_curve, other_edge_ivl.min())?;
        let other_end = sample(other_edge_curve, other_edge_ivl.max())?;

        let start_start_close = this_start[0].closer_than(xsect_tol_3d, other_start[0]);
        let start_end_close = this_start[0].closer_than(xsect_tol_3d, other_end[0]);
        let end_start_close = this_end[0].closer_than(xsect_tol_3d, other_start[0]);
        let end_end_close = this_end[0].closer_than(xsect_tol_3d, other_end[0]);

        // ThisStartPoint drop to OtherEdge->Curve
        // At a closed seam the same point has two parameters. Choose the
        // representative from the direction into this arc, not endpoint order:
        // reversed traversal starts at the other curve's upper end and ends at
        // its lower end. Choosing the opposite representative trims the
        // complementary arc even though both endpoints still agree.
        // A perpendicular tie (dot exactly zero) tells nothing about direction. It goes to
        // the end representative because the reversal test below, which also sees such a
        // tie when both ends sit on the seam, reads `<= 0.0` as reversed: the guess and
        // the reversal then agree about one and the same arc.
        let start_guess = if start_start_close && start_end_close {
            Some(if this_start[1].dot(other_start[1]) <= 0.0 {
                other_end_guess
            } else {
                other_start_guess
            })
        } else if start_start_close {
            Some(other_start_guess)
        } else if start_end_close {
            Some(other_end_guess)
        } else {
            None
        };
        let start_drop = other_edge_curve.drop_point(
            k,
            &other_edge_ivl,
            this_start[0],
            None,
            xsect_tol_3d,
            start_guess,
            SolverOperation::Minimize,
        );

        // ThisEndPoint drop to OtherEdge->Curve
        let end_guess = if end_start_close && end_end_close {
            Some(if this_end[1].dot(other_end[1]) <= 0.0 {
                other_start_guess
            } else {
                other_end_guess
            })
        } else if end_end_close {
            Some(other_end_guess)
        } else if end_start_close {
            Some(other_start_guess)
        } else {
            None
        };
        let end_drop = other_edge_curve.drop_point(
            k,
            &other_edge_ivl,
            this_end[0],
            None,
            xsect_tol_3d,
            end_guess,
            SolverOperation::Minimize,
        );

        // check both drops worked - do no harm
        let (Some(start_drop), Some(end_drop)) = (ignored(start_drop)?, ignored(end_drop)?) else {
            return Ok(());
        };
        if !start_drop.success || !end_drop.success {
            return Ok(());
        }
        let mut other_start_param = start_drop.parameter;
        let mut other_end_param = end_drop.parameter;

        // Not upstream (#3683): an end of this edge on a closed other edge's seam (within
        // the tolerance of either of its ends) drops to either end of the other's interval,
        // and the guess picks one. This edge runs along the piece of the other edge that
        // holds its own midpoint: where the midpoint lies on the other edge, within the
        // tolerance, outside the drops' range, the end on the seam is taken at the
        // interval's other end. Elsewhere the drops stand as upstream has them.
        let other_closed = other_start[0].closer_than(xsect_tol_3d, other_end[0]);
        let start_on_seam = other_closed && (start_start_close || start_end_close);
        let end_on_seam = other_closed && (end_start_close || end_end_close);
        if start_on_seam != end_on_seam {
            let mid = sample(this_edge_curve, this_edge_ivl.evaluate(0.5))?[0];
            let mid_drop = ignored(other_edge_curve.drop_point(
                k,
                &other_edge_ivl,
                mid,
                None,
                xsect_tol_3d,
                None,
                SolverOperation::Minimize,
            ))?;
            if let Some(t) = mid_drop.filter(|d| d.success).map(|d| d.parameter) {
                let on_other = sample(other_edge_curve, t)?[0].closer_than(xsect_tol_3d, mid);
                let lo = min2(other_start_param, other_end_param);
                let hi = max2(other_start_param, other_end_param);
                if on_other && (t < lo || t > hi) {
                    let across = |u: f64| {
                        if u - other_edge_ivl.min() < other_edge_ivl.max() - u {
                            other_edge_ivl.max()
                        } else {
                            other_edge_ivl.min()
                        }
                    };
                    if start_on_seam {
                        other_start_param = across(other_start_param);
                    } else {
                        other_end_param = across(other_end_param);
                    }
                }
            }
        }

        // copy pOtherEdgeCurve
        let mut copy = other_edge_curve.copy(k)?;

        // Trim interval bounded by DropPoint Params (may snap to existing knots)
        let mut final_ivl = Extent1d::new();
        ignored(final_ivl.set_min_max(
            min2(other_start_param, other_end_param),
            max2(other_start_param, other_end_param),
        ))?;
        ignored(copy.trim(k, &mut final_ivl, TrimMode::Notify))?;

        // reparameterize the OtherCurveCopy to the ThisEdge Interval (not upstream, #15505:
        // exactly, as ThisEdge keeps its interval; ends the same within the scaled zero
        // were left outside the copy's natural interval)
        ignored(copy.edit_parameterization_exactly(k, &this_edge_ivl))?;

        // when needed reverse parameterization: by the tangents at the seam when both ends
        // are on it, else by the order of the drops (not upstream, #3683: upstream took the
        // tangents with one end on the seam too, this edge's at its start against the other
        // edge's at the seam, which are not at one point when only the end is on it)
        if (start_on_seam && end_on_seam && this_start[1].dot(other_start[1]) <= 0.0)
            || (!(start_on_seam && end_on_seam) && other_start_param > other_end_param)
        {
            ignored(copy.reverse_parameterization(k, &this_edge_ivl))?;
        }

        // Set ThisEdge->Curve from OtherEdge->Curve Copy
        access.set_edge_curve(this_edge, copy)?;
    }

    Ok(())
}

// ---- classify face interval ------------------------------------------------------------

/// The classification data `ClassifyFaceInterval` reads besides the interval.
pub struct FaceIntervalContext<O> {
    doing_fillets: bool,
    curve: Option<O>,
    uv_curve1: Option<O>,
    src_zone_tol_3d: f64,
    face: O,
    old_face: Option<O>,
    do_point_classify: bool,
    uv_space_okay: bool,
    face_index: Option<u64>,
}

/// The answer of a face query on an interval end: inside the face, and whether the
/// answer is to be doubted (`bPossibleProblem`).
#[derive(Debug, Clone, Copy, Default)]
pub struct EndInside {
    pub inside: bool,
    pub possible_problem: bool,
}

/// The classification curve `m_cpCurve` of a [`FaceIntervalContext`].
fn context_curve<'g, O: ClassObject>(
    geometry: &'g impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<&'g Curve> {
    let c = ctx.curve.ok_or(SolidError::invalid_input(
        OP_FACE,
        "no classification curve",
    ))?;
    geometry.curve(c).ok_or(SolidError::invalid_input(
        OP_FACE,
        "unresolved curve handle",
    ))
}

/// The classification's surface-1 UV curve (`GetUVCurve1()`) of a
/// [`FaceIntervalContext`].
fn context_uv_curve1<'g, O: ClassObject>(
    geometry: &'g impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<Option<&'g Curve>> {
    match ctx.uv_curve1 {
        Some(c) => geometry.curve(c).map(Some).ok_or(SolidError::invalid_input(
            OP_FACE,
            "unresolved UV curve handle",
        )),
        None => Ok(None),
    }
}

/// `*m_cpCurve` and `GetUVCurve1()` of a [`FaceIntervalContext`], copied out of the
/// adapter (in that order: the first unresolved one is the error).
fn context_curves<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<(Curve, Option<Curve>)> {
    let curve = context_curve(geometry, ctx)?.clone();
    let uv_curve = context_uv_curve1(geometry, ctx)?.cloned();
    Ok((curve, uv_curve))
}

/// The body of [`CurveClassification::classify_face_interval`] on a copy of the
/// interval. The curves are copied for the face queries, which may need the adapter
/// mutably.
fn classify_face_interval_on<O: ClassObject>(
    k: &Kernel,
    access: &mut impl FaceQueries<O>,
    ctx: &FaceIntervalContext<O>,
    ivl: &mut CurveInterval<O>,
) -> Result<()> {
    // no work - ClassifMid not classified to UNKNOWN or FACE when given pOldFace
    let mid_class = ivl.mid.point_class();
    if !(mid_class == PointClassType::Unknown
        || (ctx.old_face.is_some() && mid_class == PointClassType::Face))
    {
        return Ok(());
    }

    // no work - OldFace not ivl's classifObj
    if ctx.old_face.is_some()
        && ivl.mid.face_object().is_some()
        && ctx.old_face != ivl.mid.face_object()
    {
        return Ok(());
    }

    let face = ctx.face;
    let mut did_min = false;
    let mut did_mid = false;
    let mut did_max = false;
    let mut min = EndInside::default();
    let mut max = EndInside::default();

    // 1. When StartPoint is classified to a vertex or edge (looking forwards)
    match ivl.start.point_class() {
        PointClassType::Vertex => {
            did_min = true;
            let v = ivl
                .start
                .object()
                .ok_or_else(|| missing_defect(OP_FACE, PC_NO_OBJECT))?;
            let (curve, uv_curve) = context_curves(access.geometry(), ctx)?;
            min = access.find_vertex_sector(
                k,
                face,
                v,
                &curve,
                uv_curve.as_ref(),
                ivl.interval.min(),
                ivl.interval.max(),
                OrientType::Same,
                ctx.src_zone_tol_3d,
                ctx.uv_space_okay,
            )?;
        }
        PointClassType::Edge => {
            did_min = true;
            let e = ivl
                .start
                .object()
                .ok_or_else(|| missing_defect(OP_FACE, PC_NO_OBJECT))?;
            let curve = context_curve(access.geometry(), ctx)?.clone();
            min = access.edge_curve_on_classify(
                k,
                face,
                e,
                ivl.start.t_param(),
                &curve,
                &ivl.interval,
                OrientType::Same,
                ctx.src_zone_tol_3d,
                ctx.uv_space_okay,
                None,
            )?;
        }
        _ => {}
    }

    // 2. when EndPoint is classified to a vertex or edge (looking backwards)
    match ivl.end.point_class() {
        PointClassType::Vertex => {
            did_max = true;
            let v = ivl
                .end
                .object()
                .ok_or_else(|| missing_defect(OP_FACE, PC_NO_OBJECT))?;
            let (curve, uv_curve) = context_curves(access.geometry(), ctx)?;
            max = access.find_vertex_sector(
                k,
                face,
                v,
                &curve,
                uv_curve.as_ref(),
                ivl.interval.max(),
                ivl.interval.min(),
                OrientType::Opposite,
                ctx.src_zone_tol_3d,
                ctx.uv_space_okay,
            )?;
        }
        PointClassType::Edge => {
            did_max = true;
            let e = ivl
                .end
                .object()
                .ok_or_else(|| missing_defect(OP_FACE, PC_NO_OBJECT))?;
            let curve = context_curve(access.geometry(), ctx)?.clone();
            max = access.edge_curve_on_classify(
                k,
                face,
                e,
                ivl.end.t_param(),
                &curve,
                &ivl.interval,
                OrientType::Opposite,
                ctx.src_zone_tol_3d,
                ctx.uv_space_okay,
                ctx.face_index,
            )?;
        }
        _ => {}
    }

    // If a curve leaves a vertex tangent to a boundary, that vertex's sector
    // alone may vote outside while its unclassified opposite end lies strictly
    // inside the face (including fillet rails classified by `rails_fit` and
    // `TestRollOver`, which run with `doing_fillets = false`). Confirm that
    // unclassified end on the actual trim before testing the interval's interior.
    let opposite_end = match (did_min, did_max) {
        (true, false)
            if !min.inside
                && ivl.start.point_class() == PointClassType::Vertex
                && ivl.end.point_class() == PointClassType::Unknown =>
        {
            Some(ivl.interval.max())
        }
        (false, true)
            if !max.inside
                && ivl.end.point_class() == PointClassType::Vertex
                && ivl.start.point_class() == PointClassType::Unknown =>
        {
            Some(ivl.interval.min())
        }
        _ => None,
    };
    let mut opposite_inside = false;
    if ctx.do_point_classify && ctx.uv_space_okay {
        if let Some(t) = opposite_end {
            if let Some(curve) = context_uv_curve1(access.geometry(), ctx)? {
                let p = curve.evaluate_point(k, t)?;
                let mut sample = PointClassification::new(ctx.src_zone_tol_3d);
                access.point_classify(
                    k,
                    face,
                    Point2::new(p.x, p.y),
                    ctx.src_zone_tol_3d,
                    false,
                    true,
                    &mut sample,
                )?;
                opposite_inside =
                    sample.point_class() == PointClassType::Face && sample.object() == Some(face);
            }
        }
    }

    // 4. Do a PointClassification when interval couldn't be classified through
    // endPoint classifications
    if ctx.do_point_classify && ((!did_min && !did_max) || opposite_inside) {
        did_mid = true;

        // pick a near interval mid-point curve parameter
        let param = ivl.interval.evaluate(0.4567);

        let uv = match context_uv_curve1(access.geometry(), ctx)? {
            Some(uv_curve) if ctx.uv_space_okay => {
                let pnt = uv_curve.evaluate_point(k, param)?;
                Some(Point2::new(pnt.x, pnt.y))
            }
            _ => None,
        };
        if let Some(uv) = uv {
            // Don't put this face's classification directly into m_vMid [B97]
            let mut temp = PointClassification::new(ctx.src_zone_tol_3d);
            access.point_classify(k, face, uv, ctx.src_zone_tol_3d, false, true, &mut temp)?;
            let accept = if opposite_inside {
                temp.point_class() == PointClassType::Face && temp.object() == Some(face)
            } else {
                temp.point_class() != PointClassType::Unknown
            };
            if accept {
                ivl.mid = temp;
            }
        } else {
            let pnt = context_curve(access.geometry(), ctx)?.evaluate_point(k, param)?;

            // Don't put this face's classification directly into m_vMid [B97]
            let mut temp = PointClassification::new(ctx.src_zone_tol_3d);
            // status ignored (assume the point was not on the surface)
            ignored(access.point_3d_classify(k, face, pnt, ctx.src_zone_tol_3d, false, &mut temp))?;
            if temp.point_class() != PointClassType::Unknown {
                ivl.mid = temp;
            }
        }
    }

    // 5. check for endPoint-based classification conflicts
    if did_min && did_max && min.inside != max.inside {
        // Fix 1: use lone classification not marked as problematic
        if min.possible_problem && !max.possible_problem {
            min.inside = max.inside;
        } else if !min.possible_problem && max.possible_problem {
            max.inside = min.inside;
        } else {
            // Fix 2: use classification from endPoint with smallest deviation
            let start_dev = ivl.start.deviation();
            let end_dev = ivl.end.deviation();
            if start_dev > end_dev + 1.0E-10 {
                min.inside = max.inside;
            } else if start_dev < end_dev - 1.0E-10 {
                max.inside = min.inside;
            } else {
                // Boundary intersections already delimit this open interval. If the
                // endpoint sectors disagree equally, classify its interior on the trim.
                if ctx.doing_fillets && ctx.do_point_classify && ctx.uv_space_okay {
                    if let Some(curve) = context_uv_curve1(access.geometry(), ctx)? {
                        let p = curve.evaluate_point(k, ivl.interval.evaluate(0.4567))?;
                        let mut sample = PointClassification::new(ctx.src_zone_tol_3d);
                        access.point_classify(
                            k,
                            face,
                            Point2::new(p.x, p.y),
                            ctx.src_zone_tol_3d,
                            false,
                            true,
                            &mut sample,
                        )?;
                        if sample.point_class() == PointClassType::Face
                            && sample.object() == Some(face)
                        {
                            ivl.mid = sample;
                        }
                    }
                }
                return Ok(());
            }
        }
    }

    // 6. check for successful inside classification of interval to the face
    if (did_min && min.inside)
        || (did_max && max.inside)
        || (did_mid
            && ivl.mid.point_class() == PointClassType::Face
            && ivl.mid.object() == Some(face))
    {
        // when the classification was done through the endPoints
        if !did_mid {
            ivl.mid.set_class_object(PointClassType::Face, Some(face));
        }

        // Not upstream (#17595; see the module's Deviations): an end the boundary
        // intersections left unclassified is classified by the face's trims before it is
        // taken for a point inside the face
        let ends = [ivl.interval.min(), ivl.interval.max()];
        for (end, t) in [&mut ivl.start, &mut ivl.end].into_iter().zip(ends) {
            if end.point_class() != PointClassType::Unknown || !ctx.uv_space_okay {
                continue;
            }
            let Some(uv_curve) = context_uv_curve1(access.geometry(), ctx)? else {
                continue;
            };
            let uv = uv_curve.evaluate_point(k, t)?;
            let mut on_trims = *end;
            access.point_classify(
                k,
                face,
                Point2::new(uv.x, uv.y),
                ctx.src_zone_tol_3d,
                false,
                true,
                &mut on_trims,
            )?;
            if matches!(
                on_trims.point_class(),
                PointClassType::Edge | PointClassType::Vertex
            ) {
                *end = on_trims;
            }
        }

        // set any StartPoint or EndPoint with face (or no) classifications to the
        // MidPoint's face
        let mid_obj = ivl.mid.object();
        if matches!(
            ivl.start.point_class(),
            PointClassType::Face | PointClassType::Unknown
        ) {
            ivl.start.set_class_object(PointClassType::Face, mid_obj);
        }
        if matches!(
            ivl.end.point_class(),
            PointClassType::Face | PointClassType::Unknown
        ) {
            ivl.end.set_class_object(PointClassType::Face, mid_obj);
        }
    }

    Ok(())
}

fn bad_boundary() -> SolidError {
    SolidError::invalid_input(OP_INDEX, "boundary index out of range")
}

pub fn empty_classification(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "empty classification")
}

fn is_vertex_or_edge<O: ClassObject>(pc: &PointClassification<O>) -> bool {
    matches!(
        pc.point_class(),
        PointClassType::Vertex | PointClassType::Edge
    )
}

/// `IsConnectedTo(crTgtOwners, lFoundIndx)`: on a match the found index is updated.
fn connected_any<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    pc: &PointClassification<O>,
    targets: &[O],
    found_index: &mut u64,
) -> Result<bool> {
    match pc.is_connected_to_any(geometry, targets)? {
        Some(i) => {
            *found_index = i as u64;
            Ok(true)
        }
        None => Ok(false),
    }
}

/// `SmCrvOnSurf(uv_curve, surface)` as a curve.
fn crv_on_surf(k: &Kernel, uv_curve: &Curve, surface: Option<&Surface>) -> Result<Curve> {
    let Some(surface) = surface else {
        return Err(SolidError::invalid_input(OP_COIN, "no surface 1"));
    };
    Ok(Curve::from(CrvOnSurf::new(
        k,
        uv_curve.clone_for_evaluation()?,
        surface.clone_for_evaluation()?,
        None,
        0,
    )?))
}

// ---- callees in units not ported yet ---------------------------------------------------

/// The B-rep edge behind edge handle `edge` ([`ClassGeometry::topology_entity`]); an
/// adapter without that hook keeps the deferral on `upstream`.
pub fn edge_of<'g, O: ClassObject>(
    geometry: &'g impl ClassGeometry<O>,
    edge: O,
    upstream: &'static str,
) -> Result<(&'g Brep, EdgeId)> {
    match geometry.topology_entity(edge) {
        Some((b, EntityRef::Edge(e))) => Ok((b, e)),
        Some(_) => Err(SolidError::invalid_input(OP_GEOM, "handle is not an edge")),
        None => Err(SolidError::unported(upstream, "topology.edge")),
    }
}

/// The B-rep vertex behind vertex handle `vertex`; an adapter without the
/// [`ClassGeometry::topology_entity`] hook keeps the deferral on `upstream`.
pub fn vertex_of<'g, O: ClassObject>(
    geometry: &'g impl ClassGeometry<O>,
    vertex: O,
    upstream: &'static str,
) -> Result<(&'g Brep, VertexId)> {
    match geometry.topology_entity(vertex) {
        Some((b, EntityRef::Vertex(v))) => Ok((b, v)),
        Some(_) => Err(SolidError::invalid_input(OP_GEOM, "handle is not a vertex")),
        None => Err(SolidError::unported(upstream, "topology.vertex")),
    }
}

/// `SmEdge::GetCurve`; a `NULL` curve is dereferenced by every caller.
pub fn edge_curve<O: ClassObject>(geometry: &impl ClassGeometry<O>, edge: O) -> Result<&Curve> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetCurve")?;
    edge::curve(b, e)?
        .ok_or_else(|| SolidError::intersect(OP_GEOM, IntersectFailure::EdgeWithoutCurve))
}

/// `SmEdge::GetInterval` (of the edge object of a classification; a `NULL` edge is
/// dereferenced upstream).
pub fn edge_interval<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    edge: Option<O>,
) -> Result<Extent1d> {
    // every caller passes the object of a point classified to an edge
    let edge = edge.ok_or_else(|| missing_defect(OP_GEOM, PC_NO_OBJECT))?;
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetInterval")?;
    edge::interval(b, e)
}

/// `SmVertex::GetPoint`.
fn vertex_point<O: ClassObject>(geometry: &impl ClassGeometry<O>, vertex: O) -> Result<Point3> {
    let (b, v) = vertex_of(geometry, vertex, "SmVertex::GetPoint")?;
    vertex::point(b, v)
}

/// `SmTol::GetXSectTol3d(const SmObject*, const SmObject*)` of two edges: the sum of
/// their zone tolerances (`GetTolerance`).
pub fn edge_pair_xsect_tol_3d<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    edge: O,
    other: O,
) -> Result<f64> {
    Ok(xsect_tol_3d_from_zones(
        k,
        object_zone_tol_3d(k, geometry, Some(edge))?,
        object_zone_tol_3d(k, geometry, Some(other))?,
    ))
}

// ---- face queries ------------------------------------------------------------------------

/// The face queries of `ClassifyFaceInterval` (upstream's `const` `SmFace` members,
/// which may add UV trim curves and caches to the face's B-rep) over either kind of
/// adapter.
pub trait FaceQueries<O: ClassObject> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    /// `SmFace::FindVertexSector(pV, *m_cpCurve, GetUVCurve1(), from, to, direction,
    /// sSrcZoneTol3d, TRUE, pVUFound, bPossibleProblem, eProblem, bUVSpaceOkay)`:
    /// inside when a vertex use sector of `face` at `vertex` contains the curve leaving
    /// `from` towards `to`.
    #[allow(clippy::too_many_arguments)] // upstream's arguments
    fn find_vertex_sector(
        &mut self,
        k: &Kernel,
        face: O,
        vertex: O,
        curve: &Curve,
        uv_curve: Option<&Curve>,
        from: f64,
        to: f64,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
    ) -> Result<EndInside>;
    /// `SmFace::EdgeCurveOnClassify(pE, dEdgeParam, *m_cpCurve, ivl, eCurveDirection,
    /// sSrcZoneTol3d, rbInside, rbPossibleProblem, reProblem, bUVSpaceOkay[,
    /// lFaceIndx])`.
    #[allow(clippy::too_many_arguments)] // upstream's arguments
    fn edge_curve_on_classify(
        &mut self,
        k: &Kernel,
        face: O,
        edge: O,
        edge_param: f64,
        curve: &Curve,
        interval: &Extent1d,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<EndInside>;
    /// `SmFace::PointClassify(uv, tol, bDoXSects, bUseUV, pc)`.
    #[allow(clippy::too_many_arguments)] // upstream's arguments
    fn point_classify(
        &mut self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        use_uv: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()>;
    /// `SmFace::Point3DClassify(point, tol, bDoXSects, pc)`.
    fn point_3d_classify(
        &mut self,
        k: &Kernel,
        face: O,
        point: Point3,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()>;
}

/// The mutable and read-only topology operations of [`set_do_filleting_geometry_with`].
pub trait FilletAccess<O: ClassObject> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    fn set_vertex_point(&mut self, k: &Kernel, vertex: O, point: Point3) -> Result<()>;
    fn set_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()>;
}

/// A read-only adapter: `EdgeCurveOnClassify` and `Point3DClassify` run on a copy of
/// the face's B-rep (#614); `PointClassify` runs over the unchanged topology (a UV trim
/// it would make defers); `FindVertexSector` defers until the caller gives mutable
/// access ([`CurveClassification::classify_face_interval_mut`]).
pub struct ReadOnly<'g, G>(pub &'g G);

impl<O: ClassObject, G: ClassGeometry<O>> FilletAccess<O> for ReadOnly<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_point(&mut self, _k: &Kernel, _vertex: O, _point: Point3) -> Result<()> {
        // DISPATCH GAP: SmVertex::SetPoint (topology.vertex, green)
        // Proof (unreachable): the ReadOnly view serves queries that only make caches, and
        // 0 hits in the green difftest sweep show none met this; Mutable and the B-rep
        // impls resolve it.
        Err(SolidError::unported(
            "SmVertex::SetPoint",
            "topology.vertex",
        ))
    }
    fn set_edge_curve(&mut self, _edge: O, _curve: Curve) -> Result<()> {
        // DISPATCH GAP: SmEdge::SetCurve (topology.edge, green)
        // Proof (unreachable): the ReadOnly view serves queries that only make caches, and
        // 0 hits in the green difftest sweep show none met this; Mutable and the B-rep
        // impls resolve it.
        Err(SolidError::unported("SmEdge::SetCurve", "topology.edge"))
    }
}

impl<O: ClassObject, G: ClassGeometry<O>> FaceQueries<O> for ReadOnly<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn find_vertex_sector(
        &mut self,
        _k: &Kernel,
        _face: O,
        _vertex: O,
        _curve: &Curve,
        _uv_curve: Option<&Curve>,
        _from: f64,
        _to: f64,
        _direction: OrientType,
        _src_zone_tol_3d: f64,
        _uv_space_okay: bool,
    ) -> Result<EndInside> {
        // UNPORTED(topology.face_p4): SmFace::FindVertexSector
        // Proof (unreachable): the ReadOnly view serves queries that only make caches, and
        // 0 hits in the green difftest sweep show none met this; Mutable and the B-rep
        // impls resolve it.
        Err(SolidError::unported(
            "SmFace::FindVertexSector",
            "topology.face_p4",
        ))
    }
    fn edge_curve_on_classify(
        &mut self,
        k: &Kernel,
        face: O,
        edge: O,
        edge_param: f64,
        curve: &Curve,
        interval: &Extent1d,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<EndInside> {
        let unresolved = || {
            // DISPATCH GAP: the adapter cannot resolve the face or edge handle to its
            // `Brep` entity (`ClassGeometry::topology_entity`).
            SolidError::unported("SmFace::EdgeCurveOnClassify", "query.face_p1")
        };
        let (b, f) = resolve_face(self.0, face).ok_or_else(unresolved)?;
        let Some(e) = same_brep_edge(self.0, b, edge).ok_or_else(unresolved)?? else {
            return Ok(EndInside::default());
        };
        let mut copy = b.clone_standing_for_self()?;
        edge_curve_on_classify_in(
            k,
            &mut copy,
            f,
            e,
            edge_param,
            curve,
            interval,
            direction,
            src_zone_tol_3d,
            uv_space_okay,
            face_index,
        )
    }
    fn point_classify(
        &mut self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        use_uv: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        let geometry = self.0;
        let (b, f) = resolve_face(geometry, face).ok_or_else(unresolved_uv)?;
        let mut pc = point_class.map_objects(&mut |o| {
            geometry
                .topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_uv)
        })?;
        // read-only topology: a UV trim the walk would create is `Unported`
        let r = qf2::point_classify_prepared(
            k,
            b,
            f,
            uv,
            &mut pc,
            point_classify_options(src_zone_tol_3d, do_xsects, use_uv),
        );
        *point_class =
            pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_uv))?;
        r
    }
    fn point_3d_classify(
        &mut self,
        k: &Kernel,
        face: O,
        point: Point3,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        let geometry = self.0;
        let (b, f) = resolve_face(geometry, face).ok_or_else(unresolved_3d)?;
        let mut copy = b.clone_standing_for_self()?;
        point_3d_classify_in(
            k,
            geometry,
            &mut copy,
            b,
            f,
            point,
            src_zone_tol_3d,
            do_xsects,
            point_class,
        )
    }
}

/// The B-rep and face behind face handle `face` ([`ClassGeometry::topology_entity`]);
/// `None` for an adapter that cannot resolve it.
pub fn resolve_face<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    face: O,
) -> Option<(&Brep, FaceId)> {
    match geometry.topology_entity(face)? {
        (b, EntityRef::Face(f)) => Some((b, f)),
        _ => None,
    }
}

/// The edge behind edge handle `edge` when it is one of B-rep `b`'s: `Some(None)` for
/// an edge of another B-rep (no edge use on a face of `b`), `None` for a handle the
/// adapter cannot resolve.
pub fn same_brep_edge<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    b: &Brep,
    edge: O,
) -> Option<Result<Option<EdgeId>>> {
    let (edge_brep, entity) = geometry.topology_entity(edge)?;
    let EntityRef::Edge(e) = entity else {
        return Some(Err(SolidError::invalid_input(
            OP_FACE,
            "edge class object not an edge",
        )));
    };
    Some(Ok(core::ptr::eq(b, edge_brep).then_some(e)))
}

/// [`qf1::edge_curve_on_classify`] of face `f` of `b` (an edge of another B-rep has no
/// edge use on this face: not inside, no problem, as upstream's edge use walk finds).
#[allow(clippy::too_many_arguments)]
pub fn edge_curve_on_classify_in(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    e: EdgeId,
    edge_param: f64,
    curve: &Curve,
    interval: &Extent1d,
    direction: OrientType,
    src_zone_tol_3d: f64,
    uv_space_okay: bool,
    face_index: Option<u64>,
) -> Result<EndInside> {
    let class = qf1::edge_curve_on_classify(
        k,
        b,
        f,
        Some(e),
        curve,
        &qf1::EdgeCurveOnOptions {
            edge_param,
            curve_interval: *interval,
            curve_orientation: direction,
            curve_tolerance: src_zone_tol_3d,
            uv_space_okay,
            face_index,
        },
    )?;
    Ok(EndInside {
        inside: class.inside,
        possible_problem: class.possible_problem,
    })
}

/// The error of a `Point3DClassify` whose face or classified entity the adapter
/// cannot resolve.
pub fn unresolved_3d() -> SolidError {
    // DISPATCH GAP: the adapter cannot resolve the face handle to its `Brep` face
    // (`ClassGeometry::topology_entity`) or a classified entity back to a handle.
    SolidError::unported("SmFace::Point3DClassify", "query.face_p1")
}

/// The error of a `PointClassify` whose face or classified entity the adapter cannot
/// resolve.
pub fn unresolved_uv() -> SolidError {
    // DISPATCH GAP: the adapter cannot resolve the face handle to its `Brep` face
    // (`ClassGeometry::topology_entity`) or a classified entity back to a handle.
    SolidError::unported("SmFace::PointClassify", "query.face_p2")
}

/// `PointClassify(uv, sSrcZoneTol3d, bDoXSects, bUseUV, pc)`'s arguments (the others
/// at their defaults).
pub fn point_classify_options(
    src_zone_tol_3d: f64,
    do_xsects: bool,
    use_uv: bool,
) -> qf2::PointClassifyOptions<'static> {
    qf2::PointClassifyOptions {
        src_zone_tol_3d,
        do_boundary_intersections: do_xsects,
        use_uv_classification: use_uv,
        ..qf2::PointClassifyOptions::default()
    }
}

/// [`qf1::point_3d_classify`] of face `f` on `work` (the face's B-rep `b`, or a copy
/// of it), its classification handed back in the caller's handles
/// ([`ClassGeometry::topology_handle_in`] of `b`). `point_class` holds what the
/// classification wrote also when it fails, as upstream's.
#[allow(clippy::too_many_arguments)]
fn point_3d_classify_in<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    work: &mut Brep,
    b: &Brep,
    f: FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    do_xsects: bool,
    point_class: &mut PointClassification<O>,
) -> Result<()> {
    let mut pc = point_class.map_objects(&mut |o| {
        geometry
            .topology_entity(o)
            .map(|(_, e)| e)
            .ok_or_else(unresolved_3d)
    })?;
    let r = qf1::point_3d_classify(
        k,
        work,
        f,
        point,
        src_zone_tol_3d,
        do_xsects,
        &mut pc,
        qf1::Point3dClassifyOptions::default(),
    );
    *point_class =
        pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_3d))?;
    r
}

/// Not upstream (tangency-labs/solidcore#3339): whether edge handle `edge` is a seam, an
/// edge with the same face on both sides (`topology::edge::face_on_both_sides`); `false`
/// for a handle the adapter does not resolve to a B-rep edge.
fn seam_edge<O: ClassObject>(geometry: &impl ClassGeometry<O>, edge: O) -> Result<bool> {
    let Some((b, EntityRef::Edge(e))) = geometry.topology_entity(edge) else {
        return Ok(false);
    };
    for f in edge::faces(b, e, None)? {
        if edge::face_on_both_sides(b, e, f)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not upstream (#27212): what one curve and one seam edge are compared under in
/// [`SeamProofs`]: the classification's curve (its handle), the seam edge, and the
/// intersection tolerance the run is proved within. The edge's curve and interval are
/// those of the edge handle over the geometry `CleanupAndValidate` reads, which it does not
/// change.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeamRun<O> {
    /// The handle of the classification's curve (`None` only for a classification with no
    /// curve, which `AreCoincidentMaybe` refuses before it asks).
    pub curve: Option<O>,
    /// The seam edge.
    pub edge: O,
    /// The radius the run is proved within.
    pub tolerance: f64,
}

/// Not upstream (#27212): the stretches of curves proved to run along seam edges
/// ([`Curve::proved_near`]) during one `CleanupAndValidate`, which asks the same question
/// of a growing interval, and the stretches whose proof failed.
///
/// `CleanupAndValidate` removes one interval that passes `AreCoincidentMaybe` per pass and
/// starts again from the first interval. Where an intersection curve runs a hair beside a
/// seam (a torus cut by a plane 1e-5 beside its axis, beside two of its meridians), each
/// removal joins the next interval to the first, and the seam test of
/// `AreCoincidentMaybe` (#3339) proved the first interval, now longer, from its start
/// again. The proof bisects the curve into pieces until each lies within the tolerance,
/// and a curve 1e-5 from a seam at a tolerance of 2e-5 needs many: the passes cost the
/// square of the number of intervals, and a run longer than the proof's piece limit
/// (`MAX_PIECES`) failed after the limit on every pass, so the cut's time grew with the
/// torus's size.
///
/// Every point of a stretch proved within the tolerance of the edge's curve stays so, so
/// a run is proved by its parts that no stretch recorded for the same curve, edge and
/// tolerance covers: only those gaps are proved, each recorded as soon as it is, merged
/// with the stretches it meets (the stretches of a run are kept apart). A run no stretch
/// meets is proved whole, as before. A gap whose proof failed is recorded too, and a later
/// run whose gaps hold it is not proved, without proving again (not proving is always an
/// allowed answer: it proves nothing). A run that is not a finite interval of positive
/// length is proved whole and nothing is recorded.
///
/// A run proved in parts is proved where the whole might have run past the piece limit:
/// such a run is now taken as coincident with the seam in `CleanupAndValidate`, as a
/// shorter one always was. The other callers of `AreCoincidentMaybe` keep no record and
/// prove each run whole, so for a run that long they can still find it not proved.
#[derive(Debug)]
pub struct SeamProofs<O> {
    /// The stretches proved, each with what it was proved under.
    pub stretches: Vec<(SeamRun<O>, Extent1d)>,
    /// The stretches whose proof failed, each with what it was asked under.
    pub failed: Vec<(SeamRun<O>, Extent1d)>,
}

impl<O> Default for SeamProofs<O> {
    fn default() -> Self {
        Self {
            stretches: Vec::new(),
            failed: Vec::new(),
        }
    }
}

impl<O: ClassObject> SeamProofs<O> {
    /// Whether every point of `curve` over `interval` lies within `run.tolerance` of
    /// `edge` over its interval ([`Curve::proved_near`], no end balls), proving only the
    /// parts `proofs` does not already hold for `run` and recording what it proves and
    /// what it fails to. With no `proofs`, or a run that is not a finite interval of
    /// positive length, the whole run is proved.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::proved_near`] (the kernel's cancellation).
    pub fn proved_near(
        proofs: Option<&mut Self>,
        k: &Kernel,
        run: SeamRun<O>,
        (curve, interval): (&Curve, &Extent1d),
        (edge, edge_interval): (&Curve, &Extent1d),
    ) -> Result<bool> {
        let whole =
            |of: &Extent1d| curve.proved_near(k, of, edge, edge_interval, run.tolerance, &[]);
        let Some(proofs) = proofs else {
            return whole(interval);
        };
        let (a, b) = (interval.min(), interval.max());
        // written so that a NaN end is proved whole, as an inside-out or empty run is
        if !(a.is_finite() && b.is_finite() && a < b) {
            return whole(interval);
        }
        for gap in proofs.gaps(run, a, b) {
            let failed_inside = proofs.failed.iter().any(|(seen, held)| {
                *seen == run && gap.min() <= held.min() && held.max() <= gap.max()
            });
            if failed_inside {
                return Ok(false);
            }
            if !whole(&gap)? {
                proofs.failed.push((run, gap));
                return Ok(false);
            }
            proofs.record(run, gap.min(), gap.max());
        }
        proofs.record(run, a, b);
        Ok(true)
    }

    /// The parts of `[a, b]` (finite, `a < b`) that no stretch recorded for `run` covers,
    /// in order.
    fn gaps(&self, run: SeamRun<O>, a: f64, b: f64) -> Vec<Extent1d> {
        // the run's stretches, in order (kept apart: none meets another)
        let mut held: Vec<(f64, f64)> = self
            .stretches
            .iter()
            .filter(|(seen, _)| *seen == run)
            .map(|(_, held)| (held.min(), held.max()))
            .collect();
        held.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut gaps = Vec::new();
        let mut from = a;
        for (c, d) in held {
            if d < from {
                continue;
            }
            if c > b {
                break;
            }
            if c > from {
                gaps.push(Extent1d::from_min_max(from, c));
            }
            from = max2(from, d);
        }
        if from < b {
            gaps.push(Extent1d::from_min_max(from, b));
        }
        gaps
    }

    /// Records `[lo, hi]` (finite, proved) for `run`, merged with the stretches it meets.
    fn record(&mut self, run: SeamRun<O>, lo: f64, hi: f64) {
        let (mut from, mut to) = (lo, hi);
        self.stretches.retain(|(seen, held)| {
            let meets = *seen == run && held.max() >= lo && held.min() <= hi;
            if meets {
                from = min2(from, held.min());
                to = max2(to, held.max());
            }
            !meets
        });
        self.stretches.push((run, Extent1d::from_min_max(from, to)));
    }
}

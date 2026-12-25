// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p3` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_corner::p3::ExecutiveErrorObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_intersector;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::intersect::surface_intersector::p4::PointIntersectionOptions;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::{Brep, EdgeId, EdgeuseId, Vertex, VertexId, VertexuseId};

use super::p1::check_seam_on;
use super::p1::check_seam_out;
use super::p1::evaluate_mate;
use super::p1::set_surface_closure;
use super::p1::FilStatus;
use super::p1::FilletBrep;
use super::p1::FilletCornerId;
use super::p1::FilletCornerType;
use super::p1::FilletEdgeType;
use super::p1::FilletErrorType;
use super::p1::FilletGeom;
use super::p1::FilletGeomId;
use super::p1::FilletGeomType;
use super::p1::FilletSolverId;
use super::p1::FilletVertex;
use super::p1::FilletVertexType;
use super::p2::{srf_srf_intersection, SrfSrfCurves, SrfSrfOptions};
use super::p4::set_edge_curve;
use super::p6::move_tsp;

pub const OP: &str = "blend::fillet_geom::p3";
pub const OP_MATE: &str = "blend::fillet_geom::p3::FilletBrep::calc_mate_geom";
pub const OP_CORNER_EDGE: &str = "blend::fillet_geom::p3::FilletBrep::calc_corner_edge_geom";
pub const OP_FIF: &str = "blend::fillet_geom::p3::FilletBrep::calc_edge_fillet_int_fillet";
pub const OP_RECALC: &str = "blend::fillet_geom::p3::FilletBrep::re_calc_fillet_geom";
pub const OP_SPLIT: &str = "blend::fillet_geom::p3::FilletBrep::topology_split";

/// The deepest nesting of `CalcMateGeom` -> `CalcCornerVertGeom` (a mate whose main
/// vertex is itself a mate). Upstream's corners nest it at most once.
pub const MAX_MATE_DEPTH: usize = 64;

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

pub const fn srf(i: usize) -> SrfIndex {
    if i == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    }
}

/// `smos_Min(a, b)`: `a < b ? a : b`.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// An offset surface as a [`Surface`] (a copy; its evaluations dispatch to the
/// offset, as upstream's virtual calls on the `SmOffsetSurface*` do).
pub fn offset_as_surface(s: &OffsetSurface) -> Surface {
    Surface::from(s.surface.clone())
}

/// The fillet intersector `ReCalcFilletGeom` traces with (no solution objects; the
/// current fillet geometry is a pseudo-B-rep geometry id).
pub type FilletIntersector<'s> = fillet_intersector::FilletIntersector<'s, 's, NoObject, FilletGeomId>;

/// Whether `c` is of a kind derived from `SmBSplineCurve` (`SM_CAST_PTR` succeeds):
/// a B-spline, `SmLine`, `SmEllipse`/`SmCircle`, `SmHyperbola` or `SmParabola`.
pub const fn is_b_spline_kind(c: &Curve) -> bool {
    matches!(
        c.kind(),
        CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
    )
}

impl FilletBrep {
    /// The intersection point of vertex use `vu` (what `sm_MoveTSP` reads of it).
    pub fn tsect_of(&self, vu: VertexuseId) -> Result<TsectPnt> {
        Ok(self.fillet_vertexuse(vu)?.tsect_pnt().clone())
    }

    /// [`FilletBrep::calc_mate_geom`] at mate nesting `depth` against the caller's
    /// solver store `solvers`: `main` computes the main vertex (`CalcCornerVertGeom`
    /// at `depth + 1`) and `rail_x_side` is the geometry solver's
    /// `FindIndexOfRailXSideEdgeuse`.
    ///
    /// # Errors
    ///
    /// As [`FilletBrep::calc_mate_geom`], with `main`'s and `rail_x_side`'s errors.
    #[allow(clippy::too_many_arguments)]
    pub fn calc_mate_geom_with<S>(
        &mut self,
        k: &Kernel,
        v: VertexId,
        target: &mut Brep,
        solvers: &mut [S],
        depth: usize,
        main: impl FnOnce(&mut Self, &mut Brep, &mut [S], VertexId) -> Result<()>,
        rail_x_side: impl FnOnce(&mut [S], &Brep, FilletSolverId, EdgeuseId) -> Result<usize>,
    ) -> Result<()> {
        if depth >= MAX_MATE_DEPTH {
            return Err(invalid(
                OP_MATE,
                "mate vertices nested deeper than MAX_MATE_DEPTH",
            ));
        }

        // our mate (which is the 'real' fillet vertex) must be done first.
        let main_fv = self.fillet_vertex(v)?.mate(0).ok_or_else(|| {
            Failure::new(
                OP_MATE,
                BlendFailure::FilletSetUpInvalid(FilletSetUp::MateMainVertex),
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        if !self.fillet_vertex(main_fv)?.is_processed() {
            // upstream ignores this status; fork 9b7cd48 passes it on (SER)
            main(self, target, solvers, main_fv)?;
        }
        if !self.fillet_vertex(main_fv)?.is_processed() {
            return Ok(());
        }

        // Calculating Main's geom can cause us to be calculated also.
        if self.fillet_vertex(v)?.is_processed() {
            return Ok(());
        }

        // Just work from the first FilletGeom.
        let geoms = self.vertex_fillet_geoms(v)?;

        // check state - at least 1 railEdge must be connected to this vertex
        let fillet_geom = *geoms.first().ok_or_else(|| defect(OP_MATE, MATE_NO_RAIL))?;

        // We have to figure out which rail of the FilletGeom we're on.
        let other_side_eu = match self.fillet_vertex(main_fv)?.point_class_object() {
            None => return Ok(()),
            Some(EntityRef::Edgeuse(eu)) => eu,
            Some(_) => {
                return Err(invalid(
                    OP_MATE,
                    "main vertex classification object is not an edge use",
                ))
            }
        };

        let solver_id = self
            .geom(fillet_geom)?
            .fillet_solver()
            .ok_or_else(|| broken_link(OP_MATE, GEOM_NO_SOLVER))?;
        let rail_index = rail_x_side(solvers, target, solver_id, other_side_eu)?;
        let rail_index = 1 - rail_index; // We're on the opposite rail.

        let main_vtx_use = self
            .vu_at_rail_end(main_fv, Some(fillet_geom), None, None)?
            .ok_or_else(|| invalid(OP_MATE, "main vertex without a rail-end vertex use"))?;
        let uv = self
            .fillet_vertexuse(main_vtx_use)?
            .tsect_pnt()
            .uv_pos(srf(rail_index));

        if self
            .vu_at_rail_end(v, Some(fillet_geom), None, None)?
            .is_none()
        {
            return Ok(());
        }

        let face = match self.fillet_vertex(v)?.point_class_object() {
            Some(EntityRef::Face(f)) => f,
            None => return Err(broken_link(OP_MATE, VERTEX_NOT_CLASSIFIED)),
            Some(_) => return Err(invalid(OP_MATE, "classification object is not a face")),
        };

        // compute sPnt = pFace->Surface(sUV), use ExtendedSurface as needed
        let pnt = evaluate_mate(k, target, face, uv)?;

        // set mate outputs
        let fv = self.fillet_vertex_mut(v)?;
        fv.set_original_uv(uv);
        self.set_vertex_point(v, pnt)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// Not upstream (solidcraft#37076): the edge between two fillets that meet at a slight
    /// turn, where the intersector found no curve through both its ends. The fillets are
    /// tangent to one smooth face, and so to each other, where the edge starts on it. Where that
    /// face bends there (a flat top running on into a round), two curves of the fillets'
    /// intersection cross at the start, and the trace leaves along the other one; the fillets
    /// part so slowly beside it that a trace from the far end can miss it too. The edge is then
    /// the curve on one fillet joining the two points, where it is proved to lie on the other
    /// within `tol` ([`lifted_trim`]). `None` where it is not proved with either fillet first.
    ///
    /// # Errors
    ///
    /// A cancellation or an unported callee: any other failure to draw or prove the curve is no
    /// curve.
    ///
    /// [`lifted_trim`]: crate::blend::blend_corner::proved_trim::lifted_trim
    pub fn line_on_both_fillets(
        &self,
        k: &Kernel,
        [start, end]: [VertexId; 2],
        [surface1, surface2]: [&Surface; 2],
        tol: f64,
    ) -> Result<Option<SrfSrfCurves>> {
        for (swapped, on, across) in [(false, surface1, surface2), (true, surface2, surface1)] {
            let (curve_3d, uv, lifted) =
                match self.line_on_one_fillet(k, [start, end], on, across, tol) {
                    Ok(Some(found)) => found,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Ok(None) | Err(_) => continue,
                };
            let (uv_curve1, uv_curve2) = if swapped { (lifted, uv) } else { (uv, lifted) };
            return Ok(Some(SrfSrfCurves {
                curve_3d: Some(curve_3d),
                uv_curve1: Some(uv_curve1),
                uv_curve2: Some(uv_curve2),
            }));
        }
        Ok(None)
    }

    /// [`Self::line_on_both_fillets`] drawn on the fillet surface `on`: the curve, its trim there
    /// and its trim proved on `across`.
    fn line_on_one_fillet(
        &self,
        k: &Kernel,
        [start, end]: [VertexId; 2],
        on: &Surface,
        across: &Surface,
        tol: f64,
    ) -> Result<Option<(Curve, Curve, Curve)>> {
        let drawn = super::p4::create_uv_curve(k, self, start, end, false, on, tol)?;
        let Some(uv) = drawn.uv_curve1 else {
            return Ok(None);
        };
        let curve = if let Some(curve) = drawn.curve_3d {
            curve
        } else {
            let domain = on.natural_uv_domain_with_nurb(k)?;
            on.lift_curve(k, &domain, &uv, &uv.natural_interval(), tol / 10.0, false)?
                .curve
        };
        let span = curve.natural_interval();
        for (t, vertex) in [(span.min(), start), (span.max(), end)] {
            let off = curve
                .evaluate_point(k, t)?
                .distance(self.vertex_point(vertex)?);
            if off.is_nan() || off > tol {
                return Ok(None);
            }
        }
        let lifted = crate::blend::blend_corner::proved_trim::lifted_trim(k, across, &curve, tol)?;
        Ok(lifted.map(|lifted| (curve, uv, lifted)))
    }
}

/// Where `t` goes in the ascending `params`, or `None` when it lies within `tol` of one of
/// them (`ReCalcFilletGeom`'s sort of the rail-end points by their parameter on the edge).
pub fn sorted_insert_index(params: &[f64], t: f64, tol: f64) -> Option<usize> {
    for (kk, &p) in params.iter().enumerate() {
        if (t - p).abs() < tol {
            return None;
        } else if t < p {
            return Some(kk);
        }
    }
    Some(params.len())
}

/// Where a piece of a closed solver edge's geometry starts when it runs across the edge's
/// seam (#17016), else `None`. `ends` holds each rail end's parameter on the edge, its edge
/// use's orientation and whether its rail is a main rail (not one split off it). The start is
/// the least parameter of a main rail's start (an edge use of the same orientation); the
/// geometry wraps when any rail end of the opposite orientation, split-off rails' too, lies
/// before it.
pub fn seam_wrap_start(ends: &[(f64, OrientType, bool)]) -> Option<f64> {
    let start = ends
        .iter()
        .filter(|(_, orientation, main)| *main && *orientation == OrientType::Same)
        .map(|(t, _, _)| *t)
        .reduce(f64::min)?;
    let wraps = ends
        .iter()
        .any(|(t, orientation, _)| *orientation == OrientType::Opposite && *t < start);
    wraps.then_some(start)
}

/// A defect ([`BlendFailure::Defect`]) with the status `SM_ERR` of the `SER` it replaces.
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// A defect ([`BlendFailure::Defect`]) of an object the kernel built and that is not
/// there, with the status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// The drop of a fillet-by-fillet edge's end vertex (`at_end`: its end, else its start)
/// onto the edge's curve within `tolerance` that did not succeed: the drop's error kept as
/// the cause (`SM_ERR`), or for a drop that found no point,
/// [`BlendFailure::FilletEndOffIntersectionCurve`].
#[track_caller]
pub fn end_drop_failed<T>(drop: Result<T>, at_end: bool, tolerance: f64) -> SolidError {
    match drop {
        Err(cause) => Failure::new(
            OP_FIF,
            BlendFailure::Defect {
                why: END_DROP_FAILED,
            },
        )
        .caused_by(cause)
        .into_error(),
        Ok(_) => SolidError::blend(
            OP_FIF,
            BlendFailure::FilletEndOffIntersectionCurve { at_end, tolerance },
        ),
    }
}

/// Why no rail ends at a mate vertex.
const MATE_NO_RAIL: &str = "no rail of a fillet geometry ends at the mate vertex, though the \
     kernel makes a mate vertex at a rail's end";
/// Why a fillet geometry has no solver.
pub const GEOM_NO_SOLVER: &str = "the fillet geometry has no solver, though every geometry is \
     made by its solver and keeps it";
/// Why a fillet vertex has no classification object.
const VERTEX_NOT_CLASSIFIED: &str = "the fillet vertex has no classification object, though \
     the kernel takes the vertex's type from what it classified the vertex to";
/// Why a fillet edge has no corner.
pub const FE_NO_CORNER: &str = "the fillet edge has no corner, though the corner-edge calculations \
     run only on edges a corner made, which keep that corner";
/// Why a fillet edge has no primary edge use.
pub const FE_NO_PRIMARY_EU: &str = "a fillet edge has no primary edge use, though the kernel makes \
     every fillet edge with its edge uses";
/// Why an edge use has no mate.
pub const EU_NO_MATE: &str = "an edge use of a fillet edge has no mate, though the kernel makes the \
     edge uses of a fillet edge in mated pairs";
/// Why an edge use of a fillet-by-fillet edge has no geometry.
pub const EU_NO_GEOM: &str = "an edge use of the fillet-by-fillet edge has no fillet geometry, \
     though a corner makes such an edge between two geometries and sets one on each use";
/// Why a fillet edge has no vertex.
pub const FE_NO_VERTEX: &str = "a fillet edge has no vertex at an end, though the kernel builds \
     every fillet edge between two fillet vertices";
/// Why a fillet geometry has no fillet surface.
pub const GEOM_NO_SURFACE: &str = "the fillet geometry has no fillet surface, though the solver \
     gives every geometry its surface before a corner's edges are calculated";
/// Why no corner was passed with a fillet-by-fillet edge.
pub const CORNER_NOT_PASSED: &str = "no corner was passed for the fillet-by-fillet edge, though the \
     corner-edge dispatch passes the edge's own corner";
/// Why the intersection of two fillet surfaces failed.
pub const FILLETS_INTERSECTION_FAILED: &str = "the intersection of the two fillet surfaces of the \
     fillet-by-fillet edge failed; the intersection's error is the cause and decides the class";
/// Why the drop of an end vertex onto the fillet-by-fillet curve failed.
pub const END_DROP_FAILED: &str = "the drop of an end vertex of the fillet-by-fillet edge onto its \
     curve failed; the drop's error is the cause and decides the class";
/// Why a fillet edge's curve is gone after it was checked.
pub const FE_CURVE_GONE: &str = "the fillet edge's curve is not there, though it was just found to \
     be a B-spline curve";
/// Why an edge use has no UV trim curve.
pub const EU_NO_UV_CURVE: &str = "an edge use of the fillet-by-fillet edge has no UV trim curve, \
     though the intersection that made the edge's 3D curve made its curve on each fillet \
     surface with it";
/// Why a corner fillet's geometry has no reference curve.
pub const NO_REF_CURVE: &str = "a corner fillet's geometry is recalculated with no reference curve, \
     though the corner passes the curve its fillet follows";
/// Why the solver's edge has no curve.
pub const SOLVER_EDGE_NO_CURVE: &str = "the edge the solver blends has no curve, though the solver \
     made its offset surfaces along that curve";
/// Why a solver lacks an edge use.
pub const SOLVER_NO_EU: &str = "the solver lacks one of its two edge uses, though every solver is \
     made on the two edge uses of the edge it blends";
/// Why a solver's edge use has no UV trim curve.
pub const SOLVER_EU_NO_UV_CURVE: &str = "neither use of the edge the solver blends has a UV trim \
     curve, though that edge trims the faces the rail ends' UV points lie on";
/// Why a geometry has no rail.
pub const GEOM_NO_RAIL: &str = "the fillet geometry has no rail at that index, though the solver \
     makes every geometry with its two rails";
/// Why a rail does not have two edge uses.
pub const RAIL_NOT_TWO_USES: &str = "a rail of the fillet geometry does not have exactly two edge \
     uses, though the kernel makes every rail with a mated pair";
/// Why a rail end has no single foot on the solver's curve.
pub const RECALC_NO_FOOT: &str = "the closest-point solve of a rail end on the solver's curve did \
     not return exactly one point, though one closest point over the curve's bounded interval \
     always exists";
/// Why the one solution checked is not there.
pub const RECALC_CHECKED_SOLUTION: &str = "the solve's one solution is not there, though its count \
     was just checked to be one";
/// Why a curve evaluation has no derivative.
pub const NO_FIRST_DERIVATIVE: &str = "the curve's evaluation succeeded but returned no first \
     derivative, though the evaluator returns every order asked for";
/// Why no use of a rail is at its end vertex.
pub const RAIL_END_NO_VU: &str = "no use of the rail is at the rail's end vertex, though the vertex \
     was taken from that rail";
/// Why a closed rail has no other use at its end vertex.
pub const RAIL_END_NO_OTHER_VU: &str = "the rail's end vertex has no other use at a rail's end, \
     though a rail whose use there is not reversed is closed, and meets the vertex twice";
/// Why the solver's edge has no vertex at an end.
pub const SOLVER_EDGE_NO_VERTEX: &str = "the edge the solver blends has no vertex at that end, though \
     every edge of the body has its two end vertices";
/// Why a vertex has no corner.
pub const VERTEX_NO_CORNER: &str = "the end vertex of the solver's edge has no corner, though a \
     geometry is split only at a corner, which the executive records at that vertex";
/// Why a referenced side edge use has no geometry.
pub const REF_EU_NO_GEOM: &str = "a side edge use the geometry refers to has no fillet geometry, \
     though a geometry refers only to edge uses its geometry was set on";
/// Why a caller without a corner table changes a corner.
pub const NO_CORNER_TABLE: &str = "a caller without corners asked to change a corner, though a \
     split changes a corner only after finding it at a vertex, which no such caller has";

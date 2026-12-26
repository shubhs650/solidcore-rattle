// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_geom::p3::*;
pub(crate) use ::solidcore_blend3::blend::fillet_geom::p3::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_corner::p3::{ExecutiveErrorObject, FilletCorner};
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_intersector;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, FilletSurfaceGenerator};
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

use super::p1::{
    check_seam_on, check_seam_out, evaluate_mate, set_surface_closure, CornerLookup, FilStatus,
    FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType, FilletGeom,
    FilletGeomId, FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType,
};
use super::p2::{srf_srf_intersection, SrfSrfCurves, SrfSrfOptions};
use super::p4::set_edge_curve;
use super::p6::move_tsp;

/// `sFI.DoPointIntersection(crContext, sTsectPnts, bExtendBefore, bExtendAfter,
/// pOptMarchDir, NULL, &dTolerance, &dAngTol, ...)`: writes each point's curve
/// parameter (negative when it is not on the traced curve).
///
/// The points are copied into the intersector's point arena, the inherited driver
/// runs with the `SmFilletIntersector` overrides
/// ([`fillet_intersector::FilletIntersector::do_point_intersection`], stepping through
/// `solver` as `IntersectorSolver`; `FlushCurve` stores into `pseudo`), and every
/// point is copied back whatever the result (the error is returned after the copy).
fn do_point_intersection(
    fi: &mut FilletIntersector<'_>,
    solver: &mut dyn FilletSolverOps,
    pseudo: &mut FilletBrep,
    k: &Kernel,
    tsect_pnts: &mut [TsectPnt],
    opts: &PointIntersectionOptions,
) -> Result<()> {
    use crate::blend::fillet_solver::p4::IntersectorSolver;

    let ids: Vec<_> = tsect_pnts
        .iter()
        .map(|p| fi.base.base.alloc_point(p.clone()))
        .collect();
    let trace = [
        fi.base.base.surface(SrfIndex::First),
        fi.base.base.surface(SrfIndex::Second),
    ];
    let r = match IntersectorSolver::new(solver, trace) {
        Ok(mut is) => fi
            .do_point_intersection(&mut is, pseudo, k, &ids, opts)
            .map(|_| ()),
        Err(e) => Err(e),
    };
    for (p, &id) in tsect_pnts.iter_mut().zip(&ids) {
        p.clone_from(fi.base.base.point(id)?);
    }
    r
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend4: Sized {
    fn re_calc_fillet_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &Brep,
        is_analytic_fillet: bool,
        opt_march_dir: Option<Vec3>,
        opt_ref_curve: Option<&Curve>,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn re_calc_fillet_geom_through(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &Brep,
        is_analytic_fillet: bool,
        opt_march_dir: Option<Vec3>,
        opt_ref_curve: Option<&Curve>,
        ends: [Option<&TsectPnt>; 2],
    ) -> Result<()>;
}

impl FilletBrepInBlend4 for FilletBrep {
    /// `SmFilletGeom::ReCalcFilletGeom(bIsAnalyticFillet, pOptMarchDir, pOptRefCurve)`:
    /// recreates geometry `g`'s fillet surface through all of its rail ends. The
    /// processed rail-end points (not mates or extended-edge-use ends) are projected
    /// onto the reference curve (`opt_ref_curve` for a corner fillet; else the target
    /// edge of the solver's first edge use: its 3D curve for a tangent roll-over, its
    /// edge uses' UV trim curves otherwise), sorted by that parameter without
    /// duplicates, and the fillet is traced through them (an analytic cone or torus
    /// when `is_analytic_fillet`); then the cross-section edges are recomputed and the
    /// geometry is processed. `solver` is `g`'s solver.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without a reference curve, edge curve, rail or UV trim
    /// curve; `SM_ERR` for a rail without two edge uses or a point that does not
    /// project to exactly one curve point, or when the traced curve misses a point;
    /// [`SolidError::InvalidInput`] where upstream dereferences `NULL` (no solver, edge
    /// use, offset surface, vertex use); those of `SetupOffsetValues`, the offset
    /// evaluation and the curve solve; those of the analytic fillets' `Unported`
    /// callees (`blend.fillet_solver_p2`).
    fn re_calc_fillet_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &Brep,
        is_analytic_fillet: bool,
        opt_march_dir: Option<Vec3>,
        opt_ref_curve: Option<&Curve>,
    ) -> Result<()> {
        self.re_calc_fillet_geom_through(
            k,
            g,
            solver,
            target,
            is_analytic_fillet,
            opt_march_dir,
            opt_ref_curve,
            [None, None],
        )
    }

    /// [`FilletBrep::re_calc_fillet_geom`] through `ends` as well: sections the
    /// geometry runs through before its first rail-end point (`ends[0]`) and after its
    /// last (`ends[1]`). Not upstream (#2406): a rail end on
    /// an End's plane (an extended-edge-use end) gives the trace no point, as upstream,
    /// so a geometry traced again up to such an End runs through the End's section
    /// there.
    ///
    /// # Errors
    /// As [`FilletBrep::re_calc_fillet_geom`].
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
    fn re_calc_fillet_geom_through(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &Brep,
        is_analytic_fillet: bool,
        opt_march_dir: Option<Vec3>,
        opt_ref_curve: Option<&Curve>,
        ends: [Option<&TsectPnt>; 2],
    ) -> Result<()> {
        let [end_before, end_after] = ends;
        // the rail-end points with the End's sections before and after them
        let with_ends = |pnts: Vec<TsectPnt>| -> Vec<TsectPnt> {
            end_before
                .cloned()
                .into_iter()
                .chain(pnts)
                .chain(end_after.cloned())
                .collect()
        };
        let skip_before = usize::from(end_before.is_some());
        let geom = self.geom(g)?;
        if geom.fillet_solver().is_none() {
            return Err(invalid(OP_RECALC, "fillet geometry without solver"));
        }
        let geom_type = geom.fillet_geom_type();

        let mut b3d_test = true;
        let mut curve: &Curve;
        if geom_type == FilletGeomType::CornerFillet {
            curve = opt_ref_curve.ok_or_else(|| broken_link(OP_RECALC, NO_REF_CURVE))?;
        } else {
            if geom_type != FilletGeomType::TangentRollover {
                b3d_test = false;
            }
            let eu0 = solver
                .solver()
                .edgeuse(0)?
                .ok_or_else(|| invalid(OP_RECALC, "solver without first edge use"))?;
            let e = eu1::edge(target, eu0)?
                .ok_or_else(|| invalid(OP_RECALC, "solver edge use without edge"))?;
            curve = target
                .edge(e)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_RECALC, SOLVER_EDGE_NO_CURVE))?;
        }
        let ivl = curve.natural_interval();

        let is_closed_solver_edge =
            geom_type != FilletGeomType::CornerFillet && curve.is_closed(k, &ivl, 0.0)?;

        let off = |s: &dyn FilletSolverOps, i: usize| -> Result<OffsetSurface> {
            s.solver()
                .surface(i)?
                .map(|slot| slot.surface.clone())
                .ok_or_else(|| invalid(OP_RECALC, "solver without offset surface"))
        };
        let surf1 = off(&*solver, 0)?;
        let surf2 = off(&*solver, 1)?;
        let mut domain1 = surf1.surface.natural_uv_domain_with_nurb(k)?;
        let mut domain2 = surf2.surface.natural_uv_domain_with_nurb(k)?;
        let tolerance = solver.solver().approx_tol_3d;
        let ang_tol = solver.solver().ang_tol_rad;
        let scale = ivl.length();

        let surf_closure1 = set_surface_closure(k, &offset_as_surface(&surf1), &domain1)?;
        let surf_closure2 = set_surface_closure(k, &offset_as_surface(&surf2), &domain2)?;

        let mut tsect_pnts: Vec<VertexuseId> = Vec::new();
        let mut proj_params: Vec<f64> = Vec::new();
        // each rail-end point's parameter on the solver edge, its edge use's
        // orientation (the rail's start or end) and whether its rail is a main rail (not one
        // split off it), in the order met, on a closed solver edge
        let mut projected: Vec<(f64, OrientType, bool)> = Vec::new();
        for jj in 0..2usize {
            if !b3d_test {
                let eu_on_surf = solver
                    .solver()
                    .edgeuse(jj)?
                    .ok_or_else(|| broken_link(OP_RECALC, SOLVER_NO_EU))?;
                curve = eu1::uv_trim_curve(target, eu_on_surf)?
                    .0
                    .ok_or_else(|| broken_link(OP_RECALC, SOLVER_EU_NO_UV_CURVE))?;
            }

            let geom = self.geom(g)?;
            let mut all_rails = vec![geom.rail(jj)];
            let others = if jj == 0 {
                &geom.other_rails1
            } else {
                &geom.other_rails2
            };
            all_rails.extend(others.iter().copied().map(Some));

            for (rail_index, rail) in all_rails.into_iter().enumerate() {
                let rail = rail.ok_or_else(|| broken_link(OP_RECALC, GEOM_NO_RAIL))?;
                let fil_eus = self.brep().edge(rail)?.edgeuses.clone();
                if fil_eus.len() != 2 {
                    return Err(defect(OP_RECALC, RAIL_NOT_TWO_USES));
                }
                for eu in fil_eus {
                    let vu = self
                        .brep()
                        .edgeuse(eu)?
                        .vertexuse
                        .ok_or_else(|| invalid(OP_RECALC, "edge use without vertex use"))?;
                    let fv = self
                        .brep()
                        .vertexuse(vu)?
                        .vertex
                        .ok_or_else(|| invalid(OP_RECALC, "vertex use without vertex"))?;
                    let fv = self.fillet_vertex(fv)?;
                    if fv.status() == FilStatus::Unprocessed
                        || fv.fillet_vertex_type() == FilletVertexType::Mate
                        || fv.fillet_vertex_type() == FilletVertexType::RailXExtendedEdgeuse
                    {
                        continue;
                    }

                    let tol = EFF_ZERO;
                    let mut tsect = self.fillet_vertexuse(vu)?.tsect_pnt().clone();
                    let mut uv = tsect.uv_pos(SrfIndex::First);
                    if check_seam_out(surf1.base_surface(), &mut uv, tol, surf_closure1) {
                        *tsect.uv_pos_mut(SrfIndex::First) = uv;
                    }
                    let mut uv = tsect.uv_pos(SrfIndex::Second);
                    if check_seam_out(surf2.base_surface(), &mut uv, tol, surf_closure2) {
                        *tsect.uv_pos_mut(SrfIndex::Second) = uv;
                    }
                    self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&tsect);

                    let pnt = if b3d_test {
                        // Do a 3D test
                        if tsect.point_type == IntersectionPointType::Unknown
                            || tsect.crv_pos().is_undef()
                        {
                            let uv_pt = tsect.uv_pos(SrfIndex::First);
                            if uv_pt.x == -BIG_DOUBLE || uv_pt.y == -BIG_DOUBLE {
                                continue;
                            }
                            solver.setup_offset_values(&tsect, None)?;
                            let p = solver
                                .solver_mut()
                                .surface_mut(0)?
                                .ok_or_else(|| invalid(OP_RECALC, "solver without offset surface"))?
                                .surface
                                .surface
                                .evaluate_point_extending(k, uv_pt)?;
                            *tsect.crv_pos_mut() = p;
                            self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&tsect);
                        }
                        tsect.crv_pos()
                    } else {
                        // Do a 2D test
                        let uv = tsect.uv_pos(srf(jj));
                        let p = Point3::new(uv.x, uv.y, 0.0);
                        if p.x == -BIG_DOUBLE || p.y == -BIG_DOUBLE {
                            continue;
                        }
                        p
                    };

                    let solutions = curve.global_point_solve::<NoObject>(
                        k,
                        &ivl,
                        SolverOperation::Minimize,
                        pnt,
                        tol,
                        SolutionRequested::Single,
                        &GlobalPointSolveOptions::default(),
                    )?;
                    if solutions.len() != 1 {
                        return Err(defect(OP_RECALC, RECALC_NO_FOOT));
                    }
                    let mut t = solutions
                        .get(0)
                        .ok_or_else(|| defect(OP_RECALC, RECALC_CHECKED_SOLUTION))?
                        .start
                        .param(0)?;

                    if ivl.is_value_on_boundary(t, EFF_ZERO).0 {
                        let pv = curve.evaluate(k, t, 1, true, true)?;
                        let (p0, p1) = match pv.as_slice() {
                            [p0, p1, ..] => (*p0, *p1),
                            _ => return Err(defect(OP_RECALC, NO_FIRST_DERIVATIVE)),
                        };
                        let adjustment = line_closest_point(p0, p1, pnt);
                        t += adjustment;
                    }

                    if b3d_test
                        && is_closed_solver_edge
                        && ivl.is_value_on_boundary(t, EFF_ZERO).0
                        && eu1::orientation(self.brep(), eu)? == OrientType::Opposite
                    {
                        t = ivl.max();
                    }

                    if let Some(index_of_insert) =
                        sorted_insert_index(&proj_params, t, EFF_ZERO_SQRT * scale)
                    {
                        proj_params.insert(index_of_insert, t);
                        self.fillet_vertexuse_mut(vu)?
                            .tsect_pnt_mut()
                            .curve_parameter = -BIG_DOUBLE;
                        tsect_pnts.insert(index_of_insert, vu);
                    }

                    if is_closed_solver_edge {
                        let orientation = eu1::orientation(self.brep(), eu)?;
                        projected.push((t, orientation, rail_index == 0));
                    }
                } // end loop on both edgeuses of this rail
            } // end loop on all rails on this side
        } // end loop on both main rails, sorting SmTsectPnts

        // Not upstream (#17016): on a closed solver edge the geometry runs forward along the
        // edge from its start (its main rails' starts, the edge uses of the same orientation)
        // to its end, through the rails split off them in order. When a rail's end lies
        // before that start (the main rails' own, or, once they are split, the last split-off
        // rail's, which ends the geometry), the geometry runs across the edge's seam, and
        // each point before the start lies past the seam: one period on. Upstream sorts such
        // points by their parameter as they are (moving only an end exactly on the seam, and
        // only in the 3D test), so the last piece of a round
        // split by rollover, which ends at the seam, was traced from the seam the long way
        // round to its start and its rails trimmed to a negative interval. A 2D test drops
        // the end to the edge's UV trim curve from its section's UV point, so it lands near
        // the seam, not on it. The points are first sorted as upstream does, as they are met,
        // so a geometry that fails part way (a missing rail, an offset that cannot be set up)
        // leaves them as upstream does; only a geometry that wraps then has its points before
        // the start moved after the others.
        if is_closed_solver_edge {
            if let Some(start) = seam_wrap_start(&projected) {
                // the points before the start lie one period on: after the others, in the
                // order they are sorted in (each lies past every point from the start on)
                let (past_seam, from_start): (Vec<_>, Vec<_>) = tsect_pnts
                    .iter()
                    .copied()
                    .zip(proj_params.iter().copied())
                    .partition(|(_, t)| *t < start);
                tsect_pnts = from_start
                    .into_iter()
                    .chain(past_seam)
                    .map(|(vu, _)| vu)
                    .collect();
            }
        }

        let mut fillet_created = false;
        let exact_classes = k.fixes.fillet_exact_round_classes
            || matches!(solver.solver().fsg, Some(FilletSurfaceGenerator::Conic));
        if exact_classes
            && is_analytic_fillet
            && geom_type != FilletGeomType::TangentRollover
            && !tsect_pnts.is_empty()
        {
            // Not upstream (WR-669, the SolidCraft fork's tangency-labs/smlib@b5f2867 and
            // 7ac037e): rebuilt exactly by the round's class (`ClassifyExactBlend`,
            // `CalcExactFilletGeom(.., this, TRUE)`); errors are passed on
            let tsects = with_ends(
                tsect_pnts
                    .iter()
                    .map(|&vu| Ok(self.fillet_vertexuse(vu)?.tsect_pnt().clone()))
                    .collect::<Result<Vec<TsectPnt>>>()?,
            );
            let first = tsects
                .first()
                .ok_or_else(|| invalid(OP_RECALC, "no rail-end point"))?;
            let tried = solidcore_kernel::attempts::begin("blend.recalc_exact");
            let blend = crate::blend::fillet_exact::classify_exact_blend(solver, k, target, first)?;
            fillet_created = crate::blend::fillet_exact::calc_exact_fillet_geom(
                solver,
                k,
                target,
                self,
                &blend,
                &tsects,
                Some(g),
                true,
            )?;
            if fillet_created {
                tried.built();
            } else {
                tried.none("not an exact class: traced");
            }
        } else if !exact_classes
            && is_analytic_fillet
            && geom_type != FilletGeomType::TangentRollover
        {
            // Create analytics (the solver reads copies of the vertex uses' points)
            let tsects = with_ends(
                tsect_pnts
                    .iter()
                    .map(|&vu| Ok(self.fillet_vertexuse(vu)?.tsect_pnt().clone()))
                    .collect::<Result<Vec<TsectPnt>>>()?,
            );
            let cone =
                FilletSolver::calc_cone_fillet_geom(solver, k, target, self, &tsects, Some(g));
            fillet_created = match ignored(cone)? {
                Some(()) => true,
                None => ignored(FilletSolver::calc_torus_fillet_geom(
                    solver,
                    k,
                    target,
                    self,
                    &tsects,
                    Some(g),
                ))?
                .is_some(),
            };
        }

        if !fillet_created {
            let fi_surf1 = offset_as_surface(&off(&*solver, 0)?);
            let fi_surf2 = offset_as_surface(&off(&*solver, 1)?);
            solver.setup_offset_extension(k, &fi_surf1, &mut domain1)?;
            solver.setup_offset_extension(k, &fi_surf2, &mut domain2)?;
            // Setup FilletIntersector
            let mut fi =
                FilletIntersector::new(k, &fi_surf1, &domain1, &fi_surf2, &domain2, Some(g))?;

            let mut extend_before = false;
            let mut extend_after = false;
            let fs = solver.solver();
            if fs.first_fillet_geom()? == g {
                extend_before = fs.extend_before;
            }
            if fs.last_fillet_geom()? == g {
                extend_after = fs.extend_after;
            }

            let march_dir = if let Some(d) = opt_march_dir {
                d
            } else {
                let rail0 = self
                    .geom(g)?
                    .rail(0)
                    .ok_or_else(|| invalid(OP_RECALC, "fillet geometry without rail"))?;
                if self.brep().edge(rail0)?.curve.is_some() {
                    edge::end_tangent(k, self.brep(), rail0, true)?
                } else {
                    let first = *tsect_pnts
                        .first()
                        .ok_or_else(|| invalid(OP_RECALC, "no rail-end point"))?;
                    self.fillet_vertexuse(first)?.tsect_pnt().crv_deriv()
                }
            };

            let mut success = true;
            let mut done_checking_seams = false;
            let mut i_try = 0;

            while !done_checking_seams {
                let mut pnts = with_ends(
                    tsect_pnts
                        .iter()
                        .map(|&vu| self.fillet_vertexuse(vu).map(|r| r.tsect_pnt().clone()))
                        .collect::<Result<Vec<_>>>()?,
                );
                let traced = do_point_intersection(
                    &mut fi,
                    &mut *solver,
                    self,
                    k,
                    &mut pnts,
                    &PointIntersectionOptions {
                        extend_before_start: extend_before,
                        extend_after_end: extend_after,
                        start_direction: Some(march_dir),
                        end_direction: None,
                        approx_tol_3d: Some(tolerance),
                        ang_tol_rad: Some(ang_tol),
                    },
                );
                // the points are the vertex uses' SmTsectPnts upstream (written in
                // place even when the call fails): copy them back before SER(eStat)
                for (&vu, p) in tsect_pnts.iter().zip(pnts.iter().skip(skip_before)) {
                    self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(p);
                }
                traced?;

                success = true;
                for &vu in tsect_pnts.iter().skip(1) {
                    if self.fillet_vertexuse(vu)?.tsect_pnt().curve_parameter < 0.0 {
                        success = false;
                        break;
                    }
                }
                if success {
                    break; // Break out of while not bDoneCheckingSeams
                }

                i_try += 1;
                let last_tsp_idx = tsect_pnts.len().saturating_sub(1);
                // Not upstream (#17016): on a closed solver edge the points are in the order
                // the geometry runs, exactly: by their parameter along the edge, a piece that
                // crosses the edge's seam taking its points past the seam one period on (above).
                // A point on a closed surface's seam then only needs its UV moved to the
                // seam's other side; upstream's sm_MoveTSP would also reorder it by the traced
                // curve's tangent at the first point, whose sense need not be the march's (the
                // tangent the intersector reports runs either way along the curve), and so
                // put a piece's seam end before its start.
                // sm_CheckSeamOn(pSurf, sTsectPnts[i]->UVPos(which), ..) takes the UV by
                // reference: a point on a seam moves to the other side in the vertex
                // use's own SmTsectPnt, which the next DoPointIntersection try traces
                let on_seam =
                    |fb: &mut Self, s: &OffsetSurface, i: usize, which: SrfIndex, closure| {
                        let vu = *tsect_pnts
                            .get(i)
                            .ok_or_else(|| invalid(OP_RECALC, "no rail-end point"))?;
                        let uv = fb
                            .fillet_vertexuse_mut(vu)?
                            .tsect_pnt_mut()
                            .uv_pos_mut(which);
                        Ok::<_, SolidError>(check_seam_on(
                            &offset_as_surface(s),
                            uv,
                            tolerance,
                            closure,
                        ))
                    };
                // case 1 .. 4 fall through to the next when not on a seam
                if i_try == 1 {
                    if on_seam(self, &off(&*solver, 0)?, 0, SrfIndex::First, surf_closure1)? {
                        if !is_closed_solver_edge {
                            // fork 9b7cd48 passes this on (SER)
                            move_tsp(&mut tsect_pnts, 0, last_tsp_idx, |vu| self.tsect_of(*vu))?;
                        }
                        continue;
                    }
                    i_try += 1;
                }
                if i_try == 2 {
                    if on_seam(
                        self,
                        &off(&*solver, 0)?,
                        last_tsp_idx,
                        SrfIndex::First,
                        surf_closure1,
                    )? {
                        if !is_closed_solver_edge {
                            // fork 9b7cd48 passes this on (SER)
                            move_tsp(&mut tsect_pnts, last_tsp_idx, 0, |vu| self.tsect_of(*vu))?;
                        }
                        continue;
                    }
                    i_try += 1;
                }
                if i_try == 3 {
                    if on_seam(self, &off(&*solver, 1)?, 0, SrfIndex::Second, surf_closure2)? {
                        if !is_closed_solver_edge {
                            // fork 9b7cd48 passes this on (SER)
                            move_tsp(&mut tsect_pnts, 0, last_tsp_idx, |vu| self.tsect_of(*vu))?;
                        }
                        continue;
                    }
                    i_try += 1;
                }
                if i_try == 4
                    && on_seam(
                        self,
                        &off(&*solver, 1)?,
                        last_tsp_idx,
                        SrfIndex::Second,
                        surf_closure2,
                    )?
                {
                    if !is_closed_solver_edge {
                        // fork 9b7cd48 passes this on (SER)
                        move_tsp(&mut tsect_pnts, last_tsp_idx, 0, |vu| self.tsect_of(*vu))?;
                    }
                    continue;
                }
                // case 4 without a seam, and default: that's all.
                done_checking_seams = true;
            } // end while not bDoneCheckingSeams

            if !success {
                let mut missed = 0;
                for &vu in tsect_pnts.iter().skip(1) {
                    if self.fillet_vertexuse(vu)?.tsect_pnt().curve_parameter < 0.0 {
                        missed += 1;
                    }
                }
                return Err(SolidError::blend(
                    OP_RECALC,
                    BlendFailure::TraceMissesRailEnd {
                        missed,
                        points: tsect_pnts.len(),
                    },
                ));
            }
        } // end if Not bFilletCreated

        self.calc_cross_sections(k, g, solver.solver(), target)?;
        self.geom_mut(g)?.status = FilStatus::Processed;
        Ok(())
    }
}

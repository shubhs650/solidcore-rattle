// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_corner::p2::*;
pub(crate) use ::solidcore_blend3::blend::fillet_corner::p2::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, test_g1_continuity,
};
use crate::blend::fillet_corner::p1::{
    create_planar_surface, create_srf_of_revolution, fillet_radius,
};
use crate::blend::fillet_corner::p3::{
    move_vertexuse, primary_eu, set_vertex_point, CornerEnv, CornerPatchEnv, FilletCorner,
    FilletExecutiveData,
};
use crate::blend::fillet_corner::topology::{corner_input, no_original_face, set_up};
use crate::blend::fillet_custom_solver::SurfaceId;
use crate::blend::fillet_executive::p3::{ErrorInfo, FilletExecutive};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletGeomId,
    FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_geom::p1::{FilletErrorType, SplitHints};
use crate::blend::fillet_geom::p2::{srf_srf_intersection, SrfSrfOptions};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_section::section::{GnSectionFsg, GN_DEFAULT_THUMBWEIGHT};
use crate::blend::fillet_solver::p1::{
    FilletExecutiveRef, FilletSolver, FilletSolverType, FilletSurfaceGenerator,
    FilletSurfaceGeneratorType,
};
use crate::blend::fillet_standard_solver::p1::{FilletLaw, VariableRadiusFs};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerPatchMiss, FilletSetUp, SolverFailure};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::ObjectHandle;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};
use std::collections::BTreeMap;

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part4: Sized {
    fn make_analytic_corner_surface(&mut self, env: &mut CornerEnv<'_>) -> Result<bool>;
    fn make_analytic_corner_surface_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<bool>;
    #[allow(clippy::too_many_lines)]
    fn analytic_corner_surface(&mut self, env: &mut CornerPatchEnv<'_, '_>) -> Result<bool>;
}

impl FilletCornerInBlend4Part4 for FilletCorner {
    /// `SmFilletCorner::MakeAnalyticCornerSurface`: when the corner's three or four
    /// fillet edge curves can be filled by an analytic surface, makes it and adds it to
    /// the corner's surfaces (`true`). Corners touching a blend-curve fillet, a cubic
    /// rail-rail interpolation or a variable-radius fillet get none. A chamfer corner
    /// gets a plane (three edges) or a bilinear patch (four), and its non-linear edges
    /// are recomputed as intersections with it; a corner with a rail-rail interpolating
    /// edge gets a surface of revolution about it, or else a variable-radius fillet
    /// ([`FilletCorner::make_variable_radius_fillet`]); any other gets a sphere through
    /// its arcs, or else a constant-radius fillet (`MakeConstantRadiusFillet`).
    ///
    /// Upstream returns `SmBoolean` but exits through `SER` / `NER`, whose non-zero
    /// status its caller reads as `TRUE` although no surface was added. Here a failing
    /// upstream status is `Ok(false)` (no surface is added), so the caller builds the
    /// Coons patch (WR-254).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] where upstream dereferences `NULL` (a primary edge
    /// use, fillet solver, surface generator, start vertex or intersection curve);
    /// [`SolidError::Unported`] (`MakeConstantRadiusFillet`, unit
    /// `blend.fillet_corner_p1`); [`SolidError::Cancelled`],
    /// [`SolidError::PortInvariant`], a certificate past its work budget, and every
    /// error that carries no upstream status (such as [`SolidError::NotFound`] for an
    /// entity the corner names but the B-reps lack): none is read as a made surface.
    fn make_analytic_corner_surface(&mut self, env: &mut CornerEnv<'_>) -> Result<bool> {
        env.with_patch_env(|env| self.make_analytic_corner_surface_with(env))
    }

    /// [`FilletCorner::make_analytic_corner_surface`] against any [`CornerPatchEnv`].
    ///
    /// A failing upstream status is `Ok(false)` (WR-254); every other error is passed
    /// on.
    ///
    /// # Errors
    /// As [`FilletCorner::make_analytic_corner_surface`].
    fn make_analytic_corner_surface_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<bool> {
        match self.analytic_corner_surface(env) {
            Ok(made) => Ok(made),
            // `return sErr` / `return SM_ERR_NULL_POINTER` as an SmBoolean: no surface
            // was added, so they read as FALSE (upstream reads TRUE; WR-254). A
            // certificate past its work budget carries a status but is work given up.
            Err(e) if e.upstream_status().is_some() && !e.is_not_certified() => Ok(false),
            // `Unported`, `Cancelled`, `InvalidInput`, `PortInvariant`, and every error
            // whose `upstream_status()` is `None` (`NotFound`, `Degenerate`, ...): no
            // surface was added either, and none of them is an upstream FALSE to patch
            // over, so they are passed on.
            Err(e) => Err(e),
        }
    }

    /// [`FilletCorner::make_analytic_corner_surface`] with its `SER` / `NER` exits as
    /// errors.
    #[allow(clippy::too_many_lines)]
    fn analytic_corner_surface(&mut self, env: &mut CornerPatchEnv<'_, '_>) -> Result<bool> {
        const OP: &str = OP_ANALYTIC;
        // no work - Vertex does not have exactly 3 or 4 edges
        let total_edges = self.edges.len();
        if !(3..=4).contains(&total_edges) {
            return Ok(false);
        }

        // no work - quit if FilletVertex is connected to any BlendCurve FilletEdge
        for &fillet_edge in &self.edges {
            let prim_eu = primary_eu(env.pseudo, fillet_edge, OP)?;
            if let Some(fillet_geom) = env.pseudo.fillet_edgeuse(prim_eu)?.fillet_geom() {
                let fs = solver_ref(env, fillet_geom, OP)?;
                let fsg = fs
                    .fillet_surface_generator()
                    .ok_or_else(|| invalid(OP, "fillet solver without surface generator"))?;
                if fsg.fillet_surface_generator_type() == FilletSurfaceGeneratorType::BlendCurve {
                    // corner is not analytic when connected to a BlendCurve
                    return Ok(false);
                }
            }
        }

        let mut create_surf_of_revo = false;
        let mut curves: Vec<Curve> = Vec::new();
        let mut plane_pnts: Vec<Point3> = Vec::new();
        let mut major_arc_index = 0usize;

        // for every FilletEdge connected to this FilletVertex: check the FilletEdge
        // types, and gather the start points (chamfer), the major arc (rail-rail
        // interpolation) and the curves
        for (ii, &fillet_edge) in self.edges.iter().enumerate() {
            let fe = env.pseudo.fillet_edge(fillet_edge)?;
            if self.chamfer {
                // corner will be planar - depends on FilletEdges being given in CCW order
                // about Vertex - order sets the surface normal direction
                let start = edge::start_vertex(env.pseudo.brep(), fillet_edge)?
                    .ok_or_else(|| invalid(OP, "fillet edge without start vertex"))?;
                plane_pnts.push(env.pseudo.vertex_point(start)?);
            } else if fe.fillet_edge_type() == FilletEdgeType::RailRailInterpolation {
                // can't make analytics for CUBIC_RAIL_RAIL_INTERPOLATE case
                if fe.status() == FilStatus::CubicRailRailInterpolate {
                    return Ok(false); // Unable to create analytic
                }
                // otherwise - let the last FilletEdge seen by the Major Arc for a
                // SurfOfRevolution
                create_surf_of_revo = true;
                major_arc_index = ii;
            } else {
                // quit if any FilletEdge is a VariableRadius Fillet
                let prim_eu = primary_eu(env.pseudo, fillet_edge, OP)?;
                if let Some(fillet_geom) = edgeuse_or_mate_geom(env.pseudo, prim_eu, OP)? {
                    // fs->GetSolverType() is virtual: the concrete solver's type
                    let i = solver_of_geom(env, fillet_geom, OP)?;
                    let solver_type = env
                        .solvers
                        .solver_type(i)
                        .ok_or_else(|| invalid(OP, "fillet solver id not in the solver table"))??;
                    if solver_type == FilletSolverType::VariableRadius {
                        return Ok(false);
                    }
                }
            }

            // gather all connected FilletEdge->Curves - quit if any edge is not a
            // BSplineCurve
            let curve = env
                .pseudo
                .brep()
                .edge(fillet_edge)?
                .curve
                .as_ref()
                .ok_or_else(|| no_curve(OP, fillet_edge, SM_ERR))?;
            // Not Nurbs??
            if !is_b_spline_kind(curve) {
                return Err(SolidError::blend_at(
                    OP,
                    BlendFailure::CornerPatchNotMade(CornerPatchMiss::CurveNotBSpline {
                        kind: curve.kind().name(),
                    }),
                    EntityRef::Edge(fillet_edge),
                ));
            }
            curves.push(curve.clone());
        }

        let surface = if self.chamfer {
            // Create a 'planar' surface - SmPlane for 3pts, SmBSpline BilinearSurface
            // for 4 pts
            let Some(surface) = soft(create_planar_surface(
                env.k,
                &plane_pnts,
                self.approx_tol_3d,
            ))?
            else {
                return Ok(false);
            };

            // Re-compute geometry of each edge (the curves gathered above, one for each
            // edge in order: each edge's curve is still the one gathered when it is reached,
            // as the loop changes only the edge it is at)
            for (&fillet_edge, curve) in self.edges.iter().zip(&curves) {
                let prim_eu = primary_eu(env.pseudo, fillet_edge, OP)?;

                // skip FilletEdges which are linear
                if ignored(curve.is_line(env.k, 10, self.approx_tol_3d))?
                    .flatten()
                    .is_some()
                {
                    continue; // No need to recompute the edge
                }

                // Delete FilletEdge->Curve and UVTrimCurve
                set_edge_curve(env.pseudo.brep_mut(), fillet_edge, None)?;

                // Intersect FilletCorner->plane with FilletEdge->Surface
                let fe = env.pseudo.fillet_edge(fillet_edge)?;
                let (fillet_surface, approx_tol, ang_tol) = if fe.fillet_edge_type()
                    == FilletEdgeType::RailRailInterpolation
                {
                    // Get original face surface
                    // (NER on a fillet edge without its original face)
                    let orig_face = fe
                        .original_face()
                        .ok_or_else(|| no_original_face(OP, fillet_edge))?;
                    let s = env.target.face(orig_face)?.surface.clone();
                    (
                        s.ok_or_else(|| no_surface(OP, orig_face)),
                        face_p2::tolerance(env.target, orig_face)?,
                        30.0 * PI / 180.0,
                    )
                } else {
                    let fillet_geom = env
                        .pseudo
                        .fillet_edgeuse(prim_eu)?
                        .fillet_geom()
                        .ok_or_else(|| invalid(OP, "fillet edge use without fillet geometry"))?;
                    let fs = solver_ref(env, fillet_geom, OP)?;
                    (
                        env.pseudo
                            .geom(fillet_geom)?
                            .fillet_surface(None)?
                            .cloned()
                            .ok_or_else(|| no_fillet_surface(OP, fillet_geom, fillet_edge)),
                        fs.this_approx_tol_3d(),
                        fs.this_ang_tol_rad(),
                    )
                };
                let fillet_surface = fillet_surface?;

                let start_v = edge::start_vertex(env.pseudo.brep(), fillet_edge)?
                    .ok_or_else(|| invalid(OP, "fillet edge without start vertex"))?;
                let end_v = edge::other_vertex(env.pseudo.brep(), fillet_edge, Some(start_v))?
                    .ok_or_else(|| invalid(OP, "fillet edge without other vertex"))?;
                let start_pnt = env.pseudo.vertex_point(start_v)?;
                let end_pnt = env.pseudo.vertex_point(end_v)?;
                let mut dir = end_pnt - start_pnt;

                // intersect
                let r = srf_srf_intersection(
                    env.k,
                    Some(start_pnt),
                    Some(end_pnt),
                    Some(&mut dir),
                    None,
                    &fillet_surface,
                    &surface,
                    approx_tol,
                    ang_tol,
                    SrfSrfOptions {
                        skip_two_pnts_intersection: false,
                        ref_point: None,
                        closed_by_start_direction: false,
                        heading_side_only: false,
                    },
                )?;

                // (pUVCurve2 is deleted)
                let new_3d_curve = r
                    .curve_3d
                    .ok_or_else(|| invalid(OP, "intersection without curve"))?;
                set_edge_curve(env.pseudo.brep_mut(), fillet_edge, Some(new_3d_curve))?;
                env.pseudo
                    .set_edgeuse_uv_curve(prim_eu, r.uv_curve1, true, true)?;
            }
            surface
        } else if create_surf_of_revo {
            // create SurfOfRevolution to fill Loop of BoundaryEdges - if possible
            match soft(create_srf_of_revolution(
                env.k,
                &curves,
                major_arc_index,
                self.approx_tol_3d,
            ))? {
                Some(s) => s,
                None => {
                    // when SurfOfRevolution could not be found to fill Boundary Curves
                    // try to convert it to a variable-radius fillet to achive better G1
                    // continuity.
                    match soft(self.make_variable_radius_fillet_with(env))? {
                        Some(s) => s,
                        // when both tries fail - quit
                        None => return Ok(false),
                    }
                }
            }
        } else {
            // Try to create a sphere that fills boundary sCurves to within tolerance
            match soft(BSplineSurface::create_sphere_from_arcs(
                env.k,
                &curves,
                self.approx_tol_3d,
            ))? {
                Some(r) => Surface::from(r.sphere),
                None => {
                    // When a Sphere could not be found to fill Boundary Curves try to
                    // convert it to a constant-radius fillet.
                    match soft(self.make_constant_radius_fillet_with(env))? {
                        Some(s) => s,
                        // when both tries fail - quit
                        None => return Ok(false),
                    }
                }
            }
        };

        // save newSurface
        self.surfaces.push(surface);

        // all done
        Ok(true)
    }
}

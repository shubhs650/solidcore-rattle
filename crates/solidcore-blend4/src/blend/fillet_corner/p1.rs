// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::p1::*;
pub(crate) use ::solidcore_blend2::blend::fillet_corner::p1::*;
pub(crate) use ::solidcore_blend3::blend::fillet_corner::p1::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::collections::BTreeMap;

use crate::blend::fillet_corner::p2::{
    is_b_spline_kind, no_cross_section_geom, no_curve, no_fillet_geom, no_fillet_surface,
    no_rail_curve, no_surface, patch_miss,
};
use crate::blend::fillet_corner::p3::{
    CornerEnv, CornerFilletBrep, CornerPatchEnv, ExecutiveErrorObject, FilletCorner,
    FilletCornerKind, FilletExecutiveData,
};
use crate::blend::fillet_corner::topology::{
    corner_input, no_original_face, set_up, shape_not_built,
};
use crate::blend::fillet_custom_solver::{InitialValues, JacobianLoad, OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletEdgeType, FilletErrorType, FilletGeomId,
    FilletGeomType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_section::section::{GnSectionFsg, GN_DEFAULT_THUMBWEIGHT};
use crate::blend::fillet_solver::p1::{
    FilletExecutiveRef, FilletSolver, FilletSolverOps, FilletSolverType, FilletSurfaceGenerator,
    FilletSurfaceGeneratorType,
};
use crate::blend::fillet_standard_solver::p1::{
    constant_radius_is_kind_of, ConstantRadiusFs, VariableRadiusFs, CONSTANT_RADIUS_FS_TYPE,
};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{p2 as curve2, Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerPatchMiss, CornerShape, FilletSetUp, SolverFailure,
};
use crate::error::EntityRef;
use crate::error::{Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId,
};

use crate::blend::fillet_corner::g1::ignored;
pub(crate) use crate::blend::fillet_corner::g1::test_g1_continuity;
pub(crate) use crate::blend::fillet_corner::g1::NULL_DEREF;
pub(crate) use crate::blend::fillet_geom::p1::{check_seam_out, set_surface_closure};

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part2: Sized {
    fn make_constant_radius_fillet(&self, env: &mut CornerEnv<'_>) -> Result<Surface>;
    #[allow(clippy::too_many_lines)]
    fn make_constant_radius_fillet_with(
        &self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<Surface>;
}

impl FilletCornerInBlend4Part2 for FilletCorner {
    /// `SmFilletCorner::MakeConstantRadiusFillet`: a three-sided corner of cross
    /// sections whose shortest edge is a circular arc becomes a constant-radius fillet
    /// (the arc's radius) between the fillet surfaces of the two other edges: its rails
    /// run from the vertex opposite the arc (the start of the edge before it) to the
    /// arc's two ends, its centre line from the opposite point's projection onto the
    /// arc's axis to the arc's centre. The rails' curves (the second reversed) and the
    /// UV trim curves of their mates replace those of the two other edges and their
    /// primary edge uses; the new fillet surface is returned.
    ///
    /// # Errors
    ///
    /// [`BlendFailure::CornerPatchNotMade`] (`SM_ERR`, unable to convert) for a corner that
    /// is not three-sided ([`CornerPatchMiss::ConstantRadiusNotThreeSides`]) or has an edge
    /// that is not a cross section ([`CornerPatchMiss::ConstantRadiusSideNotCrossSection`]),
    /// a shortest edge that is not an arc ([`CornerPatchMiss::ConstantRadiusBaseNotArc`]),
    /// surface generators of different types or blend scales
    /// ([`CornerPatchMiss::ConstantRadiusGeneratorsDiffer`],
    /// [`CornerPatchMiss::ConstantRadiusBlendCurvesDiffer`]), a linear generator
    /// ([`CornerPatchMiss::ConstantRadiusLinearGenerator`]), a point that does not project
    /// exactly once onto a fillet surface ([`CornerPatchMiss::ConstantRadiusFootNotUnique`]),
    /// or a failed `ReCalcFilletGeom` ([`CornerPatchMiss::ConstantRadiusReSolveFailed`], its
    /// error kept as the cause); `SM_ERR_NULL_POINTER` for a missing fillet geometry
    /// ([`FilletSetUp::CrossSectionGeom`]), fillet surface
    /// ([`SolverFailure::FilletGeomWithoutSurface`]) or rail curve
    /// ([`FilletSetUp::RailCurve`]); those of the projections, the centre line, the evaluation
    /// and the reversals; [`SolidError::InvalidInput`] where upstream dereferences
    /// `NULL` (a vertex, curve, primary edge use, mate, vertex use, solver, surface
    /// generator, the solver of an unknown generator type, the new fillet surface) or
    /// indexes `m_vEdges[9999]` (no edge length below `SM_BIG_DOUBLE`).
    fn make_constant_radius_fillet(&self, env: &mut CornerEnv<'_>) -> Result<Surface> {
        env.with_patch_env(|env| self.make_constant_radius_fillet_with(env))
    }

    /// [`FilletCorner::make_constant_radius_fillet`] against any [`CornerPatchEnv`].
    ///
    /// # Errors
    /// As [`FilletCorner::make_constant_radius_fillet`].
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn make_constant_radius_fillet_with(
        &self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<Surface> {
        const OP: &str = OP_CONST_RAD;
        // Unable to convert: each exit names its miss
        let miss = |m: CornerPatchMiss| patch_miss(OP, m);
        let deref = || SolidError::invalid_input(OP, NULL_DEREF);

        // check state
        let total_edges = self.edges.len();
        if total_edges != 3 {
            return Err(miss(CornerPatchMiss::ConstantRadiusNotThreeSides)); // Unable to convert
        }

        // Find the shortest Edge.
        let vertex_of = |b: &Brep, e: EdgeId| edge::vertex(b, e)?.ok_or_else(deref);
        let other_of =
            |b: &Brep, e: EdgeId, v: VertexId| edge::other_vertex(b, e, Some(v))?.ok_or_else(deref);
        let mut found_index = 9999usize;
        let mut min_dist = BIG_DOUBLE;
        for (ii, &e) in self.edges.iter().enumerate() {
            if env.pseudo.fillet_edge(e)?.fillet_edge_type() != FilletEdgeType::CrossSection {
                // Unable to convert
                return Err(miss(CornerPatchMiss::ConstantRadiusSideNotCrossSection));
            }
            let v = vertex_of(env.pseudo.brep(), e)?;
            let other_v = other_of(env.pseudo.brep(), e, v)?;
            let leng = env
                .pseudo
                .vertex_point(v)?
                .distance(env.pseudo.vertex_point(other_v)?);
            if leng < min_dist {
                min_dist = leng;
                found_index = ii;
            }
        }

        let edge_at = |i: usize| {
            self.edges
                .get(i)
                .copied()
                .ok_or_else(|| SolidError::invalid_input(OP, NULL_DEREF))
        };
        let base_e = edge_at(found_index)?; // Shortest Edge
        let tol = self.approx_tol_3d;
        // SM_CAST_PTR(SmBSplineCurve, pBaseE->GetCurve()), then the virtual IsArc
        let base_arc = env
            .pseudo
            .brep()
            .edge(base_e)?
            .curve
            .clone()
            .filter(is_b_spline_kind)
            .ok_or_else(deref)?;
        // Determine the radius of fillet
        let Some((ref_frame, fillet_rad, _, _)) = base_arc.is_arc(env.k, 5, tol)? else {
            return Err(miss(CornerPatchMiss::ConstantRadiusBaseNotArc)); // Unable to convert
        };

        let edge0 = edge_at((found_index + total_edges - 1) % total_edges)?;
        let edge1 = edge_at((found_index + 1) % total_edges)?;
        let prim_of = |pseudo: &FilletBrep, e: EdgeId| {
            eu1::primary_edgeuse(pseudo.brep(), e)?.ok_or_else(deref)
        };
        let prim_eu0 = prim_of(env.pseudo, edge0)?;
        let fg0 = env
            .pseudo
            .fillet_edgeuse(prim_eu0)?
            .fillet_geom()
            .ok_or_else(|| no_cross_section_geom(OP, prim_eu0, SM_ERR_NULL_POINTER))?;
        let surface0 = env
            .pseudo
            .geom(fg0)?
            .fillet_surface(None)?
            .cloned()
            .ok_or_else(|| no_fillet_surface(OP, fg0, edge0))?;
        let prim_eu1 = prim_of(env.pseudo, edge1)?;
        let fg1 = env
            .pseudo
            .fillet_edgeuse(prim_eu1)?
            .fillet_geom()
            .ok_or_else(|| no_cross_section_geom(OP, prim_eu1, SM_ERR_NULL_POINTER))?;
        let surface1 = env
            .pseudo
            .geom(fg1)?
            .fillet_surface(None)?
            .cloned()
            .ok_or_else(|| no_fillet_surface(OP, fg1, edge1))?;

        // Create a temorary center curve
        let line_end = ref_frame.origin();
        let opposite_v = vertex_of(env.pseudo.brep(), edge0)?;
        let opposite_pnt = env.pseudo.vertex_point(opposite_v)?;
        let z_axis = ref_frame.z_axis();
        let t = line_closest_point(line_end, z_axis, opposite_pnt);
        let line_start = line_end + z_axis * t;
        let center_curve = Curve::from(Line::create_line_segment(3, line_start, line_end, None)?);

        // Drop both ends of base curve onto two fillets
        let drop_uv = |k: &Kernel, surface: &Surface, p: Point3| -> Result<Point2> {
            let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
            let solutions = surface.global_point_solve::<ObjectHandle>(
                k,
                None,
                &uv_domain,
                SolverOperation::Intersect,
                p,
                tol,
                None,
                SolutionRequested::All,
            )?;
            let [sol] = solutions.as_slice() else {
                return Err(miss(CornerPatchMiss::ConstantRadiusFootNotUnique {
                    solutions: solutions.len(),
                }));
            };
            Ok(Point2::new(sol.start.param(0)?, sol.start.param(1)?))
        };
        let v = vertex_of(env.pseudo.brep(), base_e)?;
        let uv = drop_uv(env.k, &surface0, env.pseudo.vertex_point(v)?)?;
        let other_v = other_of(env.pseudo.brep(), base_e, v)?;
        let other_uv = drop_uv(env.k, &surface1, env.pseudo.vertex_point(other_v)?)?;

        let fsg_of =
            |env: &CornerPatchEnv<'_, '_>, g: FilletGeomId| -> Result<FilletSurfaceGenerator> {
                let id = env.pseudo.geom(g)?.fillet_solver().ok_or_else(deref)?;
                usize::try_from(id.0)
                    .ok()
                    .and_then(|i| env.solvers.get(i))
                    .ok_or_else(|| {
                        SolidError::invalid_input(OP, "fillet solver id not in the solver table")
                    })?
                    .fillet_surface_generator()
                    .copied()
                    .ok_or_else(deref)
            };
        let fsg0 = fsg_of(env, fg0)?;
        let fsg1 = fsg_of(env, fg1)?;
        let fsg_type = fsg0.fillet_surface_generator_type();
        let mut max_continuity = 0u32;
        // a blend-curve generator is the fork's SmGnSectionFSG (WR-685): its
        // thumbweight, and its order as the continuity
        let mut thumbweight = GN_DEFAULT_THUMBWEIGHT;
        if fsg_type != fsg1.fillet_surface_generator_type() {
            return Err(miss(CornerPatchMiss::ConstantRadiusGeneratorsDiffer));
        }

        if fsg_type == FilletSurfaceGeneratorType::BlendCurve {
            thumbweight = fsg0.thumbweight().unwrap_or(thumbweight);
            let first_order = fsg0.continuity();
            if (thumbweight - fsg1.thumbweight().unwrap_or(f64::NAN)).abs() > EFF_ZERO
                || fsg1.continuity() != first_order
            {
                // Unable to convert
                return Err(miss(CornerPatchMiss::ConstantRadiusBlendCurvesDiffer));
            }
            let continuity = fsg1.continuity().unwrap_or(0);
            if continuity > max_continuity {
                max_continuity = continuity;
            }
        }

        // Make a constant radius fillet solver
        let fsg = match fsg_type {
            FilletSurfaceGeneratorType::Circular => {
                // the exact circle, not upstream's approximated arcs (WR-708)
                FilletSurfaceGenerator::circular(false, 1.0e-3, false, false)
            }
            FilletSurfaceGeneratorType::BlendCurve => {
                FilletSurfaceGenerator::GnSection(GnSectionFsg::new(
                    if max_continuity > 1 {
                        max_continuity as usize
                    } else {
                        2
                    },
                    thumbweight,
                ))
            }
            FilletSurfaceGeneratorType::Linear => {
                return Err(miss(CornerPatchMiss::ConstantRadiusLinearGenerator))
            }
            // no solver is made: pNewFS->SetFilletExecutive on NULL
            FilletSurfaceGeneratorType::Unknown | FilletSurfaceGeneratorType::Conic => {
                return Err(deref())
            }
        };
        // the temporary solver's identity: past the solver table
        let new_fs_id = FilletSolverId(
            u32::try_from(env.solvers.len())
                .map_err(|_| SolidError::invalid_input(OP, "solver table size"))?,
        );
        let mut new_fs = PlainConstantRadiusFs(ConstantRadiusFs::from_surfaces(
            env.k,
            env.pseudo,
            new_fs_id,
            tol * 0.1,
            10.0 * PI / 180.0,
            2.0 * PI / 180.0,
            [fillet_rad, fillet_rad],
            [
                (surface0.clone(), SurfaceId::Free(fg0.0)),
                (surface1.clone(), SurfaceId::Free(fg1.0)),
            ],
            [true, true],
        )?);
        new_fs.0.solver.set_fillet_surface_generator(Some(fsg));
        new_fs
            .0
            .solver
            .set_fillet_executive(Some(FilletExecutiveRef));
        crate::blend::fillet_solver::curve_blend_sih::inherit_executive_handler(
            &mut new_fs.0.solver,
            env.solvers,
        );
        let new_fg = new_fs.0.solver.first_fillet_geom()?;

        // Create two rails, one is along the pInterpolateEdge, the other one is along
        // the pOppositeFillet but reversed
        let rail0 = env
            .pseudo
            .make_fillet_edge(Some(opposite_v), Some(v), None)?;
        env.pseudo.geom_mut(new_fg)?.set_rail(0, Some(rail0));
        let rail1 = env
            .pseudo
            .make_fillet_edge(Some(opposite_v), Some(other_v), None)?;
        env.pseudo.geom_mut(new_fg)?.set_rail(1, Some(rail1));

        // Prepare for computing the fillet
        let mut eu0 = prim_of(env.pseudo, rail0)?;
        let mut eu1 = prim_of(env.pseudo, rail1)?;

        // Drop sOppositePnt onto both surfaces
        let opposite_uv = drop_uv(env.k, &surface0, opposite_pnt)?;
        let opposite_other_uv = drop_uv(env.k, &surface1, opposite_pnt)?;

        for (end, (uv0, uv1)) in [(opposite_uv, opposite_other_uv), (uv, other_uv)]
            .into_iter()
            .enumerate()
        {
            if end == 1 {
                let mate = |b: &Brep, eu: EdgeuseId| eu1::mate(b, eu)?.ok_or_else(deref);
                eu0 = mate(env.pseudo.brep(), eu0)?;
                eu1 = mate(env.pseudo.brep(), eu1)?;
            }
            for eu in [eu0, eu1] {
                let vu = env.pseudo.brep().edgeuse(eu)?.vertexuse.ok_or_else(deref)?;
                let tp = env.pseudo.fillet_vertexuse_mut(vu)?.tsect_pnt_mut();
                *tp.uv_pos_mut(SrfIndex::First) = uv0;
                *tp.uv_pos_mut(SrfIndex::Second) = uv1;
            }
        }

        env.pseudo
            .geom_mut(new_fg)?
            .set_fillet_geom_type(FilletGeomType::CornerFillet);
        // Compute marching direction for solver
        let mid_pnt = base_arc.evaluate_point(env.k, base_arc.natural_interval().evaluate(0.5))?;
        let march_dir = mid_pnt - opposite_pnt;
        // Unable to convert when the re-solve fails (its error is kept as the cause)
        re_solved(
            env.pseudo.re_calc_fillet_geom(
                env.k,
                new_fg,
                &mut new_fs,
                env.target,
                false,
                Some(march_dir),
                Some(&center_curve),
            ),
            || miss(CornerPatchMiss::ConstantRadiusReSolveFailed),
        )?;

        // EdgeUse current UVTrimCurves
        let rail_curve = |pseudo: &FilletBrep, e: EdgeId| -> Result<Curve> {
            pseudo
                .brep()
                .edge(e)?
                .curve
                .clone()
                .ok_or_else(|| no_rail_curve(OP, e))
        };
        let rail0_curve = rail_curve(env.pseudo, rail0)?;
        let mut rail1_curve = rail_curve(env.pseudo, rail1)?;
        let eu0_uv_trim_curve = env.pseudo.brep().edgeuse(eu0)?.uv_trim_curve.clone();
        let eu1_uv_trim_curve = env.pseudo.brep().edgeuse(eu1)?.uv_trim_curve.clone();

        // Clear EU UVTrimCurve ptrs to prevent deleting them at the wrong time
        for eu in [prim_eu0, prim_eu1, eu0, eu1] {
            env.pseudo.set_edgeuse_uv_curve(eu, None, false, false)?;
        }

        // Reset all geometry of corresponding edges: retrieve 3d & uv curves from rails,
        // delete them and replace them by new ones

        // move pRail0->Curve to pEdge0 (delete current pEdge0->Curve)
        set_edge_curve(env.pseudo.brep_mut(), rail0, None)?;
        let crv_ivl = rail0_curve.natural_interval();
        set_edge_curve(env.pseudo.brep_mut(), edge0, Some(rail0_curve))?;
        edge::set_interval(env.pseudo.brep_mut(), edge0, &crv_ivl)?;

        // move pRail1->Curve to pEdge1 (delete current pEdge1->Curve - reverse Rail1Curve
        // direction)
        set_edge_curve(env.pseudo.brep_mut(), rail1, None)?;
        let crv_ivl = rail1_curve.natural_interval();
        let crv_ivl = rail1_curve.reverse_parameterization(env.k, &crv_ivl)?;
        set_edge_curve(env.pseudo.brep_mut(), edge1, Some(rail1_curve))?;
        edge::set_interval(env.pseudo.brep_mut(), edge1, &crv_ivl)?;

        // move pEU0->UVTrimCurve to pPrimEU0 (delete current pPrimEU0->UVTrimCurve)
        env.pseudo
            .set_edgeuse_uv_curve(prim_eu0, eu0_uv_trim_curve, true, true)?;

        // move pEU1->UVTrimCurve to pPrimEU1 (delete current pPrimEU1->UVTrimCurve -
        // reverse UVTrimCurve direction)
        let mut eu1_uv_trim_curve = eu1_uv_trim_curve;
        if let Some(c) = eu1_uv_trim_curve.as_mut() {
            let uv_crv_ivl = c.natural_interval();
            c.reverse_parameterization(env.k, &uv_crv_ivl)?;
        }
        env.pseudo
            .set_edgeuse_uv_curve(prim_eu1, eu1_uv_trim_curve, true, true)?;

        env.pseudo
            .geom(new_fg)?
            .fillet_surface(None)?
            .cloned()
            .ok_or_else(deref)
    }
}

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part3: Sized {
    fn insert_intersection_topology_with_context(
        &self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        context: &mut impl CornerInsertionContext,
    ) -> Result<()>;
}

impl FilletCornerInBlend4Part3 for FilletCorner {
    /// `SmFilletCorner::InsertIntersectionTopology`: for a blending corner, registers
    /// the (empty) intersections of each face at the filleted vertex with each corner
    /// surface; then merges every fillet-B-rep edge of each corner edge on an original
    /// face (an edge of the executive's edge attribute with exactly one face) into
    /// that face of the target B-rep through the executive's topology intersector, and
    /// registers the (empty) intersection of the two faces' surfaces.
    ///
    /// `context` is the fillet executive (`GetFilletExecutive()`): its topology
    /// intersector (`RegisterExistingSSI`, `MergeCurveOnSurfaces`), its edge attribute
    /// (`m_pAttributeE`), the 780 marker attribute and `UpdateTopologyChanges`, with
    /// the curve and surface identities it retains.
    ///
    /// # Errors
    ///
    /// The first error of the context's operations, preserving earlier mutations;
    /// [`SolidError::InvalidInput`] where upstream dereferences `NULL` (a blending
    /// corner without vertex).
    fn insert_intersection_topology_with_context(
        &self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        context: &mut impl CornerInsertionContext,
    ) -> Result<()> {
        context.begin_corner()?;
        if self.blending {
            let vertex = self
                .vertex
                .ok_or_else(|| SolidError::invalid_input(OP_INSERT, NULL_DEREF))?;
            for face in vertex::faces(target, vertex)? {
                for (jj, surface) in self.surfaces.iter().enumerate() {
                    let surface_face = self.surface_faces.get(jj).copied();
                    context.register_blending_intersection(target, face, surface, surface_face)?;
                }
            }
        }
        for &rail in &self.edges {
            let record = pseudo.fillet_edge(rail)?;
            let Some(face) = record.original_face() else {
                continue;
            };
            let mapped = record.fillet_brep_edges();
            for &edge in &mapped {
                // Inserting the rails and side cuts can already have consumed
                // this edge. Check the live attribute before looking up its curve,
                // as the geometry insertion does.
                if !context.has_attribute_edge(edge)? {
                    continue;
                }
                let mut curve = context.capture_managed_curve(edge)?;
                let faces = context.managed_edge_faces(edge)?;
                let [managed_face] = faces.as_slice() else {
                    continue;
                };
                if mapped.len() == 1 {
                    curve = context.capture_pseudo_curve(pseudo, rail)?;
                }
                context.with_corner_face_scope(target, face, |context, target, marker| {
                    context.merge_corner_curve(pseudo, target, face, &curve, edge)?;
                    context.update_corner_topology(pseudo, target, marker, face)?;
                    let surface = context.capture_managed_surface(*managed_face)?;
                    context.register_bound_intersection(target, face, &surface)
                })?;
            }
        }
        Ok(())
    }
}

/// Retained dependencies of the native corner topology-insertion loop.
pub trait CornerInsertionContext {
    /// Actual curve authority captured before topology edits.
    type CurveBinding;
    /// Actual surface authority captured at its native getter position.
    type SurfaceBinding;
    /// Marker owned for one native face scope.
    type FaceMarker;
    /// Resolve the retained executive intersector.
    /// # Errors
    /// Missing actual insertion context.
    fn begin_corner(&mut self) -> Result<()>;
    /// Capture the surviving managed edge's current curve.
    /// # Errors
    /// Missing actual edge or curve authority.
    fn capture_managed_curve(&mut self, edge: EdgeId) -> Result<Option<Self::CurveBinding>>;
    /// Capture the source pseudo curve for a singleton mapped edge list.
    /// # Errors
    /// Missing actual curve authority.
    fn capture_pseudo_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        edge: EdgeId,
    ) -> Result<Option<Self::CurveBinding>>;
    /// Read the actual current edge-attribute users.
    /// # Errors
    /// Missing attribute lifecycle state.
    fn attribute_edges(&self) -> Result<Vec<EdgeId>>;
    /// Whether `edge` is a live user of the edge attribute.
    /// # Errors
    /// Missing attribute lifecycle state.
    fn has_attribute_edge(&self, edge: EdgeId) -> Result<bool> {
        Ok(self.attribute_edges()?.contains(&edge))
    }
    /// Read the managed edge's faces in owning traversal order.
    /// # Errors
    /// Missing actual topology.
    fn managed_edge_faces(&self, edge: EdgeId) -> Result<Vec<FaceId>>;
    /// Hold marker 780 through merge, topology updates and SSI registration.
    /// # Errors
    /// Marker setup or the enclosed operation fails.
    fn with_corner_face_scope<T>(
        &mut self,
        target: &mut Brep,
        face: FaceId,
        body: impl FnOnce(&mut Self, &mut Brep, &Self::FaceMarker) -> Result<T>,
    ) -> Result<T>;
    /// Resolve the edge tolerance and merge at the native call position.
    /// # Errors
    /// The actual merge fails; all partial writes remain visible.
    fn merge_corner_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        face: FaceId,
        curve: &Option<Self::CurveBinding>,
        managed_edge: EdgeId,
    ) -> Result<()>;
    /// Update records while the actual marker is still attached.
    /// # Errors
    /// The actual topology bookkeeping fails.
    fn update_corner_topology(
        &mut self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        marker: &Self::FaceMarker,
        face: FaceId,
    ) -> Result<()>;
    /// Read the managed face's surface after merge and topology updates.
    /// # Errors
    /// Missing actual surface authority.
    fn capture_managed_surface(&mut self, face: FaceId) -> Result<Option<Self::SurfaceBinding>>;
    /// Register the native empty surface intersection.
    /// # Errors
    /// Missing surface authority or the original registration error.
    fn register_bound_intersection(
        &mut self,
        target: &mut Brep,
        face: FaceId,
        surface: &Option<Self::SurfaceBinding>,
    ) -> Result<()>;
    /// Register a blending corner's actual retained patch surface.
    /// # Errors
    /// Missing patch context or the original registration error.
    fn register_blending_intersection(
        &mut self,
        target: &mut Brep,
        face: FaceId,
        surface: &Surface,
        surface_face: Option<FaceId>,
    ) -> Result<()>;
}

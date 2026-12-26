// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Topology of the blend corner's End at a smooth vertex: the blend cut by a plane through
//! the vertex, where its first rail reaches its face's end ([`end_cap`]).
//!
//! Upstream: none. The fork's `source/SMLib/src/SmBlendCornerEnd.cpp`
//! (tangency-labs/smlib `41a39ec`, smlib#124).
//!
//! | Rust                                         | Fork                                   |
//! |----------------------------------------------|----------------------------------------|
//! | [`FilletCorner::make_end_at_smooth_vertex`]  | `SmBlendCorner::MakeEndAtSmoothVertex` |
//!
//! Deviations: the caller resolves `GetFilletSolverOfEdgeuse` of the blended edge use
//! ([`EndAtSmoothTopologyEnv::solver_eu_solver`]). A missing solver, face or curve the
//! fork dereferences through `NER` is `SM_ERR_NULL_POINTER`; other missing topology is
//! an input error. The cap's plane is kept on the corner ([`FilletCorner::end_cap`],
//! `m_pEndCap`). Not the fork's: the cap is square to the edge only where no face beside the round ends at
//! the vertex across the square plane; where one does, it holds that face's end ([`end_cap`]).
//! No recursion (WR-697).
pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::end_smooth::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{defect, missing_defect, need, new_corner_vertex, radial, NO_SOLVER_OF_BLENDED_EU};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_executive::session::SolverObject;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId,
    FilletVertex, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{det, Point2, Point3, Vec2, Vec3};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::api_queries::edge_closest_point;
use crate::surface::plane::Plane;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::binormal_ignoring_status;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// Actual objects `SmBlendCorner::MakeEndAtSmoothVertex` uses.
#[derive(Debug)]
pub struct EndAtSmoothTopologyEnv<'a> {
    /// The executive's kernel.
    pub k: &'a Kernel,
    /// The target whose edge uses the corner stores.
    pub target: &'a mut Brep,
    /// The executive's actual pseudo-B-rep.
    pub pseudo: &'a mut FilletBrep,
    /// This corner's identity in the executive's corner store.
    pub corner: FilletCornerId,
    /// The executive's solver store.
    pub solvers: &'a [Option<SolverObject>],
    /// `GetFilletSolverOfEdgeuse` of `(*m_pSolverEUs)[0]` (`None`: `NULL`).
    pub solver_eu_solver: Option<FilletSolverId>,
}

impl FilletCorner {
    /// The fork's `SmBlendCorner::MakeEndAtSmoothVertex` (41a39ec): the End at a smooth
    /// vertex (`SM_BEND_AT_SMOOTH`). The blend is cut by the plane P through the vertex
    /// where its first rail reaches its face's end ([`end_cap`]: square to its edge where no
    /// face ends across that plane; [`FilletCorner::end_cap`], sized from the side faces'
    /// tight boxes). Each rail ends where it crosses P (`SM_FV_RAIL_X_EXTENDED_EDGEUSE`,
    /// found by `CalcRailIntEndSurface` on the cap); the end rib is the blend's
    /// intersection with P between the rails' ends (`SM_FE_FILLET_X_SIDE_FACE`); the
    /// cap's other two edges are the side faces' traces in P from the rails' ends to the
    /// vertex (`SM_FE_PRECOMPUTED`, `SM_FV_ON_VERTEX`; their curves `CalcEndCapEdges`).
    /// The corner is not blending.
    ///
    /// Allocations and corner-list insertions occur in the fork's order and remain
    /// visible if a later operation fails.
    ///
    /// # Errors
    /// A reviewed defect (`SM_ERR_NULL_POINTER`) without solver, side faces or edge curve;
    /// those of the evaluation, the unitizations, the tight boxes, the plane's NURB, the
    /// cap's queries and the pseudo-topology operations.
    #[allow(clippy::too_many_lines)] // one fork routine
    pub fn make_end_at_smooth_vertex(&mut self, env: EndAtSmoothTopologyEnv<'_>) -> Result<()> {
        let EndAtSmoothTopologyEnv {
            k,
            target,
            pseudo,
            corner,
            solvers,
            solver_eu_solver,
        } = env;
        let nul = |why: &'static str| missing_defect(OP, why);
        let fil_eu = need(
            self.solver_eus
                .as_deref()
                .and_then(|eus| eus.first())
                .copied(),
            "corner without blended edge use",
        )?;
        let solver = solver_eu_solver
            .and_then(|id| solvers.get(id.0 as usize))
            .and_then(Option::as_ref)
            .map(SolverObject::base)
            .ok_or_else(|| nul(NO_SOLVER_OF_BLENDED_EU))?;
        let geom = solver.first_fillet_geom()?;
        let faces = [
            eu1::face(target, fil_eu)?.ok_or_else(|| nul(NO_BLEND_FACE))?,
            eu1::face(target, radial(target, fil_eu)?)?.ok_or_else(|| nul(NO_BLEND_FACE))?,
        ];
        let corner_vertex = need(self.vertex, "corner without vertex")?;

        // P: through the vertex, where the first rail reaches its face's end
        self.end_cap = Some(end_cap_surface(
            k,
            target,
            self,
            solver,
            fil_eu,
            corner_vertex,
            faces,
        )?);

        // the rails' ends on P, and the vertex
        let mut ends = [None, None];
        for (ii, &face) in faces.iter().enumerate() {
            let fv = new_corner_vertex(k, pseudo, corner)?;
            let v = pseudo.fillet_vertex_mut(fv)?;
            v.set_point_class(PointClassType::Face, Some(EntityRef::Face(face)));
            v.set_fillet_vertex_type(FilletVertexType::RailXExtendedEdgeuse);
            self.vertices.push(fv);
            // 0 or 1: the rail whose first edge use is on the face, else the other
            let rail = solver.find_index_of_rail_on_face(target, Some(face))?;
            pseudo.make_rail_edgeuse_on(
                geom,
                rail,
                Some(fv),
                OrientType::Unknown,
                None,
                CornerLookup {
                    this: Some((Some(corner), self)),
                    ..Default::default()
                },
                solver,
                target,
            )?;
            if let Some(slot) = ends.get_mut(ii) {
                *slot = Some(fv);
            }
        }
        let [Some(end0), Some(end1)] = ends else {
            return Err(defect(
                OP,
                "the rails' ends on the end cap were not made, though the loop above makes one \
                 for each of the blend's two faces",
            ));
        };
        // the end rib, then the cap's edges on the side faces: a loop of the cap
        let rib = pseudo.make_fillet_edge(Some(end0), Some(end1), Some(corner))?;
        pseudo
            .fillet_edge_mut(rib)?
            .set_fillet_edge_type(FilletEdgeType::FilletXSideFace);
        let prim = need(
            eu1::primary_edgeuse(pseudo.brep(), rib)?,
            "fillet edge without primary edge use",
        )?;
        pseudo.set_edgeuse_fillet_geom(prim, Some(geom))?;
        self.edges.push(rib);
        let _on_vertex =
            self.push_end_cap_loop(k, pseudo, corner, corner_vertex, [end0, end1], faces)?;

        self.blending = false;
        Ok(())
    }

    /// The cap's loop beside its end rib (already the corner's first edge, between the rails'
    /// ends `ends`, `ends[i]` on `faces[i]`): the fillet vertex on the corner's vertex
    /// (`SM_FV_ON_VERTEX`) and the cap's two edges on the side faces from the rails' ends to
    /// it (`SM_FE_PRECOMPUTED`; their curves `CalcEndCapEdges`), in the order
    /// `MakeEndAtSmoothVertex` makes them (the loop's orientation is read from them). Returns
    /// the vertex on the corner's vertex, its geometry still to be placed (`CalcVertOnVert`).
    ///
    /// # Errors
    /// Those of the pseudo-topology operations.
    pub fn push_end_cap_loop(
        &mut self,
        k: &Kernel,
        pseudo: &mut FilletBrep,
        corner: FilletCornerId,
        corner_vertex: VertexId,
        ends: [VertexId; 2],
        faces: [FaceId; 2],
    ) -> Result<VertexId> {
        let [end0, end1] = ends;
        let on_vertex = new_corner_vertex(k, pseudo, corner)?;
        let v = pseudo.fillet_vertex_mut(on_vertex)?;
        v.set_point_class(
            PointClassType::Vertex,
            Some(EntityRef::Vertex(corner_vertex)),
        );
        v.set_fillet_vertex_type(FilletVertexType::OnVertex);
        self.vertices.push(on_vertex);

        let [face0, face1] = faces;
        let on_second = pseudo.make_fillet_edge(Some(end1), Some(on_vertex), Some(corner))?;
        let fe = pseudo.fillet_edge_mut(on_second)?;
        fe.set_fillet_edge_type(FilletEdgeType::Precomputed);
        fe.set_original_face(Some(face1));
        self.edges.push(on_second);
        let on_first = pseudo.make_fillet_edge(Some(on_vertex), Some(end0), Some(corner))?;
        let fe = pseudo.fillet_edge_mut(on_first)?;
        fe.set_fillet_edge_type(FilletEdgeType::Precomputed);
        fe.set_original_face(Some(face0));
        self.edges.push(on_first);
        Ok(on_vertex)
    }

    /// When this corner's smooth-end cap plane is coplanar with a planar step face `P`
    /// meeting one of the round's side faces along its cap edge `e_side`, and the end rib
    /// crosses another edge `e_wall` of `P` at an interior point `p_cross`, split `rib` at
    /// `p_cross`:
    /// - `rib_cap` (outside `P`, `orig_face = None`) stays in `self.edges` so the cap face
    ///   does not overlap `P` with opposite normal;
    /// - `rib_step` (on `P`, `orig_face = Some(step_face)`) is kept in `geom.side_eus` so
    ///   insertion splits `P` along `rib_step` and trimming removes `P`'s corner wedge;
    /// - the side cap edge along `e_side` is replaced in `self.edges` by `on_step` along
    ///   `e_wall` (`v_cross <-> on_vertex`, `FilletEdgeType::OnEdge`, `original_face = Some(wall_face)`).
    #[allow(clippy::too_many_lines)]
    pub fn split_smooth_end_at_step_face(
        &mut self,
        k: &mut Kernel,
        target: &mut Brep,
        pseudo: &mut FilletBrep,
        corner: FilletCornerId,
    ) -> Result<()> {
        let Some(cap) = self.end_cap.clone() else {
            return Ok(());
        };
        let Some(corner_vertex) = self.vertex else {
            return Ok(());
        };
        let [rib, e_second, e_first] = self.edges.as_slice() else {
            return Ok(());
        };
        let (rib, e_second, e_first) = (*rib, *e_second, *e_first);
        if pseudo.fillet_edge(rib)?.fillet_edge_type() != FilletEdgeType::FilletXSideFace {
            return Ok(());
        }
        let Some(rib_curve) = edge::curve(pseudo.brep(), rib)?.cloned() else {
            return Ok(());
        };
        let rib_ivl = edge::interval(pseudo.brep(), rib)?;
        let (Some(rib_start), Some(rib_end)) = (
            edge::start_vertex(pseudo.brep(), rib)?,
            edge::end_vertex(pseudo.brep(), rib)?,
        ) else {
            return Ok(());
        };
        let rib_start_pt = pseudo.vertex_point(rib_start)?;
        let rib_end_pt = pseudo.vertex_point(rib_end)?;
        let Some(rib_prim) = eu1::primary_edgeuse(pseudo.brep(), rib)? else {
            return Ok(());
        };
        let Some(geom_id) = pseudo.fillet_edgeuse(rib_prim)?.fillet_geom() else {
            return Ok(());
        };
        let rib_uv = eu1::uv_trim_curve(pseudo.brep(), rib_prim)?.0.cloned();
        let fillet_surface = pseudo.geom(geom_id)?.fillet_surface(None)?.cloned();

        let origin = vertex::point(target, corner_vertex)?;
        let tol_3d = self.approx_tol_3d;
        let ang_tol_cos = det::cos(self.tangency_tol_radians);
        let cap_normal = plane_normal_at(k, &cap, origin)?;

        let Some(hit) = find_step_wall_crossing(
            k,
            target,
            pseudo,
            [e_second, e_first],
            corner_vertex,
            origin,
            &cap_normal,
            &rib_curve,
            &rib_ivl,
            [rib_start_pt, rib_end_pt],
            tol_3d,
            ang_tol_cos,
        )?
        else {
            return Ok(());
        };

        // Determine which endpoint of `rib` lies on `e_side` (`end_on_step`) vs outside `P`
        // (`end_outside`), from the endpoints of `hit.side_cap_edge`.
        let (Some(sc_start), Some(sc_end)) = (
            edge::start_vertex(pseudo.brep(), hit.side_cap_edge)?,
            edge::end_vertex(pseudo.brep(), hit.side_cap_edge)?,
        ) else {
            return Ok(());
        };
        let end_on_step = if sc_start == rib_start || sc_end == rib_start {
            rib_start
        } else if sc_start == rib_end || sc_end == rib_end {
            rib_end
        } else {
            return Ok(());
        };
        let end_outside = if end_on_step == rib_start {
            rib_end
        } else {
            rib_start
        };
        let on_vertex = if sc_start == end_on_step {
            sc_end
        } else {
            sc_start
        };
        let step_is_tail = end_on_step == rib_end;

        // Create split vertex v_cross at p_cross on e_wall.
        let v_cross = pseudo.brep_mut().add_vertex(hit.p_cross)?;
        pseudo.insert_fillet_vertex(v_cross, FilletVertex::new(k, Some(corner)));
        {
            let record = pseudo.fillet_vertex_mut(v_cross)?;
            record.set_point_class(PointClassType::Edge, Some(EntityRef::Edge(hit.e_wall)));
            record.set_fillet_vertex_type(FilletVertexType::Precomputed);
            record.set_status(FilStatus::Processed);
        }
        self.vertices.push(v_cross);

        // Trim `rib` 3D curve into first half [min, t_rib_cross] and second half [t_rib_cross, max].
        let mut rib_first_3d = rib_curve.copy(k)?;
        let mut first_ivl = Extent1d::from_min_max(rib_ivl.min(), hit.t_rib_cross);
        rib_first_3d.trim(k, &mut first_ivl, TrimMode::Notify)?;
        let mut rib_second_3d = rib_curve;
        let mut second_ivl = Extent1d::from_min_max(hit.t_rib_cross, rib_ivl.max());
        rib_second_3d.trim(k, &mut second_ivl, TrimMode::Notify)?;

        // Split UV trim curve on fillet_surface if present.
        let (uv_first, uv_second) = match (rib_uv, fillet_surface) {
            (Some(uv), Some(fs)) => {
                split_rib_uv_curve(k, &uv, &fs, hit.p_cross, rib_start_pt, rib_end_pt, tol_3d)?
            }
            _ => (None, None),
        };

        let (cap_verts, cap_3d, cap_uv, step_verts, step_3d, step_uv) = if step_is_tail {
            (
                (end_outside, v_cross),
                rib_first_3d,
                uv_first,
                (v_cross, end_on_step),
                rib_second_3d,
                uv_second,
            )
        } else {
            (
                (v_cross, end_outside),
                rib_second_3d,
                uv_second,
                (end_on_step, v_cross),
                rib_first_3d,
                uv_first,
            )
        };

        // Helper closure-free build of each rib piece in `pseudo`.
        let rib_cap =
            build_split_rib_edge(k, pseudo, corner, geom_id, cap_verts, cap_3d, cap_uv, None)?;
        let rib_step = build_split_rib_edge(
            k,
            pseudo,
            corner,
            geom_id,
            step_verts,
            step_3d,
            step_uv,
            Some(hit.step_face),
        )?;

        // Build `on_step` replacing `hit.side_cap_edge` to close the cap loop head-to-tail:
        // Case 1 (side_cap_edge is edges[1]): edges[0]=rib_cap(end_outside->v_cross), edges[1]=on_step(v_cross->on_vertex)
        // Case 2 (side_cap_edge is edges[2]): edges[0]=rib_cap(v_cross->end_outside), edges[2]=on_step(on_vertex->v_cross)
        let on_step_verts = if hit.cap_edge_index == 1 {
            (v_cross, on_vertex)
        } else {
            (on_vertex, v_cross)
        };
        let on_step_pts = if hit.cap_edge_index == 1 {
            (hit.p_cross, origin)
        } else {
            (origin, hit.p_cross)
        };
        let mut on_step_curve = hit.wall_b_spline;
        let mut trim_ivl = Extent1d::from_min_max(
            hit.t_wall_corner.min(hit.t_wall_cross),
            hit.t_wall_corner.max(hit.t_wall_cross),
        );
        on_step_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?;
        let check_ivl = on_step_curve.natural_interval();
        let p_min = on_step_curve.evaluate_point(k, check_ivl.min())?;
        let p_max = on_step_curve.evaluate_point(k, check_ivl.max())?;
        if p_min.distance(on_step_pts.1) + p_max.distance(on_step_pts.0)
            < p_min.distance(on_step_pts.0) + p_max.distance(on_step_pts.1)
        {
            on_step_curve.reverse_parameterization(k, &check_ivl)?;
        }
        let on_step =
            pseudo.make_fillet_edge(Some(on_step_verts.0), Some(on_step_verts.1), Some(corner))?;
        {
            let fe = pseudo.fillet_edge_mut(on_step)?;
            fe.set_fillet_edge_type(FilletEdgeType::OnEdge);
            fe.set_original_edge(Some(hit.e_wall));
            fe.set_original_face(Some(hit.wall_face));
            fe.set_status(FilStatus::Processed);
        }
        let on_step_ivl = on_step_curve.natural_interval();
        set_edge_curve(pseudo.brep_mut(), on_step, Some(on_step_curve))?;
        edge::set_interval(pseudo.brep_mut(), on_step, &on_step_ivl)?;

        // Update corner edges and remove old unsplit `rib` + `hit.side_cap_edge` from `pseudo` & `geom.side_eus`.
        if let Some(slot) = self.edges.get_mut(0) {
            *slot = rib_cap;
        }
        if let Some(slot) = self.edges.get_mut(hit.cap_edge_index) {
            *slot = on_step;
        }
        pseudo
            .geom_mut(geom_id)?
            .side_eus
            .retain(|&eu| eu != rib_prim);
        pseudo.delete_wire_fillet_edge(k, rib)?;
        pseudo.delete_wire_fillet_edge(k, hit.side_cap_edge)?;
        let _ = rib_step;
        Ok(())
    }
}

/// The cap P of an End cut at its vertex: the plane through `vertex` where the round of
/// `solver` (the blended edge use `fil_eu`'s, between `faces`) ends ([`end_cap`]: square to
/// the edge there unless a face's end leans across that plane), sized past every point of
/// the side faces, as `MakeEndAtSmoothVertex` makes it. The round's radius is the largest of
/// the solver's offsets; a face's end is a crease where its faces meet at more than the
/// corner's 3D tolerance over that radius (a tangent end is rolled over instead).
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the blended edge or its curve; those of the evaluation, the
/// unitizations, the tight boxes and the plane's NURB.
pub fn end_cap_surface(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    solver: &crate::blend::fillet_solver::p1::FilletSolver,
    fil_eu: EdgeuseId,
    vertex: VertexId,
    faces: [FaceId; 2],
) -> Result<Surface> {
    let nul = |why: &'static str| missing_defect(OP, why);
    let e = eu1::edge(target, fil_eu)?.ok_or_else(|| {
        nul("the blended edge use has no edge, though its solver was made for that edge")
    })?;
    let ivl = edge::interval(target, e)?;
    let at_start = edge::start_vertex(target, e)? == Some(vertex);
    let curve = edge::curve(target, e)?.ok_or_else(|| {
        nul("the blended edge has no curve, though its solver's rails were set up along it")
    })?;
    let pv = curve.evaluate(
        k,
        if at_start { ivl.min() } else { ivl.max() },
        1,
        true,
        true,
    )?;
    let origin = vertex::point(target, vertex)?;
    let tangent = pv
        .get(1)
        .copied()
        .ok_or_else(|| {
            nul(
                "the edge curve's evaluation asked for its first derivative returned no \
                 tangent, though it returns the point and each derivative asked for",
            )
        })?
        .unitize()?;
    // the round's radius, and the angle at which a face's end is a crease, not a tangent
    // edge the rail rolls over: the corner's 3D tolerance over the radius
    let mut radius: f64 = 0.0;
    for slot in solver.surfaces.iter().flatten() {
        radius = radius.max(slot.surface.offset_distance().abs());
    }
    let crease_rad = if radius > 0.0 {
        corner.approx_tol_3d / radius
    } else {
        corner.tangency_tol_radians
    };
    let at = EndAt {
        vertex,
        fil_eu,
        blended: e,
        faces,
        tangent,
        onto: if at_start { tangent } else { -tangent },
        radius,
        crease_rad,
        tol_3d: corner.approx_tol_3d,
        tangent_cos: det::cos(corner.tangency_tol_radians),
    };
    let normal = end_cap(k, target, &at)?;
    cap_plane_through(k, target, faces, origin, normal)
}

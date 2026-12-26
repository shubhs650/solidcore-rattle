// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::face::p1::*;
pub(crate) use ::solidcore_geometry6::query::face::p1::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::ignored;
use crate::error::query::QueryFailure;
use crate::geom::certified::{above, gamma};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{coincidence_tol_3d, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{ClassGeometry, PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{NOW, NOZ};
use crate::query::brep::LazyBrep;
use crate::query::face::p2::{face_surface_cache, stored_face_surface_cache, FaceSurfaceCache};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::face::p2 as fp2;
use crate::topology::shell::{self, ShellType};
use crate::topology::{
    edge, edgeuse::p1 as eu1, topology_traverser, vertex, Brep, BrepEdit, EdgeId, EdgeuseId,
    FaceId, LoopId, LoopuseStart, RegionId, ShellId,
};
use crate::{EntityRef, Result, SolidError};

/// `SmFace::Point3DClassify`: classifies the 3D point `point` against face `f` into `pc`:
/// the point is dropped onto the face's surface within `src_zone_tol_3d` (a local drop
/// from [`Point3dClassifyOptions::guess_uv`] first, else the global drop over the face's
/// UV domain); a drop outside the UV domain (by more than a thousandth of its diagonal)
/// leaves `pc` unknown; else the UV point is classified by
/// [`super::p2::point_classify`], `pc`'s gap becomes the distance from `point` to the
/// surface point, and a classification to the face, an edge or a vertex whose gap
/// exceeds the intersection tolerance of `src_zone_tol_3d` and the classified object's
/// zone tolerance is reset to unknown. `pc` starts unknown on this face with source
/// tolerance `src_zone_tol_3d`; its other members are kept unless written.
///
/// `b` is mutable because [`super::p2::point_classify`] is.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without surface (upstream dereferences null)
/// or with a coordinate above `1e150` (HANG-29); those of the point solves and of
/// [`super::p2::point_classify`]. `pc` keeps what was
/// written before the failure.
pub fn point_3d_classify(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    do_boundary_intersections: bool,
    pc: &mut PointClassification<EntityRef>,
    opts: Point3dClassifyOptions<'_>,
) -> Result<()> {
    point_3d_classify_at(
        k,
        b,
        f,
        point,
        src_zone_tol_3d,
        do_boundary_intersections,
        pc,
        opts,
    )
    .map(|_| ())
}

/// [`point_3d_classify`], also giving the face's (u, v) the point was dropped to and classified
/// at: `None` where the drop found none or fell outside the UV domain (`pc` stays unknown).
///
/// # Errors
///
/// Those of [`point_3d_classify`].
#[allow(clippy::too_many_arguments)]
pub fn point_3d_classify_at(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    do_boundary_intersections: bool,
    pc: &mut PointClassification<EntityRef>,
    opts: Point3dClassifyOptions<'_>,
) -> Result<Option<Point2>> {
    point_3d_classify_edit(
        k,
        b.into(),
        f,
        point,
        src_zone_tol_3d,
        do_boundary_intersections,
        pc,
        opts,
    )
}

/// [`point_3d_classify_at`] on a B-rep lent as a [`BrepEdit`] (not upstream): it is written
/// through [`BrepEdit::edit`] only where the classification makes a lazy edit, so under
/// [`Brep::with_rollback_on_write`] a classification that makes none takes no snapshot.
/// The face's trimmed surface cache the surface keeps is reused as it is without a write
/// ([`stored_face_surface_cache`], the same steps as [`face_surface_cache`]'s for it); one
/// made (with the face's missing UV trim curves) is a write, as are the UV trim curves
/// [`super::p2::point_classify`] makes, while the ones that exist are read.
///
/// # Errors
///
/// Those of [`point_3d_classify_at`], among them those of [`Brep::snapshot`] at the first
/// write.
#[allow(clippy::too_many_arguments)]
pub fn point_3d_classify_edit(
    k: &Kernel,
    mut b: BrepEdit<'_>,
    f: FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    do_boundary_intersections: bool,
    pc: &mut PointClassification<EntityRef>,
    opts: Point3dClassifyOptions<'_>,
) -> Result<Option<Point2>> {
    let uv_domain = fp2::uv_domain(&b, f)?;
    // HANG-29: refuse coordinates the point classification cannot handle
    crate::query::face::p3::check_face_coordinates(k, &b, f, OP_POINT)?;

    // init output - SM_PC_UNKNOWN is used for OUTSIDE the face's trim boundary
    pc.set_class_object(PointClassType::Unknown, None);
    pc.set_face(Some(EntityRef::Face(f)));
    pc.set_src_zone_tol_3d(src_zone_tol_3d);

    // SmSurfaceCache *pTSC = smsurf_GetSurfaceCache(pSurface): the surface's trimmed
    // surface cache (built with its face containment when the face has loops), else
    // its surface cache. PointClassify below finds the trimmed one again
    // (SmCacheMgr::GetObjectCache) and classifies through its leaf nodes first.
    // (the stored cache reused as it is writes nothing; a lookup that makes one writes)
    let looked_up = match stored_face_surface_cache(&b, f) {
        Ok(Some(lease)) => Ok(lease),
        Ok(None) => face_surface_cache(k, b.edit()?, f),
        Err(e) => Err(e),
    };
    let mut lease = FaceSurfaceCacheGuard(match looked_up {
        Ok(lease) => Some(lease),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) if e.upstream_status() == Some(crate::error::SM_ERR_NULL_POINTER) => {
            return Err(SolidError::invalid_input(OP_POINT, "face without surface"));
        }
        Err(_) => None,
    });

    let uv = {
        let surface = fp2::surface(&b, f)?
            .ok_or_else(|| SolidError::invalid_input(OP_POINT, "face without surface"))?;

        // when given a hint - use it in LocalSolve
        let mut found = None;
        if let Some(guess) = opts.guess_uv {
            // intersect 3dPoint with surface
            let r = surface.local_point_solve::<NoObject>(
                k,
                &uv_domain,
                SolverOperation::Intersect,
                point,
                guess,
            )?;
            if r.found {
                found = Some(solution_uv(&r.solution.start.parameters)?);
            }
        }

        // when Local Solve did not get an answer - try global solves
        if let Some(uv) = found {
            uv
        } else {
            // intersect 3DPoint with surface; no retries with larger tolerances
            // (the trimmed cache's point testing is off for the solves)
            let solutions = surface.global_point_solve_point_test_off::<NoObject>(
                k,
                Some(NoObject),
                &uv_domain,
                SolverOperation::Intersect,
                point,
                src_zone_tol_3d,
                None,
                SolutionRequested::Single,
            )?;
            let Some(first) = solutions.as_slice().first() else {
                // Point may not be inside of the boundary of the face.
                return Ok(None);
            };
            solution_uv(&first.start.parameters)?
        }
    };

    // low work - UVPoint not contained by Face's domain
    let size = uv_domain.size().length();
    if !uv_domain.contains_point(uv, size / 1000.0) {
        return Ok(None);
    }

    // else pass the call along to PointClassify to classify the UVPoint (`point_classify`
    // on the lent B-rep: the same call, no kept face cache)
    super::p2::point_classify_live(
        k,
        b.reborrow(),
        f,
        uv,
        pc,
        super::p2::PointClassifyOptions {
            src_zone_tol_3d,
            do_boundary_intersections,
            use_uv_classification: false,
            tgt_loops_only: opts.tgt_loops_only,
            tgt_loops: opts.tgt_loops,
            uv_space_okay: opts.uv_space_okay,
            trim_cache: lease
                .0
                .as_mut()
                .and_then(|l| l.trimmed.then_some(&mut l.cache)),
        },
        None,
    )?;

    // PointClassify set the gap to that of the surface point; use the distance between
    // the 3D point and its surface point instead.
    let surface = fp2::surface(&b, f)?
        .ok_or_else(|| SolidError::invalid_input(OP_POINT, "face without surface"))?;
    if let Some(surface_point) = ignored(surface.evaluate_point(k, uv))? {
        pc.set_gap_3d(point.distance(surface_point));
    }

    // If we classified to something but not within the specified tolerance, return no
    // classification.
    if pc.point_class() != PointClassType::Unknown && pc.point_class() != PointClassType::Region {
        let geometry = BrepGeometry { b: &b };
        let xsect_tol_3d =
            xsect_tol_3d_from_zones(k, src_zone_tol_3d, pc.obj_zone_tol_3d(k, &geometry)?);
        if pc.gap_3d(k, &geometry, None)? > xsect_tol_3d {
            pc.set_class_object(PointClassType::Unknown, None);
        }
    }

    Ok(Some(uv))
}

/// `SmFace::SectorClassifyCurveOn` with the same edge use as both sector bounds (in
/// opposite directions), the edge's tolerance for both and no singularity.
fn sector_classify_curve_on(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    edgeuse: EdgeuseId,
    edge_tolerance: f64,
    curve: &Curve,
    opts: &EdgeCurveOnOptions,
) -> Result<CurveOnClassification> {
    use crate::query::face::p3::{SectorClassifyInput, SectorEdgeuse};
    let eu = |orientation| SectorEdgeuse {
        edgeuse,
        param: opts.edge_param,
        zone_tol_3d: edge_tolerance,
        orientation,
    };
    // `lFaceIndx` only selects debug output upstream
    let class = crate::query::face::p3::sector_classify_curve_on(
        k,
        b,
        f,
        &SectorClassifyInput {
            eu1: eu(OrientType::Same),
            eu2: eu(OrientType::Opposite),
            curve,
            curve_interval: opts.curve_interval,
            curve_orientation: opts.curve_orientation,
            curve_zone_tol_3d: opts.curve_tolerance,
            on_singularity: false,
            singularity_uv: Point2::new(0.0, 0.0),
            uv_space_okay: opts.uv_space_okay,
        },
    )?;
    Ok(CurveOnClassification {
        inside: class.inside,
        possible_problem: class.possible_problem,
        problem: class.problem,
    })
}

/// The 3D curve of a 2D `curve` on face `f`'s surface (`SmCrvOnSurf::SetAll`).
pub fn lift_to_face(k: &Kernel, b: &Brep, f: FaceId, curve: &Curve) -> Result<Curve> {
    let surface = fp2::surface(b, f)?
        .ok_or_else(|| SolidError::invalid_input(OP_EDGE_CURVE, "face without surface"))?;
    Ok(Curve::new(CurveKind::CrvOnSurf(Box::new(CrvOnSurf::new(
        k,
        curve.clone_for_evaluation()?,
        surface.clone_for_evaluation()?,
        None,
        0,
    )?))))
}

/// `SmFace::EdgeCurveOnClassify`: classifies the segment of `curve` that crosses the
/// face's boundary at `edge` (at [`EdgeCurveOnOptions::edge_param`]) as inside or outside
/// the face, against every upward edge use of the edge on this face (a seam edge has
/// two; an outside answer does not stop the search). A possible problem is passed on;
/// the first inside answer ends the search. A 2D `curve` is taken as a curve on the
/// face's surface.
///
/// `b` is mutable because the sector classification is.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a null `edge`; [`SolidError::InvalidInput`] for a face with
/// a coordinate above `1e150` (HANG-29); those of the edge use list, the curve lift
/// and the sector classification
/// ([`crate::query::face::p3::sector_classify_curve_on`]).
pub fn edge_curve_on_classify(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    edge: Option<EdgeId>,
    curve: &Curve,
    opts: &EdgeCurveOnOptions,
) -> Result<CurveOnClassification> {
    let edge = edge.ok_or_else(|| SolidError::query(OP_EDGE_CURVE, QueryFailure::NoEdgeGiven))?;

    // init outputs
    let mut out = CurveOnClassification::default();

    let edgeuses = edge::edgeuses(b, edge, None, None)?;
    let upward = fp2::upward_faceuse(b, f)?;
    // HANG-29: refuse coordinates the sector classification cannot handle
    crate::query::face::p3::check_face_coordinates(k, b, f, OP_EDGE_CURVE)?;

    // work in 3d: a 2D curve is taken as an SmCrvOnSurf on this face's surface
    let mut lifted = None;

    // for every edgeuse
    for eu in edgeuses {
        // skip all but the upward edgeuses (closed curves get 2) connected to this face
        if eu1::face(b, eu)? != Some(f) || eu1::faceuse(b, eu)? != upward {
            continue;
        }

        // Have found upward edgeuse connected to this face - classify curve relative to it
        let eu_tol = edge::tolerance(b, edge)?;
        let this_curve = if curve.dim() == 2 {
            if lifted.is_none() {
                lifted = Some(lift_to_face(k, b, f, curve)?);
            }
            lifted
                .as_ref()
                .ok_or_else(|| SolidError::invalid_input(OP_EDGE_CURVE, "missing lifted curve"))?
        } else {
            curve
        };
        let mine = sector_classify_curve_on(k, b, f, eu, eu_tol, this_curve, opts)?;

        // pass on any detected problems
        if mine.possible_problem {
            out.possible_problem = true;
            out.problem = mine.problem;
        }

        // pass on the answer
        if mine.inside {
            out.inside = true;
            return Ok(out);
        }

        // not all done: a seam edge has two upward edge uses connected to this face
    }

    Ok(out)
}

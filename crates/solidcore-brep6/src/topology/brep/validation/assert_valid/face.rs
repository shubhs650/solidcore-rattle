// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::face::*;
use crate::methods::*;

use std::collections::BTreeMap;

use super::{base, class, geometry_key, seams, Cx};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{EntityRef, Result};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::solution_array::SolutionType;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::query::face::p2::{
    face_vertices, point_classify_indexed, FaceVertexIndex, PointClassifyOptions,
};
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1::HealLoopHandle;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1::SeamProblem;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p4::{has_seam_problem_in_brep_mut, HasSeamProblemOptions};
use crate::topology::{
    vertex as tv, vertexuse as tvu, Brep, FaceId, FaceuseId, VertexId, VertexuseId, VertexuseOwner,
};

/// `SmFace::AssertValid(SM_NO_WALK)`.
#[allow(clippy::too_many_lines)]
pub fn face(k: &mut Kernel, b: &mut Brep, cx: &mut Cx<'_>, f: FaceId) -> Result<bool> {
    let this = EntityRef::Face(f);
    let mut rtn = true;

    // call the base class AssertValid
    if cx.bases() {
        rtn &= base::topology(b, cx, this)?;
    }

    // not upstream: the geometric tests of a face whose neighbourhood passed them on a
    // body before are skipped ([`crate::geom::check_memo`]); the structural ones run
    let geo = !crate::geom::check_memo::face_clean(k, f);

    // locals
    let face_zone_tol = fp2::tolerance(b, f)?;
    let domain = fp2::uv_domain(b, f)?;
    let need = cx.rep.need(0);
    // SM_ASSERT_TEST_NEED(n, SM_LEVEL_0) of the gated blocks: false at SM_LEVEL_GIVEN
    // (no test requests)
    let gate = cx.rep.test_need(0);

    // Face and the objects it attaches to need to share common contexts
    rtn &= cx.rep.this_bool(b, C, this, 0, true)?;
    let has_surface = b.face(f)?.surface.is_some();
    if let Some(surface) = b.face(f)?.surface.as_ref() {
        let natural = surface.natural_uv_domain_with_nurb(k)?;
        rtn &= cx.rep.this_bool(b, C, this, 1, true)?;
        let ok = !need || domain.is_contained_by(&natural, EFF_ZERO);
        rtn &= cx
            .rep
            .this_value(b, C, this, 2, ok, EFF_ZERO, || UNDEF_DOUBLE)?;
        let ok = !need || (domain.x_length() > EFF_ZERO && domain.y_length() > EFF_ZERO);
        rtn &= cx
            .rep
            .this_value(b, C, this, 22, ok, EFF_ZERO, || UNDEF_DOUBLE)?;
    }

    // check 1: Face->Surface pointer is not NULL
    rtn &= cx.rep.this_bool(b, C, this, 3, !need || has_surface)?;

    // check 1: Face<->Surface back pointers
    if let (true, true, Some(surface_face)) = (has_surface, gate, surface_face(b, cx, f)?) {
        let surface_face_zone_tol = fp2::tolerance(b, surface_face)?;

        // Face->Surface->Face must be this Face
        rtn &= cx.rep.this_bool(b, C, this, 4, surface_face == f)?;

        // The face UVDomain must be contained within the Surface domain
        let surface = super::super::required(b.face(f)?.surface.as_ref())?;
        let natural = surface.natural_uv_domain_with_nurb(k)?;
        let ok = domain.is_contained_by(&natural, EFF_ZERO);
        rtn &= cx
            .rep
            .this_value(b, C, this, 23, ok, 0.0, || UNDEF_DOUBLE)?;

        // Get Face->Surface->Poles (if any)
        let singular = if geo {
            Some(surface.get_singularities(k, true, false)?)
        } else {
            None
        };

        // When the surface has singularities (poles) - they must be marked by vertices
        // or out of the model
        if let Some(singular) = singular.filter(|s| s.singular != SS_NONE) {
            // for every possible pole:[UMinPole, VMinPole, UMaxPole, VMaxPole]
            for pole in singular
                .pole_points
                .unwrap_or([crate::math::Point3::UNDEF; 4])
            {
                // when point is a pole
                if pole.is_undef() {
                    continue;
                }
                // Not upstream: a pole at one of the face's own vertices is marked by that
                // vertex, which is what this test asks. The classification below finds that
                // vertex too, but first builds the face's whole trimmed-surface cache for this
                // one point: on a blend's corner patches, a fifth of the check of the result.
                if pole_at_vertex(b, f, pole, surface_face_zone_tol)? {
                    rtn &= cx.rep.this_bool(b, C, this, 24, true)?;
                    continue;
                }
                // classify the point against the Face->Brep
                let mut pc = PointClassification::new(surface_face_zone_tol);
                crate::error::ignored(point_3d_classify(
                    k,
                    b,
                    f,
                    pole,
                    surface_face_zone_tol,
                    true,
                    &mut pc,
                    Point3dClassifyOptions::default(),
                ))?;
                let class = pc.point_class();
                let ok = class != PointClassType::Face && class != PointClassType::Edge;
                rtn &= cx.rep.this_bool(b, C, this, 24, ok)?;
            }
        }
    } else if has_surface && gate {
        // The surface used by this face must have an owner
        rtn &= cx.rep.this_bool(b, C, this, 35, false)?;
    }

    // vertices classify onto this face (tests 12-13)
    if gate {
        let vertices = face_vertices(b, f, false, None)?;
        // (#431) each classification below would list the face's vertices again; build
        // lazily only when a vertex cannot be proved directly on a planar face
        let mut vertex_index: Option<Option<FaceVertexIndex>> = None;
        for v in vertices {
            let mut connections = 0;
            for vu in tv::vertexuses(b, v)? {
                // look for those vertexuses which connect this vertex to the face
                let Some(fu) = tvu::faceuse(b, vu)? else {
                    continue;
                };
                if b.faceuse(fu)?.face != Some(f) {
                    continue;
                }
                // count the number of times the vertex connects to this face
                connections += 1;
                if !geo {
                    break;
                }
                let ok = if k.memoize_curve_caches
                    && planar_vertex_classifies_on_face(b, f, &domain, face_zone_tol, v, vu)?
                {
                    true
                } else {
                    let mut pc = PointClassification::new(face_zone_tol);
                    if vertex_index.is_none() {
                        vertex_index = Some(FaceVertexIndex::new(b, f));
                    }
                    let vi = vertex_index.as_ref().and_then(Option::as_ref);
                    // Not upstream: a vertex use whose trims meet on a singular side of the surface
                    // (a pole, an apex) is classified at its edge use's trim end, a point of the
                    // face; its foot on the surface may lie outside the face's parameter range
                    // there, where the face cannot classify it (`tvu::uv_on_singular_side`)
                    let on_side = tvu::uv_on_singular_side(k, b, vu)?;
                    // side effect: builds the UV trim curve
                    match on_side.map_or_else(|| tvu::compute_uv_point(k, b, vu, true), Ok) {
                        Ok(uv) => {
                            crate::error::ignored(point_classify_indexed(
                                k,
                                b,
                                f,
                                uv,
                                &mut pc,
                                PointClassifyOptions {
                                    src_zone_tol_3d: VERTEXUSE_ZONE_TOL_3D,
                                    do_boundary_intersections: true,
                                    use_uv_classification: true,
                                    ..PointClassifyOptions::default()
                                },
                                vi,
                            ))?;
                        }
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => {
                            let point = b.vertex(v)?.point;
                            crate::error::ignored(point_3d_classify(
                                k,
                                b,
                                f,
                                point,
                                VERTEXUSE_ZONE_TOL_3D,
                                true,
                                &mut pc,
                                Point3dClassifyOptions::default(),
                            ))?;
                        }
                    }
                    // Every face->Vertex must classify back to the face
                    pc.point_class() != PointClassType::Unknown
                };
                rtn &= cx.rep.this_bool(b, C, this, 12, ok)?;
                // need to check only one VU of each Vertex that connects to this face
                break;
            }
            // Every Face->Vertex must connect back to the face at least once
            rtn &= cx.rep.this_bool(b, C, this, 13, connections >= 1)?;
        }
    }

    // Check all connected Faceuses
    let (fu1, fu2) = fp2::faceuses(b, f)?;
    if let Some(fu) = fu1 {
        rtn &= faceuse(b, cx, fu)?;
    }
    if let Some(fu) = fu2 {
        rtn &= faceuse(b, cx, fu)?;
    }

    if geo {
        rtn &= face_shape(k, b, cx, f, &domain, has_surface)?;
    }
    // 39: no Vertex may be shared by two Face Loops
    let ok = !need || assert_test_face39(b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 39, ok)?;
    // The seam classifier reads and refreshes vertex-to-face gaps at every check level.
    if geo || !crate::geom::check_memo::face_tolerances_clean(k, f) {
        rtn &= face_seams(k, b, cx, f)?;
    }
    if geo && has_surface && cx.bases() {
        let level = cx.rep.level;
        rtn &= seams::surface_assert_valid(
            k,
            b,
            f,
            cx.rep.array.as_deref_mut(),
            level,
            geometry_key(20002, f.index()),
        )?;
    }

    // all done
    Ok(rtn)
}

/// The geometric tests of [`face`] on its seams (29, 31, 36).
fn face_seams(k: &mut Kernel, b: &mut Brep, cx: &mut Cx<'_>, f: FaceId) -> Result<bool> {
    let this = EntityRef::Face(f);
    let mut rtn = true;

    // Test = FALSE when pFace->Edges intersects pFace->PeriodicSurface->Seam (run at
    // every level; status ignored)
    let problem = crate::error::ignored(has_seam_problem_in_brep_mut::<HealLoopHandle>(
        k,
        b,
        f,
        HasSeamProblemOptions::default(),
    ))?
    .map_or(
        SeamProblem {
            crossed: SurfParamType::Neither,
            missing: SurfParamType::Neither,
            near_miss: SurfParamType::Neither,
        },
        |c| c.problem,
    );
    // 29: Face OuterLoop boundaries cannot cross a periodic surface seam
    let ok = !cx.rep.need(2) || problem.crossed == SurfParamType::Neither;
    rtn &= cx.rep.this_bool(b, C, this, 29, ok)?;
    // 31: FaceSeams must be represented by Edges
    let ok = !cx.rep.need(2) || problem.missing == SurfParamType::Neither;
    rtn &= cx.rep.this_bool(b, C, this, 31, ok)?;
    // 36: FaceSeams must not have near miss
    let ok = !cx.rep.need(2) || problem.near_miss == SurfParamType::Neither;
    rtn &= cx.rep.this_bool(b, C, this, 36, ok)?;

    Ok(rtn)
}

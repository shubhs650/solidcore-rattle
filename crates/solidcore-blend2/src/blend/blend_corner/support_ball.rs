// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::support_ball` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::ball::bad_input;
use crate::blend::blend_corner::ball::bad_setup;
use crate::blend::blend_corner::ball::ball_triangle_face;
use crate::blend::blend_corner::ball::defect;
use crate::blend::blend_corner::ball::edge_use_without_edge;
use crate::blend::blend_corner::ball::face_without_surface;
use crate::blend::blend_corner::ball::missing_defect;
use crate::blend::blend_corner::ball::solver_input;
use crate::blend::blend_corner::ball::unbuildable;
use crate::blend::blend_corner::ball::unbuildable_missing;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, nurbs_curve};
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_corner::topology::{find_side_edgeuse, new_corner_vertex};
use crate::blend::fillet_custom_solver::{offset_local_point_solve, offset_natural_uv_domain};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP_CLASSIFY: &str = "blend::blend_corner::support_ball::classify_support_ball";
pub const OP_TOPOLOGY: &str = "blend::blend_corner::support_ball::make_support_ball_topology";
pub const OP_PLACE: &str = "blend::blend_corner::support_ball::place_support_ball_vertices";
pub const OP_BUILD: &str = "blend::blend_corner::support_ball::support_ball_edge_geom";
pub const OP_PATCH: &str = "blend::blend_corner::support_ball::create_support_ball_patches";

/// Why a corner without its support change's members is the kernel's fault.
pub const NO_EVENT: &str = "the support change's members are set with its event, when the corner \
     is classified, before its topology is made";

/// Why a corner whose vertices or edges are not the topology's is the kernel's fault.
pub const NOT_ITS_TOPOLOGY: &str = "the support change's topology makes five vertices and six \
     edges, in its order, and nothing else changes them";

/// The ring of a support change at its vertex: its four faces and its edge uses (outward
/// from the vertex).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SupportRing {
    /// G: the plane square to the cylinder's axis that the torus rolls on.
    pub floor: FaceId,
    /// H: the face between `B_G` and `B_Y`.
    pub between: FaceId,
    /// W: the plane running tangent into the cylinder along the seam.
    pub wall: FaceId,
    /// Y: the cylinder.
    pub cylinder: FaceId,
    /// The seam between W and Y, not blended.
    pub seam: EdgeuseId,
    /// `B_W`'s edge, between G and W.
    pub floor_wall: EdgeuseId,
    /// `B_G`'s edge, between G and H.
    pub floor_between: EdgeuseId,
    /// `B_Y`'s edge, between H and Y.
    pub between_cylinder: EdgeuseId,
    /// The solvers of `B_W`, `B_G` and `B_Y`.
    pub solvers: [FilletSolverId; 3],
}

/// The balls of a support change in closed form.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportGeometry {
    /// The rounds' radius.
    pub radius: f64,
    /// The torus's centre: where the balls' centres' plane meets the cylinder's axis.
    pub origin: Point3,
    /// The cylinder's unit axis.
    pub axis: Vec3,
    /// The balls' centres' distance from the axis (the torus's major radius).
    pub major: f64,
    /// The cylinder's radius.
    pub cylinder_radius: f64,
    /// `+1` where the cylinder's normal out of the material points away from its axis,
    /// `-1` where toward it.
    pub cylinder_out: f64,
    /// G's unit normal out of the material.
    pub floor_out: Vec3,
    /// C0: the centre of `B_W`'s ball on its section through the seam's line.
    pub seam_centre: Point3,
    /// C0's contact with G.
    pub seam_on_floor: Point3,
    /// C0's contact with W (on the seam).
    pub seam_on_wall: Point3,
    /// C: the centre of the ball touching G, H and Y.
    pub centre: Point3,
    /// C's contact with G.
    pub on_floor: Point3,
    /// C's contact with H.
    pub on_between: Point3,
    /// C's contact with Y.
    pub on_cylinder: Point3,
}

/// A face of the corner until its patch takes it: its surface and its natural loop.
#[derive(Debug, Clone)]
pub struct SupportPatch {
    /// The surface (the torus, or the sphere's patch).
    pub surface: Surface,
    /// Its loop's curves.
    pub curves_3d: Vec<Curve>,
    /// Their uv curves.
    pub uv_curves: Vec<Curve>,
    /// Their orientations.
    pub orients: Vec<OrientType>,
}

/// A support change's own members on its corner.
#[derive(Debug, Clone)]
pub struct SupportBall {
    /// The ring.
    pub ring: SupportRing,
    /// The balls.
    pub geometry: SupportGeometry,
    /// The two faces, from the edge geometry until the patches take them.
    pub patches: Vec<SupportPatch>,
}

pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The part of `v` square to the unit `axis`.
pub fn across(v: Vec3, axis: Vec3) -> Vec3 {
    v - axis * v.dot(axis)
}

/// The quadric `face` lies on.
pub fn face_quadric(k: &Kernel, b: &Brep, face: FaceId, tol: f64) -> Result<BlendQuadric> {
    let surface =
        face2::surface(b, face)?.ok_or_else(|| face_without_surface(OP_CLASSIFY, face))?;
    BlendQuadric::from_surface(k, surface, face2::uv_domain(b, face)?.mid(), tol)
}

/// Whether `point`, on `face`'s surface, lies in the face's trimmed domain (on its edges
/// too), not past them.
pub fn contact_in_face(k: &Kernel, b: &mut Brep, face: FaceId, point: Point3) -> Result<bool> {
    let zone = face2::tolerance(b, face)?;
    let mut class = PointClassification::new(zone);
    point_3d_classify(
        k,
        b,
        face,
        point,
        zone,
        true,
        &mut class,
        Point3dClassifyOptions::default(),
    )?;
    Ok(class.point_class() != PointClassType::Unknown)
}

/// The radius the rounds `(radius, tolerance)` share and the least tolerance: each radius
/// within that tolerance of the first, the radius placement measures every rail against
/// (neighbours within the tolerance of each other can drift apart by more). `None` for
/// rounds of different radii or no rounds.
pub fn common_radius(rounds: &[(f64, f64)]) -> Option<(f64, f64)> {
    let &(first, _) = rounds.first()?;
    let mut tol = f64::MAX;
    for &(_, t) in rounds {
        tol = smin(tol, t);
    }
    for &(r, _) in rounds {
        // !(|r - first| <= tol), NaN included
        if (r - first)
            .abs()
            .partial_cmp(&tol)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            return None;
        }
    }
    Some((first, tol))
}

/// The edge of `eu`.
pub fn edge_of(b: &Brep, eu: EdgeuseId, op: &'static str) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(op, eu))
}

/// The vertex use of `fv` at the end of a rail of geometry `g`.
pub fn rail_vertexuse(
    pseudo: &FilletBrep,
    fv: VertexId,
    g: FilletGeomId,
) -> Result<crate::topology::VertexuseId> {
    pseudo
        .vu_at_rail_end(fv, Some(g), None, None)?
        .ok_or_else(|| bad_setup(OP_PLACE, FilletSetUp::RailEndVertexUse, None))
}

/// The curve of `curves` from `a` to `b` (one of them reversed where it runs from `b` to
/// `a`), within `tol`; `None` where none does.
pub fn curve_between(
    k: &Kernel,
    curves: &[Curve],
    a: Point3,
    b: Point3,
    tol: f64,
) -> Result<Option<Curve>> {
    for curve in curves {
        let ivl = curve.natural_interval();
        let lo = curve.evaluate_point(k, ivl.min())?;
        let hi = curve.evaluate_point(k, ivl.max())?;
        let forward = lo.distance(a) <= tol && hi.distance(b) <= tol;
        let backward = lo.distance(b) <= tol && hi.distance(a) <= tol;
        if !forward && !backward {
            continue;
        }
        let mut copy = curve.clone();
        if backward {
            copy.reverse_parameterization(k, &ivl)?;
        }
        return Ok(Some(copy));
    }
    Ok(None)
}

/// The natural loop of `surface`, its corners left out where degenerate.
pub fn natural_loop(k: &Kernel, surface: Surface) -> Result<SupportPatch> {
    let natural = surface.natural_uv_domain_with_nurb(k)?;
    let trims = surface.create_natural_uv_trim_curves(k, &natural, SurfParamType::V, true)?;
    Ok(SupportPatch {
        surface,
        curves_3d: trims.curves_3d,
        uv_curves: trims.uv_curves.into_iter().map(Curve::from).collect(),
        orients: trims.orients,
    })
}

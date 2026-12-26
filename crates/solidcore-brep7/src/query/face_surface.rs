// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::query::face_surface::*;
use crate::methods::*;

use crate::error::query::QueryFailure;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::surface::extend::Continuity;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::side::BoxSide;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection};
use crate::topology::brep_cache::CacheObject;
use crate::topology::face;
use crate::{Brep, FaceId, Kernel, Point2, Point3, Result, SolidError, Vec3};

/// Where the whole line through `through` along `direction` (both ways, any length but not
/// none) meets face `id` within its trim, ordered along the line: the face's line intersection
/// ([`face::p4::global_line_intersect`] over the face's (u, v) domain, every solution, at the
/// face's own tolerance) on its exact surface, whatever its kind. Each place once: a periodic
/// surface solves a place on its seam on each side of it (u at the start and the end of its
/// period), and two solutions within the face's tolerance of each other are one place. A
/// stretch of the line lying on the face is no single place and is left out. Missing UV trims
/// may be created on `brep`, as a face classification does.
///
/// # Errors
/// A direction the ray refuses ([`crate::query::brep::Ray::new`]); a dangling face;
/// [`SolidError::InvalidInput`] for a face without a surface (as
/// [`crate::query::brep::BrepQuery::first_face_hit`]); those of the line intersection.
pub fn face_line_hits(
    k: &Kernel,
    brep: &mut Brep,
    id: FaceId,
    through: Point3,
    direction: Vec3,
) -> Result<Vec<FaceLineHit>> {
    const OP: &str = "query::face_line_hits";
    let line = crate::query::brep::Ray::new(through, direction)?;
    let (o, d) = (line.origin(), line.direction());
    let surface = face::surface(brep, id)?
        .ok_or_else(|| SolidError::invalid_input(OP, "a face without a surface"))?;
    let handle = LineSurface(surface.natural_uv_domain_with_nurb(k)?);
    let domain = face::uv_domain(brep, id)?;
    let tolerance = face::tolerance(brep, id)?;
    let solutions = face::p4::global_line_intersect(
        k, brep, id, handle, &domain, o, d, None, false, tolerance,
    )?;
    let mut hits = Vec::new();
    for s in solutions.as_slice() {
        if s.solution_type != SolutionType::SingleValue {
            continue;
        }
        let parameter = s.start.param(0)?;
        hits.push(FaceLineHit {
            parameter,
            uv: Point2::new(s.start.param(1)?, s.start.param(2)?),
            point: o + d * parameter,
        });
    }
    hits.sort_by(|x, y| x.parameter.total_cmp(&y.parameter));
    hits.dedup_by(|later, kept| later.point.distance(kept.point) <= tolerance);
    Ok(hits)
}

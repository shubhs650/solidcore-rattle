// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge_contacts` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::query::edge_contacts::*;

use crate::curve::curve::CurveKind;
use crate::error::EntityRef;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType, ANG_TOL_RAD};
use crate::intersect::api_intersectors::curve_plane_parameters;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::mass::integrator::properties::region_material;
use crate::math::det;
use crate::query::api_queries::{edge_inward, face_normal_at_edge, get_edges, get_faces};
use crate::query::brep::{face_hits, BrepClassifier, Ray};
use crate::query::face::p1::point_on_face;
use crate::surface::implicit::AnalyticSupport;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2::outer_faceuse;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId};
use crate::{Point3, Result, SolidError, Vec3};

/// The stretches of the run from `run[0]` to `run[1]`, with their parameters in [0, 1] and the
/// gap at their ends (`gap`, the run's at its two ends, taken along it: a contact's gap is linear
/// along its straight run), where `body` leaves the space beside the run open. Decided at the run
/// itself, not at a standoff: the run is cut where it meets `body`'s faces ([`face_hits`] along
/// it), and each piece, however short, is tested at its middle ([`BrepClassifier`]), both at
/// `body`'s own zone tolerance ([`brep_zone_tol_3d`]), so a point that close to a face is a hit
/// and a piece's middle speaks for all of it. A piece is taken where its middle is in `body`'s
/// material, or on its boundary with `body` on the `air` side (the middle moved twice the zone
/// tolerance along the unit `air`, an entry's own, is in its material or on its boundary): a part
/// standing in the corner or lying over the joint, however thin, takes the stretch it stands on.
/// Open pieces next to each other are joined; an open stretch no longer than `tol` is dropped.
/// All of the run when `body` keeps clear. For a caller cutting a contact found between two
/// bodies where a third one stands on it; `t` and `gap` are the given run's, so a stretch can be
/// cut again by another body.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `tol` that is not finite and positive, a run of no length,
/// a point, gap or `air` that is not finite, or `air` of no length; [`SolidError::UnsureRegion`]
/// for a piece's middle in a region the kernel is unsure is material; those of the hits and the
/// classification.
pub fn open_stretches(
    k: &Kernel,
    body: &mut Brep,
    run: [Point3; 2],
    gap: [f64; 2],
    air: Vec3,
    tol: f64,
) -> Result<Vec<OpenStretch>> {
    if !(tol.is_finite() && tol > 0.0 && gap.iter().all(|g| g.is_finite())) {
        return Err(SolidError::invalid_input(
            OP,
            "a tolerance that is not finite and positive, or a gap that is not finite",
        ));
    }
    // (scaled: a finite direction of any size, its square past the floating range included)
    let (_, air) = air
        .length_and_unit()
        .ok_or_else(|| SolidError::invalid_input(OP, "an air direction of no length"))?;
    let [p0, p1] = run;
    let along = Vec3::between(p0, p1);
    let length = along.length();
    let ray = Ray::new(p0, along)?;
    let mut cuts = vec![0.0, 1.0];
    for hit in face_hits(k, body, ray)? {
        let t = hit.distance / length;
        if t > 0.0 && t < 1.0 {
            cuts.push(t);
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let zone = brep_zone_tol_3d(k, body, SmallTopoType::NormalSize);
    let mut classifier = BrepClassifier::of_brep(body);
    let mut taken = |p: Point3| -> Result<Option<bool>> {
        let pc = classifier.point_3d_classify(k, p, zone, true)?;
        match (pc.point_class(), pc.object()) {
            (PointClassType::Region, Some(EntityRef::Region(r))) => {
                Ok(Some(region_material(classifier.brep(), r)?))
            }
            (PointClassType::Region, _) => Err(SolidError::invalid_input(
                OP,
                "a region classified without its region",
            )),
            // on the boundary: the caller looks at the air side
            _ => Ok(None),
        }
    };
    let mut out: Vec<[f64; 2]> = Vec::new();
    let mut joined = false;
    for w in cuts.windows(2) {
        let &[t0, t1] = w else {
            continue;
        };
        let mid = lerp(p0, p1, 0.5 * (t0 + t1));
        let open = match taken(mid)? {
            Some(material) => !material,
            None => taken(mid + air * (2.0 * zone))? == Some(false),
        };
        if !open {
            joined = false;
            continue;
        }
        match out.last_mut() {
            Some(last) if joined => last[1] = t1,
            _ => out.push([t0, t1]),
        }
        joined = true;
    }
    out.retain(|[t0, t1]| (t1 - t0) * length > tol);
    let at = |t: f64| gap[0] + (gap[1] - gap[0]) * t;
    Ok(out
        .into_iter()
        .map(|t| OpenStretch {
            t,
            run: t.map(|t| lerp(p0, p1, t)),
            gap: t.map(at),
        })
        .collect())
}

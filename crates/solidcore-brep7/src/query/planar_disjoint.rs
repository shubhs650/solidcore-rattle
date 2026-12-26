// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::planar_disjoint` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::query::planar_disjoint::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::CurveKind;
use crate::geom::certified::Verdict;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::mass::integrator::properties::region_material;
use crate::math::{Point3, Vec3};
use crate::query::api_queries::{face_bounding_box, face_normal_at_edge};
use crate::query::brep::BrepClassifier;
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2::{face_side_regions, faceuses};
use crate::topology::{loopuse, Brep, EdgeId, FaceId, FaceuseId};
use crate::{EntityRef, Result};

/// Whether `a` and `b` are proved to share no interior volume when every face meeting their
/// overlap box is planar with straight edges.
pub fn planar_interiors_disjoint(
    k: &Kernel,
    a: &mut Brep,
    b: &mut Brep,
    box_a: (Point3, Point3),
    box_b: (Point3, Point3),
) -> Result<Verdict> {
    let (Some(ba), Some(bb)) = (
        Aabb::from_pair(box_a.0, box_a.1),
        Aabb::from_pair(box_b.0, box_b.1),
    ) else {
        return Ok(Verdict::Undecided);
    };
    let Some(overlap) = ba.intersect(bb) else {
        return Ok(Verdict::Yes);
    };
    let union_lo = Point3::new(
        ba.lo.x.min(bb.lo.x),
        ba.lo.y.min(bb.lo.y),
        ba.lo.z.min(bb.lo.z),
    );
    let union_hi = Point3::new(
        ba.hi.x.max(bb.hi.x),
        ba.hi.y.max(bb.hi.y),
        ba.hi.z.max(bb.hi.z),
    );
    let scale = (union_hi - union_lo).length().max(1.0);
    if !scale.is_finite() {
        return Ok(Verdict::Undecided);
    }

    let tol_a = brep_zone_tol_3d(k, a, SmallTopoType::NormalSize);
    let tol_b = brep_zone_tol_3d(k, b, SmallTopoType::NormalSize);
    let tol_max = tol_a.max(tol_b).max(1e-5);
    let eps = 1e-9 * scale;
    let region = overlap.inflated(16.0 * tol_max);
    let other_region_a = bb.inflated(16.0 * tol_max);
    let other_region_b = ba.inflated(16.0 * tol_max);

    let Some(faces_a) = extract_planar_faces(k, a, region, other_region_a, eps)? else {
        return Ok(Verdict::Undecided);
    };
    let Some(faces_b) = extract_planar_faces(k, b, region, other_region_b, eps)? else {
        return Ok(Verdict::Undecided);
    };

    // Map each edge id to all overlap-region faces incident to it (for reflex-edge checks).
    let edge_faces_a = index_edge_faces(&faces_a);
    let edge_faces_b = index_edge_faces(&faces_b);

    // Track `Undecided` without short-circuiting so a proved `Verdict::No` overlap in a later
    // check always wins over a sub-tolerance `Undecided` in an earlier check. A false `Yes` is
    // impossible because `undecided` prevents returning `Verdict::Yes`.
    let mut undecided = false;
    let mut record = |v: Verdict| -> Option<Verdict> {
        match v {
            Verdict::Yes => None,
            Verdict::No => Some(Verdict::No),
            Verdict::Undecided => {
                undecided = true;
                None
            }
        }
    };

    // Check A: every vertex of `faces_a` against `b`, and vice versa.
    if let Some(no) = record(check_vertices(k, &faces_a, b, &faces_b, tol_b, eps)?) {
        return Ok(no);
    }
    if let Some(no) = record(check_vertices(k, &faces_b, a, &faces_a, tol_a, eps)?) {
        return Ok(no);
    }

    // Check B: every edge of `faces_a` split at every face plane of `faces_b`, and vice versa.
    if let Some(no) = record(check_edges(k, &faces_a, b, &faces_b, tol_b, eps)?) {
        return Ok(no);
    }
    if let Some(no) = record(check_edges(k, &faces_b, a, &faces_a, tol_a, eps)?) {
        return Ok(no);
    }

    // Check C: face-face coplanar and transverse crossing analysis.
    if let Some(no) = record(check_face_pairs(
        k,
        &faces_a,
        &faces_b,
        &edge_faces_a,
        &edge_faces_b,
        tol_max,
        eps,
    )?) {
        return Ok(no);
    }

    // Check D: one certified strict interior point of every face in `faces_a` against `b`,
    // and vice versa (catches full-face containment whose boundary lies on the other solid's
    // edges, such as an equatorial slice of an octahedron).
    if let Some(no) = record(check_face_interiors(k, &faces_a, b, &faces_b, tol_b, eps)?) {
        return Ok(no);
    }
    if let Some(no) = record(check_face_interiors(k, &faces_b, a, &faces_a, tol_a, eps)?) {
        return Ok(no);
    }

    Ok(if undecided {
        Verdict::Undecided
    } else {
        Verdict::Yes
    })
}

/// Classifies `p` strictly against `brep` (whose overlap-region faces are `faces`) with no
/// sub-tolerance blind spot.
fn classify_point_strict(
    k: &Kernel,
    brep: &Brep,
    faces: &[PlanarFace],
    p: Point3,
    tol: f64,
    eps: f64,
) -> Result<StrictPoint> {
    let mut d_min = f64::INFINITY;
    let mut second_d_min = f64::INFINITY;
    let mut nearest: Option<&PlanarFace> = None;
    for face in faces {
        let d = point_to_face_distance_3d(face, p);
        if d < d_min {
            second_d_min = d_min;
            d_min = d;
            nearest = Some(face);
        } else if d < second_d_min {
            second_d_min = d;
        }
        if d_min <= eps {
            return Ok(StrictPoint::OnBoundary);
        }
    }

    // Use the body's normal tolerance when clear of all overlap faces, or a tightened
    // tolerance strictly below `d_min` inside the sub-tolerance band so a shallow penetration
    // (such as 5e-6 mm inside a 1e-5 mm tolerance) is never misclassified as OnBoundary.
    let query_tol = if d_min > 2.0 * tol {
        tol
    } else {
        (0.25 * d_min).max(eps * 0.25)
    };
    let mut classifier = BrepClassifier::of_brep(brep);
    let pc = match classifier.point_3d_classify(k, p, query_tol, true) {
        Ok(pc) => pc,
        Err(e) if e.is_cancelled() => return Err(e),
        Err(_) => return Ok(StrictPoint::Undecided),
    };
    Ok(match (pc.point_class(), pc.object()) {
        (PointClassType::Region, Some(EntityRef::Region(r))) => {
            if region_material(classifier.brep(), r)? {
                StrictPoint::Inside
            } else {
                StrictPoint::Outside
            }
        }
        _ => {
            // In the sub-tolerance band where `p` is strictly off every face (`d_min > eps`)
            // yet the B-rep's own face tolerance absorbed `point_3d_classify`, a unique
            // nearest planar face whose 2D interior contains `p`'s projection certifies the
            // exact side from its outward normal.
            nearest
                .filter(|face| {
                    d_min <= 2.0 * tol
                        && d_min + eps < second_d_min
                        && point_in_polygon_2d(&face.loops_2d, face.project_2d(p), eps)
                            == PolyClass::Inside
                })
                .map_or(StrictPoint::Undecided, |face| {
                    let signed = (p - face.origin).dot(face.normal);
                    if signed < -eps {
                        StrictPoint::Inside
                    } else if signed > eps {
                        StrictPoint::Outside
                    } else {
                        StrictPoint::Undecided
                    }
                })
        }
    })
}

fn check_vertices(
    k: &Kernel,
    from_faces: &[PlanarFace],
    other: &Brep,
    other_faces: &[PlanarFace],
    other_tol: f64,
    eps: f64,
) -> Result<Verdict> {
    let mut tested: Vec<Point3> = Vec::new();
    let mut undecided = false;
    for face in from_faces {
        for lp in &face.loops_3d {
            for &p in lp {
                if tested.iter().any(|&q| q.distance(p) <= eps) {
                    continue;
                }
                tested.push(p);
                k.check_cancelled("query::contact::planar_interiors_disjoint")?;
                match classify_point_strict(k, other, other_faces, p, other_tol, eps)? {
                    StrictPoint::Inside => return Ok(Verdict::No),
                    StrictPoint::Undecided => undecided = true,
                    StrictPoint::Outside | StrictPoint::OnBoundary => {}
                }
            }
        }
    }
    Ok(if undecided {
        Verdict::Undecided
    } else {
        Verdict::Yes
    })
}

fn check_edges(
    k: &Kernel,
    from_faces: &[PlanarFace],
    other: &Brep,
    other_faces: &[PlanarFace],
    other_tol: f64,
    eps: f64,
) -> Result<Verdict> {
    let mut seen_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut undecided = false;
    for face in from_faces {
        for edge in &face.edges {
            if edge.synthetic || !seen_edges.insert(edge.edge_id) {
                continue;
            }
            k.check_cancelled("query::contact::planar_interiors_disjoint")?;
            let dir = edge.end - edge.start;
            let len = dir.length();
            if !(len > eps && len.is_finite()) {
                undecided = true;
                continue;
            }
            let e_box = Aabb::from_segment(edge.start, edge.end, eps);
            let mut params = vec![0.0_f64, 1.0_f64];
            for other_face in other_faces {
                if !e_box.meets(other_face.bbox) {
                    continue;
                }
                let denom = dir.dot(other_face.normal);
                if denom.abs() <= 1e-12 * len {
                    continue;
                }
                let t = (other_face.origin - edge.start).dot(other_face.normal) / denom;
                if t > 0.0 && t < 1.0 && t.is_finite() {
                    params.push(t);
                }
            }
            params.sort_by(f64::total_cmp);
            let merged = dedup_sorted(&params, (eps / len).max(1e-12));
            for pair in merged.windows(2) {
                let (Some(&t0), Some(&t1)) = (pair.first(), pair.get(1)) else {
                    continue;
                };
                if (t1 - t0) * len <= eps {
                    continue;
                }
                let mid = edge.start + dir * (0.5 * (t0 + t1));
                match classify_point_strict(k, other, other_faces, mid, other_tol, eps)? {
                    StrictPoint::Inside => return Ok(Verdict::No),
                    StrictPoint::Undecided => undecided = true,
                    StrictPoint::Outside | StrictPoint::OnBoundary => {}
                }
            }
        }
    }
    Ok(if undecided {
        Verdict::Undecided
    } else {
        Verdict::Yes
    })
}

fn check_face_interiors(
    k: &Kernel,
    from_faces: &[PlanarFace],
    other: &Brep,
    other_faces: &[PlanarFace],
    other_tol: f64,
    eps: f64,
) -> Result<Verdict> {
    let mut undecided = false;
    for face in from_faces {
        k.check_cancelled(OP)?;
        let Some(pt) = face_interior_point_3d(k, face, eps)? else {
            undecided = true;
            continue;
        };
        match classify_point_strict(k, other, other_faces, pt, other_tol, eps)? {
            StrictPoint::Inside => return Ok(Verdict::No),
            StrictPoint::Undecided => undecided = true,
            StrictPoint::Outside | StrictPoint::OnBoundary => {}
        }
    }
    Ok(if undecided {
        Verdict::Undecided
    } else {
        Verdict::Yes
    })
}

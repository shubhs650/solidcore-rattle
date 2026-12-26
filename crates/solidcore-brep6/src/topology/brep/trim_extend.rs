// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::trim_extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep5::topology::brep::trim_extend::*;
use crate::methods::*;


use std::collections::BTreeMap;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::api_intersectors::intersect_curves;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::primitive::api_curves::create_line_segment;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::validation::CheckLevel;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::{Brep, EdgeId, FaceId};
use crate::EntityRef;

/// The grown face `g` made in `nb` (on its own copy of the plane, the upward use the same way
/// as the plane), as a [`Built`]. `nb`'s other faces are untouched; its cached topology is
/// refreshed.
///
/// # Errors
///
/// `Unsupported` where the curves make no face or a curve makes no edge of it; those of the
/// face constructor.
pub fn build_into(k: &mut Kernel, nb: &mut Brep, g: Grown) -> Result<Built> {
    let Grown {
        surface: grown,
        domain: grown_domain,
        counts,
        curves: all,
        tol,
    } = g;
    let mut curves = Vec::new();
    let mut orientations = Vec::new();
    let mut ends: Vec<(Option<EdgeId>, Point3, Point3, Curve)> = Vec::new();
    for c in &all {
        let iv = c.curve.natural_interval();
        let (a, z) = (
            c.curve.evaluate_point(k, iv.min())?,
            c.curve.evaluate_point(k, iv.max())?,
        );
        ends.push((c.from, a, z, c.curve.copy(k)?));
        curves.push(Some(c.curve.copy(k)?));
        orientations.push(c.orientation);
    }

    let made = {
        let mut state = ArenaNotifyState::new(&*nb);
        let mut env = state.env(None);
        let key_of = env.key_of;
        let this_face = |f: FaceId| key_of(EntityRef::Face(f));
        let region = nb.infinite_region();
        make_face_with_curves(
            k,
            nb,
            region,
            FaceCurvesInput {
                loops: counts,
                curves_3d: Some(curves),
                uv_curves: None,
                orientations,
                loop_points: Vec::new(),
            },
            grown,
            &grown_domain,
            OrientType::Same,
            None,
            &this_face,
            &mut env,
        )?
    };
    let face = made
        .face
        .ok_or_else(|| unsupported("the extended trim makes no face"))?;
    nb.refresh_cached_topology();

    // each new edge by its ends and its middle (two edges can share both ends: a half disc's
    // arc and chord, a hole of two half circles), each taken once: the old edge it continues,
    // or an added one
    let mut by_ends: BTreeMap<EdgeId, (Point3, Point3, Point3)> = BTreeMap::new();
    for ne in crate::topology::face::p4::edges(nb, face, None, false, None)? {
        let edge = nb.edge(ne)?;
        let [a, z] = edge.vertices;
        let middle = edge
            .curve
            .as_ref()
            .ok_or_else(|| unsupported("an edge of the extended trim without a curve"))?
            .evaluate_point(k, edge.interval.evaluate(0.5))?;
        by_ends.insert(ne, (nb.vertex(a)?.point, nb.vertex(z)?.point, middle));
    }
    // within ten of the tolerance: the face constructor merges vertices and shares curves
    // within its tolerance, and an edge's curve is within the tolerance of its vertices
    let close = |p: Point3, q: Point3| (p - q).length() <= 10.0 * tol;
    let mut edges: Vec<(EdgeId, EdgeId)> = Vec::new();
    let mut added = Vec::new();
    // the edges taken, for a curve the loop runs along twice
    let mut taken: BTreeMap<EdgeId, (Point3, Point3, Point3)> = BTreeMap::new();
    let matching = |pool: &BTreeMap<EdgeId, (Point3, Point3, Point3)>,
                    (a, z, curve): (Point3, Point3, &Curve)|
     -> Result<Option<EdgeId>> {
        for (&ne, &(p, q, middle)) in pool {
            if !((close(p, a) && close(q, z)) || (close(p, z) && close(q, a))) {
                continue;
            }
            if passes_through(k, curve, middle, 10.0 * tol)? {
                return Ok(Some(ne));
            }
        }
        Ok(None)
    };
    for (from, a, z, curve) in ends {
        if let Some(ne) = matching(&by_ends, (a, z, &curve))? {
            if let Some(v) = by_ends.remove(&ne) {
                taken.insert(ne, v);
            }
            match from {
                Some(old) => edges.push((old, ne)),
                None => added.push(ne),
            }
        } else if matching(&taken, (a, z, &curve))?.is_none() {
            // not the second use of an edge the loop runs along twice (a seam: the
            // constructor shares the two coincident curves as one edge)
            return Err(unsupported("a curve of the extended trim made no edge"));
        }
    }
    Ok(Built { face, edges, added })
}

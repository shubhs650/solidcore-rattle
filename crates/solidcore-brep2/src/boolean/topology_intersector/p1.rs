// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p1` has in this crate, besides all that the crates below have under this name.


use core::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::boolean::{
    BooleanFailure, BooleanStage, ClassificationStep, PlacedEntity, RelateSide,
};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ShapeMember;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::query::face::p2::BrepCacheFace;
use crate::surface::surface::certified_line::LinePasses;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p5::{DropPoint, DropPointOptions};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::{
    face_build_tolerances, prepare_face_surface_cache_state, prepare_face_trim_cache, FaceQueries,
    PreparedFaceQueries, PreparedTrimCache,
};
use crate::surface::surface_cache::{SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p2::is_closed_manifold;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};
use crate::EntityRef;

/// Not upstream (#15718): a vertex tolerance to grow, with the vertices its ball must not
/// reach: for each, its handle (`None` when it has none), a lower bound of its distance
/// and its stored tolerance.
pub struct Growth<K> {
    /// The vertex.
    pub vertex: K,
    /// Its grown tolerance.
    pub tolerance: f64,
    /// `(far vertex, distance lower bound, stored tolerance)` per far vertex.
    pub reach: Reach<K>,
}

/// A growth's far vertices: `(far vertex, distance lower bound, stored tolerance)` each.
pub type Reach<K> = Vec<(Option<K>, f64, f64)>;

/// Not upstream: the vertices of the groups of `covers` whose grown balls all stay clear of
/// every one of their far vertices, each with its grown tolerance (docs/booleans.md, "What
/// a vertex stands for"). A group is the vertices one definition made, which `relate` gives
/// one tolerance, the largest: each carries that one, and the group is taken or left
/// whole, since a vertex left at its stored tolerance would be raised to the others' all
/// the same. A far vertex is taken at the largest tolerance any of `growths` (applied
/// whatever is decided here, with the raises their edges cascade to their vertices) or of
/// `covers` would give it, or its stored one where that is larger: the answer for one
/// group does not depend on which of the others fit, so it is the same in any order. A
/// NaN distance or tolerance passes no test, and that group is left out.
pub fn covers_staying_clear<K: Copy + PartialEq>(
    growths: &[Growth<K>],
    covers: &[Vec<Growth<K>>],
) -> Vec<(K, f64)> {
    let grown = |far: Option<K>, stored: f64| {
        growths
            .iter()
            .chain(covers.iter().flatten())
            .filter(|h| far == Some(h.vertex))
            .fold(stored, |t, h| t.max(h.tolerance))
    };
    covers
        .iter()
        .filter(|group| {
            group.iter().all(|g| {
                g.reach
                    .iter()
                    .all(|&(far, apart, stored)| g.tolerance + grown(far, stored) < apart)
            })
        })
        .flatten()
        .map(|g| (g.vertex, g.tolerance))
        .collect()
}

// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
pub(crate) use ::solidcore_geometry6::topology::face::p3::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};
use crate::mass::loop_moments::{
    pieces_length, projected_area_sign, sign_cuts, CoordinatePlane, LoopPiece,
};
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as qf2;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::topology_traverser::face_edges;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId,
};
use std::collections::BTreeMap;

/// Not upstream: the key of the 3D walk of a face loop ([`loop_orientation_walk`]), the digest
/// of all it reads: face `f`'s surface, tolerance and parameter domain
/// ([`check_memo::surface_id`]); for each of `edgeuses` in order its sense and its edge's curve,
/// interval and tolerance ([`check_memo::edge_geometry_id`]); the B-rep's tolerance, which sets
/// the floor of the planar shortcut ([`planar_loop_orientation`]); all under the kernel's inputs
/// ([`check_memo::salt`]). The walk reads no vertex position and not the face's sense on its
/// surface. Its answer is a function of these alone (its sample budget and passes are
/// constants), so a loop met again with the same content walks to the same answer: a blend's
/// candidate results, refused and built again with other edges, carry the same corner patch,
/// each walked again at seconds a time. `None` when the memo is off, or a part has no digest (a
/// blend's own definition).
pub fn loop_walk_key(k: &Kernel, b: &Brep, f: FaceId, edgeuses: &[EdgeuseId]) -> Option<ContentId> {
    let mut d = Digest::new();
    d.tag(0x100F);
    d.hashed(&check_memo::salt(k, false)?);
    d.hashed(&check_memo::surface_id(b, f)?);
    d.f64(b.tolerance());
    d.usize(edgeuses.len());
    for &eu in edgeuses {
        d.hashed(&eu1::orientation(b, eu).ok()?);
        d.hashed(&check_memo::edge_geometry_id(b, eu1::edge(b, eu).ok()??)?);
    }
    Some(d.finish())
}

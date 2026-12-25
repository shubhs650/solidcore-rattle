// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::coincident_strip` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::curve::proximity::foot_on;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d, USE_DEFAULT};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::{object_zone_tol_3d, ClassObject, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::math::gamma;
use crate::surface::normal_cone::{may_have_normal_cones, seam_strip_width};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::face::p2 as face_p2;
use crate::topology::proto_topology::DeclaredContact;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, Brep, EdgeId};

use super::p1::{can_imprint, ignore_soft, FaceIntersection};

/// A face pair's intersection as `intersect_topology` keeps it until the proto topology is
/// made: the two faces, whether their surfaces coincide, the intersection and its single
/// points.
pub type FacePairIntersection<O> = (O, O, bool, FaceIntersection<O>, Vec<Point3>);
